# 底盘运动控制说明（motor_control）

> 2026-12-16 A 批已落地：锁存软件急停、USART3 遥测、诊断计数、看门狗与栈溢出保护。**完整协议/遥测字段表/CLI 以 [tools/host/README.md](../../../tools/host/README.md) 为上位机真源**；C 协议常量在 [`log/host_protocol.h`](../log/host_protocol.h)。本页说明模块职责与使用要点。

## 1. 模块职责

```
USART3 二进制帧 ─▶ comm 任务：解析/校验/入队（不碰硬件、不改共享参数）
                         │
                         ├─ 普通队列：速度、舵机、pid/ff、store/dump、遥测频率
                         └─ 紧急队列：0x03 急停 / 0x04 解除（独立，不被速度淹没）
                                         ▼
motor 任务（10 ms，优先级 5，唯一所有者）
  ├─ 优先处理急停/解除 → 强制零目标/零补偿/零 CCR
  ├─ 消费普通命令：锁存中丢弃速度、舵机；调参/存储等由本任务落到状态
  ├─ encoder_update → 低通实测 rpm
  ├─ 差速运动学 v,w → 左右目标 rpm → 斜坡 → 增量式 PID + 前馈/补偿 → PWM
  ├─ 50 Hz 文本 pid_l/pid_r；默认 20 Hz USART3 遥测 0x81
  ├─ 停车后执行待处理 Flash 请求
  └─ 最后喂 IWDG
```

- 只做轮速内环，**不含 IMU 航向融合**；yaw 现在只进遥测/诊断，不参与控制。
- `comm` 只解析和投递。`motor` 任务是两轮、舵机、调参参数、待执行存储请求的唯一写者；`motor_control_get_health()` 供 `stat` 在短临界区读快照。
- 上电默认零目标；收到有效速度后先经过 1500 rpm/s 斜坡；IWDG 启动后只有 `motor` 任务每周期喂狗。

## 2. 串口分工与帧格式

| 口 | 波特/格式 | 对端 | 内容 |
|---|---|---|---|
| USART3 PD8 TX/PD9 RX | 115200 8N1 TTL | 上位机 USB-TTL | 下行 0x01–0x07，上行 0x81 遥测v2/0xFF 错帧 |
| USART1 PA9 TX/PA10 RX | 115200 8N1 TTL | HORCO 的 COM30/USB-TTL | 文本命令、所有文本日志；不解析二进制控制 |
| USART2 PD5/PD6 | 115200 8N1 | 汇电籽-601 | 姿态输入，只读 |

USART3 帧沿用 `uart_protocol`：

```
AA 55 | DEV=01 | CMD | LEN | PAYLOAD[LEN] | CKSUM
```

- 多字节字段小端；LEN 最大 64；CKSUM=CRC-8/SMBUS(poly 0x07, init 0)，覆盖 `DEV..PAYLOAD`。
- 发送端整帧写出；LEN 现在要求与命令严格匹配，旧的非规范超长 payload 会被拒绝。
- 未知 CMD 或 LEN 非法，回 `AA 55 01 FF 01 <原CMD> CRC8`。0x01/0x02 成功依然无专门 ACK，要确认实际动作请用遥测。

## 3. 下行命令

| CMD | LEN | Payload | 说明 |
|---:|---:|---|---|
| 0x01 | 4 | `int16 v_mm_s, int16 w_mrad_s` | 线速度 mm/s（+前进）、角速度 mrad/s（+逆时针）；固件钳到 ±1000 / ±3000 |
| 0x02 | 2 | `int16 angle_deg` | 舵机 0–180°，超范围钳位；经 motor 任务执行，锁存中丢弃 |
| 0x03 | 0 | 无 | 锁存软件急停 |
| 0x04 | 0 | 无 | 静止时解除急停，不恢复旧速度 |
| 0x05 | 1 | `uint8 hz` | 遥测频率 0（关）或 1–50 Hz，默认 20 Hz |

`0x01` 必须周期发送（建议 50 Hz）。**300 ms** 没有新帧 → 有效指令变为零 → 正常斜坡减速并刹车（这是普通断流超时，不是急停）。
`0x04`/文本 `clear` 是否成功看遥测 flags；遥控调参等待期请优先用遥测/CSV，不要只靠 USART1 文本日志，因为日志队列仍可能在拥塞时丢行（`stat` 可查看计数）。

示例帧（旧示例校验值保留）：

| 动作 | 完整帧 HEX |
|---|---|
| 速度归零 | `AA 55 01 01 04 00 00 00 00 79` |
| 前进 200 mm/s | `AA 55 01 01 04 C8 00 00 00 63` |
| 前进 300 mm/s + 左转 500 mrad/s | `AA 55 01 01 04 2C 01 F4 01 73` |
| 原地左转 1000 mrad/s | `AA 55 01 01 04 00 00 E8 03 9B` |
| 原地右转 1000 mrad/s | `AA 55 01 01 04 00 00 18 FC 7C` |
| 舵机 90° | `AA 55 01 02 02 5A 00 16` |
| 锁存急停 | `AA 55 01 03 00 54` |
| 解除急停 | `AA 55 01 04 00 3F` |
| 遥测 20 Hz | `AA 55 01 05 01 14 AF` |
| 遥测关闭 | `AA 55 01 05 01 00 C3` |

## 4. 软件急停（A 批核心）

- **入口**：USART3 `0x03` 或 USART1 文本 `stop`。进入独立紧急队列，motor 任务每 10 ms 周期首先处理。
- **进入**：清 `cmd`（v=w=0、时间戳作废）；对两轮直接 `pid_manual`、清 `target/trim/duty/kick/cmd`，`motor_set_speed(0)`——TIM CCR 写 0，TB6612 刹车；**不走正常减速斜坡**。锁存标志 `estop_latched=1`；`estop_count` 每次进入只加一，重复 stop 不重复计数，也不重复刷 `estop:LATCHED`。
- **锁存期间**：新的 0x01/0x02 被丢弃；允许读/调参/dump/遥测配置。舵机保持最后位置，不断电、不自动回中；软件急停也不切断电源。
- **解除**：`clear` 或 `0x04`。只有两轮实测低通 rpm 绝对值均 <5 且目标为零时才生效；否则保持锁存并回 `estop:CLEAR_REJECT`。成功时先排空普通队列积压命令，再清锁定并回 `estop:CLEARED`。旧速度不会复活：**解除生效后必须由上位机发一个新速度帧**。
- **不是安全回路**：只覆盖控制任务正常运行时的软件停车；控制任务挂死由 IWDG（标称约 2 s）兜底复位，但复位后电机引脚为复位输入态，实际驱动板是否可靠停止需按实车上下拉/断电波形验收。最终安全仍是独立切断动力。

`stop`/`clear` 经 comm 入队，本身回显异步：以 `estop:LATCHED/CLEARED/CLEAR_REJECT` 与遥测 flags 为准；`console:ERR` 仅代表参数/入队失败。

## 5. 文本调参（USART1，不是 USART3）

ASCII 行 `\n` 结尾，单行 ≤64 B，小写。

| 命令 | 例子 | 说明 |
|---|---|---|
| `pid:<loop>,<kp>,<ki>,<kd>` | `pid:0,4,15,0` | 0=左 1=右；校验后入普通队列，由 motor 任务生效，回 `param:PID_OK` |
| `ff:<loop>,<kff>,<deadband>` | `ff:0,3.2,90` | 同上，回 `param:FF_OK` |
| `store:<0\|1\|2>` | `store:1` | 0=Flash 加载、1=保存、2=恢复默认；任务回 `param:REQ` 后停车/最多等 2 s 再执行，结果 `param:LOADED/SAVED/DEFAULT/*_FAIL` |
| `dump[:0]` | `dump` | 由 motor 任务输出当前参数，异步于命令行回显 |
| `stop` | `stop` | 锁存急停 |
| `clear` | `clear` | 请求解除 |
| `stat` | `stat` | 诊断，字段见顶层 README §5.4 |
| `imu` / `cal` / `help` | — | 601 观测/校准/帮助（`cal` 不自动停车，校准约 5 s 期间必须静止） |

合法范围：`kp≤20, ki≤200, kd≤1, kff≤10, deadband≤300`；`loop` 必须恰为 0 或 1。参数默认 `kp=3, ki=12, kd=0, ff=3, deadband=80`，Flash 版本 `0x4D01`，上电自动尝试加载。`store:1` 完成后不要立即断电；`store:2` 仅恢复 RAM 默认，需再 `store:1` 才写 Flash。

A 批已去掉 `req/req_tick` 跨任务写法；所有写入都在 motor 任务内顺序完成。极端突发（队列满）命令返回 `ERR_TIMEOUT`，comm 以 `console:ERR`/0xFF 体现。

## 6. 上行遥测与日志

- **USART3 遥测 0x81**：默认 20 Hz，56 B payload，v1。完整字段/偏移/flags 与 Python 解码见 [tools/host/README.md](../../../tools/host/README.md#4-上行遥测-0x81板--pc)。它包含有效指令、实测速度、左右目标 rpm/占空比、yaw/有效年龄、急停、看门狗复位等；是后续调底盘的主观测数据。
- `CMD_FRESH` 只在本次上电或解除急停后**确实收到过上位机速度帧**且未超过300 ms时置位；开机隐含的零目标、急停解除后的状态都不会把它置位。`target/meas/duty` 在超时/急停时均为0。
- **USART1 文本**：`pid_l:`/`pid_r:` 50 Hz，5 个 float：`target_rpm, meas_rpm, trim, duty, count`；`imu:` 1 Hz，`yaw,pitch,roll`；另有 `param:*`、`servo:<deg>`、`estop:*`、`proto:ERR`（最多每秒一条，之后合并计数）。`app_log` 队列已从 8 扩到 16，最终台架 `log_stats.dropped=0`，但极端洪泛仍可能丢，`stat` 的 `log_stats`/`heap_stats` 可观测；调参精确记录请用遥测/CSV。
- `stat` 新增 `imu_stats/log_stats/ctrl_stats/reset_cause/task_stack/heap_stats/proto_stats`；`ctrl_stats` 含 overrun 次数、最大迟到 ms、急停次数、遥测序号/失败数。字段顺序见顶层 README §5.4。

## 7. 运动学与原有速度环（未改增益/机械参数）

| 参数 | 当前值 |
|---|---|
| 控制周期 | 10 ms（100 Hz） |
| 轮径 `WHEEL_D_M` / 轨距 `TRACK_M` | 0.047 m / 0.177 m（实测名义值） |
| 编码器 `COUNTS_PER_REV` | 60000（500线×4×30） |
| 限幅 | v ±1.0 m/s、w ±3.0 rad/s、单轮 ±400 rpm、PWM ±1000 |
| 斜坡 | 目标 1500 rpm/s |
| 起步补偿 | 前 15 个周期（150 ms）开环给 ff·target + deadband，之后增量 PID |
| 实测低通 | α=0.4，近零(<0.01 rpm)归零 |

`v_l = v − wB/2`，`v_r = v + wB/2`；`rpm = v_wheel·60/(πD)`；遥测 `meas_v/meas_w` 用左右轮低通实测反算，用名义轮径/轨距，未经定位标定。底盘调参建议先低速、架空，再落地；速度内环 PID 当前与 A 批前相同。

A 批新增的 `motor_control_get_health()`/遥测中 `meas_w` 是编码器换算式观测；**不是陀螺仪测得角速度**。B1 初版代码已加入**显式启用**的航向保持，见下节和 [上位机说明 §4.1](../../../tools/host/README.md)。

## 8. B1 航向保持与遥测 v2（2026-12-17 初版，待动态验证）

- 新命令 `0x06 int16 delta_ccw_cdeg`（±18000，+左/CCW）、`0x07 release`。0x06 以当时原始 yaw 为基准，`turned_ccw=-wrap(yaw_now-yaw_ref)`，`error=wrap(target-turned)`；只在有新鲜0x01且v≠0时运行 `w=clamp(Kp*error+I,±0.80rad/s)`，忽略0x01的w；v=0/断流不补转。
- 初始增益 `Kp=0.020 (rad/s)/°，Ki=0.005 (rad/s)/(°·s)`，积分限±0.25rad/s。**未做手转/落地动态验证，不能视为已调好，更不能直接上地高速使用。** IMU无效/年龄>250ms时mode=2/YAW_FAULT、清速度/积分、拒绝0x01并正常减速；0x07或恢复后重发0x06解除。急停回直接模式，清旧速度。
- 遥测 v2 LEN64：增加 yaw_target_cdeg / yaw_error_cdeg / yaw_cmd_mrad_s / reserved；mode0直接/1保持/2故障，flags bit7/8。旧v1解码仍保留在Python工具用于重放。
- 后续WCH COM18实机结果（顶层README §7.5）：20Hz实收v2、0x06/0x07开关、v=0不驱动轮、手转左90°时yaw下降90.26°且误差-9026cdeg、IMU失效约75ms进FAULT均已验证；**非零v闭环响应/增益未测试，不宣称航向闭环已验收**。

## 9. 后续 B 批方向（底盘调稳后）

1. 用遥测/CSV 实测定量：手转车 yaw 符号/比例与 0/360 跨零、低速直行外环增益和打滑；现行架空速度环数据见顶层 README §7.3。
2. 航向保持通过后再实现定距/定角运动原语及完整状态码。不要直接凭空拟合增益。
3. 之后才接舵机“抬抛物线框”的标定/动作编排与目标识别；舵机当前只是原有 0x02 直写角度，由 motor 任务异步执行。
