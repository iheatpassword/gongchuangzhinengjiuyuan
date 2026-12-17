# 履带车上位机工具与协议（A/B1 + N10 安全层，遥测 v3）

> **2026-12-18 当前实车链路（优先于下文历史说明）**：USART3 上位机改接 **HORCO COM19**（serial `a60fe966`）；COM30（`1b207a35`）仍是 USART1 文本调试/SWD。当前遥测为 **v4 LEN=92**；新增 `gc_host.turn`（二进制0x08固件自动原地转，终态 flags bit11 DONE/bit12 FAILED）及 mode1 停车 flags bit9 BRAKING/bit10 TRIMMING。`_wait_live_telemetry` 已改37Hz标记并用序号/uptime过滤驱动重放。600调参与阶段一的状态、门槛缺口及原始证据索引见 [600底盘整定与阶段一工作记录](../../reports/600底盘整定与阶段一_工作记录.md)。下文 WCH/旧增益/旧遥测版本描述是历史记录。

本目录是 PC 侧测试工具，不参与 STM32 构建。核心 `gc_host/protocol.py` 不依赖第三方库；只有真正打开串口时才需要 `pyserial`。

> **串口别接错**：这些命令走 **USART3（PD8 TX / PD9 RX，115200 8N1，3.3 V TTL，共地）**。HORCO 探针的 COM30 是 **USART1**，只说话文本控制台/日志，不能运行本 CLI，也不是 0x01 控制口。
>
> **先架空履带、手边可切断电机动力**。软件急停与看门狗不是独立安全回路；A 批已在架空带速下验证过急停/复位，见 `reports/有线探针验收与架空调参记录.md`；落地载重仍是下一道安全边界。

## 1. 安装与运行

```powershell
cd tools/host
python -m pip install -r requirements.txt    # 仅 pyserial

# 监视：首次发 0x05 打开 20 Hz 遥测，并保存全部字段到 CSV
python -m gc_host monitor --port COM7 --hz 20 --csv ..\..\reports\run.csv --duration 20

# 持续给速度：50 Hz 发 0x01，持续 2 s；正常结束自动补发零速
python -m gc_host drive --port COM7 --v 150 --w 0 --seconds 2 --rate 50

# 阶跃实验：0.5s零速 → 2.5s 200mm/s → 1.5s零速；要求实时遥测，边发边录50Hz CSV
python -m gc_host step --port COM7 --v 200 --w 0 --pre 0.5 --on 2.5 --post 1.5 --rate 50 --hz 50 --csv ..\..\reports\step.csv

# 用 UART1 控制台读/改参数（不是 USART3）
python -m gc_host console --port COM30 --cmd dump --wait 0.5

# 离线分析 step 的 CSV（无串口依赖）：数据完整性、超调、上升/稳态/调节时间
python -m gc_host.analyze ..\..\reports\step.csv
python -m gc_host console --port COM30 --cmd "pid:0,3.5,18,0" --wait 0.4

# 单独锁存急停（一帧即锁存；脚本发 3 帧冗余）
python -m gc_host estop --port COM7

# 仅当车辆静止时解除，并等遥测确认 ESTOP_LATCHED 清零；不会发速度
python -m gc_host clear --port COM7
```

- 在 `tools/host` 下运行也可用 `$env:PYTHONPATH=(Get-Location).Path` 后再 `python -m gc_host ...`。
- **HORCO/WCH/Windows 可能重放旧缓存**：打开串口或改波特率后，可能先涌出一批旧遥测；WCH下这些帧还会成批同时到达，host到达间隔不能当新鲜度时钟（实测同一host时刻收到20多帧）。`_open_serial` 清输入；`step`/`clear` 的 `_wait_live_telemetry()` 改为**频率握手**：先请求一个不同的标记频率（expected=5时用10，否则用5），收到固件实际发出该标记频率的帧才证明新命令已执行；随后清残留、请求目标频率并接受其帧。旧缓存不会让过期的 `latched=0` 放行动作。`drive` 仍是原60ms宽松预读（正式调参请用`step`）。
- `drive` **正常结束**补发 5 帧零速（走正常斜坡，不锁存）；**Ctrl-C 或串口中途写失败**会立即补发 `0x03` 急停并保持锁存（退出码 130），要显式 `clear` 后才会再次接受运动。串口彻底断了时，仍有固件的 300 ms 链路超时和外部断电兜底。
- `monitor` 默认连续运行、3 s 无有效遥测退出码 2；`--every N` 降屏显频率但 CSV 写所有帧。CSV 每一行对应一个遥测快照、含 flags 原始整数值。
- `step` 必须先收到实时遥测且未锁存才允许运动（无遥测退出2、锁存退出3）；正常结束发零速；异常/Ctrl-C发急停。`--hz` 默认50，**当前WCH链路建议用 `--hz 20 --rate 20`**（20Hz下10s实测连续无缺帧；50Hz一次手转/轮动压测中出现丢帧/CRC错/乱序，未确认是WCH驱动还是接线扰动，不要默认50Hz）。CSV列增加 `host_time_s,phase,command_v_mm_s,command_w_mrad_s`；phase 为 `pre/on/post`。
- `step --yaw-hold-cdeg <±18000>`（可选，B1）：先发0x06并等遥测确认mode=1且target相等，才允许开始0x01阶跃；`--w`必须0。CSV多一列`yaw_hold_cdeg`，可直接观察`yaw_target_cdeg/yaw_error_cdeg/yaw_cmd_mrad_s/mode`；正常结束时先发零速再发0x07释放，异常发急停（自动退出航向）。如果运行中看到mode=2会拒绝继续控制。WCH建议同时`--rate 20 --hz 20`，不要把它用于未获准的落地高速试验。
- `step --max-loop-gap`（默认0.25s）：主机控制循环若被调度停顿超过此时间，立即中止、发送锁存急停并抛出错误，不会在恢复后继续速度阶段；这是为防止固件300ms失联保护已把车刹停、主机醒来又自动续跑。CSV的`host_time_s`是主机收到遥测的时刻，WCH可能延迟批量交付，不能用它判断车何时动；请用遥测`uptime_ms/cmd_*/target_rpm_{left,right}`。
- `clear` 同样等实时遥测确认解锁，避免把旧缓存当回执。`estop` 是一发式，不读回执；用 `monitor` 或 `clear` 的遥测确认；`clear` 超时退出1（仍锁存/仍在动/遥测没回）。
- `--port`：`monitor/drive/step/estop/clear` 是接到 USART3 的适配器口；**当前实际用 WCH USB串口 COM18**（用户换线后HORCO COM19不在位）；`console` 用HORCO USART1 **COM30**。当前链路实测见 §6.2。pyserial可装在 `tools/host/.deps`（已忽略），运行时PYTHONPATH含它和`tools/host`。

## 2. 下行命令（PC → 板）

帧：`AA 55 | DEV=01 | CMD | LEN | PAYLOAD[LEN] | CRC-8/SMBUS(DEV..PAYLOAD)`。多字节小端，payload ≤64。

| CMD | 名称 | LEN | PAYLOAD |
|---:|---|---:|---|
| 0x01 | 速度 | 4 | `int16 v_mm_s, int16 w_mrad_s`；+v 前进、+w 逆时针。固件限幅 ±1000 mm/s、±3000 mrad/s |
| 0x02 | 舵机 | 2 | `int16 angle_deg`，0–180°，超范围钳位。A 批仅保留既有功能；锁存时丢弃 |
| 0x03 | 锁存软件急停 | 0 | 无 |
| 0x04 | 解除急停 | 0 | 无；车辆静止才生效 |
| 0x05 | 遥测频率配置 | 1 | `uint8 hz`，0=关闭，1–50=约此频率，默认 20 |
| 0x06 | 航向保持（B1实验） | 2 | `int16 delta_ccw_cdeg`，相对使能瞬间车体的期望CCW转角，+左转，范围±18000（±180°）；使能后忽略0x01的w，由yaw外环输出w |
| 0x07 | 退出航向保持 | 0 | 回直接速度模式；清旧速度，必须重新发0x01 |

**LEN 现在是严格相等**（0x01=4、0x02=2、0x03/04=0、0x05=1、0x06=2、0x07=0）；不合法或未知命令的应答仍是 `AA 55 01 FF 01 <原CMD> CRC8`。沿用旧 `motor README` 里 LEN 更大的非规范帧会被拒绝。

0x01/0x02 成功受理仍**没有专用 ACK**。判断“车到底执行了”要看 0x81 遥测：`flags`、`cmd_*`、`meas_*`、`target_rpm_*`、`duty_*`、`payload.imu_*`。

常用示例帧（仍与 README 的旧示例兼容）：

| 动作 | 完整帧（HEX） |
|---|---|
| 速度归零 0x01 | `AA 55 01 01 04 00 00 00 00 79` |
| 前进 200 mm/s，不转 | `AA 55 01 01 04 C8 00 00 00 63` |
| 前进 300 mm/s、左转 500 mrad/s | `AA 55 01 01 04 2C 01 F4 01 73` |
| 锁存急停 0x03 | `AA 55 01 03 00 54` |
| 解除急停 0x04 | `AA 55 01 04 00 3F` |
| 遥测设 20 Hz | `AA 55 01 05 01 14 AF` |
| 关闭遥测 | `AA 55 01 05 01 00 C3` |
| 航向保持0°（当前直行基准） | `AA 55 01 06 02 00 00 C0` |
| 左转目标+90°（相对使能瞬间） | `AA 55 01 06 02 28 23 2F` |
| 退出航向保持 | `AA 55 01 07 00 00` |

## 3. 软件急停语义（A 批）

- `stop`（USART1 文本）与 `0x03`（USART3 二进制）进入同一“紧急队列”，优先于普通命令队列，不会被 50 Hz 速度帧挤掉。
- 生效时：清除当前速度目标与时间戳，**不经过 1500 rpm/s 斜坡**；两轮 `cmd/target/trim/duty/kick` 清零、PID 切手动、`motor_set_speed(0)` → TIM CCR 写 0、TB6612 两方向输入置刹车；`estop_latched=1`，进入次数 `estop_count` 加一（重复 `stop` 不重复计数）。
- 锁存期间：0x01 与 0x02 入普通队列后直接丢弃（0x01 仍返回到“已入队”，不会触发 0xFF 错帧风暴）；调参/dump/读状态/改遥测频率仍可用。**舵机保持在最后位置，不主动卸力/断电。**
- 解除条件：`|左轮 meas rpm| < 5` 且 `|右轮 meas rpm| < 5`（以及目标接近 0，实际已被急停归零）。不满足则回 `estop:CLEAR_REJECT`、继续保持锁存；遥测 flags 仍是 `ESTOP_LATCHED`。
- 解除成功：**先排空普通队列中所有积压命令**，再清锁存并回 `estop:CLEARED`；旧速度/旧目标不保存、不恢复。之后的上位机必须发新的 0x01 才会再动。
- 急停不是断电；解除前确认周边安全。静止（无速度）链路断流仍沿用原 300 ms 超时，但它是“正常斜坡归零”，不是急停。

## 4. 上行遥测 0x81（板 → PC）

**N10 安全层起固件默认发 v3：`DEV=01, CMD=0x81, LEN=88, payload v3`**。每帧线上94 B（含6 B开销）；20 Hz约1880 B/s。解码器仍兼容旧 v2 LEN=64/线上70 B 与 v1 LEN=56/线上62 B，用于重放已有CSV/bin。`UART_PROTO_MAX_PAYLOAD` 已从64提到96以容纳 v3。UART3发送从motor异步入队；`telemetry_drops`（饱和u16）和`stat ctrl_stats/uart3`可查失败。Python测试共38项。

v3 长度固定88（v2=64、v1=56；旧版本不识别扩展字段）。version错误或长度不符报 `ProtocolError`。字段偏移：

| Off | Size | 类型 | 字段 | 说明 |
|---:|---:|---|---|---|
| 0 | 1 | u8 | `version` | 固件发送=3；解码器也接受1/2（缺省的新字段为0） |
| 1 | 2 | u16 | `flags` | 位见下表 |
| 3 | 1 | u8 | `mode` | 0=直接速度，1=航向保持，2=航向IMU故障（锁住速度直到0x07/0x06重试） |
| 4 | 4 | u32 | `sequence` | 每次发送尝试 +1；丢帧会体现为跳号 |
| 8 | 4 | u32 | `uptime_ms` | 上电 tick 换算 ms（约 49.7 天回绕） |
| 12 | 4 | u32 | `estop_count` | 进入锁存的累计次数 |
| 16 | 4 | u32 | `ctrl_overruns` | 控制环迟到 ≥2 tick 的累计次数 |
| 20 | 2 | u16 | `ctrl_max_late_ms` | 启动以来最大迟到 ms（本周期实际 tick 差） |
| 22 | 2 | u16 | `telemetry_hz` | 当前配置频率，0=关 |
| 24 | 2 | i16 | `cmd_v_mm_s` | 当前**有效**线速度指令；超时/急停时 0 |
| 26 | 2 | i16 | `cmd_w_mrad_s` | 当前有效角速度指令；直接模式来自0x01（超时/急停0）；航向保持时是外环最终输出 |
| 28 | 2 | i16 | `meas_v_mm_s` | 两轮低通实测换算的线速度 mm/s |
| 30 | 2 | i16 | `meas_w_mrad_s` | 由左右轮实测差换算的角速度 mrad/s，+逆时针 |
| 32 | 4 | f32 | `meas_rpm_left` | 左轮实测 rpm，低通后（可为负/小数） |
| 36 | 4 | f32 | `meas_rpm_right` | 右轮实测 rpm |
| 40 | 2 | i16 | `target_rpm_left` | 斜坡后目标 rpm（取整） |
| 42 | 2 | i16 | `target_rpm_right` | 同上右轮 |
| 44 | 2 | i16 | `duty_left` | 最终 PWM −1000..1000；急停/停车为 0 |
| 46 | 2 | i16 | `duty_right` | 同上右轮 |
| 48 | 4 | f32 | `yaw_deg` | 601 yaw，度；仅 IMU_VALID=1 时有意义，否则 0 |
| 52 | 2 | u16 | `imu_age_ms` | 最近有效帧年龄；无效时为 0xFFFF |
| 54 | 2 | u16 | `telemetry_drops` | 遥测入队/编码失败累计（饱和） |
| 56 | 2 | i16 | `yaw_target_cdeg` | v2新增：相对使能瞬间原始yaw的期望CCW转角×100，+左转；直接/故障0 |
| 58 | 2 | i16 | `yaw_error_cdeg` | v2新增：wrap到(-180,180]的CCW航向误差×100；直接/故障0 |
| 60 | 2 | i16 | `yaw_cmd_mrad_s` | v2新增：航向外环输出mrad/s（保持模式）；否则0 |
| 62 | 2 | u16 | `reserved` | v2新增：0 |
| 64 | 1 | u8 | `safety_state` | v3新增：0=INIT(未取得完整覆盖，禁止运动) 1=READY 2=RISK_LATCHED 3=FAULT_LATCHED |
| 65 | 1 | u8 | `safety_coverage_pct` | 新鲜扇区百分比 0..100（72 个 5° 扇区） |
| 66 | 1 | u8 | `safety_fresh_sectors` | 年龄≤300ms 的扇区数 0..72 |
| 67 | 1 | u8 | `safety_flags` | v3：bit0=安全层锁存中；其余保留0 |
| 68 | 2 | u16 | `safety_reason` | bit0=前方风险 bit1=后方风险 bit2=旋转风险 bit3=NO_DATA bit4=COVERAGE bit5=QUALITY |
| 70 | 2 | u16 | `safety_nearest_mm` | 全向最近有效距离；无数据 0xFFFF |
| 72 | 2 | i16 | `safety_nearest_angle_cdeg` | 最近扇区中心角（车体坐标，+CCW/左，度×100） |
| 74 | 2 | u16 | `safety_front_mm` | 车头 ±45° 内最小距离；无数据 0xFFFF |
| 76 | 2 | u16 | `safety_frame_age_ms` | 最新合法N10帧年龄；从未收到 0xFFFF |
| 78 | 2 | u16 | `safety_latch_count` | 上电以来安全层锁存次数 |
| 80 | 2 | u16 | `safety_max_latency_ms` | READY且运动时观测到的最坏最新帧年龄 |
| 82 | 4 | u32 | `safety_last_brake_ms` | 最近一次安全层强制制动时的固件 uptime_ms；无=0xFFFFFFFF |
| 86 | 2 | u16 | `safety_last_brake_age_ms` | 距最近安全制动的毫秒数；无=0xFFFF |

Flags（u16）：

| 位 | 名称 | 含义 |
|---:|---|---|
| 0 | `ESTOP_LATCHED` | 软件急停锁存中 |
| 1 | `CMD_FRESH` | 当前速度指令在 300 ms 内且未锁存 |
| 2 | `IMU_VALID` | 601 有数据且 `imu_age_ms ≤ 1000`（当前校准/无帧/超期则清） |
| 3 | `WATCHDOG_ENABLED` | IWDG 启动成功、正在周期喂 |
| 4 | `RESET_WATCHDOG` | 本次启动由 IWDG 复位引起（来自复位时 `RCC->RSR`） |
| 5 | `LEFT_PID_ON` | 左轮闭环进行中 |
| 6 | `RIGHT_PID_ON` | 右轮闭环进行中 |
| 7 | `YAW_HOLD` | 航向保持模式进行中 |
| 8 | `YAW_FAULT` | 航向保持因IMU无效/超时进入故障，速度被忽略 |
| 9..15 | 保留 | 解析器应忽略 |

注意：`meas_*` 是编码器换算实际状态；`yaw_deg` 是IMU原始yaw（0..360）。B1航向保持尚需**落地/手转车体**验证符号、增益和稳定性，只有显式发0x06才激活，默认/现有step仍为直接模式。还没有里程计/定距/定角等运动原语。

### 4.1 B1 航向保持（实验，待动态验证）

- 使能0x06：要求IMU新鲜（≤250ms）；成功记录当前原始yaw为基准，mode=1/flags YAW_HOLD，清掉旧速度，所以主机需继续/随后按50Hz发0x01提供v；**0x01中的w被忽略**。`delta_ccw=0`即保持直行航向；当前实现把yaw减小视为左转(CCW)，由硬件实测方向决定。
- 外环只在有新鲜且非零v时工作；v=0或断流时不自行原地补转。外环输出 `w` 经差速运动学给两轮；初始 `Kp=0.020 (rad/s)/°`、`Ki=0.005 (rad/s)/(°·s)`，积分限±0.25rad/s，输出限±0.80rad/s。**增益只经过离线构建，尚未实车/手转验证，不应直接上地高速跑。**
- IMU无数据/超250ms：自动进 `mode=2/YAW_FAULT`，清速度与积分、拒绝0x01，轮速按正常斜坡受控降到0；`yawhold:IMU_LOST`文本日志。此时发0x07回到直接模式，或IMU恢复后重新发0x06（都需重新发0x01）。
- 0x07退出：清旧速度、积分、目标，mode=0；主机必须重发0x01。急停同样把航向模式清回direct，解除后不会恢复旧目标。
- 手动旋转验证建议：保持架空且不发0x01 → 发0x06 delta0 → 手转车体左转约30°，观察 `yaw_deg`、`yaw_error_cdeg` 应为正(CCW)误差；右转误差为负。确认符号/比例后，再做低速直行闭环与增益调整，最后才地面验证。

## 5. 离线测试与扩展

```powershell
cd tools/host
python -m unittest discover -s tests -v
```

当前 **43 项**：旧文档示例帧仍逐字节一致、CRC、新帧、全字段遥测黄金向量、range 校验、粘包/拆包/坏 CRC/坏长度重同步、CLI 正常结束零速与中断发急停、主机循环停顿>max-loop-gap时锁存急停不续跑、WCH成批缓存的频率握手/标记未确认超时、`gc_host.analyze` 的已知阶跃指标/缺失帧检测/未收敛不掩盖/航向误差汇总/编码器运动学积分/WCH延迟交付按固件cmd与uptime切分，B1 `0x06/0x07` 黄金帧与v2遥测/旧v1兼容解码；N10 安全层新增 v3 遥测往返/长度/旧版兼容、v3帧分片解析、安全未 READY 时 step/drive 拒动、`gc_host.autotune` 的参数边界/停止包络/场地预算/评分指标/SimRobot 全流程，以及 `gc_host.stopping` 的锁存到停稳计时/编码器位移/N10净距稳定性/自动恢复与残余PWM探测。串口实收需 pyserial + 实际 USART3 适配器；离线测试不需要硬件。

`gc_host.analyze` **以固件遥测 `cmd_v_mm_s/cmd_w_mrad_s` 非零的样本作为实际驱动窗口，时间用固件 `uptime_ms`**，不依赖host侧`phase/host_time_s`（WCH可能主机卡顿几秒后批量交付旧时段遥测，host时间会把驱动中段误标为post）。除轮速指标外还输出 `kinematics`：编码器积分左右轮距离、差值、驱动窗口距离、yaw总变化与驱动窗口变化（打滑不可由编码器观测）。出现 mode=1时还会附加 `heading`：模式计数、目标、全段/稳态 yaw 误差均值与标准差、最大绝对误差、外环角速度输出均值/范围、饱和样本数。它只分析已记录 CSV，不在线闭环控制。零速保持实验（无任何非零命令）因无速度阶跃会报 `no nonzero effective cmd in telemetry`，请不要把该报错当控制故障。

新增二进制命令或遥测字段时：同步改 `Core/App/log/host_protocol.h`（C 真源）、`gc_host/protocol.py` 的布局/常量、两组测试和本表；如果修改遥测长度/版本，升级 `HOST_TELEMETRY_VERSION`，不要悄悄复用 v1。

## 6. 串口适配器识别：HORCO 的 USB serial 与当前 WCH 通路

两只探针的 `VID:PID` 都是 `0xFAED:0x4873`，Windows 会把它们都显示为 `Horco CMSIS-DAP v2`；某一次枚举成 COM13/COM19/COM30 只说明本次结果，不能用 VID/PID 或 COM 号当永久身份。**USB 复合设备实例名是每只探针的稳定序列号**，Windows 的 COM 号可能随插到不同 USB 口而变。

无需管理员权限和 pyserial，可运行只读枚举脚本（只读注册表/串口名，不打开串口、不碰 SWD）：

```powershell
.\tools\host\find_probes.ps1
# 机器可读： .\tools\host\find_probes.ps1 -Json
```

**HORCO 历史枚举（2026-12-16）；当前只有第一行 COM30 仍在位**：

| 角色（用户接线） | COM 号 | 探针 USB 序列号 | USB 物理位置 |
|---|---|---|---|
| UART1 调试台 | COM30 | `1b207a35` | Port_#0003.Hub_#0001 |
| UART3（曾用有线HORCO，后已掉线） | COM19（现已不在位） | `a60fe966` | Port_#0003.Hub_#0003 |

- 给线束贴“serial”标签，不要硬编码 COM号。`find_probes.ps1`只识别HORCO的 `VID_FAED&PID_4873&MI_02`，**不会列出WCH**；当前HORCO只有COM30，WCH COM18需另查（见6.2）。
- 本脚本只识别 USB CDC（`MI_02` 串口接口）。两个探针 USB 接口、同一探针的 DAP 和 UART 都由各自唯一 serial 区分。
- OpenOCD 同型号多探针时用序列号选 DAP：在 `init` 之前加 `-c "adapter serial <serial>"`（例如 `-c "adapter serial 1b207a35"`）。不指定 serial 时 OpenOCD 只会任意选一个。
- 两路 UART、SWD **不要共线**：一个探针的 UART RX 接目标 TX、UART TX 接目标 RX，并共地；若两个探针的 SWD 同时接到同一颗 MCU 的 SWDIO/SWCLK，同时调试可能互抢总线。建议定一只做为唯一 SWD 调试器，另一只只用 UART。若必须换调试器，先断开/关掉另一只的 SWD。

### 6.1 换有线后的真实验收结论

- 早先未通配置下的 COM13(serial `a8bdec14`) 读0B、发送不到MCU，记录保留在 `reports/双探针测试记录.md`；换有线模式后该实例不再枚举，新实例 **COM19(serial `a60fe966`)** 已全面通过，不要拿旧COM号排查当前。
- **COM19 收**：1.6s 原始抓取2108B=34帧×62B，CRC/长度错误0，seq5436→5469，约50ms/帧20Hz，IMU_VALID有效；pyserial `monitor --hz 10`真实生效为100ms间隔，恢复20Hz为50ms。
- **COM19 发 + COM30 并发**：COM19发0x05改频、0x03急停、0x04解除，COM19实收50Hz共160帧无缺口，COM30通过文本`stat`读到 `uart3.rx_bytes`增加、遥测seq推进；`estop:LATCHED/CLEARED`日志与遥测flags同步。6.2s内控制周期+620次、遥测seq+124次、tx_bytes+124×62B。COM30日志`dropped=0`、无新增协议错；**UART1/UART3两口同时双向工作已验证，无可见互扰**。
- 架空带速：300mm/s时发0x03后17.5ms内首个遥测已经latched/cmd=0/duty=0，约138ms实测<5rpm；锁存期间注入的速度无效，clear不自动恢复。运行时IWDG复位后输出0，两轮实测约250ms内滑停（自由滑行，不是主动刹车）。细节见 `reports/有线探针验收与架空调参记录.md` 与顶层 README §7.3。
- 新探针的 SWD 未作为本阶段必要验证；本阶段只把COM19用作UART3、COM30探针作为唯一OpenOCD调试器。不要同时用两只DAP调同一MCU。

### 6.2 当前实际链路：WCH USB 串口 COM18 → 目标 USART3

- 用户换线后，Windows当前枚举 **COM30**（HORCO，`1b207a35`，UART1文本台）和 **COM18**（WCH，`VID_1A86&PID_8012&MI_01`，接目标USART3）。原HORCO `a60fe966`不在位；`find_probes.ps1`应只列COM30，这是正常的。
- **WCH COM18 实收v2**：固件发 `0x81 LEN64`，线上70B/帧。全量抓取/解析显示version=2、LEN64、CRC0、每帧70B。20Hz静置10s实测 **200帧**，seq逐个+1、无缺口，CRC/长度错误0，只有开流时`discarded≈67`（从半帧/旧缓存起读的中段丢弃）；再一轮10s收到202帧、10s跨度、无缺口。遥测flags=0x0C（IMU_VALID+WATCHDOG），ages约10ms，drops0/overruns0。
- **WCH 下行实测**：COM18发`0x05 0x0A`→遥测实际变10Hz（间隔100ms）；发`0x05 0x14`→恢复20Hz（50ms间隔）；发`0x06/0x07`→mode/flags/误差字段随动（见§4.1及`reports/WCH链路与B1实机验证记录.md`）。A批带速急停也经WCH实际触发验证。
- **速率/稳定性边界**： WCH在20Hz静置和手转记录（13s）可做到CRC0、seq无缺口；但**50Hz一次手转捕获**出现545个有效样（预期约750）、10次CRC错、少量乱序/重复，另一次50Hz轮动捕获尾部约1s无遥测（同时yaw大幅变化，可能有人为搬动/接线扰动，根因未定位）。因此当前建议WCH用**20Hz遥测/20Hz命令**，不要把50Hz作为已验证稳定工作点；更高吞吐/闭环比赛前优先恢复有线HORCO或排查WCH短线/屏蔽/驱动。`_wait_live_telemetry`已改为频率握手以适应WCH成批缓存。

## 7. N10 安全层与限定场地自动调参工具（2026-12-17）

以下命令在上位机目录 `tools/host` 下运行；先设置 `PYTHONPATH` 包含 `.deps` 和 `tools/host`，
`PYTHONIOENCODING=utf-8`。遥测使用 v3，WCH 仍建议 20 Hz。

```powershell
# 架空/地面安全证据脚本（每条遥测都写 CSV）
python -m gc_host.safety_bench drive   --port COM18 --out reports\bench_drive_100.csv --v 100 --seconds 1.0
python -m gc_host.safety_bench wait-risk --port COM18 --out reports\bench_risk_100.csv --v 100 --timeout 120 --hold-after 3
python -m gc_host.safety_bench recover --port COM18 --out reports\bench_recover.csv --expect-latched --pulse-v 100 --pulse-seconds 0.5
python -m gc_host.safety_bench nodata  --port COM18 --console COM30 --console-log reports\bench_nodata_console.txt --out reports\bench_nodata.csv

# 离线核查一次RISK_LATCHED的停车证据（不碰硬件；用v3遥测的固件时间）
python -m gc_host.stopping reports\bench_risk_100.csv

# 只看不动的安全诊断（USART1 文本台 COM30）
python -m gc_host console --port COM30 --cmd safe --wait 0.8        # safe_stats / safe_detail / safe_orient
python -m gc_host console --port COM30 --cmd safe:scan --wait 0.6  # 12个30°格最小距离；用于安装角标定
python -m gc_host console --port COM30 --cmd n10:raw --wait 0.5   # 最近一帧16点原始距离/强度（分析0/0xFFFF/弱回波）
python tools/host/n10_capture.py --port COM30 --seconds 12 --out reports\n10_raw.txt

# 限定场地自动调参：先离线仿真（不接硬件、不动轮子）
python -m gc_host.autotune --simulate --outdir reports\autotune_sim

# 真实地面：必须人工确认 1.5m×2.5m 矩形净空、车在中心朝长边、物理防护/断电就绪后才加 --confirm-field-clear
python -m gc_host.autotune --confirm-field-clear --nominal-speed 150 --hold 1.0 `
    --baseline-trials 2 --search-rounds 12 --validation-trials 2 --outdir reports\autotune_ground1
# 可选 --reboot-cmd "<重上电/reset命令>"：SAVE 后自动重启并 dump 校验；不加时仍做 store:1→store:0→dump 往返校验
```

- `safety_bench.py`：`drive`要求全程 READY且确实转动；`wait-risk` 发送非零指令直到安全层锁存，
  之后仍继续发非零确认不会自动恢复；`recover` 发0x04后不自动恢复旧速度，可选再发全新速度脉冲；
  `nodata` 通过USART1发 `n10:stop` 使雷达减速/失覆盖，实测先触发 FAULT_LATCHED(COVERAGE)，
  `n10:start` 恢复点云后仍锁存，0x04 才解除且不自动恢复。
- `stopping.py`：只离线读取`wait-risk`生成的v3 CSV，报告首次RISK锁存的状态/原因/距离/帧龄、从锁存观测到首次两轮|rpm|<5的固件时间、`safety_last_brake_ms`到该样本的时间、低通遥测积分得到的粗略编码器停车位移（窗口含锁存前最多一个样本）、N10前向距离下降与停车后净距。停车后N10净距仍大幅变化（span>10mm提示）通常说明障碍被移动或几何回波变化，不能把它当准确制动距离；这是证据整理工具，不是测距尺或安全认证，也不能代替真实地面制动测试。
- `autotune.py`：只有 `safety_state==READY` 且未急停才允许发运动；所有试验 `w=0`、限速150 mm/s、
  行程/急停包络/车体半长/150mm边界保留必须放进1.5m×2.5m虚拟矩形；拒绝超出预算或里程回中残差>250mm 的试验；
  只调 `kp/ki/ff/deadband`（双轮一致，窄边界：kp1.5..6、ki6..30、ff2..4、db10..60），不能改安全阈值；
  `Tuner` 两轮基线 → 12轮坐标搜索 → 两轮独立验证 → 通过后 `store:1` 保存并 `store:0` 回读校验，
  否则回滚基线并验证。每轮遥测写 `trial_XX.csv`，总报告 `autotune_report.json`。
- `tools/host/build_firmware.ps1`：本机沙箱下 `ninja` 曾卡住不启动编译器，该脚本用 `ninja -n -v` 取待执行命令逐条
  经 `cmd /c` 编译链接，并可用 `-Flash` 选 HORCO 探针烧录。正常终端仍可 `cmake --build --preset Debug`。
- 纯 C 单测（N10 协议 + 安全核心）用 MSVC：`powershell -NoProfile -ExecutionPolicy Bypass -File tools\host\run_c_tests.ps1`
  → 协议 161 项、安全核心 132 项；Python 38 项。
