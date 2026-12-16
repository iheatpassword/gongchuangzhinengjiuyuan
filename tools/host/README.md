# 履带车 A 批上位机工具与协议（v1）

本目录是 PC 侧测试工具，不参与 STM32 构建。核心 `gc_host/protocol.py` 不依赖第三方库；只有真正打开串口时才需要 `pyserial`。

> **串口别接错**：这些命令走 **USART3（PD8 TX / PD9 RX，115200 8N1，3.3 V TTL，共地）**。HORCO 探针的 COM30 是 **USART1**，只说话文本控制台/日志，不能运行本 CLI，也不是 0x01 控制口。
>
> **先架空履带、手边可切断电机动力**。软件急停与看门狗不是独立安全回路；带速急停与复位时的实际电机输出尚未在本工作区实车验收。

## 1. 安装与运行

```powershell
cd tools/host
python -m pip install -r requirements.txt    # 仅 pyserial

# 监视：首次发 0x05 打开 20 Hz 遥测，并保存全部字段到 CSV
python -m gc_host monitor --port COM7 --hz 20 --csv ..\..\reports\run.csv --duration 20

# 持续给速度：50 Hz 发 0x01，持续 2 s；正常结束自动补发零速
python -m gc_host drive --port COM7 --v 150 --w 0 --seconds 2 --rate 50

# 单独锁存急停（一帧即锁存；脚本发 3 帧冗余）
python -m gc_host estop --port COM7

# 仅当车辆静止时解除，并等遥测确认 ESTOP_LATCHED 清零；不会发速度
python -m gc_host clear --port COM7
```

- 在 `tools/host` 下运行也可用 `$env:PYTHONPATH=(Get-Location).Path` 后再 `python -m gc_host ...`。
- `drive` 启动先读约 60 ms 遥测；若看到 `ESTOP_LATCHED` 会拒绝运行（退出码 3），需先 `clear`。若没收到遥测，它会警告“状态未确认”，但仍尝试发速度帧，因此首次使用先 `monitor`。
- `drive` **正常结束**补发 5 帧零速（走正常斜坡，不锁存）；**Ctrl-C 或串口中途写失败**会立即补发 `0x03` 急停并保持锁存（退出码 130），要显式 `clear` 后才会再次接受运动。串口彻底断了时，仍有固件的 300 ms 链路超时和外部断电兜底。
- `monitor` 默认连续运行、3 s 无有效遥测退出码 2；`--every N` 降屏显频率但 CSV 写所有帧。CSV 每一行对应一个遥测快照、含 flags 原始整数值。
- `estop` 是一发式，不读回执；用 `monitor` 或 `clear` 的遥测确认。`clear` 在超时后退出码 1，可能是仍锁存、仍测得在动（|rpm|≥5）、或遥测没回。
- `--port` 是接到 USART3 的适配器口。本机验收时仅枚举到 COM30（USART1），所以 CLI 的实收路径以假串口自动化验证；真实 USART3 端到端在接入第二只 USB-TTL 后补测。

## 2. 下行命令（PC → 板）

帧：`AA 55 | DEV=01 | CMD | LEN | PAYLOAD[LEN] | CRC-8/SMBUS(DEV..PAYLOAD)`。多字节小端，payload ≤64。

| CMD | 名称 | LEN | PAYLOAD |
|---:|---|---:|---|
| 0x01 | 速度 | 4 | `int16 v_mm_s, int16 w_mrad_s`；+v 前进、+w 逆时针。固件限幅 ±1000 mm/s、±3000 mrad/s |
| 0x02 | 舵机 | 2 | `int16 angle_deg`，0–180°，超范围钳位。A 批仅保留既有功能；锁存时丢弃 |
| 0x03 | 锁存软件急停 | 0 | 无 |
| 0x04 | 解除急停 | 0 | 无；车辆静止才生效 |
| 0x05 | 遥测频率配置 | 1 | `uint8 hz`，0=关闭，1–50=约此频率，默认 20 |

**LEN 现在是严格相等**（0x01=4、0x02=2、0x03/04=0、0x05=1）；不合法或未知命令的应答仍是 `AA 55 01 FF 01 <原CMD> CRC8`。沿用旧 `motor README` 里 LEN 更大的非规范帧会被拒绝。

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

## 3. 软件急停语义（A 批）

- `stop`（USART1 文本）与 `0x03`（USART3 二进制）进入同一“紧急队列”，优先于普通命令队列，不会被 50 Hz 速度帧挤掉。
- 生效时：清除当前速度目标与时间戳，**不经过 1500 rpm/s 斜坡**；两轮 `cmd/target/trim/duty/kick` 清零、PID 切手动、`motor_set_speed(0)` → TIM CCR 写 0、TB6612 两方向输入置刹车；`estop_latched=1`，进入次数 `estop_count` 加一（重复 `stop` 不重复计数）。
- 锁存期间：0x01 与 0x02 入普通队列后直接丢弃（0x01 仍返回到“已入队”，不会触发 0xFF 错帧风暴）；调参/dump/读状态/改遥测频率仍可用。**舵机保持在最后位置，不主动卸力/断电。**
- 解除条件：`|左轮 meas rpm| < 5` 且 `|右轮 meas rpm| < 5`（以及目标接近 0，实际已被急停归零）。不满足则回 `estop:CLEAR_REJECT`、继续保持锁存；遥测 flags 仍是 `ESTOP_LATCHED`。
- 解除成功：**先排空普通队列中所有积压命令**，再清锁存并回 `estop:CLEARED`；旧速度/旧目标不保存、不恢复。之后的上位机必须发新的 0x01 才会再动。
- 急停不是断电；解除前确认周边安全。静止（无速度）链路断流仍沿用原 300 ms 超时，但它是“正常斜坡归零”，不是急停。

## 4. 上行遥测 0x81（板 → PC）

`DEV=01, CMD=0x81, LEN=56, payload v1`。按 20 Hz 计每帧线上 62 B（含 6 B 开销），约 1240 B/s；50 Hz 约 3100 B/s。另有主机 50 Hz 的 10 B 速度帧约 500 B/s，115200 8N1 余量足够。UART3 发送从 motor 任务异步入队，不阻塞控制周期；失败数既报在遥测 `telemetry_drops`（饱和 u16）也报在 `stat` 的 `ctrl_stats`/`uart3`。

Payload 长度固定 56，版本错误或长度不符，Python 解码器报 `ProtocolError`。字段偏移：

| Off | Size | 类型 | 字段 | 说明 |
|---:|---:|---|---|---|
| 0 | 1 | u8 | `version` | =1 |
| 1 | 2 | u16 | `flags` | 位见下表 |
| 3 | 1 | u8 | `mode` | v1 恒 0（直接速度模式），为后续运动原语保留 |
| 4 | 4 | u32 | `sequence` | 每次发送尝试 +1；丢帧会体现为跳号 |
| 8 | 4 | u32 | `uptime_ms` | 上电 tick 换算 ms（约 49.7 天回绕） |
| 12 | 4 | u32 | `estop_count` | 进入锁存的累计次数 |
| 16 | 4 | u32 | `ctrl_overruns` | 控制环迟到 ≥2 tick 的累计次数 |
| 20 | 2 | u16 | `ctrl_max_late_ms` | 启动以来最大迟到 ms（本周期实际 tick 差） |
| 22 | 2 | u16 | `telemetry_hz` | 当前配置频率，0=关 |
| 24 | 2 | i16 | `cmd_v_mm_s` | 当前**有效**线速度指令；超时/急停时 0 |
| 26 | 2 | i16 | `cmd_w_mrad_s` | 当前有效角速度指令；超时/急停时 0 |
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
| 7..15 | 保留 | v1 未用，解析器应忽略 |

注意：0x81 的 `meas_*` 是编码器换算的**实际状态**；`yaw_deg` 是 IMU 的观测，不是已启用航向控制。A 批没有里程计/位姿/定距等原语。

## 5. 离线测试与扩展

```powershell
cd tools/host
python -m unittest discover -s tests -v
```

当前 15 项：旧文档示例帧仍逐字节一致、CRC、新帧、全字段遥测黄金向量、range 校验、粘包/拆包/坏 CRC/坏长度重同步、CLI 正常结束零速与中断发急停。串口实收需 pyserial + 实际 USART3 适配器；离线测试不需要硬件。

新增二进制命令或遥测字段时：同步改 `Core/App/log/host_protocol.h`（C 真源）、`gc_host/protocol.py` 的布局/常量、两组测试和本表；如果修改遥测长度/版本，升级 `HOST_TELEMETRY_VERSION`，不要悄悄复用 v1。

## 6. 两只同型号 HORCO 探针：用 USB 序列号区分（不是 VID/PID）

两只探针的 `VID:PID` 都是 `0xFAED:0x4873`，Windows 会把它们都显示为 `Horco CMSIS-DAP v2`；“新插入的是 COM13”只能说明这一次枚举结果，不能用 VID/PID 或 COM 号当永久身份。**USB 复合设备实例名是每只探针的稳定序列号**，Windows 的 COM 号可能随插到不同 USB 口而变。

无需管理员权限和 pyserial，可运行只读枚举脚本（只读注册表/串口名，不打开串口、不碰 SWD）：

```powershell
.\tools\host\find_probes.ps1
# 机器可读： .\tools\host\find_probes.ps1 -Json
```

**2026-12-16 当前枚举结果**（重新插拔后请重新跑脚本）：

| 角色（用户接线） | COM 号 | 探针 USB 序列号 | USB 物理位置 |
|---|---|---|---|
| UART1 调试台 | COM30 | `1b207a35` | Port_#0003.Hub_#0001 |
| UART3 上位机 | COM13 | `a8bdec14` | Port_#0003.Hub_#0003 |

- 给两只探针/线束贴“serial”标签。以后脚本找同名 serial 对应的 COM，不要硬编码 COM13/COM30；CLI 的 `--port` 仍填当前 COM 号。
- 本脚本只识别 USB CDC（`MI_02` 串口接口）。两个探针 USB 接口、同一探针的 DAP 和 UART 都由各自唯一 serial 区分。
- OpenOCD 同型号多探针时用序列号选 DAP：在 `init` 之前加 `-c "adapter serial <serial>"`（例如 `-c "adapter serial 1b207a35"`）。不指定 serial 时 OpenOCD 只会任意选一个。
- 两路 UART、SWD **不要共线**：一个探针的 UART RX 接目标 TX、UART TX 接目标 RX，并共地；若两个探针的 SWD 同时接到同一颗 MCU 的 SWDIO/SWCLK，同时调试可能互抢总线。建议定一只做为唯一 SWD 调试器，另一只只用 UART。若必须换调试器，先断开/关掉另一只的 SWD。

### 6.1 本次双探针并发结论（详见 `reports/双探针测试记录.md`）

- **可同时枚举、同时打开**两个 COM 口；并发读取 12 s 期间 COM30(UART1) 的 604 条 `pid_l`、604 条 `pid_r`、12 条 `imu` 全部收到，日志 `dropped=0`，控制/遥测计数连续，没有看到 COM13 的打开/写入/读取对 COM30 或控制环造成扰动。
- **但 COM13 尚未链路连通**：独立读取 1.2 s、多种 DTR/RTS 设置、并发窗口均收到 **0 B**；从 COM13 发 `0x05 00` 想关遥测，COM30 `stat` 显示遥测序号仍按 20 Hz 上升，`uart3.rx_bytes=172/rx_errors=5/proto_stats=1` 在整个后续测试中完全不变。说明当前接线/设置下 COM13 的 UART 数据既没到 MCU USART3 RX，也没把 USART3 TX 送回来；**不能把这轮当作第二只探针 UART 已验证通过**。
- SWD 只读：探针 `1b207a35`(COM30) 可识别 Cortex-M7 目标；`a8bdec14`(COM13) 能被选中但 `Error connecting DP: cannot read IDR`（该探针的 SWD 未接通/接线异常）。未同时使用两只探针的 SWD。
- 优先检查：HORCO 的 RX/TX 是否按上表**交叉**接对、GND 是否共地、杜邦线/插座；可把已验证的 COM30 探针的 UART 临时接到 USART3 对照，或检查 COM13 探针对应的 UART 桥。接入正确后预期：COM13 每 50 ms 收到 62 B 帧（约 20 Hz），从 COM13 发 `0x05 14` 后 COM30 的 `uart3.rx_bytes` 增加 7、遥测序号保持 20 Hz。
- 排线/测试前先架空履带，确认正常遥测后再运行本页 `monitor`/`drive`。本轮只读和配置遥测，没有发送非零速度。
