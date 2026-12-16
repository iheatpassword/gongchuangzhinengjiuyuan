# 履带车上位机工具与协议（A/B1，遥测 v2）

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
- **HORCO/Windows 可能重放旧缓存**：实测打开串口/`reset_input_buffer` 后仍有一批早先20Hz帧涌出，host时间挤在一起、uptime却相差几十秒。`_open_serial` 会清输入；`step`/`clear` 使用 `_wait_live_telemetry()`：要求连续帧的host间隔与uptime间隔相当、并匹配新设置的遥测频率，才认作当前状态，不会用旧缓存里的 `latched=0` 放行动作。`drive` 仍保留原60ms宽松预读（看到锁存会拒绝，无遥测则警告），正式调参请用 `step`。
- `drive` **正常结束**补发 5 帧零速（走正常斜坡，不锁存）；**Ctrl-C 或串口中途写失败**会立即补发 `0x03` 急停并保持锁存（退出码 130），要显式 `clear` 后才会再次接受运动。串口彻底断了时，仍有固件的 300 ms 链路超时和外部断电兜底。
- `monitor` 默认连续运行、3 s 无有效遥测退出码 2；`--every N` 降屏显频率但 CSV 写所有帧。CSV 每一行对应一个遥测快照、含 flags 原始整数值。
- `step` 必须先收到实时遥测且未锁存才允许运动（无遥测退出2、锁存退出3）；正常结束发零速；异常/Ctrl-C发急停。`--hz` 默认50，CSV列增加 `host_time_s,phase,command_v_mm_s,command_w_mrad_s`；phase 为 `pre/on/post`。用于架空/落地调参的可重复实验。
- `clear` 同样等实时遥测确认解锁，避免把旧缓存当回执。`estop` 是一发式，不读回执；用 `monitor` 或 `clear` 的遥测确认；`clear` 超时退出1（仍锁存/仍在动/遥测没回）。
- `--port`：`monitor/drive/step/estop/clear` 是接到 USART3 的适配器口（当前 **COM19**）；只有 `console` 用 USART1（当前 **COM30**）。本机已用有线探针完成真实 USART3 端到端，见 §6.1。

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

**B1起固件默认发 v2：`DEV=01, CMD=0x81, LEN=64, payload v2`**。每帧线上70 B（含6 B开销）；20 Hz约1400 B/s，50 Hz约3500 B/s。解码器仍兼容旧 v1 LEN=56/62B，用于重放已有CSV/bin。UART3发送从motor异步入队；`telemetry_drops`（饱和u16）和`stat ctrl_stats/uart3`可查失败。Python测试共21项。

v2 长度固定64（v1=56不识别扩展字段）。version错误或长度不符报 `ProtocolError`。字段偏移：

| Off | Size | 类型 | 字段 | 说明 |
|---:|---:|---|---|---|
| 0 | 1 | u8 | `version` | 固件发送=2；解码器也接受1 |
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

当前 **21 项**：旧文档示例帧仍逐字节一致、CRC、新帧、全字段遥测黄金向量、range 校验、粘包/拆包/坏 CRC/坏长度重同步、CLI 正常结束零速与中断发急停、旧缓存突发拒绝/实时遥测接受门槛、`gc_host.analyze` 的已知阶跃指标/缺失帧检测/未收敛不掩盖，以及B1 `0x06/0x07` 黄金帧与v2遥测/旧v1兼容解码。串口实收需 pyserial + 实际 USART3 适配器；离线测试不需要硬件。

新增二进制命令或遥测字段时：同步改 `Core/App/log/host_protocol.h`（C 真源）、`gc_host/protocol.py` 的布局/常量、两组测试和本表；如果修改遥测长度/版本，升级 `HOST_TELEMETRY_VERSION`，不要悄悄复用 v1。

## 6. 两只同型号 HORCO 探针：用 USB 序列号区分（不是 VID/PID）

两只探针的 `VID:PID` 都是 `0xFAED:0x4873`，Windows 会把它们都显示为 `Horco CMSIS-DAP v2`；某一次枚举成 COM13/COM19/COM30 只说明本次结果，不能用 VID/PID 或 COM 号当永久身份。**USB 复合设备实例名是每只探针的稳定序列号**，Windows 的 COM 号可能随插到不同 USB 口而变。

无需管理员权限和 pyserial，可运行只读枚举脚本（只读注册表/串口名，不打开串口、不碰 SWD）：

```powershell
.\tools\host\find_probes.ps1
# 机器可读： .\tools\host\find_probes.ps1 -Json
```

**2026-12-16 当前枚举结果**（重新插拔后请重新跑脚本）：

| 角色（用户接线） | COM 号 | 探针 USB 序列号 | USB 物理位置 |
|---|---|---|---|
| UART1 调试台 | COM30 | `1b207a35` | Port_#0003.Hub_#0001 |
| UART3 上位机（有线模式） | **COM19** | **`a60fe966`** | Port_#0003.Hub_#0003 |

- 给两只探针/线束贴“serial”标签。以后脚本找同名 serial 对应的 COM，不要硬编码 COM13/COM19/COM30；CLI 的 `--port` 仍填当前 COM 号。用户曾把它叫 COM14，但当前系统实际枚举是 **COM19**。
- 本脚本只识别 USB CDC（`MI_02` 串口接口）。两个探针 USB 接口、同一探针的 DAP 和 UART 都由各自唯一 serial 区分。
- OpenOCD 同型号多探针时用序列号选 DAP：在 `init` 之前加 `-c "adapter serial <serial>"`（例如 `-c "adapter serial 1b207a35"`）。不指定 serial 时 OpenOCD 只会任意选一个。
- 两路 UART、SWD **不要共线**：一个探针的 UART RX 接目标 TX、UART TX 接目标 RX，并共地；若两个探针的 SWD 同时接到同一颗 MCU 的 SWDIO/SWCLK，同时调试可能互抢总线。建议定一只做为唯一 SWD 调试器，另一只只用 UART。若必须换调试器，先断开/关掉另一只的 SWD。

### 6.1 换有线后的真实验收结论

- 早先未通配置下的 COM13(serial `a8bdec14`) 读0B、发送不到MCU，记录保留在 `reports/双探针测试记录.md`；换有线模式后该实例不再枚举，新实例 **COM19(serial `a60fe966`)** 已全面通过，不要拿旧COM号排查当前。
- **COM19 收**：1.6s 原始抓取2108B=34帧×62B，CRC/长度错误0，seq5436→5469，约50ms/帧20Hz，IMU_VALID有效；pyserial `monitor --hz 10`真实生效为100ms间隔，恢复20Hz为50ms。
- **COM19 发 + COM30 并发**：COM19发0x05改频、0x03急停、0x04解除，COM19实收50Hz共160帧无缺口，COM30通过文本`stat`读到 `uart3.rx_bytes`增加、遥测seq推进；`estop:LATCHED/CLEARED`日志与遥测flags同步。6.2s内控制周期+620次、遥测seq+124次、tx_bytes+124×62B。COM30日志`dropped=0`、无新增协议错；**UART1/UART3两口同时双向工作已验证，无可见互扰**。
- 架空带速：300mm/s时发0x03后17.5ms内首个遥测已经latched/cmd=0/duty=0，约138ms实测<5rpm；锁存期间注入的速度无效，clear不自动恢复。运行时IWDG复位后输出0，两轮实测约250ms内滑停（自由滑行，不是主动刹车）。细节见 `reports/有线探针验收与架空调参记录.md` 与顶层 README §7.3。
- 新探针的 SWD 未作为本阶段必要验证；本阶段只把COM19用作UART3、COM30探针作为唯一OpenOCD调试器。不要同时用两只DAP调同一MCU。
