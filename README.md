# H7a 履带车固件

STM32H723VGT6 + FreeRTOS 履带小车固件。CubeMX 生成底层工程，手写应用层（`Core/App`）与设备层（`Core/BSP`），CMake + Ninja + arm-none-eabi-gcc 构建。

> **2026-12-18 05:38–06:15 最新进展（以此为准）**：上位机遥测/指令改用 **HORCO COM19**（serial a60fe966），COM30 仍是 USART1 调试台。600 mm/s 地面整定进行了多轮实车试验：发现并修复 ICM42688 时间戳 32 位溢出（运行约71.6分钟后航向失效）；加入线速度加速包络（默认 0.75 m/s²）、航向保持零速主动制动、停车后原地残余航向自动回中、积分阻尼恢复为 Kd=0.012（mode3 原地转向固定用原 0.004）。600 mm/s 已实测达到约244 rpm/轮的速度目标（稳态 duty 约740–800/1000，无持续饱和，较12月17日晚 duty 双1000 的状态有大幅余量），并出现 1 s 后最大误差0.43°、末1.5 s 峰峰0.76–0.81° 的干净直线保持轮次；但重复性仍不足：其它轮次起步偏航可到 −2.3…−3.2°、末1.5 s 峰峰约1.0–1.7°，+10° 阶跃尚未达 V2 全部门限。阶段一已落地 **0x08 固件原地转向 + 自动 DONE/TIMEOUT + 终态 flags + `gc_host.turn`**，以及实时遥测握手（37Hz 标记＋序号/uptime 校验），±1°/−1° 自动回中已在实车通过；完整路径重复尚未验收。详见 [600调参与阶段一记录](reports/600底盘整定与阶段一_工作记录.md)。下面的早期阶段描述保留为历史资料。

> 仓库：<https://github.com/iheatpassword/gongchuangzhinengjiuyuan>（`main`）
> 生成工具：STM32CubeMX 6.15（工程文件 `H7a.ioc`，工程名 `H7a`）

---

## 0. 交接速览

| 项目 | 状态 |
|---|---|
| Debug 固件（N10安全层 + 遥测v3） | FLASH 131352 B / 1 MB（12.53%），DTCMRAM 36056 B / 128 KB（27.51%） |
| 构建 | `cmake --preset Debug` + `cmake --build --preset Debug` |
| 烧录 | CMSIS-DAP 探针 + OpenOCD（`program ... verify reset exit`） |
| 调试串口 USART1 | ✅ 收发都验证过（VOFA+ FireWater 文本日志） |
| 电机左右 / 极性 | ✅ 换线后验证：`+duty` = 前进，左/右对应正确 |
| 编码器 | ✅ 前进计数为正；静止时 3×60 s 只出现 1 次单点跳变（偶发噪声，未复现） |
| IMU（汇电籽-601） | ✅ 平装，**yaw = 航向**，三轴方向都验证过，无需软件适配 |
| 舵机 | ✅ 驱动正常（0/90/180 都动）；角度行程与方向未细测，暂不影响 |
| 软件急停 / 看门狗 | ✅ **架空带速实测**：300 mm/s 时下个遥测样本（17.5 ms 后）已见 latched/cmd=0/duty=0，约138 ms 实测转速降到<5 rpm，锁存期间注入新速度无效，clear 后不自动恢复；运行时 IWDG 复位后输出0并约250 ms自由滑停 |
| 当前串口链路 | **UART3=WCH COM18**（VID_1A86/PID_8012，用户换线接入），**UART1=HORCO COM30**(`1b207a35`)；此前HORCO COM19(`a60fe966`)已不在位。WCH已验证遥测v2收发/20Hz静置连续无缺口/0x05改频/0x06/0x07/急停；50Hz压测曾有丢帧，建议20Hz |
| N10 激光雷达 + 自动防撞（USART10） | ✅ PE2 RX/PE3 TX、230400 8N1、5V；点云稳定约280–300帧/s、72×5°扇区约100ms覆盖整圈，`checksum_errors=0`。固件安全层：INIT禁止运动/READY/RISK_LATCHED/FAULT_LATCHED；前向/后退/旋转保守包络、NODATA/COVERAGE/QUALITY故障、主动刹停且不自动恢复、显式0x04。真实地面200/300 mm/s防撞通过（停稳余距约189/251mm），架空100mm/s与传感器失覆盖通过。C协议161+安全核心132 checks，Python43项。详见 [方案与阶段进展](方案与阶段进展.md)、`reports/N10防撞安全层与场地自动调参验收记录.md` |
| 底盘速度环 / 自动调参 | ✅ 当前活动参数 `kp=3.5,ki=22,kd=0,ff=2.8,db=30`（真实地面16轮无人摆车自动调参，由ki18→22，保存/回读/复位加载验证）。带载100/200/300mm/s稳态误差最大1.69%、超调≤4.15%，安全层全程READY、无锁存/异常。原始数据见`reports/autotune_ground1`与`reports/ground_validate_summary.json` |
| 航向闭环 | ⚠️ 架空带v外环已实测输出差速（误差+10°→w正→右轮快/左轮慢），直接回归/手转/故障通过；**支架固定车体未真转，yaw收敛、打滑、带载增益尚未验收** |
| B1 航向保持 / 遥测（当前v3） | ⚠️ 可选未结项：0x06/0x07基础路径、手转符号、IMU故障已验证，架空差速输出正确；真实地面转向收敛未验收。正式遥测现为v3 LEN88/线上94B，0x04同时解除急停/安全锁存且不恢复速度 |
| 舵机抬框 / 目标识别 / 整机联调 | ❌ 按本阶段目标不纳入验收；底盘+N10防撞+限定场地自动调参已达标，可结项 |

**还没做的东西**（按优先级）见 [第 9 节](#9-已知问题与后续待办)。

---

## 1. 硬件资源与引脚

| 功能 | 引脚 | 说明 |
|---|---|---|
| 调试串口 USART1 | TX **PA9** / RX **PA10** | 115200 8N1。控制台命令 + 日志输出；接探针的 USB 串口（本机 COM30） |
| 姿态模块 USART2 | TX **PD5** / RX **PD6** | 115200 8N1。汇电籽-601（ICM42688），模块 TX→PD6、模块 RX→PD5 |
| 上位机 USART3 | TX **PD8** / RX **PD9** | 115200 8N1。二进制 `0x01..0x07` 下行、`0x81` 遥测v2/`0xFF` 错帧上行 |
| N10 激光雷达 USART10 | TX **PE3 (AF11)** / RX **PE2 (AF4)** | **230400 8N1**，无流控。N10 绿 TX→PE2、黄 RX→PE3（可选）；N10 用 5 V 供电、与 MCU 共地。已实测识别，约 10 Hz |
| 左电机 | AIN1 **PA2**、AIN2 **PA4**、PWM **PB14**（TIM12_CH1） | TB6612，`invert_direction=1` |
| 右电机 | BIN1 **PD10**、BIN2 **PD11**、PWM **PB15**（TIM12_CH2） | TB6612，`invert_direction=1` |
| 左编码器 | TIM2_CH1 **PA0** / CH2 **PA1** | 软件反相开启（`invert=true`） |
| 右编码器 | TIM3_CH1 **PC6** / CH2 **PC7** | 不反相 |
| 舵机 | TIM4_CH1 **PD12** | 50 Hz，0.5–2.5 ms ↔ 0–180° |
| 参数存储 | OCTOSPI1 → W25Q128 | 末尾 8 KiB 双扇区，带版本号 + CRC；PE2 改 USART10_RX 后只用单线读(03h)/写(02h)，PA6(HOLD#) 固定高 |
| 按键 | KEY1 PD2 / KEY2 PD3 / KEY3 PD4 / KEY4 PB9 | 已编译，**未使用** |
| LED | LED1 PE0 / LED2 PE1 / LED3–LED7 PE4–PE8 | 已编译，**未使用** |

MCU：STM32H723VGT6（LQFP100），CPU 520 MHz，HSE + PLL。

> 引脚复用提示：**PE2 同时连接 W25Q128 的 OCTOSPI1_IO2/WP#**。USART10 占用 PE2 后，固件不再用四线
> 读 Flash（统一 03h 单线读），并在 `octospi.c` 把 PA6(IO3/HOLD#) 固定输出高。实测切换后
> `dump` 仍能加载原 W25Q128 参数（`param_l/r:3.5,18,0,2.8,30`）。详见 [n10_lidar README §8](Core/App/n10_lidar/README.md)。

---

## 2. 目录结构

```
Core/
  App/                      应用层
    log/comm.c              通信：文本行 / 二进制帧解析与分发（唯一解析者）
    log/host_protocol.c     上位机协议：命令码 + 遥测 v2/v1 快照编码（纯 C，可离线测）
    log/app_log.c           日志：统一格式化出口
    motor_control/          底盘：差速运动学 + 双轮速度闭环 + 舵机 + 参数持久化 + 急停 + 遥测
    uart_icm42688/          601 姿态模块解析
    n10_lidar/              N10 激光雷达：纯 C 协议解析 + USART10 解析任务 + 主机单测
  BSP/                      设备层
    uart/ motor/ encoder/ pid/ storage/ led/ key/ platform_*/ watchdog/
  Src/main.c                入口（时钟/外设初始化）
  Src/freertos.c            组合根：只做 init，不放业务
  Inc/                      头文件（含 FreeRTOSConfig.h）
cmake/stm32cubemx/          CubeMX 生成的源文件清单 / 库定义
cmake/gcc-arm-none-eabi.cmake   工具链文件
CMakeLists.txt              顶层（用户源文件列表在这里）
CMakePresets.json           Debug / Release preset（Ninja，build/<preset>）
H7a.ioc                     CubeMX 工程
STM32H723xG_flash.ld        链接脚本（FLASH 1 MB）
startup_stm32h723xx.s       启动文件
tools/host/                 Python 上位机：协议库、monitor/drive/estop/clear CLI、离线单测
```

各模块的细节说明在各自目录的 README：

- [Core/App/README.md](Core/App/README.md) —— **应用层约定**：任务/队列设计、如何新增控制台命令
- [Core/App/motor_control/README.md](Core/App/motor_control/README.md) —— 运动控制、二进制帧、调参命令与示例帧
- [Core/App/log/README.md](Core/App/log/README.md) —— 通信 / 日志子系统
- [Core/App/uart_icm42688/README.md](Core/App/uart_icm42688/README.md) —— 601 模块协议与校准
- [Core/BSP/encoder/README.md](Core/BSP/encoder/README.md) —— 编码器接线、CPR 标定
- [Core/BSP/pid/README.md](Core/BSP/pid/README.md)
- [Core/BSP/storage/README.md](Core/BSP/storage/README.md)
- [tools/host/README.md](tools/host/README.md) —— **A 批上位机协议、遥测布局、CLI 与台架步骤**

---

## 3. 构建环境

本机（Windows）用 **STM32CubeIDE for VS Code** 的 `cube` bundle 工具链，装在
`%LOCALAPPDATA%\stm32cube\bundles\<包名>\<版本>\bin`：

| 工具 | 版本 |
|---|---|
| arm-none-eabi-gcc | gnu-tools-for-stm32 **15.3.1+st.1** |
| cmake | **4.4.3+st.1** |
| ninja | **1.13.2+st.1** |
| arm-none-eabi-gdb | 15.3.1+st.1 |
| STM32_Programmer_CLI | 2.24.0+st.1 |
| OpenOCD | openocd-gdbserver **0.12.1+st.2** |

把上面这些 `bin` 目录加进 `PATH` 后即可（VS Code 扩展会自动拼）。

### 编译

```powershell
cmake --preset Debug        # configure  → build/Debug
cmake --build --preset Debug
```

产物：`build/Debug/H7a.elf`（+ `H7a.map`）。Release 同理 `--preset Release`。

> ⚠️ 在受限环境（如某些沙箱）里 ninja 一编译就卡死（无法为编译器子进程建管道）。
> 这种环境下需要全权限执行构建。

### 烧录

探针：Horco CMSIS-DAP v2（VID `0xfaed` / PID `0x4873`）。

```powershell
$ocd = "$env:LOCALAPPDATA\stm32cube\bundles\openocd-gdbserver\0.12.1+st.2\bin\openocd.exe"
$scr = "$env:LOCALAPPDATA\stm32cube\bundles\openocd-gdbserver\0.12.1+st.2\scripts"
& $ocd -s $scr -f interface/cmsis-dap.cfg -f target/stm32h7x.cfg `
      -c "program C:/Users/iheat/Desktop/gongCahung/build/Debug/H7a.elf verify reset exit"
```

- **ELF 路径用正斜杠 `/`**：用 `cmd /c` 传反斜杠会被转义吃掉（`couldn't open C:Users...`）。
- 成功标志：`** Programming Finished **` → `** Verified OK **` → `** Resetting Target **`。
- `.vscode/tasks.json`（本机、不入库）里有 Build / Flash (OpenOCD) / Reset & Run 三个任务。
- 串口调试：USART1 经探针的 USB 串口映射为 **COM30**，115200 8N1。

---

## 4. 运行架构

### 4.1 启动顺序

`main()`（时钟、GPIO、DMA、TIM、USART、OCTOSPI 初始化）→ `osKernelInitialize()` →
`MX_FREERTOS_Init()`（**组合根，只做 init**）：

```c
uart_board_init();       /* BSP：UART + 接收缓冲 + 发送任务 */
app_log_init(uart1);     /* 日志出口 */
comm_init();             /* 通信任务：启动收发 */
icm42688_init(NULL);     /* 601：启动 USART2 接收 + 解析任务（上电软复位+校准 ~5.5 s） */
n10_lidar_init();        /* N10：启动 USART10 接收 + 解析任务（雷达上电自动输出，~10 Hz） */
motor_control_init();    /* 底盘：编码器/电机/舵机 + 10 ms 控制任务 */
```

→ `osKernelStart()`。

### 4.2 任务

| 任务 | 优先级 | 栈 (words) | 周期 | 职责 |
|---|---:|---:|---|---|
| `motor` | 5 | 512 | 10 ms | 急停/普通命令队列 → 编码器测速 → 差速运动学 → 双轮 PID → PWM；50 Hz 打 `pid_l/pid_r`；20 Hz 遥测；喂 IWDG；停车后处理 Flash |
| `comm` | 4 | 384 | 事件驱动 | USART3 二进制帧（0x01/0x02）+ USART1 文本行 → 分发 |
| `icm42688` | 4 | 384 | 帧驱动 | 解析 601 上报，维护最新姿态；1 Hz 自动打 `imu:` |
| `n10` | 4 | 384 | 帧驱动 | 从 USART10 取字节、N10 滑动窗口解析/校验，维护最近一帧 N10 快照；首次/恢复打 `n10:READY`，超 500 ms 打 `n10:NODATA` |
| `uarttx` ×3 | 3 | 256 | 帧驱动 | 每个 UART 一个发送任务，帧不交错 |
| `log` | 1 | 768 | 队列驱动 | 格式化 + 异步发送 |
| `defaultTask` | Normal | 256 | 1 ms | CubeMX 默认，空转 |

FreeRTOS：`configTICK_RATE_HZ = 1000`，`configTOTAL_HEAP_SIZE = 24576`，
`configUSE_TRACE_FACILITY = 1`，A 批已开启 `configCHECK_FOR_STACK_OVERFLOW = 2`。
所有电机/舵机/调参/存储写入都由 `motor` 任务独占；`comm` 只解析并投递队列，急停/解除走独立的优先队列。

### 4.3 数据流

```
USART1 (PA9/PA10, 调试控制台) ─┐
                               ├─→ BSP 环形缓冲(256B) ─→ comm 任务
USART3 (PD8/PD9, 上位机) ──────┘        ├─ USART3: 0x01 速度 / 0x02 舵机 → motor 任务
                                        └─ USART1: 文本命令 (stat/imu/cal/pid/ff/store/dump/help)
USART2 (PD5/PD6, 601 IMU) ─→ icm42688 任务 ─→ icm42688_data_t（查询接口）
USART10 (PE2/PE3, N10 雷达) ─→ n10 任务（58 B 帧/累加和/重同步）─→ n10_lidar_data_t（查询接口）
任意任务 → app_log_*() → log 队列 → log 任务 → uart1 异步发送 → 50/1 Hz 日志
motor 任务 → 遥测帧 0x81（v1，56 B payload）→ USART3 异步发送，默认 20 Hz
USART3 ← comm：0x01 速度 / 0x02 舵机 / 0x03 急停 / 0x04 解除 / 0x05 频率 / 0x06 航向保持 / 0x07 退出航向
```

约定：**comm 只解析/校验/入队，不碰硬件不耗时；耗时逻辑放各模块自己的任务；
共享状态只由拥有者任务写。** 详见 `Core/App/README.md`。

---

## 5. 串口协议

### 5.1 USART1 · 调试控制台 + 日志（115200 8N1，文本）

文本命令：ASCII 行，**`\n` 结尾**（`\r\n` 也可以），单行 ≤ 64 字节。

| 命令 | 例子 | 说明 |
|---|---|---|
| `stat` | `stat` | 打印 uart1/uart3/uart10 统计，以及 `imu_stats/n10_stats/log_stats/ctrl_stats/reset_cause/task_stack/heap_stats/proto_stats`；字段见 §5.4 |
| `imu` | `imu` | 打印最近一帧姿态：`imu:yaw,pitch,roll`（无数据 `imu:NODATA`） |
| `cal` | `cal` | 触发 601 `0x10` 静止校准（约 5 s，期间须静止） |
| `pid` | `pid:0,3,12,0` | `pid:<0左\|1右>,<kp>,<ki>,<kd>`，入队后由 motor 任务生效，回 `param:PID_OK` |
| `ff` | `ff:0,3,80` | `ff:<0\|1>,<kff>,<deadband>`，入队后生效，回 `param:FF_OK` |
| `store` | `store:1` | `0`=从 Flash 加载、`1`=保存、`2`=恢复默认；**停车后**才执行 |
| `dump` | `dump` | 打印 `param_l:` / `param_r:` 当前参数 |
| `help` | `help` | 打印命令列表 |
| `stop` | `stop` | **锁存软件急停**：下个控制周期零目标/零占空比刹车；等同二进制 `0x03` |
| `clear` | `clear` | 解除急停：仅静止时生效；丢弃积压指令、不恢复旧速度；等同 `0x04` |
| `n10` | `n10` / `n10:stat` / `n10:start` / `n10:stop` | N10 诊断摘要/统计；`start/stop` 是**雷达旋转电机**启停（188 B 指令，无 ACK），与车辆急停无关 |

错误回显：参数非法 → `console:ERR`；未知命令 → `console:UNKNOWN`。
超过 64 字节的行整行丢弃，等下一个换行重新同步。

`pid`/`ff`/`dump`/`store` 由通信任务校验并入队，真正的生效、打印或 Flash 操作在 `motor` 任务执行，所以回显是异步的；`pid`/`ff` 成功回 `param:PID_OK`/`FF_OK`，`store` 先回 `param:REQ`。急停任务用 `estop:LATCHED`、`estop:CLEARED`、`estop:CLEAR_REJECT`、`estop:ALREADY_CLEAR` 回报。

**上行日志 = VOFA+ FireWater 协议**（`tag:ch0,ch1,...,chN\n`，`tag:` 可省略、换行必须有）：

| 日志 | 频率 | 通道 |
|---|---|---|
| `pid_l:` / `pid_r:` | 50 Hz | `target_rpm, meas_rpm, trim, duty, count` |
| `imu:` | 1 Hz | `yaw, pitch, roll`（度） |
| `param_l:` / `param_r:` | `dump` 时 | `kp, ki, kd, ff, deadband` |

> VOFA+ 用法：数据引擎选 **FireWater**，串口开 USART1 的 COM 口，115200 8N1；
> 波形图会自动按 `pid_l` / `pid_r` / `imu` 分组。发参数时记得勾"追加换行"。

### 5.2 USART3 · 上位机二进制协议（115200 8N1）

帧格式：

```
+------+------+------+------+------+-----------------+--------+
| 0xAA | 0x55 | DEV  | CMD  | LEN  |   PAYLOAD[LEN]  | CKSUM  |
+------+------+------+------+------+-----------------+--------+
```

- 多字节字段**小端**；`LEN` ≤ 64；`DEV = 0x01`（也接受广播 `0xFF`）
- `CKSUM` = **CRC-8/SMBUS**（poly 0x07，init 0x00），覆盖 `DEV..PAYLOAD`
- 收到未知命令 / 校验或长度不对 → 回 `AA 55 01 FF 01 <原CMD> CRC8`

| CMD | LEN | PAYLOAD | 含义 |
|---|---:|---|---|
| `0x01` | 4 | `int16 v_mm_s`, `int16 w_mrad_s` | 线速度 mm/s（前进为正）、角速度 mrad/s（逆时针为正）；固件限幅 ±1000 mm/s、±3000 mrad/s |
| `0x02` | 2 | `int16 angle_deg` | 舵机 0–180°，超范围钳位；锁存期间丢弃 |
| `0x03` | 0 | 无 | **锁存软件急停** |
| `0x04` | 0 | 无 | **解除急停**：两轮低通实测 `|rpm| < 5` 才生效；成功后不恢复旧速度 |
| `0x05` | 1 | `uint8 hz` | 遥测频率：`0` 关闭，`1..50` Hz；默认 20 Hz |
| `0x06` | 2 | `int16 delta_ccw_cdeg` | **B1 航向保持**：相对使能瞬间的期望左转(CCW)角×100，±18000；需IMU新鲜，否则进入故障；使能/退出会清旧速度，需重发0x01；保持时忽略0x01的w |
| `0x07` | 0 | 无 | 退出航向保持回直接模式，清航向状态、积分和旧速度，必须重发0x01 |
| `0x81` | 64 | 遥测快照 | **上行周期遥测 v2**，70 B/帧；在v1 56B后追加yaw_target/error/cmd 目标/误差/外环输出；兼容解码旧v1；布局见 [tools/host/README.md](tools/host/README.md) |
| `0xFF` | 1 | 原命令码 | 上行错误应答（命令码不支持或 LEN 不合法） |

**`0x01` 必须持续发（建议 50 Hz）：300 ms 没有新帧 → 目标归零 → 刹车。**
`0x01`/`0x02` 的 LEN 现在严格等于 4/2；成功受理仍不回 ACK，请用 `0x81` 遥测中的 `flags/cmd/meas/duty` 判断实际状态。急停锁存期间继续发送 `0x01` 会被静默丢弃、不会报错或自动恢复。要解除：先停车，发 `0x04`，等遥测 `ESTOP_LATCHED` 清零后再重新发新的速度帧。

B1 航向保持（`0x06`）初始 `Kp=0.020 (rad/s)/°`、`Ki=0.005 (rad/s)/(°·s)`，输出±0.80 rad/s、积分±0.25 rad/s；**未经动态验证的初始增益**。使能后只保留v，0x01的w被忽略；外环只在实际有新鲜非零v时修正。IMU无有效帧/年龄>250ms 时自动 `mode=2/YAW_FAULT`，拒速度、清积分并正常减速；需要0x07或在IMU恢复后重新0x06。急停同时退出航向模式，解除后不恢复旧目标。详见 [上位机说明 §4.1](tools/host/README.md)。
示例帧（串口助手 HEX 发）：

| 动作                | 帧                               |
| ----------------- | ------------------------------- |
| 停车                | `AA 55 01 01 04 00 00 00 00 79` |
| 前进 200 mm/s       | `AA 55 01 01 04 C8 00 00 00 63` |
| 原地左转 1000 mrad/s  | `AA 55 01 01 04 00 00 E8 03 9B` |
| 原地右转 1000 mrad/s  | `AA 55 01 01 04 00 00 18 FC 7C` |
| 锁存急停 `0x03`       | `AA 55 01 03 00 54`             |
| 解除急停 `0x04`       | `AA 55 01 04 00 3F`             |
| 遥测设为 20 Hz `0x05` | `AA 55 01 05 01 14 AF`          |
| 关闭遥测 `0x05 00`    | `AA 55 01 05 01 00 C3`          |
| 航向保持基准0° `0x06`   | `AA 55 01 06 02 00 00 C0`       |
| 期望左转+90°（相对当时）    | `AA 55 01 06 02 28 23 2F`       |
| 退出航向保持 `0x07`     | `AA 55 01 07 00 00`             |

Python 上位机工具、遥测字段表与台架步骤见 [tools/host/README.md](tools/host/README.md)。

### 5.3 USART2 · 601 姿态模块

- 汇电籽-601（ICM42688，6 轴无磁力计），设备 ID `0x60`，115200，**SUM 校验**（不是 CRC8）
- 上电自动：软复位(0x12) → 静止校准(0x10, 5 s) → 设模式(0x0B) → 开始上报(0x0A)，
  **约 5.5 s 后才有有效数据**；校准期间必须静止
- 默认只发姿态（ATTITUDE，LEN=6）；全数据模式 LEN=18（含原始加速度/陀螺仪）
- 接口：`icm42688_read()`、`icm42688_calibrate()`、`icm42688_set_mode()`、`icm42688_frame_count()` …
  见 [uart_icm42688 README](Core/App/uart_icm42688/README.md)

### 5.4 `stat` 新增诊断行（均为 `tag:整数,...`）

| 标签 | 字段顺序 |
|---|---|
| `imu_stats` | 有效帧数、错误数、icm 任务剩余栈（word） |
| `n10_stats` | N10 数据是否新鲜、最近合法帧年龄 ms、成功帧数、校验和错误次数、重同步丢弃字节数、n10 任务剩余栈（word） |
| `log_stats` | 成功入队、队列满丢弃、格式错误、发送失败 |
| `ctrl_stats` | 控制周期数、overrun 次数、最大迟到 ms、急停进入次数、遥测序号、遥测发送失败数、`estop_latched`、`watchdog_enabled` |
| `reset_cause` | 启动时捕获的原始 `RCC->RSR`；`0x04000000` 位为 IWDG1 复位标志 |
| `task_stack` | motor、log、comm、icm42688 的剩余栈（word，越大越空闲） |
| `heap_stats` | FreeRTOS 堆当前剩余字节、历史最小剩余字节 |
| `proto_stats` | 非法帧/坏校验总数、上次放行日志后被合并的条数 |

`proto:ERR` 现在最多每秒写一条；被限速合并的条数随下一条日志输出 `proto_suppressed:<n>`。这些统计是快照，`stat` 自身也走日志队列，如果 `log_stats` 的 `dropped` 非零，个别日志行（包括 `stat` 行）仍可能丢失，不代表控制任务没运行。遥测在 USART3 单独发送，不受 USART1 日志队列影响。

### 5.5 USART10 · N10 激光雷达（230400 8N1）

- 引脚 **PE2=USART10_RX ← N10 绿 TX**（必需），**PE3=USART10_TX → N10 黄 RX**（仅发启停命令时需要）；
  N10 红 VCC 接 **5 V**、黑 GND 共地，信号为 3.3 V TTL。
- 雷达上电自动以 230400 输出点云，**58 B/帧**：`A5 5A 3A | speed(2,us) | start_angle(2,×100) |
  16×(distance_mm(2)+intensity(1)) | end_angle(2,×100) | sum8`；多字节大端，校验是 Byte0..Byte56
  的 8 位累加和（不是 CRC8）。`0xFFFF` 距离为官方无效点。
- `n10` 任务（优先级 4、栈 384 words）在 BSP 的 USART10 环形缓冲上做滑动窗口拼帧/重同步，
  只保留最近一帧；500 ms 无新合法帧判失效。后续控制/避障调用 `n10_lidar_read()` 取快照，
  角度可用 `n10_frame_point_angle_cdeg()` 按官方 ROS 驱动方式插值（0.01° 单位）。
- 控制台：`n10` 打 `n10_stats` + `n10_frame`；`n10:stat` 只打统计；`n10:start`/`n10:stop`
  投递雷达电机启停。事件日志 `n10:READY`/`n10:NODATA`/`n10_ctrl:*`。**`n10:stop` 只停雷达，
  不是车辆急停。** 详细接线、字段、API 与测试见 [Core/App/n10_lidar/README.md](Core/App/n10_lidar/README.md)。
- **PE2 与 W25Q128 的 OCTOSPI1_IO2 复用**：USART10 占用 PE2 后，参数 Flash 改为单线读、PA6(IO3/HOLD#)
  固定输出高；已实测复位后 `dump` 加载原 W25Q128 参数 `3.5,18,0,2.8,30`，并临时
  `ff:0,2.8,31`→`store:1`（`SAVED`）→恢复 `ff:0,2.8,30`→`store:1`→复位 `LOADED` 通过，
  单线读/写/掉电保持正常。
- 状态（2026-12-17 实测）：换到 USART10 后**已正常识别真实 N10 点云**。约上电数秒 `n10` 返回
  `n10_stats:1,1,2566,0,1,275`、`n10_frame:4166,3853,5052,1000,3445,12,15`；随后
  `frames_ok` 5792→6630→6914 持续增长、`valid=1`、`age_ms=1–2`、`checksum_errors=0`，
  `speed_us=4156–4168` → `scan_hz_x100=999–1002`（约 10 Hz），最小距离随场景变化（526/767/3445 mm）。
  `uart10` 累计 `rx_bytes=401013,rx_dropped=0`；`format_errors=1`/`rx_errors=1` 是上电首字节的一次
  毛刺，之后不再增长。`heap_stats=4936,4936`、n10 栈余 275 word。`n10:start/stop` 在真实雷达上
  未专门复测，仍以默认上电自动出数为准。详见 [模块 README §7](Core/App/n10_lidar/README.md)。

---

## 6. 底盘控制

```
v,w ──差速运动学──▶ 左/右目标 rpm ──斜坡──▶ PID(增量式) + 前馈 + 死区补偿 ──限幅──▶ PWM
                              ▲
                    编码器测速 ▸ 一阶低通(α=0.4)
```

| 参数 | 值 |
|---|---|
| 控制周期 | 10 ms（100 Hz） |
| 轮径 `WHEEL_D_M` | 0.047 m（履带有效滚动直径，实测） |
| 轨距 `TRACK_M` | 0.177 m（两履带接地中心距，实测） |
| 编码器 `COUNTS_PER_REV` | 60000（500 线 × 4 倍频 × 30 减速比） |
| 限速 | `|v| ≤ 1.0 m/s`，`|w| ≤ 3.0 rad/s`，单轮 ≤ 400 rpm |
| 目标斜坡 | 1500 rpm/s |
| 指令超时 | 300 ms 无新帧 → 目标归零刹车 |
| 软件急停 | `stop`/`0x03` 锁存；**下个 10 ms 控制周期**清目标/补偿/占空比并写零 CCR 刹车，不走斜坡；直到静止后 `clear`/`0x04` 才解除 |
| 看门狗 | IWDG1，LSI/64、重装 999，标称约 2 s；只在 `motor` 任务每周期喂一次；复位后启动时记录 `RCC->RSR`（`reset_cause`），遥测 `RESET_WATCHDOG` 位报告本次是否看门狗复位 |
| 遥测 | USART3 `0x81`，默认 20 Hz（`0x05` 可设 0 或 1–50）；不与 USART1 文本日志争口 |
| 起步补偿 | 开环 150 ms（15 个周期）给 `kff·target + deadband`，之后切闭环 |
| 默认参数 | `kp=3, ki=12, kd=0, ff=3, deadband=80` |
| 参数记录 | 版本 `0x4D01`，存 W25Q128；上电自动加载 |
| 日志 | `pid_l/pid_r` 50 Hz |

`v_l = v − w·B/2`，`v_r = v + w·B/2`；`rpm = v_wheel·60/(π·D)`。

**调参顺序**（VOFA+ 看 `pid_l/pid_r` 波形，USART3 发恒速指令）：

1. 先标定 CPR / 轮径 / 轨距（否则 rpm 换算都是错的）
2. 只开前馈：`pid:0,0,0,0`、`ff:0,<kff>,<deadband>`，让前馈把 `meas` 带到 `target` 的 80–90%
3. 加 `kp`：阶跃（0→300 mm/s）无超调、上升快；振荡就减半
4. 加 `ki`：消静差，到静态无差、不过冲
5. `kd` 一般不需要（履带摩擦大、编码器噪声会被微分放大）
6. 左右分别调（`pid:0,…` 左、`pid:1,…` 右）→ `store:1` 保存

---

## 7. 已验证的硬件映射（实测记录）

| 项目 | 结论 |
|---|---|
| USART1 收发 | `help` 回显正常；`pid_l/pid_r` 50 Hz、`imu` 1 Hz 正常上行 |
| 电机左右 | `motor_l` = **物理左轮**，`motor_r` = **物理右轮**（换线后确认） |
| 电机极性 | `+duty`（开环 `+300`）= **前进**，两轮一致 |
| 编码器 | 前进 → 计数增加（rpm 为正），左 TIM2 反相、右 TIM3 不反相，均已验证 |
| IMU 安装 | **平装，yaw 即航向**：车头左转 yaw 减小、右转增大；车头下压 pitch 增大；左倾 roll 增大 → **不需要软件适配** |
| N10 激光雷达（USART10） | **PE2=RX / PE3=TX，230400 8N1 实测正常**：`valid=1`、约 10 Hz、`frames_ok` 持续增长到 6914、`checksum_errors=0`；`format_errors` 仅上电首字节计 1；`dump` 仍加载 W25Q128 原参数 |
| 舵机 | 0/90/180 都转动正常；具体角度线性 / 方向未细测（暂不影响控制） |

**编码器静止漂移排查**（3 × 60 s 窗口）：只出现 1 次单点阶跃（左轮 −1029 counts、右轮 +2，同一采样时刻），其余 179 s 完全不动 → 判定为偶发噪声，非持续漂移。若以后频繁出现，先查编码器 A/B 上下拉（TIM2/TIM3 输入目前是 `GPIO_NOPULL`）与走线屏蔽。

### 7.1 A 批台架记录（2026-12-16，HORCO 探针 + COM30=USART1）

- `cmake --build --preset Debug` 通过；OpenOCD `program ... verify reset exit` 返回 `Verified OK`，复位后 `pid_l/pid_r`、`imu` 正常上行。
- 新增诊断 `stat` 可用：静止时 `ctrl_stats` 显示 `overruns=0, ctrl_max_late_ms=0, telemetry_tx_drops=0, watchdog_enabled=1`，`task_stack` 为 motor/log/comm/icm 的剩余 word。IMU 实测约 100 Hz（≈5.5 s 校准完成后）。原日志队列深度 8 时，一次 `stat` 突发使 `log_stats` 捕获到 `dropped=2` 且末尾两行缺失；A 批把队列扩到 **16**，`stat` 增加 `heap_stats`，最终固件连续多轮 `stat`/`stop`/`clear`/`dump` 实测 `dropped=0`、`heap_stats=6872,6872`（堆当前/历史最小剩余字节），`task_stack` 约 `378,517,243,265`，`ctrl_stats` overrun/迟到/遥测失败均 0。
- 连续发两次文本 `stop`：只出现一次 `estop:LATCHED`，`ctrl_stats` 的急停进入次数=1、`estop_latched=1`，两轮目标/实测/占空比仍为 0；发 `clear` 后 `estop:CLEARED`，再次 `stat` 为 `estop_latched=0`、进入次数仍=1，期间未发送任何非零速度，未发生自动运动。带速急停与运行时复位后来在接入有线 UART3 后补测，见 §7.3。
- 看门狗：OpenOCD 默认把 `DBGMCU_APB4FZ1` 的 IWDG1 调试冻结位置 1（读回 `0x000C0000`），因此直接暂停不会复位；IO 读出 IWDG1 `PR=4, RLR=0x3E7(999), SR=0, WINR=0xFFF`。在调试会话中清除 bit18（改为 `0x00080000`）后保持内核暂停 3300 ms，OpenOCD 报 `external reset detected`；重启后 `stat` 的 `reset_cause=0x04420000`（bit26 IWDG1RSTF=1）、`ctrl_stats` 控制周期数归零并重新计数、`watchdog_enabled=1`。**这证明 IWDG 超时确实触发 MCU 复位；没有证明运动中断电瞬间电机行为。**
- 遥测发送：`stat` 中 USART3 的 `tx_bytes` 始终是 62 的整数倍（采样时可能有一帧还在发送中）、`tx_queued` 与遥测序号一致、`tx_dropped=0`、`ctrl_stats` 发送失败=0，默认 20 Hz。初测时本机只枚举到 COM30(USART1)，当时未做无线/未通探针实收；有线 COM19 的实收后来在 §7.3 通过。
- 尚未做的侵入测试：故意触发栈溢出钩子、长时间满载日志压力、电机端电压/电流波形实测。软件急停、IWDG 都不是独立安全回路，实行动作前仍需保持可断电条件。

### 7.2 双 HORCO 探针：序列号识别与初测历史（2026-12-16 晚，换有线前）

- 两只探针同为 `VID_FAED/PID_4873`，稳定身份是 **USB serial**；COM 号随枚举变化，运行 `tools\host\find_probes.ps1` 按 serial 找当前 COM；OpenOCD 用 `-c "adapter serial <serial>"` 选择，不能靠 VID/PID/COM。
- 换有线前，探针13(当时枚举 COM13, serial `a8bdec14`) 与 COM30 可同时打开、COM30 控制台 12 s 并发日志不丢，但探针13 UART 收到 0 B、发送也不到 MCU，且其 SWD 读不到目标。当时记录见 `reports/双探针测试记录.md`；**该结果只代表换线前，不是“已互扰”**。
- 用户改接有线模式后，原先探针不再枚举；新在位探针 serial **`a60fe966` 枚举为 COM19**（不是用户口误的 COM14），UART 收发全部通过，见 §7.3。

### 7.3 有线双探针验收、带速安全复验与架空速度环调参（2026-12-16 深夜）

**双探针真实链路**

- 当前只插入两只：COM30=`1b207a35`→UART1；COM19=`a60fe966`→UART3。COM19 只读 1.6 s 收 **2108 B=34×62 B**，FrameParser 校验 34/34，seq 5436→5469，帧间隔约 50 ms，CRC/长度/discarded=0，flags=0x0C（IMU_VALID+WATCHDOG），`telemetry_drops=0`。
- pyserial 实收：`gc_host monitor --port COM19 --hz 10` 后测得帧间隔100 ms；`--hz 20` 恢复后50 ms；0x05 确实从 COM19 到达 MCU 并生效。`gc_host console --port COM30 --cmd stat/dump` 正常。
- 双口并发3.2 s：COM30 发 `stat`/读日志，同时 COM19 50 Hz 遥测并写 `0x05 0x03(ESTOP)/0x04(CLEAR)`：实收160帧 seq6746→6905、无缺口、50 Hz；flags从0x0C→0x0D约0.9 s再回0x0C，日志分别有 `estop:LATCHED` 和 `estop:CLEARED`；COM30 的 `pid_l/pid_r`各160行、`imu`3行，日志 dropped=0、overrun/迟到/遥测失败=0。UART1 文本与 UART3 二进制同时双向无可见干扰。

**带速安全（最终固件，架空，后续已保存候选参数）**

- 300 mm/s 稳态后从 USART3 发 `0x03`：发送前遥测 `cmd=300,target=122rpm,duty≈379`；host发帧后 **17.5 ms** 的首个遥测已为 `flags=0x0D, estop_count=1, cmd=0,target=0,duty=0,duty±0`，实测仍117.3 rpm随后衰减；距离发帧约 **138 ms** 两轮实测<5 rpm。`overruns=0,max_late=0,tx_drops=0`，149个样本 seq无缺口。
- 锁存期间故意再发两次 `v=150`：55个 latched 帧中 `cmd`始终0、`duty`始终0、未解锁；com30日志无异常。1.90 s发`0x04`，约19 ms后首个遥测已 `latched=0,estop_count仍1`，此后51帧 `cmd=0`、实测0、flags=0x0C，**未自动恢复速度**。
- 运行时 IWDG：300 mm/s稳态中由探针30 OpenOCD 清调试冻结后暂停内核3300 ms → 报 `external reset detected`；重启后 `reset_cause=0x04420000` bit26=1，遥测 seq从0、uptime重新计、default20Hz、`flags=0x18`（RESET_WATCHDOG+WATCHDOG_ENABLED，**CMD_FRESH=false**）、cmd/target/duty全0，实测从约59 rpm滑行到250 ms内0。说明带速看门狗会复位并撤销驱动输出；但复位到再初始化期间为自由滑行，不是主动刹车，最终安全仍是断电。
- 发现并修复一个遥测语义 bug：原 `fresh` 只看tick，开机300 ms内 cmd_received隐含0也被报告为CMD_FRESH；已加 `cmd_received`，复位/解除后必须真正收到上位机速度帧才置位。最终固件 115004 B（10.97%），烧录Verified OK，复位后实读 flags=0x08→0x0C、无CMD_FRESH。CLI `step` 使用“实时遥测门槛”：拒绝 USB/驱动缓存的旧突发帧，避免拿过期标志做启动判断。

**架空速度环数据（100 Hz内环，50 Hz遥测，全部 seq无缺口/overrun=0/日志drop=0）**

| 模式/速度 | 原始默认（kp3 ki12 ff3 db80） | 候选（kp3.5 ki18 kd0 ff2.8 db30） |
|---|---|---|
| +100 mm/s (41 rpm) | 超调左23.9%/右29.0%，峰值50.8/52.9 rpm，末1s均值40.3/40.34 | 超调左约1.4%/右约1.0%，峰值约41.57/41.42；均值40.52/40.54，std0.63/0.32；缓慢爬升，5%带边界因噪声偶有擦边 |
| +200 mm/s (81 rpm) | 超调7.5%/9.3%，进入±5%约319/301 ms | 超调约1.5%/1.1%，进入±5%约199 ms（最终固件复测左299/右200ms，存在run-to-run波动）；末1s均值81.3/81.2，std0.53–0.69/0.32–0.44 |
| +300 mm/s (122 rpm) | 超调0.7%/1.1%，±5%约140 ms | 超调约0.8–1.3%/0.4–0.5%，约200 ms；末1s均值约121.8/121.9 rpm，std0.55–0.68/0.35–0.43 |
| +500 mm/s (203 rpm) | 未测（候选） | 超调1.0%/2.0%，±5%约200 ms，末1s均值203.36/203.29，std0.53/0.39，duty约617/607 |
| -200 mm/s (-81 rpm) | 未测（候选） | 超调1.9%/1.1%，±5%约319/220 ms，均值-81.43/-81.32，std0.52/0.31，fault/饱和未出现 |
| 原地 w=±1000 mrad/s | 未测（候选） | 目标L/R=-36/+36 rpm，稳态约-35.89/+35.92；反向右转对称。std0.29–0.55，方向正确；架空车体不转故yaw不变属预期 |

- 未选中间方案 kp4.5/ki30（低速稳态振荡 std≈0.65，部分边界反复越界）与纯前馈候选（响应较慢）。最终候选是低超调、稳态误差<1 rpm、全测试速度段未见饱和/报错的折中，**只代表架空无载台架**。
- `store:1` 返回 `param:SAVED`，并经 IWDG 复位后 `dump` 确认实板从 W25Q 自动加载 `param_l/r:3.5,18,0,2.8,30`。**源码默认常量仍为3/12/0/3/80未改，落地负载尚未验证**；若上地不启动/带载超调，应重新调参而非把候选当最终。
- 复测数据 CSV/OCD日志都在 `reports/`（被git忽略）：`final_v200...csv`、`final_v300...csv`、`final_estop_under_speed.csv`、`final_wdg_reset_under_motion.csv`、`COM19遥测原始.bin`、`双探针双向验收_raw.txt`、`有线探针验收与架空调参记录.md`。

### 7.4 B1 航向保持初版 / 遥测 v2（2026-12-17 凌晨，实现记录；后续WCH实测见7.5）

- 在等用户落地验证期间，先实现了 **显式启用的相对航向保持**：USART3 `0x06 int16 delta_ccw_cdeg`、`0x07 release`；默认直接速度路径不变，未发生自动启用。算法在motor任务内：以上位机发0x06时的原始yaw为基准，`turned_ccw = -wrap(yaw-now - yaw_ref)`（-1来自硬件“左转yaw减小”记录），`error=wrap(target_ccw-turned_ccw)`；仅在新鲜0x01且v≠0时输出 `w=clamp(Kp*error+积分,±0.8rad/s)`，0x01的w被忽略；无新鲜v/0速不会自行原地补转。IMU无效或年龄>250ms进入锁定故障并正常减速；0x07/急停回到直接模式并清旧速度，必须重新发0x01。
- 遥测升级 **v2 LEN=64（线上70B）**：追加 `yaw_target_cdeg, yaw_error_cdeg, yaw_cmd_mrad_s, reserved`；`mode` 0直接/1保持/2IMU故障，flags bit7 YAW_HOLD、bit8 YAW_FAULT。Python解码同时接受旧v1(56B)用于重放；离线测试后来扩到26项（新增航向命令黄金帧、v2全字段/旧v1兼容、错误长度拒绝、WCH频率握手、航向误差汇总、编码器运动学汇总、WCH延迟交付按固件cmd/uptime切分、主机停顿锁存急停）。
- 最终构建已烧录 `Verified OK`：FLASH **116780 B（11.14%）**，DTCMRAM34072B（25.99%）。通过COM30 `stat` 确认重启后 `uart3.tx_bytes` 与 `telemetry_seq×70` 严格对应（例：seq664, tx_bytes46480=664×70），`watchdog=1, overruns=0, drops=0`，Flash候选参数仍加载。烧录后原HORCO COM19掉线，初时仅COM30和WCH COM18；用户随后明确让用WCH连COM，WCH实测见7.5。

### 7.5 WCH COM18 链路与 B1 实机验证（2026-12-17 凌晨）

- **链路确认**：UART3=WCH COM18（注册表 `VID_1A86&PID_8012&MI_01`），UART1=HORCO COM30(`1b207a35`)。`find_probes.ps1`只报HORCO（当前只列COM30），不会列WCH，不代表COM18不可用。WCH原始读打开后先涌旧缓存再成批到达，不能按host到达时间判新鲜；已将`_wait_live_telemetry()`改为**0x05频率握手**：先请求标记频率（5Hz，若expected5则10Hz），收到实际标记帧才证明新命令生效；清残留、请求目标频率再接受。离线后来26项通过（新增握手与超时拒绝、航向误差汇总、驱动窗运动学积分、WCH延迟交付按固件cmd/uptime切分、主机停顿急停）。
- **v2实收**：WCH COM18在20Hz静置10s实测200帧，seq逐个+1、无缺口、CRC/长度错0、丢帧数0，flags=0x0C，imu_age约10ms；校准后另一轮10s 199/202帧仍顺序无缺口。`gc_host monitor`能解析v2 `version=2,LEN64,线上70B`及新字段。`0x05`改10Hz→实测间隔100ms；恢复20Hz→50ms间隔，证明WCH TX到MCU RX与MCU TX到WCH RX双向。
- **yaw静漂/校准**：手转几次后WCH静置10s测得原始 yaw从106.03降到102.14（-0.387°/s）偏大；通过COM30发`cal`，保持静止约6.5s后`imu`恢复有效（yaw98.76）。再次20Hz静置10s：199帧、无缺口/CRC错，yaw98.77→98.82，漂移 **+0.005°/s**，峰峰 **0.05°**，样本标准差约0.011°。说明601需在静止状态重新校准，校后短期静漂满足航向保持前提；不能忽略开机自动校准前的运动。
- **手转符号/公式/跨零（干净20Hz）**：车体保持架空、**全程不发0x01**，发`0x06 delta=0`，COM18采13s得255帧、CRC0、seq无缺口，模式0→1（flags0x0C→0x8C）。原始yaw从 **98.89→8.63**（-90.26°，用户向左CCW手转约90°），`yaw_error_cdeg`同步到 **-9026**，中间经0°/359°边界无误；`yaw_target_cdeg=0`、`yaw_cmd_mrad_s=0`、两轮rpm/duty/target全0（v=0时外环不驱动轮是设计）。`yaw_error = -Δyaw_ccw相对值`负反馈符号与目标一致：左转过头→误差负→PID输出负（右修正）。15s的50Hz另一次手转也显示跨多圈时`error_cdeg ≡ round(wrap(yaw−yaw_ref)*100)`精确成立（ref87.62），但那次50Hz链路有丢失/乱序，仅作辅助。
- **IMU失效安全**：保持模式（mode1,flags0x8C,v0）中经COM30发`cal`，约**74.6ms**后COM18遥测已 `mode=2,flags=0x108`（YAW_FAULT+WDG_ENABLED、IMU_VALID=0），target/error/yaw_w/v/targetRPM/duty全0；COM30日志`yawhold:IMU_LOST`。随后`0x07`回mode0；校准完成后flags恢复0x0C。`cal`本身不清输出，但保持环看到IMU无效会自己撤销——路径符合设计。这些验证均未驱动电机。
- **B1固件直接模式低风险回归（WCH20Hz）**：用`step --port COM18 --v100 --rate20 --hz20`：收到56有效遥测，seq连号无缺口/overrun0/发失败0；命令0x01正常生效（cmd100,target41rpm），轮速实测升到约42–43rpm峰值、稳态约40.56rpm、duty约151–159，零命令后回0。**但本次只覆盖前约2.85s，后约1.1s遥测未收到**；原因是WCH/驱动缓存/搬运扰动还是其他未定位（目标`stat`无tx错误/drop）。同时轮动期间yaw约8→8.8°，轮动结束后再次读到205.8°、明显有人为搬动/转动，无法确认测试全程车体完全静止；因此这次不作为完整回归或航向闭环验收。WCH的50Hz一次手转压测出现545有效帧/约10 CRC错/少量重复乱序；**当前建议WCH只用20Hz并进一步查线/驱动稳定性**。
- **仍需动态验证**：`0x06`配合非零v的低速直行闭环（Kp/Ki初始值未调）；闭环中打滑/振荡/饱和；真实转向到目标90°的转角精度/响应；最终仍需用户明确“已落地”后在安全空地做带载速度环验证。航向基础路径通过不等于航向闭环已验收。
- **实验入口**：`gc_host step --yaw-hold-cdeg <δ> [--v ... --rate 20 --hz 20 --csv ...]` 可自动先发0x06并确认mode1，再发速度阶跃，CSV含航向误差/外环输出，结束先零速后0x07；已用 `--v 0 --yaw-hold-cdeg 0` 在WCH上实测30帧mode1/flags0x8E、全为0运动、seq无缺口，确认不会误驱动轮。
- **用户确认“架空”后的完整续测（WCH20Hz遥测/20Hz命令）**：
  - 直接模式（mode0）v=100：发80个速度帧，CSV实收79帧、host跨3.8765s/uptime3.9s，seq连号无缺口、overrun0、telemetry_drops0；target41rpm，峰左41.04/右41.05（超调0.09%/0.13%），末段稳态40.40±0.42/40.48±0.27rpm，duty148.9/142.6；收零命令后回0、未锁存/未故障。**完整直接回归通过**（此前尾部缺失是有人搬动/线扰动的单次异常，后一次同条件完整成功）。
  - 航向保持`--yaw-hold-cdeg 0` + v=100（3s）：108遥测seq连号无缺口，mode1；yaw 205.83–205.86°，误差仅-1..+2cdeg（全段均值0.0058°±0.0115°，max0.02°），角速度外环取整0，两轮同目标41rpm正常跟随，无急停/故障；正常结束先零速后0x07，随后mode0/flags0x0C、cmd/target/duty全0。说明轻微误差不会乱给差速，模式保持稳定。
  - **外环真实输出/差速验证**：架空v=100同时给相对目标+10°（`--yaw-hold-cdeg 1000`，3s）：CSV108行、seq无缺口、on段60样本mode1；误差持续约+9.98~+10°，yaw205.85–205.87°几乎不变（车体被架空支架固定，轮子空转未引起整车转向）。外环从纯P的200mrad/s渐加到末端345mrad/s（含积分，未到±800限幅），`cmd_w`与`yaw_w`一致；两轮目标由等速41/41逐步分化为左28/右53rpm（实测末约29/52.7，PWM约108/179）——误差正(需左转CCW)→w正→右轮快、左轮慢，执行方向和差速混合正确，无异常、无饱和、无急停。**这验证了误差→外环→轮速目标→PWM的执行链；不证明实际闭环收敛/转向精度，因支架未让车体转。**

### 7.6 首次落地带载 100 mm/s 短测（用户确认已落地）

- 用户确认“已经落地”。B1固件/候选参数/WCH20Hz不变，直接模式短测：`step --port COM18 --v100 --w0 --pre0.4 --on1.2 --post1.8 --rate20 --hz20`，发68帧，遥测67条，host/uptime约3.32s，seq20607→20673连号无缺口，overrun0、max_late0、telemetry_drops0、无CRC报错、无急停/故障。结束后另读mode0/flags0x0C、cmd/target/duty/rpm全0、estop0。
- 轮目标41rpm；峰值左43.03/右41.91rpm（超调4.96%/2.23%）；`on`末1s（含地面纹路/打滑波动）均值左37.48±4.00/右37.76±4.07rpm，平均duty152.6/145.7；较架空无载波动明显增大、均值偏低但1.2s包含起步，不能当稳态结论。编码器rpm积分估算含停车总位移约左111.30/右110.68mm（差约0.56%）；是否真实前进/打滑需用户目测。
- yaw由`pre`101.85°到`on`末101.14°（约-0.71°），停车稳定约101.44°；短时带载直行无明显偏转。该结果证明**首次带载能起步并停稳**，不证明200/300mm/s、长时间稳态、带载航向/转向精度。20Hz WCH在本轮采集无缺口。
- **下一步**：已弹窗请用户确认车是否确实前进、两履带是否都转/是否明显跑偏，并摆回安全起点回复“摆好”。之后优先更长时间100mm/s看带载稳态并评估是否需增大ff/deadband或调PID，再做200→300mm/s短测；未收到摆好前不再发非零速度。原始CSV见 `reports/ground_v100_attempt1.csv`，记录 `reports/落地带载验证记录.md`。

#### 7.6.1 第二轮：100 mm/s、3.0 s 带载稳态（用户摆回起点后）

- 用户回复“已经回到起点”。同固件/候选/WCH20Hz，`step --v100 --pre0.4 --on3.0 --post2.0 --rate20 --hz20`。CSV104条遥测，seq连号无缺口、overrun0、max_late0、telemetry_drops0、无CRC错误、无急停/故障；实际驱动窗口由固件`cmd_v_mm_s=100,target=41`的60帧确定，uptime1088300→1091250约2.95s，随后回0停稳。
- **WCH延迟交付及分析修正**：本次主机在约1.05s后到4.18s一直接收不到帧，很多遥测到4.18s才批量读到，因此host侧`phase`与`host_time_s`不再代表控制时刻；按host phase原会把run中段误算成停转。已修改`gc_host.analyze`：以固件遥测的`cmd_v_mm_s/cmd_w_mrad_s`非零为驱动窗口，用固件`uptime_ms`算上升/稳态/距离，不再依赖host phase。控制本身在固件内100Hz持续闭环，遥测序列完整无缺口，车没有中途停转。
- 有效驱动窗口末1s（按uptime）：左均值 **40.40±1.51rpm**（min37.75,max43.57），右 **40.59±1.23rpm**（min38.50,max43.67）；均值误差约-0.60/-0.41rpm（-1.5%/-1.0%），平均duty158.0/148.8。峰值左43.57/右43.67（约6.3%/6.5%，为地面动态/纹路波动；均值贴近目标）。较短测均值偏差减小、未失速/堵转。
- 编码器积分总位移左291.56/右290.71mm，均值 **291.1mm**（含停车滑行；驱动窗口内约282.4mm，3s×100mm/s理论300mm，差约4–6%可能来自有效履带直径/打滑/起止；左右差0.85mm≈0.29%）。这是编码器估算，不是尺测实距。
- yaw 101.44→101.25°，范围101.22–101.61°，总变化约 **-0.19°**（驱动窗口约-0.24°），直行基本稳定。
- 结论：**落地100mm/s、3s带载能平稳起步、跟随到约40.4–40.6rpm并直行停稳，速度均值误差约1–1.5%，暂无需为此立即重调增益。** 200/300mm/s、更长时间、落地转向/航向仍待测。已弹窗请用户确认实际位移约0.3m且基本直，再摆回≥1m安全起点回复“摆好”，其前不发速度。
- **主机侧安全增强**：`step --max-loop-gap`默认0.25s；若Python/上位机主循环本身停顿超过阈值，中止并锁存急停，而不是醒来继续速度阶跃。新增离线测试确认：停顿前只发过一次目标帧，随后写的是3帧急停，无再次速度命令。WCH遥测批量延迟不等于主机循环停顿，固件控制不受影响。随后在WCH20Hz进行了真实零速`step --v0 --rate20 --hz20`：25帧mode0、flags0x0C/0x0E、seq连号无缺口，所有cmd/target/duty/rpm为0、未误触发急停，证明默认门槛在成批交付下不误杀。

---

## 8. 开发约定（新增功能时）

- 应用层约定见 [Core/App/README.md](Core/App/README.md)：组合根只 init；模块自建任务；comm 只解析转发。
- 新增文本命令：在 `Core/App/log/comm.c` 的 `commands[]` 加一行 + 写处理函数。
- 新增二进制命令：在 `comm.c` 的 `CMD` 枚举 + `handle_packet()` 里加分支。
- 新增源文件：要同时加到 `CMakeLists.txt` 的 `target_sources`（头文件目录加到 `target_include_directories`）。
- 日志统一走 `app_log_*()`，不要直接 `uart_send()`。
- CubeMX 重新生成代码后：只把自己写的代码放在 `USER CODE BEGIN/END` 里；`CMakeLists.txt` 顶部有"user free to modify"，不会被覆盖。

---

## 9. 已知问题与后续待办

**A 批后当前剩余（按对“先调好底盘”的影响排序）**

1. **落地已过100mm/s短测和3s带载，下一步200→300mm/s**：3s带载稳态均值约左40.40±1.51/右40.59±1.23rpm（目标41），编码器估算总位移约291mm、yaw约-0.19°，能平稳起步/直行/停稳，暂无需立刻重调；候选仍存实板Flash、源码默认未改。待用户确认实际位移和直行、并再次摆回安全起点回复“摆好”后，做200→300mm/s短测（建议20Hz WCH）；再验证带载航向/转向。注意WCH可能延迟批量交付遥测，分析以固件uptime/cmd为准，host phase不作时间依据。
2. **B1闭环执行链通过，真实转向收敛/增益未验证**：架空误差+10°时外环输出差速正确、轮子分速；但车体被支架固定yaw未实际变化，所以无法评价实际转向响应、超调、打滑、抗扰和Kp/Ki。需要可自由转向的架空悬挂或安全落地低速测试；先观察小误差/10°目标能否收敛和是否振荡，再调参。初版增益禁止直接高速上地。
3. **WCH稳定性与SWD**：WCH COM18用于UART3，当前不是HORCO、不出现在find_probes输出；50Hz一次捕获有CRC/缺帧/重复，根因待定位。SWD调试只使用HORCO COM30；若两只DAP同接一MCU不应同时调试。
4. **软件急停边界**：它让两轮零占空比刹车并锁存（架空带速实测约17.5 ms内首个遥测归零、138 ms转速<5rpm），舵机保持当前位置，不切断电机/舵机供电，不能防止控制任务之外的硬件故障；消除判定仅用两轮低通实测<5rpm。独立断电/硬件急停仍需最终方案保留。
5. **IWDG复位是释放输出自由滑停**：带速实测约250ms（架空）才归零，不是主动刹车或断电；坡道/载重行为需评估。它是控制任务卡死兜底，不代替硬件安全回路。
6. `app_log` 队列扩为深度16、低优先级；实测 dropped=0、heap 6872B，但极端日志洪泛仍可能满；调参数据以 USART3 CSV 为准。`proto:ERR` 已限速。
7. 栈溢出钩子已开启但未故意注入触发；`Error_Handler()`无串口输出仅LED3；按键/LED未作为用户功能。舵机行程/方向未精确标定，`0x02`异步执行且锁存期间丢弃——后续抬抛物线框前先标定。
8. `motor_board_init.c` 右轮注释仍旧；零占空比现在先清CCR再刹车。`CMD_FRESH`开机假置位已修复，复位/解除后仅真实收到上位机速度才置位。
9. **N10/USART10 已实板识别，下一步才可接入避障**：PE2/PE3 已收到并解析真实点云（10 Hz、`frames_ok` 持续增长、校验错 0、`valid=1`），点云坐标/量程过滤和避障策略尚未实现；`n10:start/stop` 在真实雷达上未专门复测；W25Q128 单线读/写/复位加载已实测（原参数已恢复）；PE2 同时是 W25Q128 IO2/WP#，由 N10 TX 驱动，勿写状态寄存器。

---

## 10. Git 与协作

- 主远端 **`github`**：`https://github.com/iheatpassword/gongchuangzhinengjiuyuan.git`（`main`）
- `origin` 仍指向已下线的自建服务器（`ssh://git@192.168.1.1/...`）——**不要再用**
- 本机 `git` 全局配了 `http.proxy=http://127.0.0.1:7892`；代理没开时需临时绕过：
  `git -c http.proxy= -c https.proxy= push github main`
- `.gitignore` 已排除：`build/`、`.vscode/`、`.settings/`、`compile_commands.json`、`*.log`、`硬件/`、`归档/`、`saiTi/` 等
  （编译产物、IDE 本机配置、比赛资料均不入库）

日常：

```powershell
git add -A
git commit -m "..."
git push github main
```

**提交历史**

| 提交 | 说明 |
|---|---|
| `ddc1dd3` | init：STM32H723 工程首次提交 |
| `f61873d` | chore：忽略 建模/归档 目录 |
| `0adef10` | feat(diag)：硬件自检命令 `test:motor/servo/imu`（临时） |
| `e06ca2e` | Revert 上一条：验证完已删除自检代码 |
| `34035fb` | chore：忽略目录改为 `硬件/` |
| `2d96dd9` | docs：交接 README |
| `6613164` | feat(control)：A 批锁存急停、遥测诊断、看门狗与上位机工具 |
