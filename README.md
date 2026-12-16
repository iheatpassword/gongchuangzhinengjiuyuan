# H7a 履带车固件

STM32H723VGT6 + FreeRTOS 履带小车固件。CubeMX 生成底层工程，手写应用层（`Core/App`）与设备层（`Core/BSP`），CMake + Ninja + arm-none-eabi-gcc 构建。

> 仓库：<https://github.com/iheatpassword/gongchuangzhinengjiuyuan>（`main`）
> 生成工具：STM32CubeMX 6.15（工程文件 `H7a.ioc`，工程名 `H7a`）

---

## 0. 交接速览

| 项目 | 状态 |
|---|---|
| Debug 固件（A 批） | FLASH 114956 B / 1 MB（10.96%），DTCMRAM 34056 B / 128 KB（25.98%） |
| 构建 | `cmake --preset Debug` + `cmake --build --preset Debug` |
| 烧录 | CMSIS-DAP 探针 + OpenOCD（`program ... verify reset exit`） |
| 调试串口 USART1 | ✅ 收发都验证过（VOFA+ FireWater 文本日志） |
| 电机左右 / 极性 | ✅ 换线后验证：`+duty` = 前进，左/右对应正确 |
| 编码器 | ✅ 前进计数为正；静止时 3×60 s 只出现 1 次单点跳变（偶发噪声，未复现） |
| IMU（汇电籽-601） | ✅ 平装，**yaw = 航向**，三轴方向都验证过，无需软件适配 |
| 舵机 | ✅ 驱动正常（0/90/180 都动）；角度行程与方向未细测，暂不影响 |
| 软件急停 / 看门狗 | ⚠️ A 批已实现并烧录：静止台架 `stop`/`clear` 通过，IWDG 超时复位并上报复位原因；**带速急停、带速复位后的输出仍需架空履带复核** |
| 状态遥测 | ⚠️ A 批已实现：USART3 默认 20 Hz、56 B 遥测；固件统计显示实际发送无丢帧、上位机离线解码测试通过；COM30 是 USART1，调试也需把 USART3 接到独立 USB-TTL 做端到端复核 |
| 航向闭环 | ❌ 尚未实现（IMU 数据只读不参与控制） |
| 运动原语 / 目标识别 | ❌ 尚未实现；下一步先把底盘跑稳，再接舵机抬框与识别 |

**还没做的东西**（按优先级）见 [第 9 节](#9-已知问题与后续待办)。

---

## 1. 硬件资源与引脚

| 功能 | 引脚 | 说明 |
|---|---|---|
| 调试串口 USART1 | TX **PA9** / RX **PA10** | 115200 8N1。控制台命令 + 日志输出；接探针的 USB 串口（本机 COM30） |
| 姿态模块 USART2 | TX **PD5** / RX **PD6** | 115200 8N1。汇电籽-601（ICM42688），模块 TX→PD6、模块 RX→PD5 |
| 上位机 USART3 | TX **PD8** / RX **PD9** | 115200 8N1。二进制 `0x01..0x05` 下行、`0x81` 遥测/`0xFF` 错帧上行 |
| 左电机 | AIN1 **PA2**、AIN2 **PA4**、PWM **PB14**（TIM12_CH1） | TB6612，`invert_direction=1` |
| 右电机 | BIN1 **PD10**、BIN2 **PD11**、PWM **PB15**（TIM12_CH2） | TB6612，`invert_direction=1` |
| 左编码器 | TIM2_CH1 **PA0** / CH2 **PA1** | 软件反相开启（`invert=true`） |
| 右编码器 | TIM3_CH1 **PC6** / CH2 **PC7** | 不反相 |
| 舵机 | TIM4_CH1 **PD12** | 50 Hz，0.5–2.5 ms ↔ 0–180° |
| 参数存储 | OCTOSPI1 → W25Q128 | 末尾 8 KiB 双扇区，带版本号 + CRC |
| 按键 | KEY1 PD2 / KEY2 PD3 / KEY3 PD4 / KEY4 PB9 | 已编译，**未使用** |
| LED | LED1 PE0 / LED2 PE1 / LED3–LED7 PE4–PE8 | 已编译，**未使用** |

MCU：STM32H723VGT6（LQFP100），CPU 520 MHz，HSE + PLL。

---

## 2. 目录结构

```
Core/
  App/                      应用层
    log/comm.c              通信：文本行 / 二进制帧解析与分发（唯一解析者）
    log/host_protocol.c     上位机协议：命令码 + 遥测 v1 快照编码（纯 C，可离线测）
    log/app_log.c           日志：统一格式化出口
    motor_control/          底盘：差速运动学 + 双轮速度闭环 + 舵机 + 参数持久化 + 急停 + 遥测
    uart_icm42688/          601 姿态模块解析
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
motor_control_init();    /* 底盘：编码器/电机/舵机 + 10 ms 控制任务 */
```

→ `osKernelStart()`。

### 4.2 任务

| 任务 | 优先级 | 栈 (words) | 周期 | 职责 |
|---|---:|---:|---|---|
| `motor` | 5 | 512 | 10 ms | 急停/普通命令队列 → 编码器测速 → 差速运动学 → 双轮 PID → PWM；50 Hz 打 `pid_l/pid_r`；20 Hz 遥测；喂 IWDG；停车后处理 Flash |
| `comm` | 4 | 384 | 事件驱动 | USART3 二进制帧（0x01/0x02）+ USART1 文本行 → 分发 |
| `icm42688` | 4 | 384 | 帧驱动 | 解析 601 上报，维护最新姿态；1 Hz 自动打 `imu:` |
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
任意任务 → app_log_*() → log 队列 → log 任务 → uart1 异步发送 → 50/1 Hz 日志
motor 任务 → 遥测帧 0x81（v1，56 B payload）→ USART3 异步发送，默认 20 Hz
USART3 ← comm：0x01 速度 / 0x02 舵机 / 0x03 急停 / 0x04 解除 / 0x05 遥测频率
```

约定：**comm 只解析/校验/入队，不碰硬件不耗时；耗时逻辑放各模块自己的任务；
共享状态只由拥有者任务写。** 详见 `Core/App/README.md`。

---

## 5. 串口协议

### 5.1 USART1 · 调试控制台 + 日志（115200 8N1，文本）

文本命令：ASCII 行，**`\n` 结尾**（`\r\n` 也可以），单行 ≤ 64 字节。

| 命令 | 例子 | 说明 |
|---|---|---|
| `stat` | `stat` | 打印 uart1/uart3 统计，以及 `imu_stats/log_stats/ctrl_stats/reset_cause/task_stack/heap_stats/proto_stats`；字段见 §5.4 |
| `imu` | `imu` | 打印最近一帧姿态：`imu:yaw,pitch,roll`（无数据 `imu:NODATA`） |
| `cal` | `cal` | 触发 601 `0x10` 静止校准（约 5 s，期间须静止） |
| `pid` | `pid:0,3,12,0` | `pid:<0左\|1右>,<kp>,<ki>,<kd>`，入队后由 motor 任务生效，回 `param:PID_OK` |
| `ff` | `ff:0,3,80` | `ff:<0\|1>,<kff>,<deadband>`，入队后生效，回 `param:FF_OK` |
| `store` | `store:1` | `0`=从 Flash 加载、`1`=保存、`2`=恢复默认；**停车后**才执行 |
| `dump` | `dump` | 打印 `param_l:` / `param_r:` 当前参数 |
| `help` | `help` | 打印命令列表 |
| `stop` | `stop` | **锁存软件急停**：下个控制周期零目标/零占空比刹车；等同二进制 `0x03` |
| `clear` | `clear` | 解除急停：仅静止时生效；丢弃积压指令、不恢复旧速度；等同 `0x04` |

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
| `0x81` | 56 | 遥测快照 | **上行周期遥测**，小端，v1；布局见 [tools/host/README.md](tools/host/README.md) |
| `0xFF` | 1 | 原命令码 | 上行错误应答（命令码不支持或 LEN 不合法） |

**`0x01` 必须持续发（建议 50 Hz）：300 ms 没有新帧 → 目标归零 → 刹车。**
`0x01`/`0x02` 的 LEN 现在严格等于 4/2；成功受理仍不回 ACK，请用 `0x81` 遥测中的 `flags/cmd/meas/duty` 判断实际状态。急停锁存期间继续发送 `0x01` 会被静默丢弃、不会报错或自动恢复。要解除：先停车，发 `0x04`，等遥测 `ESTOP_LATCHED` 清零后再重新发新的速度帧。
示例帧（串口助手 HEX 发）：

| 动作 | 帧 |
|---|---|
| 停车 | `AA 55 01 01 04 00 00 00 00 79` |
| 前进 200 mm/s | `AA 55 01 01 04 C8 00 00 00 63` |
| 原地左转 1000 mrad/s | `AA 55 01 01 04 00 00 E8 03 9B` |
| 原地右转 1000 mrad/s | `AA 55 01 01 04 00 00 18 FC 7C` |
| 锁存急停 `0x03` | `AA 55 01 03 00 54` |
| 解除急停 `0x04` | `AA 55 01 04 00 3F` |
| 遥测设为 20 Hz `0x05` | `AA 55 01 05 01 14 AF` |
| 关闭遥测 `0x05 00` | `AA 55 01 05 01 00 C3` |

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
| `log_stats` | 成功入队、队列满丢弃、格式错误、发送失败 |
| `ctrl_stats` | 控制周期数、overrun 次数、最大迟到 ms、急停进入次数、遥测序号、遥测发送失败数、`estop_latched`、`watchdog_enabled` |
| `reset_cause` | 启动时捕获的原始 `RCC->RSR`；`0x04000000` 位为 IWDG1 复位标志 |
| `task_stack` | motor、log、comm、icm42688 的剩余栈（word，越大越空闲） |
| `heap_stats` | FreeRTOS 堆当前剩余字节、历史最小剩余字节 |
| `proto_stats` | 非法帧/坏校验总数、上次放行日志后被合并的条数 |

`proto:ERR` 现在最多每秒写一条；被限速合并的条数随下一条日志输出 `proto_suppressed:<n>`。这些统计是快照，`stat` 自身也走日志队列，如果 `log_stats` 的 `dropped` 非零，个别日志行（包括 `stat` 行）仍可能丢失，不代表控制任务没运行。遥测在 USART3 单独发送，不受 USART1 日志队列影响。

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
| 舵机 | 0/90/180 都转动正常；具体角度线性 / 方向未细测（暂不影响控制） |

**编码器静止漂移排查**（3 × 60 s 窗口）：只出现 1 次单点阶跃（左轮 −1029 counts、右轮 +2，同一采样时刻），其余 179 s 完全不动 → 判定为偶发噪声，非持续漂移。若以后频繁出现，先查编码器 A/B 上下拉（TIM2/TIM3 输入目前是 `GPIO_NOPULL`）与走线屏蔽。

### 7.1 A 批台架记录（2026-12-16，HORCO 探针 + COM30=USART1）

- `cmake --build --preset Debug` 通过；OpenOCD `program ... verify reset exit` 返回 `Verified OK`，复位后 `pid_l/pid_r`、`imu` 正常上行。
- 新增诊断 `stat` 可用：静止时 `ctrl_stats` 显示 `overruns=0, ctrl_max_late_ms=0, telemetry_tx_drops=0, watchdog_enabled=1`，`task_stack` 为 motor/log/comm/icm 的剩余 word。IMU 实测约 100 Hz（≈5.5 s 校准完成后）。原日志队列深度 8 时，一次 `stat` 突发使 `log_stats` 捕获到 `dropped=2` 且末尾两行缺失；A 批把队列扩到 **16**，`stat` 增加 `heap_stats`，最终固件连续多轮 `stat`/`stop`/`clear`/`dump` 实测 `dropped=0`、`heap_stats=6872,6872`（堆当前/历史最小剩余字节），`task_stack` 约 `378,517,243,265`，`ctrl_stats` overrun/迟到/遥测失败均 0。
- 连续发两次文本 `stop`：只出现一次 `estop:LATCHED`，`ctrl_stats` 的急停进入次数=1、`estop_latched=1`，两轮目标/实测/占空比仍为 0；发 `clear` 后 `estop:CLEARED`，再次 `stat` 为 `estop_latched=0`、进入次数仍=1，期间未发送任何非零速度，未发生自动运动。**带速急停尚未实测。**
- 看门狗：OpenOCD 默认把 `DBGMCU_APB4FZ1` 的 IWDG1 调试冻结位置 1（读回 `0x000C0000`），因此直接暂停不会复位；IO 读出 IWDG1 `PR=4, RLR=0x3E7(999), SR=0, WINR=0xFFF`。在调试会话中清除 bit18（改为 `0x00080000`）后保持内核暂停 3300 ms，OpenOCD 报 `external reset detected`；重启后 `stat` 的 `reset_cause=0x04420000`（bit26 IWDG1RSTF=1）、`ctrl_stats` 控制周期数归零并重新计数、`watchdog_enabled=1`。**这证明 IWDG 超时确实触发 MCU 复位；没有证明运动中断电瞬间电机行为。**
- 遥测发送：`stat` 中 USART3 的 `tx_bytes` 始终是 62 的整数倍（采样时可能有一帧还在发送中）、`tx_queued` 与遥测序号一致、`tx_dropped=0`、`ctrl_stats` 发送失败=0，默认 20 Hz。由于本机只枚举到 COM30（USART1），**未把 USART3 接到第二只 USB-TTL 做上位机实际收包**；协议库以黄金向量离线单测（15 项）通过。
- 尚未做的危险/侵入测试：带速急停、看门狗复位时电机端电压/电流波形、故意触发栈溢出钩子、长时间满载日志压力。软件急停、IWDG 都不是独立安全回路，首次实行动作仍应架空履带、手边可断动力。

### 7.2 双 HORCO 探针识别与并发测试（2026-12-16 晚）

- 两只探针同为 `VID_FAED/PID_4873`，用 **USB serial** 区分：当前 COM30(UART1)=`1b207a35`，COM13(UART3)=`a8bdec14`。断电重插后 COM 号可能变，运行 `tools\host\find_probes.ps1` 按 serial 找当前 COM；OpenOCD 用 `-c "adapter serial <serial>"` 选择，不能靠 COM 号或 VID/PID。
- **同时打开 COM30/COM13 12 s**：COM30 收到 604 条 `pid_l` +604 条 `pid_r` +12 条 `imu`，日志 dropped=0；控制周期约100 Hz、遥测 seq 约20 Hz继续，无复位/新增错误。打开、写入、读取 COM13 未对 COM30/控制造成可见干扰。
- **COM13 数据链路尚未连通**：单口只读 0 B（DTR/RTS 四种组合也是0）；经 COM13 发关闭/恢复遥测的合法帧后，COM30 `stat` 显示遥测 seq 仍按20 Hz递增，`uart3 rx_bytes=172/rx_errors=5/proto_stats=1` 在后续测试中保持不变。说明当前接线/设置下它的 UART 没到 H7 的 USART3；优先检查 RX/TX 交叉、共地、线序或探针 UART 桥。**所以双探针 UART 并行工作尚未验收通过，不是“已互相干扰”。**
- SWD 只读：探针30(`1b207a35`)能识别目标；探针13(`a8bdec14`)按 serial 选中后读不到 DP IDR。没有同时驱动两套 SWD；若两只 SWD 同时接同一 MCU，不应当同时调试，推荐固定一只作唯一调试器、另一只只用 UART。
- 详细记录、原始计数与排查步骤见 `reports/双探针测试记录.md`；枚举脚本与并发结论摘要见 `tools/host/README.md` §6。本轮未改固件、未发非零速度。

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

**A 批完成后剩余（按对当前“先调好底盘”的影响排序）**

1. **带速安全验收未做**：静止台架已验证 `stop/clear` 与 IWDG 复位，但还没在轮子转动时验证下个周期归零、以及复位期间的实际电机输出。上台前保持架空/可断动力。
2. **没有航向闭环 / 运动原语**：IMU 现在进入遥测与 `stat`，但仍只读不参与控制；下一步先测 yaw 噪声、响应、打滑，再做航向保持、定距、定角。当前先手动/CLI 持续速度调底盘。
3. **遥测缺第二只 USB-TTL 的实收验证**：固件侧已按 62 B/帧发送，接 USART3 后运行 `python -m gc_host monitor --port COMx` 确认；COM30 不能直接当上位机口。
4. **软件急停边界**：它让两轮零占空比刹车并锁存，舵机保持当前位置，不切断电机/舵机供电，也不能防止控制任务之外的硬件故障；独立断电/硬件急停仍放在最终方案里。解除判定仅用两轮低通实测 <5 rpm。
5. `app_log` 队列扩为深度 16、低优先级；最终 A 批台架测 `dropped=0`、堆仍余 6872 B，但极端日志洪泛仍可能满。现在有 `log_stats`/`heap_stats` 可观测，`proto:ERR` 已限速；主要调参数据应改看 USART3 二进制遥测/CSV，而不是依赖文本日志不丢。
6. 看门狗复位后电机脚复位为输入态，是否经驱动板可靠滑行/停止取决于外部上下拉，需按 §7.1 的未测项实测；若不安全应调整硬件或禁用 IWDG。
7. 栈溢出钩子已开启并会强制零输出+故障灯+等 IWDG 复位，但没做故意触发验证；`Error_Handler()` 无串口输出，仅点 LED3。
8. 按键/LED 仍未作为用户功能使用（LED3 仅故障用）；舵机行程/方向未精确标定，`0x02` 现在由 motor 任务异步执行、锁存期间丢弃。
9. `motor_board_init.c` 右轮注释仍写旧 `direction=0`；零占空比时现在除刹车方向外也会把 TIM CCR 清零。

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
| 最新提交 | docs：交接 README（本条） |
