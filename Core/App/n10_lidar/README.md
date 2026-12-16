# N10 激光雷达（USART10）

镭神 N10 单线 TOF 机械式激光雷达的 STM32H723 驱动，按
《N10数据输出协议V1.1》《N10规格书v1.1-20250326》移植到本工程。

> 当前状态（2026-12-17）：协议解析、USART10 接入、FreeRTOS 任务、控制台命令和单测已完成，
> `Debug` 构建 **0 warning / 0 error**；已 OpenOCD 烧录 `Verified OK`，接 N10 后实板
> **已正常识别点云**：`valid=1`、约 10 Hz、`frames_ok` 持续增长、`checksum_errors=0`
> （实测见 §7）。`store/dump` 所用的 W25Q128 参数加载也仍然正常，见 §8。

## 1. 接线与 USART10 资源

N10 串口是 **3.3 V TTL、230400 bps、8N1、无流控**，上电自动输出点云，默认不需要 MCU
发命令。手册接口定义：

| N10 线色/管脚 | 接到 | 说明 |
|---|---|---|
| 红 VCC | 5 V（4.75–5.25 V） | 启动约 300 mA，工作约 180 mA；**不能接 3.3 V** |
| 黑 GND | GND | 必须与 MCU 共地 |
| 绿 TX（雷达数据输出） | **PE2 = USART10_RX** | 必需，单向点云输入 |
| 黄 RX（功能控制脚） | **PE3 = USART10_TX** | 可选；仅 `n10:start`/`n10:stop` 发启停指令时用 |

- MCU 逻辑电平 3.3 V，可直接对接 N10 的 3.3 V TTL 信号线。
- 只接 VCC/GND/绿 TX 三根线也能正常收点云；PE3 悬空不影响接收。
- 引脚按用户接线用 **PE2 = USART10_RX（AF4）**、**PE3 = USART10_TX（AF11）**。
  注意 PE2 同时是板上 W25Q128 的 OCTOSPI1_IO2/WP#：本驱动占用 PE2 后，参数 Flash 已改成
  单线读取并把 HOLD# 固定为高，详见 §8。此前试过的 UART4（PD0/PD1）已撤掉。
- 配置：`MX_USART10_UART_Init()` 在 `main.c` 中由 CubeMX 风格的生成代码调用；
  USART10 内核时钟沿用 USART16910 组的 PLL3Q = 96 MHz（与 USART1 同组）。
  `HAL_UART_Init` 后 FIFO 关闭，使用和 USART1/2/3 相同的 HAL 中断收发方式。
- `HAL_UART_RxCpltCallback` / `HAL_UART_ErrorCallback` 由现有 BSP
  `Core/BSP/uart/uart_stm32.c` 的实例表分发给 `uart10`，单字节中断写入 256 B 环形缓冲；
  USART10 句柄为 `huart10`，中断入口 `USART10_IRQHandler` 在 `stm32h7xx_it.c`。

N10 平均码流只有约 580 B/s（10 Hz × 58 B），230400 bps 下瞬时每 43.4 µs 一个字节、
每 100 ms 一帧 58 B 突发，256 B 环形缓冲和优先级 4 的解析任务足够。

## 2. 文件与数据流

| 文件 | 作用 |
|---|---|
| `n10_protocol.h/.c` | 纯 C 协议层：58 B 帧解析、累加和校验、滑动窗口重同步、角度/转速辅助函数；不依赖 HAL/RTOS，可主机单测 |
| `n10_lidar.h/.c` | App 层驱动：启动 USART10 接收、创建 `n10` 任务（384 words，优先级 4）、维护最近一帧/统计、排队发送启停指令 |
| `tests/test_n10_protocol.c` | 主机单测（真实抓包向量 + 错帧/垃圾/坏校验/回绕/重同步） |

```
USART10 RX 中断 → BSP 256 B 环形缓冲 → uart_read(uart10)
  → n10 任务逐字节 n10_parser_push() → 校验成功 → s_latest 快照（Mutex 保护）
  → n10_lidar_read() 给后续控制/避障逻辑；n10/stat 给控制台诊断
```

`uart_stm32_init()` 对 uart10 使用 `buffered_rx=true, queued_tx=false`：
不建第四个发送任务/消息缓冲以节省约 1.1 KB 堆；启停指令由 n10 任务用同步
`uart_send()` 分两段（94+94 B）发出。**uart10 的 TX 只能由 n10 任务发送**，其它模块不要
直接调用 `uart_send(uart10, ...)`，否则可能与 188 B 指令交错。

启动顺序在 `MX_FREERTOS_Init()`：
`uart_board_init()` → `app_log_init()` → `comm_init()` → `icm42688_init()` →
**`n10_lidar_init()`** → `motor_control_init()`。`n10_lidar_init()` 只建信号量/队列/任务和
启动接收，不主动发动电机指令，因为 N10 上电自动出数。初始化失败走 `Error_Handler()`。

## 3. 协议要点（V1.1）

一帧固定 **58 字节**，所有多字节字段 **大端**：

| 字节 | 字段 | 说明 |
|---|---|---|
| 0–1 | 帧头 | `A5 5A` |
| 2 | 长度 | `3A`（58，含帧头到校验字节） |
| 3–4 | `speed_us` | 一个码盘齿时间，单位 µs；24 齿一圈，`f = 1e6/(24*speed_us)` Hz（4166 µs → 10 Hz） |
| 5–6 | `start_angle_cdeg` | 起始角 ×100（0.01°），例 `0x170E` → 59.02° |
| 7–54 | 16 × 点 | 每点 3 B：距离 **mm**（2 B 大端）+ 强度 PEAK（1 B） |
| 55–56 | `end_angle_cdeg` | 结束角 ×100；过 360→0 时会小于起始角 |
| 57 | 校验 | **Byte0…Byte56 的 8 位累加和**（手册叫 CRC，但不是 CRC8/CRC16） |

实测抓包（资料包《STM32读取镭神雷达数据说明》第 4 页）：

```
A5 5A 3A 10 5D 17 0E 01 55 3F ... 01 C6 68 1B BA 8E
```

解析结果：`speed_us=4189`（9.94 Hz 的码盘齿时间）、起始角 59.02°、结束角 70.98°、
16 个点；第 1 点 341 mm/强度 63；校验和 `0x8E`。该向量已写进主机单测。

- 距离 `0xFFFF` 是官方 ROS 驱动判定的无效点；原始 `0`/小距离是否有效请上层按场景过滤。
  驱动**不丢点、不滤波、不篡改原始距离/强度**。
- 原始帧只给起始/结束角。`n10_frame_point_angle_cdeg(frame, i)` 按官方 ROS 驱动的方式
  在二者之间均匀插值（`start + span*i/15`）并处理 360° 回绕；这是估算，不是帧内字段。
- `n10_frame_scan_hz_x100(frame)` 返回 0.01 Hz 单位转速（4166 µs → 1000 即 10.00 Hz）。

### 解析/重同步状态机

- 帧头 `A5 5A`、长度 `3A` 任一不符即滑动窗口逐字节丢弃并重新找帧头；连在一起的
  `A5 A5 5A 3A` 会保留第二个 `A5`。不会因为一个错帧后的杂字节就永久失步。
- 收满 58 B 后校验失败：`checksum_errors++`，丢掉窗口首字节后继续在剩余 57 B 中找
  合法帧头。**假帧内部如果藏着下一帧的真帧头，会被保留并继续拼完**（有单测）。
- 计数口径：
  - `frames_ok`：校验成功并产出的帧数；
  - `checksum_errors`：收满 58 B 但校验和错误的次数；
  - `format_errors`：重同步中丢弃的**字节数**（含坏校验后为重新找帧头而丢掉的字节），
    不是“错误帧数”。

## 4. C 接口（`n10_lidar.h`）

```c
#include "n10_lidar.h"

n10_lidar_data_t data;
if (n10_lidar_read(&data)) {
    n10_frame_t *f = &data.frame;           /* 拷贝后的稳定快照 */
    for (uint8_t i = 0; i < N10_POINTS_PER_FRAME; ++i) {
        uint16_t mm = f->points[i].distance_mm;
        uint8_t peak = f->points[i].intensity;
        int32_t angle_cdeg = n10_frame_point_angle_cdeg(f, i);
        /* angle_deg = angle_cdeg / 100.0f; 上层自行做无效点/量程过滤 */
    }
}
```

| 接口 | 说明 |
|---|---|
| `int n10_lidar_init(void)` | 必须在 `uart_board_init()` 后、调度器启动前调用；已在本工程 `freertos.c` 调用 |
| `bool n10_lidar_read(n10_lidar_data_t *out)` | 任务上下文读取最近一帧。`true` 表示有合法且≤500 ms 的新帧；超时/从未收到返回 `false`，`out->valid=false` |
| `int n10_lidar_get_status(n10_lidar_status_t *out)` | 读 `valid, age_ms, frames_ok, checksum_errors, format_errors` 快照；未初始化返回 `ERR_STATE` |
| `int n10_lidar_request_motor(bool run)` | 非阻塞投递启停请求，真正 188 B 发送在 n10 任务里；`ERR_OK` 仅表示入队/受理，雷达无 ACK。队列满返回 `ERR_TIMEOUT` |
| `uint32_t n10_lidar_stack_free_words(void)` | n10 任务历史最小剩余栈（word） |
| `void n10_lidar_deinit(void)` | 停任务/关接收/释放资源；运行中不用调用 |

`n10_lidar_data_t` 字段：`valid`、`sequence`（上电后成功帧序号从 1 起）、
`timestamp_ms`（解析到该帧时的 tick 毫秒）、`frame`（`speed_us / start_angle_cdeg /
end_angle_cdeg / points[16]`）。超过 **500 ms** 无新合法帧即失效并打一次 `n10:NODATA`；
收到新帧才恢复，`READY` 只在首次/恢复时打，不周期刷日志。

`n10_protocol` 纯 C 层还导出 `n10_parser_init/n10_parser_push/n10_frame_decode/
n10_checksum`，便于以后在 PC 上位机或其它芯片复用。

## 5. 控制台与 `stat` 诊断（USART1，115200）

| 命令/日志 | 内容 |
|---|---|
| `n10` | 输出两行：`n10_stats` 和 `n10_frame`（无有效帧时 `n10_frame:NODATA`） |
| `n10:stat` | 只输出 `n10_stats` |
| `n10:start` / `n10:stop` | 队列投递雷达电机启动/停转（188 B 指令）；发送完成由 n10 任务打 `n10_ctrl:START_SENT` / `STOP_SENT`，失败 `n10_ctrl:SEND_FAIL` |
| 事件日志 | `n10:READY`（首次/恢复合法帧）、`n10:NODATA`（超过 500 ms 无合法帧） |
| `stat` 新增 | `uart10:<rx_bytes,rx_errors,rx_dropped,tx_bytes,tx_queued,tx_dropped,tx_timeouts,tx_errors>` 与 `n10_stats:<valid,age_ms,frames_ok,checksum_errors,format_errors,stack_free_words>` |

`n10_stats` 字段顺序：`valid, age_ms, frames_ok, checksum_errors, format_errors, stack_free_words`；
从未收到帧时 `age_ms=4294967295`（0xFFFFFFFF）。`n10_frame` 字段顺序：
`speed_us, start_angle_cdeg, end_angle_cdeg, scan_hz_x100, min_distance_mm, min_index, min_intensity`
（最小距离只在 `0<d<0xFFFF` 的点里挑，用于快速判断有没有点；完整 16 点应调用 `n10_lidar_read()`）。

接上雷达后建议的确认步骤（USART1 文本口）：

1. 上电等几秒，日志出现一次 `n10:READY`；
2. 发 `n10`，`n10_stats` 的 `valid=1`、`frames_ok` 持续增长、`checksum_errors=0`（`format_errors` 正常应保持不变；启动瞬间可能因上电毛刺计 1），
   `n10_frame` 的 `speed_us` 约 4100–4200、`scan_hz_x100` 约 1000（10 Hz）；
3. 用手在雷达前遮挡/移开，`min_distance_mm` 应明显变化；
4. 发 `n10:stop`，约 0.5 s 后出现 `n10:NODATA`；发 `n10:start`，约 1 s 后恢复 `n10:READY`
   （需接 PE3→黄 RX；未接时 `START_SENT` 只代表 MCU 已把字节移出）。

> `n10:stop` 只停 **激光雷达旋转电机**，不刹履带车、不锁存急停，不是车辆安全指令。
> 车辆急停仍然只用文本 `stop` / USART3 `0x03`。反之车辆的 `stop` 也不会停雷达。

## 6. 构建与单测

固件（本机，2026-12-17）：

```powershell
cmake --preset Debug
cmake --build --preset Debug
# FLASH 120932 B / 1 MB (11.53%)，DTCMRAM 34752 B / 128 KB (26.51%)
# 烧录：CMSIS-DAP(serial 1b207a35) + OpenOCD program verify reset exit -> Verified OK
```

主机单测（纯 C，不跑在 MCU 上）：

```powershell
# 在 VS x64 Native Tools / Developer PowerShell 中：
cl /nologo /utf-8 /W4 /WX /std:c11 `
   /Fe:test_n10_protocol.exe `
   Core\App\n10_lidar\n10_protocol.c `
   Core\App\n10_lidar\tests\test_n10_protocol.c
.\test_n10_protocol.exe
```

本次结果：**161 checks, 0 failures**（覆盖真实抓包解码、累加和、角度线性插值/360°回绕、
转速换算、逐字节/连续帧、垃圾前缀重同步、坏校验后重同步、坏帧内嵌真帧头保留、
连续 `A5 A5 5A 3A` 帧头恢复、各类拒绝路径）。

## 7. 实板验证结果（USART10，PE2/PE3）

**已识别成功（2026-12-17，CMSIS-DAP 烧录 `Verified OK` 后，COM30=USART1 控制台）**：

- 早期接线在 UART4（PD0/PD1）时 `uart4.rx_bytes=0`、没有点云；按用户要求换到
  **USART10（PE2=RX / PE3=TX）** 后重新编译烧录，N10 点云立即正常收到，**无需再发启动指令**
  （N10 上电自动输出）。
- 首次查询（约上电几秒后）：

  ```text
  n10_stats:1,1,2566,0,1,275
  n10_frame:4166,3853,5052,1000,3445,12,15
  ```

  即 `valid=1, age_ms=1, frames_ok=2566, checksum_errors=0, format_errors=1, stack_free=275`；
  帧 `speed_us=4166`（10.00 Hz）、`start=38.53°`、`end=50.52°`、最近点 3445 mm（第 12 点，强度 15）。
- 间隔约 2 s（含控制台耗时）再次查询：

  ```text
  n10_stats:1,2,5792,0,1,275     n10_frame:4156,30386,31589,1002,526,0,172
  n10_stats:1,1,6630,0,1,275     n10_frame:4168,22659,23858,999,767,15,143
  n10_stats:1,1,6914,0,1,275
  ```

  `frames_ok` 持续增长到 6914，`valid` 始终 1、`age_ms` 1–2 ms，`checksum_errors` 始终 0；
  实测 `speed_us=4156–4168` → `scan_hz_x100=999–1002`，约 **10 Hz**，`start/end` 角度和最小距离
  随场景变化（最小距离 526/767/3445 mm），证明是真实点云解析，不是回显/噪声。
  `format_errors=1` 与 `uart10.rx_errors=1` 只在启动时各出现一次（上电第一个无效字节），之后
  计数不再增长；`uart10` 累计 `rx_bytes=401013`、`rx_dropped=0`、`tx_bytes=0`（未发启停指令）。
- 系统指标：`heap_stats:4936,4936`，n10 任务剩余栈 275 word（384 word 栈，余量充足）；
  `ctrl_stats` overrun/迟到/遥测失败仍为 0，`log_stats` dropped 0，原有任务栈/IMU 输出正常。
- **W25Q128 参数加载正常**：切到 USART10 后复位执行 `dump`：

  ```text
  param_l:3.5,18,0,2.8,30
  param_r:3.5,18,0,2.8,30
  ```

  这是原先存在 W25Q128 里的候选参数，说明改单线读后 Flash 能正常初始化并加载记录。
- **W25Q128 单线写/掉电保持也已验证**：临时执行 `ff:0,2.8,31` → `store:1`（`param:SAVED`），
  再恢复 `ff:0,2.8,30` → `store:1`（`param:SAVED`）；IWDG/OpenOCD 复位后 `dump` 返回
  `param:LOADED` 且左右均为原值 `3.5,18,0,2.8,30`。N10 点云仍在同时接收（复位后
  `n10_stats:1,2,885,0,9,275`，随后 `frames_ok` 3429→3733、`valid=1`、`checksum_errors=0`）。
  复位时会从雷达正发送的帧中间开始，当前残帧被丢弃（实测复位后 `format_errors=9`），
  之后保持 9 不再增长，属于正常的滑动重同步。

**未验证 / 边界**：

- `n10:start`/`n10:stop` 仅做过无/有雷达时的 TX 路径冒烟（`uart10.tx_bytes` 188/376 递增、
  `n10_ctrl:*_SENT` 日志），**在 USART10 接真实 N10 后没有专门再发启停命令验证雷达停转/重启**
  （当前有意保持雷达自动运行）；如需使用启停请先架空确认。
- W25Q128 的 WP# 仍接在 PE2 网络，现在由 N10 TX 驱动；按芯片定义 WP# 只保护状态寄存器，
  本驱动不写状态寄存器。改参→`store:1`→恢复原值→复位 `LOADED` 已在点云持续接收时实测通过。
- 没有做 DMA 空闲中断/超时断帧：当前是单字节中断 + 软件滑动窗口；若以后改成高扫描频率
  或复用得更重的串口负载，应评估中断开销与 256 B 环形缓冲。
- 驱动只保留最近一帧，不维护整圈扫描缓存；需要扫描匹配/建图时由上层把连续帧拼成
  360° 扫描（注意帧内是估算插值角度）。
- 启停 188 B 指令按 V1.1 手册与官方 ROS 驱动的 N10 分支构造；雷达无应答，驱动不重试、
  不等待 ACK；只做电机启停，未实现手册外的调速/滤波设置。

## 8. 与 W25Q128 参数 Flash 的引脚复用

硬件上 **PE2 同时连接 W25Q128 的 OCTOSPI1_IO2**（单线模式下为 WP#）。用户指定 USART10 用
PE2/PE3 后，PE2 不能同时作 OSPI 数据脚，处理如下：

- `Core/Src/usart.c`：PE2 → USART10_RX（**AF4**），PE3 → USART10_TX（**AF11**）。
- `Core/Src/octospi.c`：MSP 不再把 PE2 配成 OCTOSPI；PA6（IO3 / W25Q128 HOLD#）在
  `USER CODE BEGIN OCTOSPI1_MspInit 1` 里改成 GPIO 推挽输出高；CLK/NCS/IO0/IO1 不变。
- `Core/BSP/storage/storage.c`：所有读改为 **03h 单线读**，不再发 6Bh 四线读、不再检查 QE；
  写/擦除原本就是单线 02h/20h。读 2 个页槽、ID/SR 都正常。
- 已在实板验证：复位后自动加载原参数（`param_l/r:3.5,18,0,2.8,30`），并临时改左轮死区
  保存（`SAVED`）再恢复原值保存、复位后 `LOADED`（详见 §7）。
- 注意：PE2 现在由 N10 TX 驱动，N10 发点云时 W25Q128 的 WP# 会随数据翻转；W25Q128 在
  SRP0=0 时 WP# 只保护状态寄存器写入，但**若后续升级为写状态寄存器或改硬件复用方式，需先复核**。
