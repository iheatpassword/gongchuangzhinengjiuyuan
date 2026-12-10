# 汇电籽-601 姿态模块（App 层模块 uart_icm42688）

汇电籽-601 是串口姿态模块（板载 ICM42688），本模块负责：

1. 启动 BSP 的 USART2 接收；
2. 创建自己的解析任务 `icm42688`，解析 601 协议帧；
3. 维护最新姿态/原始数据，供 App 其他任务读取；
4. 提供启动/停止上报、设置模式、校准等控制接口；
5. 给控制台提供 `imu` 命令（打印最近一帧角度）。

## 1. 架构（方案 A）

```
CubeMX 生成：USART2(PD5/PD6) + huart2 + USART2_IRQHandler
        │
BSP：uart_board_init() 把 huart2 绑定成通用 uart2 实例（接收环缓冲 + 发送队列）
        │
App：icm42688_init() 启动 uart2 接收，创建任务 icm42688
        └─ icm42688_task：uart_read() → uart_protocol 解析 → icm42688_data_t
               ├─ icm42688_read() 供其他任务读
               └─ icm42688_start() 等发控制帧
```

- **BSP 只负责通用串口**：`Core/BSP/uart/uart_stm32.c` + `uart_board_init.c`（`uart1`、`uart2`）。
- **601 的协议解析、任务、控制逻辑全部在 App 层**（本目录）。
- 控制台的 `imu` 命令在 `Core/App/log/comm.c` 里调用 `icm42688_read()`。

## 2. CubeMX 配置（必须）

USART2 由 CubeMX 生成，**不要**再在代码里手写 `USART2_IRQHandler`/GPIO 初始化。
`H7a.ioc` 已经加好以下配置，打开 CubeMX 后核对一遍：

- `Connectivity → USART2 → Mode: Asynchronous`
- 参数：**115200**、8 数据位、1 停止位、无校验、无硬件流控、16 倍过采样
- 引脚：**PD5 = USART2_TX，PD6 = USART2_RX**（AF7）
- `NVIC Settings`：勾选 **USART2 global interrupt**，Preemption Priority = **5**，Sub Priority = 0
  （必须 ≥ 5，因为 BSP 在接收中断里调用 FreeRTOS 的 FromISR API）
- Clock Configuration：USART2 时钟源保持 `PLL3Q = 96 MHz` 即可

然后 **Generate Code**。生成后应能看到：

- `Core/Src/usart.c`：`UART_HandleTypeDef huart2;` 和 `MX_USART2_UART_Init()`
- `Core/Src/main.c`：调用 `MX_USART2_UART_Init()`
- `Core/Src/stm32h7xx_it.c`：`USART2_IRQHandler()` 里调用 `HAL_UART_IRQHandler(&huart2)`
- `Core/Inc/usart.h`：`extern UART_HandleTypeDef huart2;`

> 目前工程的 `usart.c/usart.h/main.c/stm32h7xx_it.c` 里已有一份和 CubeMX 输出一致的
> USART2 初始化代码（用于保证现在就能编译）。你在 CubeMX 里 Generate Code 后会得到
> 同样的结果，不需要额外修改。

## 3. 接线

| 汇电籽-601 | STM32H723VGT6 |
|---|---|
| V（电源） | 5V |
| G（地） | GND |
| T（模块 TX） | **PD6**（USART2_RX） |
| R（模块 RX） | **PD5**（USART2_TX） |

注意 TX/RX 交叉、必须共地、波特率固定 115200。

## 4. 初始化流程（已接好）

```c
/* Core/Src/freertos.c 的 MX_FREERTOS_Init() */
if (icm42688_init(NULL) != ERR_OK)
    Error_Handler();
```

`NULL` 使用默认配置：

```c
icm42688_config_t cfg = {
    .device_id      = 0x60,                 /* 模块默认 ID */
    .mode           = ICM42688_MODE_ATTITUDE,/* 仅姿态，12 字节一帧 */
    .auto_start     = true,                 /* 最后发 0x0A 开始上报 */
    .auto_reset     = true,                 /* 先发 0x12 软复位 */
    .auto_calibrate = true,                 /* 复位后发 0x10 静止校准 */
    .yaw_scale_deg  = 0.0f,                 /* 0 = 不写 0x14；需要单圈校准时填 360.0f */
};
```

任务启动后的顺序（参考模块例程）：

1. `0x12` 软复位，等待 **500 ms**（模块重新启动）；
2. `0x10` 静止校准，等待 **5000 ms**（**此时模块必须保持静止；校准完成前数据无效**）；
3. `0x0B` 设置输出模式；
4. （可选）`0x14` 写入 Yaw 单圈实际角度；
5. `0x0A` 开始上报。

因此上电后大约 **5.5 秒**才会输出第一帧有效数据；校准期间 `icm42688_read()` 返回
`false`，收到的上报帧也会被丢弃，不会把校准中的错误数据交给上层。

> 如果设备上电时就在运动，把 `auto_calibrate` 设为 `false`，
> 否则零漂校准会建立在错误的姿态上；等静止后再手动发 `cal`。

`icm42688_init()` 必须在 `uart_board_init()` 之后调用（`freertos.c` 里就是按这个顺序），且要在调度器启动前。

## 5. 读取数据

```c
#include "log/app_log.h"
#include "uart_icm42688.h"

void imu_task(void *argument)
{
    icm42688_data_t data;

    for (;;) {
        if (icm42688_read(&data)) {
            float angles[3] = { data.yaw, data.pitch, data.roll };
            app_log_f32("imu", angles, 3);   /* 串口输出 imu:yaw,pitch,roll */
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
```

- `icm42688_read()` 复制最近一帧；返回 `false` 表示还没有数据或已超时；
- 超过 1 秒没收到新帧，`valid` 自动清 0；
- 全数据模式下还可以读 `data.raw_acc[3]` / `data.raw_gyro[3]`。

另外 `icm42688_task` 任务本身会**每 1 秒自动输出一次** `imu:yaw,pitch,roll` 日志
（没有数据时输出 `imu:NODATA`），不需要额外写上报代码。

控制台也可以直接发 `imu` 查看最近角度。

## 6. 控制接口

```c
icm42688_start();                           /* 0x0A 01 开始上报 */
icm42688_stop();                            /* 0x0A 00 停止上报 */
icm42688_set_mode(ICM42688_MODE_FULL);      /* 0x0B 全数据 */
icm42688_calibrate();                       /* 0x10 重新校准 */
icm42688_soft_reset();                      /* 0x12 软复位 */
icm42688_cal_yaw_scale(360.0f);             /* 0x14 Yaw 比例校准 */
```

`icm42688_cal_yaw_scale(360.0f)` 发出的帧是：

```
AA 55 60 14 04 00 00 B4 43 6F
```

应答（`0xF0`）可通过 `icm42688_last_ack(&cmd, &status)` 读取。

## 7. 协议摘要（使用 BSP 统一底层协议 `uart_protocol`）

- 帧格式（与模块协议一致）：

```
AA 55 | DEV | CMD | LEN | DATA[LEN] | CKSUM
```

- 校验方式由 `uart_protocol` 的实例配置决定：
  - `UART_PROTO_CKSUM_SUM`：`(DEV + CMD + LEN + DATA) & 0xFF` —— **601 使用这种**；
  - `UART_PROTO_CKSUM_CRC8`：CRC-8/SMBUS（控制台二进制协议使用）。
- 设备 ID：模块默认 `0x60`（广播地址 `0xFF`）。
- 小端；角度 = 原始整型 / 100.0
- 上报（CMD 0x01）：
  - LEN=18 全数据：`[AccX,AccY,AccZ,GyroX,GyroY,GyroZ,Pitch,Roll,Yaw]`
  - LEN=6 仅姿态：`[Yaw,Pitch,Roll]`
- 控制：0x0A 上报开关、0x0B 模式、0x10 校准、0x12 软复位、0x14 Yaw 比例校准
- 应答：0xF0，DATA[0] = 被应答的 CMD

## 8. 航向角漂移怎么处理

601 是 **6 轴模块（ICM42688，没有磁力计）**，Yaw 完全靠陀螺仪积分，所以**零漂是原理性的**，
只能减小、不能彻底消除。可以从下面几层入手：

1. **上电静止校准**：默认初始化已经发 `0x10`（`auto_calibrate = true`），
   校准约需 **5 秒**，期间模块必须保持静止、且上层拿不到有效数据；
   如果上电时在动，改成 `false`，静止后再用串口发 `cal`（同样约 5 秒）。
2. **Yaw 单圈比例校准（0x14）**：修正"转一圈不是 360°"的**比例误差**。
   让模块实际转一整圈，读回累计 Yaw（例如 357.5°），然后调用
   `icm42688_cal_yaw_scale(357.5f)`；一次装配后做一次即可，模块会保存比例。
3. **起步零位**：比赛前记录 `yaw0 = data.yaw`，之后用
   `(data.yaw - yaw0 + 360.0f) % 360.0f` 作为相对航向，避免每次上电绝对角不同。
4. **外部参考融合**：长距离/长时间运行不能只信 6 轴 Yaw，建议结合
   编码器、磁力计、赛道线/视觉等做互补滤波或 PID 的外环修正；
   每圈过已知特征点时可以重置航向。
5. **机械/电气**：模块要刚性固定、加减震；远离电机和电源发热/大电流走线；
   5V 供电要干净；UART 线尽量短并共地。
6. **降低对绝对 Yaw 的依赖**：短时间差速控制用相对角即可；
   长时间直行可以用外部传感器做航向环。

> `0x10` 和 `0x14` 都要求模块**静止或按真实角度旋转**，动作过程中校准会得到错误结果。

## 9. 调试

- `icm42688_frame_count()` / `icm42688_error_count()`：正常帧数/校验错误数；
- 收不到数据：检查 TX/RX 是否交叉、共地、5V 供电、设备 ID（默认 0x60）；
- 错误计数持续增长：波特率、地线或噪声问题；
- 角度不变：确认 `0x0A 01` 已发出（`icm42688_start()`）；
- 串口发 `imu` 可以快速确认当前姿态；
- 静止时串口发 `cal` 可重新触发 `0x10` 校准（会回 `cal:OK` / `cal:FAIL`）；
- 不要在其他文件里再定义 `USART2_IRQHandler`，否则和 CubeMX 生成的重复。
