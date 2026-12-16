# App 层约定：控制台模块如何创建任务并与其他部分配合

本目录下的应用模块采用统一模式：

> **组合根（`freertos.c`）只负责初始化；每个模块在自己的 `xxx_init()` 里创建自己的任务和队列；通信层只解析命令并转发，不执行耗时操作。**
>
> **A 批（2026-12-16）补充**：`motor` 任务还独占急停/解除紧急队列、普通命令队列（速度/舵机/调参/存储）、50 Hz 文本日志之外的 USART3 遥测与 IWDG 喂狗；`comm` 的 `stat` 从 `motor_control_get_health()`/`app_log_get_stats()` 等读快照。紧急队列优先于普通队列，解除会先清空积压普通命令。协议与验收见顶层 README 和 `tools/host/README.md`。

以后新增"控制台"（例如 `motor:`、`servo:`）都按这个模式来，不需要再改 `freertos.c`。

---

## 1. 现有任务与资源

| 任务 / 资源 | 创建者 | 优先级 | 栈 | 职责 |
|---|---|---:|---:|---|
| `comm`（`comm_run`） | `comm_init()` | 4 | 384 words | 从 BSP 环形缓冲取字节，拼行/收二进制帧，查命令表**分发**；不做耗时操作 |
| `motor`（`motor_control_task`） | `motor_control_init()` | 5 | 512 words | 10 ms 周期：编码器测速、差速运动学、双轮 PID，50 Hz 输出 `pid_l`/`pid_r` 调参日志 |
| `icm42688`（`icm42688_task`） | `icm42688_init()` | 4 | 384 words | 解析汇电籽-601 上报帧，维护最新姿态/原始数据 |
| `n10`（`n10_lidar_task`） | `n10_lidar_init()` | 4 | 384 words | 从 USART10 取 N10 字节，滑动窗口解析/累加和校验 58 B 点云帧，维护最近一帧与统计；启停指令也由该任务发送（该 USART10 不建发送任务） |
| `log`（`log_task`） | `app_log_init()` | 1 | 768 words | 日志格式化并交给串口异步发送队列 |
| `uarttx`（`uart_tx_task`） | `uart_stm32_init()` | 3 | 256 words | 每个 UART 实例一个：从发送消息队列取整帧、串行发出（多任务安全） |
| `defaultTask`（`StartDefaultTask`） | CubeMX 生成 | Normal | 256 words | CubeMX 默认任务，只做 `osDelay(1)` 空转；**不放业务逻辑** |
| `app_log` 消息队列 | `app_log_init()` | - | - | 深度 16（A 批由 8 扩容），元素 `log_item_t` |
| 串口发送消息队列 | `uart_stm32_init()` | - | - | 640 B，按整帧保存 |
| 串口接收环形缓冲 | `uart_stm32_init()` | - | - | 256 B/实例，中断写入、`comm` 任务读取 |

`freertos.c` 的 `MX_FREERTOS_Init()` 里只做：

```c
uart_board_init();      /* BSP：UART + 接收缓冲 + 发送任务 */
app_log_init(uart1);    /* 日志出口 */
comm_init();            /* 通信模块：启动接收 + 创建 comm 任务 */
icm42688_init(NULL);      /* 601 模块：启动 USART2 接收 + 创建解析任务 */
n10_lidar_init();         /* N10 雷达：启动 USART10 接收 + 创建解析任务 */
motor_control_init();     /* 底盘：编码器/电机初始化 + 10 ms 控制任务 */
```

调度器启动后，各任务自动开始运行；`defaultTask` 保持 CubeMX 默认状态。

---

## 2. 数据流

```
USART3（上位机）中断 ─┐
USART1（调试控制台）中断 ─┴→ 各自的 BSP 环形缓冲
   └─ comm 任务：uart_read() 分别取两个口
        ├─ USART3 → 二进制帧 → 0x01 速度 / 0x02 舵机 → 电机任务
        └─ USART1 → 文本行 → stat / imu / cal / pid / ff / store / dump / help
USART10（PE2/PE3，N10 雷达） → n10 任务（58 B 帧/累加和/重同步） → n10_lidar_data_t → n10_lidar_read()
日志：任意任务 → app_log_*() → 日志任务 → uart_write_async(uart1) → 串口发送任务
```

关键原则：

1. **comm 任务只做"解析 + 校验 + 入队"**，不碰 Flash、不做 PID、不阻塞等待。
2. **耗时/实时操作放在模块自己的任务里**（Flash 擦写几十 ms；电机控制要按固定周期）。
3. **日志统一走 `app_log_*()`**，不要在模块里直接 `uart_send()`，否则可能和日志/其他模块的发送交错（虽然 BSP 有互斥，但统一出口更清晰）。
4. **共享状态只由拥有者任务写**。其他任务要读，用"查询函数读快照"或加锁/队列，不要直接改结构体。

---

## 3. 新增一个控制台模块（以 `motor` 为例）

### 3.1 头文件 `Core/App/motor_control.h`

```c
#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include "err_codes.h"
#include <stddef.h>
#include <stdint.h>

int motor_control_init(void);                                  /* 创建队列+任务 */
int motor_handle_command(const char *args, size_t len);        /* comm 任务调用：只校验+入队 */
void motor_run(void *argument);                                /* 电机任务主体 */

#endif
```

### 3.2 源文件 `Core/App/motor_control.c`（骨架）

```c
#include "motor_control.h"
#include "log/app_log.h"

#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"

/* 本模块自己的任务参数：按最坏调用链 + 余量定，用 .su 文件核对。 */
#define MOTOR_TASK_STACK_WORDS 384u
#define MOTOR_TASK_PRIORITY    5u   /* 控制环通常要高于通信任务 */
#define MOTOR_QUEUE_DEPTH      4u

typedef struct {
    float target;   /* 已解析好的命令参数 */
} motor_request_t;

static QueueHandle_t requests;

int motor_control_init(void)
{
    /* 硬件/状态初始化（编码器、PID、电机输出等） */

    requests = xQueueCreate(MOTOR_QUEUE_DEPTH, sizeof(motor_request_t));
    if (!requests)
        return ERR_STATE;

    if (xTaskCreate(motor_run, "motor", MOTOR_TASK_STACK_WORDS, NULL,
                    MOTOR_TASK_PRIORITY, NULL) != pdPASS)
        return ERR_STATE;

    return ERR_OK;
}

int motor_handle_command(const char *args, size_t len)
{
    /* 只做解析和范围检查；不要在这里跑 PID、不要在这里等 Flash/串口。 */
    if (len == 0)
        return ERR_INVAL;

    motor_request_t req = { .target = /* 解析 args */ 0.0f };

    /* 非阻塞提交；队列满说明命令太密集，让上层回 console:ERR。 */
    return xQueueSend(requests, &req, 0) == pdTRUE ? ERR_OK : ERR_TIMEOUT;
}

void motor_run(void *argument)
{
    TickType_t last = xTaskGetTickCount();
    (void)argument;

    for (;;) {
        motor_request_t req;
        if (xQueueReceive(requests, &req, pdMS_TO_TICKS(10)) == pdTRUE) {
            /* 应用新目标值（下一控制周期生效） */
        }

        /* 固定周期的控制/上报逻辑 */
        TickType_t now = xTaskGetTickCount();
        if ((now - last) >= pdMS_TO_TICKS(10)) {
            last = now;
            /* motor_pid_compute(); encoder_update(); ... */
        }
    }
}
```

### 3.3 注册到通信层

在 `Core/App/log/comm.c` 加两处即可：

```c
#include "motor_control.h"

static const command_entry_t commands[] = {
    {"stat",  comm_handle_stat},
    {"help",  comm_handle_help},
    {"motor", motor_handle_command},   /* 新增一行 */
};
```

再在 `freertos.c` 的初始化里加一行 `motor_control_init()`（失败则 `Error_Handler()`），
`CMakeLists.txt` 的 `target_sources` 里加上 `Core/App/motor_control.c`。

二进制协议同理：在 `comm.c` 的 `enum` 里加命令码，在 `handle_packet()` 的 `switch` 里调用
`motor_handle_command()` 或专门的二进制入口，需要应答时调用 `send_packet()`。

---

## 4. 任务/队列设计建议

| 项目 | 建议 |
|---|---|
| 任务创建位置 | 模块自己的 `xxx_init()` 里，`xTaskCreate()`（调度器启动前创建也可以） |
| 栈大小 | 默认 384~512 words；公式：最深调用链 + 中断/RTOS 开销 + 30% 余量 |
| 优先级 | 控制环 > 通信 > 日志 > 默认任务；同优先级会时间片轮转，实时性要求高时别和通信同级 |
| 耗时操作 | 放在模块任务里，绝不放 `comm` 任务 |
| 队列长度 | 命令频率 × 处理延迟，一般 2~8；满了返回 `ERR_TIMEOUT`，上层回 `console:ERR` |
| 周期上报 | 放在模块任务里做（例如状态帧每秒一次），不要占用通信任务 |
| 日志 | 模块任务里调用 `app_log_*()`；不要直接操作串口 |
| 共享状态 | 只在拥有者任务里写；其他任务用查询函数/快照/队列读取 |

## 5. 常见错误

- 在 `comm_handle_xxx()` 里直接 `storage_save()` / `HAL_Delay()` / 长循环 → 通信任务被卡住，命令和日志都会变慢。
- 在模块任务里直接 `uart_send()` → 绕过日志出口，可能打乱日志顺序（BSP 互斥能防止字节交错，但语义不清晰）。
- 多个任务同时写同一个全局状态，却不加锁 → 偶发数据错乱。
- 栈给太小（< 256 words）→ 偶发 HardFault；先看 `.su` 文件，再留余量。
- 在 `xxx_init()` 里假定调度器已经启动（例如 `vTaskDelay`）→ 初始化发生在 `osKernelStart()` 之前，`vTaskDelay` 不可用。
