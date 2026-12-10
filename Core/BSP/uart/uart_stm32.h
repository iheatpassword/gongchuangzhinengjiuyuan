#ifndef UART_STM32_H
#define UART_STM32_H

#include "uart_base.h"

#include <stdbool.h>
#include <stdint.h>

#include "stm32h7xx_hal.h"

#ifndef UART_STM32_TX_MAX_FRAME
#define UART_STM32_TX_MAX_FRAME        128u
#endif

#ifndef UART_STM32_TX_TIMEOUT_MS
#define UART_STM32_TX_TIMEOUT_MS       1000u
#endif

/* 接收环形缓冲大小（字节）。每个实例一份，放在实例结构体里。 */
#ifndef UART_STM32_RX_BUFFER_SIZE
#define UART_STM32_RX_BUFFER_SIZE      256u
#endif

/* 发送队列容量（字节，含每条消息的长度开销）。 */
#ifndef UART_STM32_TX_QUEUE_BYTES
#define UART_STM32_TX_QUEUE_BYTES      640u
#endif

#ifndef UART_STM32_TX_TASK_STACK
#define UART_STM32_TX_TASK_STACK       256u
#endif

#ifndef UART_STM32_TX_TASK_PRIORITY
#define UART_STM32_TX_TASK_PRIORITY    3u
#endif

#define UART_STM32_CTL_GET_STATS       UART_CTL_GET_STATS
#define UART_STM32_CTL_CLEAR_STATS     UART_CTL_CLEAR_STATS

/* 统计结构复用通用定义（uart_stats_t），字段含义见 uart_base.h。 */
typedef uart_stats_t uart_stm32_stats_t;

/* 每个串口实例的初始化配置。 */
typedef struct {
    /* true：中断收到的字节写入内部环形缓冲，应用用 uart_read() 取；
     * false：保持旧的“每字节回调”模式（uart_rx_start 传入回调）。 */
    bool buffered_rx;
    /* true：创建发送消息队列和发送任务，uart_write_async() 可多任务安全地入队。 */
    bool queued_tx;
    /* 发送任务优先级，0 表示使用默认 UART_STM32_TX_TASK_PRIORITY。 */
    uint32_t tx_task_priority;
} uart_stm32_config_t;

typedef struct {
    uart_base_t base;
    UART_HandleTypeDef *huart;
    bool started;

    /* ---- 接收中断 ---- */
    volatile bool rx_enabled;
    uart_rx_byte_fn rx_cb;
    void *rx_ctx;
    uint8_t rx_byte;

    /* ---- 缓冲接收：单生产者（ISR）/单消费者（任务）环形缓冲 ---- */
    bool buffered_rx;
    uint8_t rx_buf[UART_STM32_RX_BUFFER_SIZE];
    volatile uint32_t rx_head;
    volatile uint32_t rx_tail;
    void *rx_waiter;   /* TaskHandle_t：阻塞在 uart_read 里的唯一读取者 */

    /* ---- 异步发送 ---- */
    bool queued_tx;
    void *tx_queue;    /* MessageBufferHandle_t */
    void *tx_mutex;    /* SemaphoreHandle_t：同步发送与发送任务互斥 */
    void *tx_task;     /* TaskHandle_t */

    uart_stm32_stats_t stats;
} uart_stm32_t;

/*
 * 在 MX_USARTx_UART_Init() 后绑定已配置的 HAL 句柄。
 * config 为 NULL 时按“缓冲接收 + 队列发送”初始化（推荐）。
 */
int uart_stm32_init(uart_stm32_t *me, const char *name,
                    UART_HandleTypeDef *huart,
                    const uart_stm32_config_t *config);

void uart_stm32_stop(uart_stm32_t *me);
void uart_stm32_deinit(uart_stm32_t *me);

#endif /* UART_STM32_H */
