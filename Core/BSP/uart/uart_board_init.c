#include "uarts.h"
#include "uart_base.h"
#include "err_codes.h"

#include <stdint.h>

#ifdef ESP
#include "uart_esp32.h"
#include "driver/uart.h"
static uart_esp32_t g_uart1;
#else
#include "uart_stm32.h"
#include "usart.h"

static uart_stm32_t g_uart1;
static uart_stm32_t g_uart2;
static uart_stm32_t g_uart3;
static uart_stm32_t g_uart10;

/* CubeMX 生成：USART2（PD5/PD6，115200 8N1，NVIC = USART2 global interrupt）。 */
extern UART_HandleTypeDef huart2;
/* CubeMX 生成：USART3（PD8/PD9，115200 8N1，NVIC = USART3 global interrupt）。 */
extern UART_HandleTypeDef huart3;
/* CubeMX 生成：USART10（PE2/PE3，230400 8N1，NVIC = USART10 global interrupt）。 */
extern UART_HandleTypeDef huart10;

/* USART1：控制台/日志。中断收到字节进环形缓冲，应用用 uart_read() 取；
 * 发送走消息队列 + 发送任务，多任务调用 uart_write_async() 不会交错。 */
static const uart_stm32_config_t uart1_config = {
    .buffered_rx = true,
    .queued_tx = true,
    .tx_task_priority = 3u,
};

/* USART2：汇电籽-601 姿态模块，配置同上（独立发送任务和接收缓冲）。 */
static const uart_stm32_config_t uart2_config = {
    .buffered_rx = true,
    .queued_tx = true,
    .tx_task_priority = 3u,
};

/* USART3：上位机通信，配置同上。 */
static const uart_stm32_config_t uart3_config = {
    .buffered_rx = true,
    .queued_tx = true,
    .tx_task_priority = 3u,
};

/* USART10：N10 激光雷达点云。只有本模块的 n10 任务使用；
 * 接收用缓冲模式，发送为同步 uart_send（不建发送任务/消息缓冲，节省堆）。
 * n10 任务独占该口发送，188B 启停指令分成两段连续同步发送。 */
static const uart_stm32_config_t uart10_config = {
    .buffered_rx = true,
    .queued_tx = false,
    .tx_task_priority = 0u,
};
#endif

uart_base_t *uart1;
uart_base_t *uart2;
uart_base_t *uart3;
uart_base_t *uart10;

int uart_board_init(void)
{
    int rc;

#ifdef ESP
    rc = uart_esp32_init(&g_uart1, "uart1", UART_NUM_1, 43, 44);
    if (rc != ERR_OK) {
        return rc;
    }

    uart1 = &g_uart1.base;
#else
    rc = uart_stm32_init(&g_uart1, "uart1", &huart1, &uart1_config);
    if (rc != ERR_OK) {
        return rc;
    }
    uart1 = &g_uart1.base;

    /* 注意：MX_USART2_UART_Init() 必须在 uart_board_init() 之前由 main.c 调用。 */
    rc = uart_stm32_init(&g_uart2, "uart2", &huart2, &uart2_config);
    if (rc != ERR_OK) {
        return rc;
    }
    uart2 = &g_uart2.base;

    rc = uart_stm32_init(&g_uart3, "uart3", &huart3, &uart3_config);
    if (rc != ERR_OK) {
        return rc;
    }
    uart3 = &g_uart3.base;

    rc = uart_stm32_init(&g_uart10, "uart10", &huart10, &uart10_config);
    if (rc != ERR_OK) {
        return rc;
    }
    uart10 = &g_uart10.base;
#endif

    return ERR_OK;
}
