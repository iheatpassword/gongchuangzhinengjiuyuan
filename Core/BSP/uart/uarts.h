#ifndef UARTS_H
#define UARTS_H

#include "uart_base.h"

#include <stdint.h>

/* uart1：控制台/日志（USART1，CubeMX 生成 huart1）。 */
extern uart_base_t *uart1;

/* uart2：汇电籽-601 姿态模块（USART2，CubeMX 生成 huart2）。 */
extern uart_base_t *uart2;

/* uart3：上位机通信（USART3，PD8/PD9，CubeMX 生成 huart3）。 */
extern uart_base_t *uart3;

/* uart10：N10 激光雷达（USART10，PE2=RX/PE3=TX，230400 8N1，huart10）。 */
extern uart_base_t *uart10;

int uart_board_init(void);

#endif /* UARTS_H */
