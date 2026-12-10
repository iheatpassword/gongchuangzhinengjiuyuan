#ifndef UART_BASE_H
#define UART_BASE_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#include "err_codes.h"

#define container_of(ptr, type, member) \
    ((type *)((char *)(ptr) - offsetof(type, member)))

struct uart_base;
struct uart_ops;
typedef struct uart_base uart_base_t;
typedef struct uart_ops uart_ops_t;

/* 逐字节接收回调（中断上下文）：仅在 rx_start(me, cb, ctx) 的“回调模式”下使用。
 * 回调运行在中断里，只能做短小、非阻塞的操作。 */
typedef void (*uart_rx_byte_fn)(void *ctx, uint8_t byte);

struct uart_ops {
    /* 同步发送：阻塞到发送完成。 */
    int (*send)(uart_base_t *me, const uint8_t *data, uint32_t len);
    /* 兼容旧的轮询接收：阻塞等待首字节，返回当前可读字节数。 */
    int (*recv)(uart_base_t *me, uint8_t *buf, uint32_t len, uint32_t timeout);
    int (*flush_input)(uart_base_t *me);

    int (*ctl)(uart_base_t *me, uint32_t cmd, void *arg);

    /* 启动接收中断。cb 非空为“回调模式”；cb 为空为“缓冲模式”，
     * 此时 BSP 把接收到的字节写入内部环形缓冲，应用用 uart_read() 取。
     * 缓冲模式每个实例只允许一个读取者（通常在同一个任务里读）。 */
    int (*rx_start)(uart_base_t *me, uart_rx_byte_fn cb, void *ctx);
    int (*rx_stop)(uart_base_t *me);

    /* 缓冲模式读取：在 timeout_ms 内等待，返回实际读到的字节数（0 为超时）。 */
    int (*read)(uart_base_t *me, uint8_t *buf, uint32_t len, uint32_t timeout_ms);
    /* 异步发送：把整帧拷入发送队列后立即返回；由 BSP 的发送任务串行发出。
     * 多任务可以同时调用，帧与帧之间不会交错。未实现时返回 ERR_NOSYS。 */
    int (*write_async)(uart_base_t *me, const uint8_t *data, uint32_t len);
};

struct uart_base {
    const char *name;
    const uart_ops_t *ops;
};

/* 通用串口统计（ctl 命令码 + 便捷接口共用）。 */
#define UART_CTL_GET_STATS     1u
#define UART_CTL_CLEAR_STATS   2u

typedef struct {
    uint32_t rx_bytes;
    uint32_t rx_errors;
    uint32_t rx_dropped;
    uint32_t tx_bytes;
    uint32_t tx_queued;
    uint32_t tx_dropped;
    uint32_t tx_timeouts;
    uint32_t tx_errors;
} uart_stats_t;

int uart_base_init(uart_base_t *me, const char *name, const uart_ops_t *ops);

/*
 * 统一返回码：>= 0 为实际处理的字节数，< 0 为错误码（见 err_codes.h）。
 * send/recv 为必须实现的操作；ctl 为可选操作（未实现时返回 ERR_OK）。
 */
int uart_send(uart_base_t *me, const uint8_t *data, uint32_t len);
/*
 * STM32：len 为缓冲区容量。timeout（毫秒）只用于等待首字节，0 表示立即轮询。
 * 收到数据就返回当前可读的字节数，最多 len 字节。首字节超时返回 ERR_TIMEOUT，
 * len 为 0 时返回 0。上层仅将正返回值对应的字节交给解析器。
 */
int uart_recv(uart_base_t *me, uint8_t *buf, uint32_t len, uint32_t timeout);
int uart_flush_input_base(uart_base_t *me);
int uart_ctl(uart_base_t *me, uint32_t cmd, void *arg);

/* 读取/清零底层串口统计。底层未实现时返回 ERR_NOSYS。 */
int uart_get_stats(uart_base_t *me, uart_stats_t *stats);
int uart_clear_stats(uart_base_t *me);

/*
 * 开启接收中断。cb 非空：每收到 1 字节在中断里回调 cb；cb 为空：进入缓冲模式，
 * 之后用 uart_read() 取数据（推荐）。调用时机：初始化阶段或任务上下文。
 * 同一实例不要混用两种模式；不要和阻塞式 uart_recv() 同时用。
 */
int uart_rx_start(uart_base_t *me, uart_rx_byte_fn cb, void *ctx);
/* 关闭接收中断，并丢弃内部接收缓冲。 */
int uart_rx_stop(uart_base_t *me);

/*
 * 从内部接收环形缓冲读数据（缓冲模式专用）。
 * 返回 >0：实际读到的字节数；0：timeout_ms 内没有数据；<0：错误。
 * 本函数会阻塞当前任务（基于 RTOS 通知），只能在任务上下文调用。
 */
int uart_read(uart_base_t *me, uint8_t *buf, uint32_t len, uint32_t timeout_ms);

/*
 * 异步发送整帧（非阻塞）。成功返回入队的字节数；队列满返回 ERR_TIMEOUT，
 * 参数非法返回 ERR_INVAL，底层未实现返回 ERR_NOSYS。
 * 多任务并发调用是安全的；整帧由 BSP 发送任务串行发出，不会交错。
 */
int uart_write_async(uart_base_t *me, const uint8_t *data, uint32_t len);

#endif /* UART_BASE_H */
