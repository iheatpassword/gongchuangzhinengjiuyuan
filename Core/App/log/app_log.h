#ifndef APP_LOG_H
#define APP_LOG_H

#include "uart_base.h"

typedef struct {
    uint32_t enqueued;       /* 成功入队的日志条数 */
    uint32_t dropped;        /* 日志队列满而丢弃的条数 */
    uint32_t format_errors;  /* 单行超过 128 字节，格式化失败的条数 */
    uint32_t send_errors;    /* 异步/同步发送都失败的条数 */
} app_log_stats_t;

/* 调度器启动前初始化一次，串口对象在日志任务运行期间必须有效。 */
int app_log_init(uart_base_t *uart);

/* 仅供任务调用。标签最长 23 字节，单帧支持 8 个 float/u32、24 个 u8
 * 或 64 字节文本。成功表示数据已复制入队，队满立即返回 ERR_TIMEOUT。
 * 发送优先走串口的异步发送队列，不阻塞调用者。 */
int app_log_f32(const char *tag, const float *values, size_t count);
int app_log_u32(const char *tag, const uint32_t *values, size_t count);
int app_log_u8(const char *tag, const uint8_t *values, size_t count);
int app_log_text(const char *tag, const char *text);

/* 读取日志健康计数；日志任务剩余栈（word）。供 stat 诊断使用。 */
int app_log_get_stats(app_log_stats_t *out);
uint32_t app_log_stack_free_words(void);

/* 宏只接受实际数组；持有指针时调用小写函数，显式指定元素数。 */
#define APP_LOG_F32(tag, values) app_log_f32((tag), (values), sizeof(values) / sizeof((values)[0]))
#define APP_LOG_U32(tag, values) app_log_u32((tag), (values), sizeof(values) / sizeof((values)[0]))
#define APP_LOG_U8(tag, values)  app_log_u8((tag), (values), sizeof(values) / sizeof((values)[0]))

#endif
