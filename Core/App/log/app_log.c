#include "app_log.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include <stdio.h>
#include <string.h>

typedef enum { LOG_F32, LOG_U32, LOG_U8, LOG_TEXT } log_type_t;

/* 100 行/s 的 pid 日志之上，stat 一次会突发约 10 行；A 批把队列从 8 增到 16，
 * 给诊断突发留余量。堆余量由 stat 的 heap_stats 可观测。 */
#define APP_LOG_QUEUE_DEPTH 16u

typedef struct {
    char tag[24];
    log_type_t type;
    size_t count;
    union {
        float f32[8];
        uint32_t u32[8];
        uint8_t u8[24];
        char text[65];
    } data;
} log_item_t;

static QueueHandle_t messages;
static TaskHandle_t s_log_task;
static volatile uint32_t s_enqueued;
static volatile uint32_t s_dropped;
static volatile uint32_t s_format_errors;
static volatile uint32_t s_send_errors;

static int enqueue(const char *tag, log_item_t *item)
{
    if (!messages)
        return ERR_STATE;
    if (!tag || !*tag || strnlen(tag, sizeof(item->tag)) == sizeof(item->tag) ||
        strpbrk(tag, ":\r\n"))
        return ERR_INVAL;
    strcpy(item->tag, tag);
    if (xQueueSend(messages, item, 0) == pdTRUE) {
        __atomic_fetch_add(&s_enqueued, 1u, __ATOMIC_RELAXED);
        return ERR_OK;
    }
    __atomic_fetch_add(&s_dropped, 1u, __ATOMIC_RELAXED);
    return ERR_TIMEOUT;
}

int app_log_f32(const char *tag, const float *values, size_t count)
{
    log_item_t item = {.type = LOG_F32, .count = count};
    if (!values || !count || count > sizeof(item.data.f32) / sizeof(float))
        return ERR_INVAL;
    memcpy(item.data.f32, values, count * sizeof(float));
    return enqueue(tag, &item);
}

int app_log_u32(const char *tag, const uint32_t *values, size_t count)
{
    log_item_t item = {.type = LOG_U32, .count = count};
    if (!values || !count || count > sizeof(item.data.u32) / sizeof(uint32_t))
        return ERR_INVAL;
    memcpy(item.data.u32, values, count * sizeof(uint32_t));
    return enqueue(tag, &item);
}

int app_log_u8(const char *tag, const uint8_t *values, size_t count)
{
    log_item_t item = {.type = LOG_U8, .count = count};
    if (!values || !count || count > sizeof(item.data.u8))
        return ERR_INVAL;
    memcpy(item.data.u8, values, count);
    return enqueue(tag, &item);
}

int app_log_text(const char *tag, const char *text)
{
    log_item_t item = {.type = LOG_TEXT};
    if (!text || strnlen(text, sizeof(item.data.text)) == sizeof(item.data.text) ||
        strpbrk(text, "\r\n"))
        return ERR_INVAL;
    strcpy(item.data.text, text);
    return enqueue(tag, &item);
}

/* 格式化只在发送任务里执行。128 字节与当前 STM32 串口的单帧上限一致。 */
static size_t format_line(const log_item_t *item, char line[129])
{
    size_t used = strlen(item->tag);
    memcpy(line, item->tag, used);
    line[used++] = ':';
    if (item->type == LOG_TEXT) {
        size_t len = strlen(item->data.text);
        memcpy(line + used, item->data.text, len);
        used += len;
    }
    for (size_t i = 0; i < item->count; ++i) {
        if (i)
            line[used++] = ',';
        size_t room = 129 - used;
        int len;
        switch (item->type) {
        case LOG_F32:
            len = snprintf(line + used, room, "%.6g", (double)item->data.f32[i]);
            break;
        case LOG_U32:
            len = snprintf(line + used, room, "%lu", (unsigned long)item->data.u32[i]);
            break;
        default:
            len = snprintf(line + used, room, "%u", (unsigned)item->data.u8[i]);
            break;
        }
        if (len < 0 || (size_t)len >= room)
            return 0;
        used += (size_t)len;
    }
    if (used >= 128)
        return 0;
    line[used++] = '\n';
    return used;
}

static void log_task(void *arg)
{
    uart_base_t *uart = arg;
    log_item_t item;
    char line[129];
    for (;;) {
        if (xQueueReceive(messages, &item, portMAX_DELAY) == pdTRUE) {
            size_t size = format_line(&item, line);
            if (!size) {
                __atomic_fetch_add(&s_format_errors, 1u, __ATOMIC_RELAXED);
            } else if (uart_write_async(uart, (const uint8_t *)line, size) < 0) {
                /* 异步队列不可用时退回同步发送；两条路径都失败才计错误。 */
                if (uart_send(uart, (const uint8_t *)line, size) < 0)
                    __atomic_fetch_add(&s_send_errors, 1u, __ATOMIC_RELAXED);
            }
        }
    }
}

int app_log_init(uart_base_t *uart)
{
    if (!uart)
        return ERR_INVAL;
    if (messages)
        return ERR_STATE;
    messages = xQueueCreate(APP_LOG_QUEUE_DEPTH, sizeof(log_item_t));
    if (!messages)
        return ERR_STATE;
    if (xTaskCreate(log_task, "log", 768, uart, tskIDLE_PRIORITY + 1, &s_log_task) != pdPASS) {
        vQueueDelete(messages);
        messages = NULL;
        return ERR_STATE;
    }
    return ERR_OK;
}

int app_log_get_stats(app_log_stats_t *out)
{
    if (!out)
        return ERR_INVAL;
    taskENTER_CRITICAL();
    out->enqueued = s_enqueued;
    out->dropped = s_dropped;
    out->format_errors = s_format_errors;
    out->send_errors = s_send_errors;
    taskEXIT_CRITICAL();
    return ERR_OK;
}

uint32_t app_log_stack_free_words(void)
{
    return s_log_task ? (uint32_t)uxTaskGetStackHighWaterMark(s_log_task) : 0u;
}
