#include "n10_lidar.h"

#include "log/app_log.h"
#include "uart_base.h"
#include "uarts.h"

#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"

#include <string.h>

#ifndef N10_LIDAR_TASK_STACK_WORDS
#define N10_LIDAR_TASK_STACK_WORDS  384u
#endif
#ifndef N10_LIDAR_TASK_PRIORITY
#define N10_LIDAR_TASK_PRIORITY     4u
#endif
#ifndef N10_LIDAR_RX_TIMEOUT_MS
#define N10_LIDAR_RX_TIMEOUT_MS     20u
#endif

#define N10_LIDAR_RX_CHUNK          64u
#define N10_LIDAR_CTL_QUEUE_DEPTH   2u
#define N10_CTL_FRAME_SIZE          188u
/* BSP 单次同步发送上限 128B；n10 任务独占该口发送，分两段连续发出。 */
#define N10_CTL_FRAME_CHUNK         94u

static SemaphoreHandle_t s_lock;
static QueueHandle_t s_ctl_queue;
static TaskHandle_t s_task;
static bool s_ready;

static n10_parser_t s_parser;
static n10_lidar_data_t s_latest;
static n10_safety_t s_safety;
static TickType_t s_last_valid_tick;
static uint32_t s_sequence;
static bool s_has_frame;
static bool s_announced; /* 任务私有：已打 READY、尚未打 NODATA */

static uint32_t tick_to_ms(TickType_t tick)
{
    return (uint32_t)(((uint64_t)tick * 1000u) /
                      (uint64_t)configTICK_RATE_HZ);
}

static uint32_t tick_span_ms(TickType_t now, TickType_t then)
{
    return (uint32_t)(((uint64_t)(TickType_t)(now - then) * 1000u) /
                      (uint64_t)configTICK_RATE_HZ);
}

static void publish_frame(const n10_frame_t *frame)
{
    TickType_t now = xTaskGetTickCount();
    uint32_t now_ms = tick_to_ms(now);
    bool announce = !s_announced;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_latest.frame = *frame;
    s_latest.valid = true;
    s_latest.sequence = ++s_sequence;
    s_latest.timestamp_ms = now_ms;
    s_last_valid_tick = now;
    s_has_frame = true;
    n10_safety_on_frame(&s_safety, frame, s_sequence, now_ms);
    xSemaphoreGive(s_lock);

    if (announce) {
        s_announced = true;
        (void)app_log_text("n10", "READY");
    }
}

static void update_freshness(void)
{
    if (!s_announced) {
        return;
    }

    TickType_t now = xTaskGetTickCount();
    if ((now - s_last_valid_tick) <=
        pdMS_TO_TICKS(N10_LIDAR_STALE_MS)) {
        return;
    }

    s_announced = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_latest.valid = false;
    xSemaphoreGive(s_lock);
    (void)app_log_text("n10", "NODATA");
}

/*
 * 发送 V1.1 手册的 PC 控制指令（整帧 188B，其余字节为 0）：
 *   A5 5A 55 00 ... 00 01 <0=停转/1=启动> FA FB
 * 注意：这与点云帧完全不是同一种协议；雷达对指令不应答。
 */
static void send_motor_command(uint8_t run)
{
    uint8_t frame[N10_CTL_FRAME_SIZE];
    int sent = 0;
    int rc = ERR_OK;

    memset(frame, 0, sizeof(frame));
    frame[0] = 0xA5u;
    frame[1] = 0x5Au;
    frame[2] = 0x55u;
    frame[184] = 0x01u;
    frame[185] = (run != 0u) ? 0x01u : 0x00u;
    frame[186] = 0xFAu;
    frame[187] = 0xFBu;

    while (sent < (int)N10_CTL_FRAME_SIZE) {
        int n = uart_send(uart10, &frame[sent], N10_CTL_FRAME_CHUNK);
        if (n <= 0) {
            rc = (n == 0) ? ERR_IO : n;
            break;
        }
        sent += n;
    }

    if (rc == ERR_OK) {
        (void)app_log_text("n10_ctrl", run != 0u ? "START_SENT" : "STOP_SENT");
    } else {
        (void)app_log_text("n10_ctrl", "SEND_FAIL");
    }
}

static void n10_lidar_task(void *argument)
{
    uint8_t chunk[N10_LIDAR_RX_CHUNK];

    (void)argument;

    for (;;) {
        int n = uart_read(uart10, chunk, sizeof(chunk), N10_LIDAR_RX_TIMEOUT_MS);

        if (n > 0) {
            for (int i = 0; i < n; ++i) {
                n10_frame_t frame;
                n10_parse_event_t event =
                    n10_parser_push(&s_parser, chunk[i], &frame);
                if (event == N10_PARSE_FRAME) {
                    publish_frame(&frame);
                }
                /* 校验/格式错误只累加在 s_parser 计数中，由 n10/stat 查询；
                 * 不在这里逐条打日志，避免坏线/错波特率时灌满日志队列。 */
            }
        } else if (n < 0) {
            /* uart_read 只在状态异常时返回负值；让出 CPU，避免忙等。 */
            vTaskDelay(pdMS_TO_TICKS(10));
        }

        uint8_t control;
        while (xQueueReceive(s_ctl_queue, &control, 0) == pdTRUE) {
            send_motor_command(control);
        }

        /* 把解析器累计错误计数同步给安全层：READY 后计数增长记为质量异常。 */
        xSemaphoreTake(s_lock, portMAX_DELAY);
        n10_safety_note_parse(&s_safety, s_parser.checksum_errors,
                              s_parser.format_errors,
                              tick_to_ms(xTaskGetTickCount()));
        xSemaphoreGive(s_lock);

        update_freshness();
    }
}

int n10_lidar_init(void)
{
    int rc;

    if (s_ready) {
        return ERR_STATE;
    }
    if (uart10 == NULL) {
        return ERR_STATE; /* 必须在 uart_board_init() 之后调用 */
    }

    n10_parser_init(&s_parser);
    memset(&s_latest, 0, sizeof(s_latest));
    n10_safety_init(&s_safety, NULL, tick_to_ms(xTaskGetTickCount()));
    s_last_valid_tick = 0;
    s_sequence = 0u;
    s_has_frame = false;
    s_announced = false;

    s_lock = xSemaphoreCreateMutex();
    if (s_lock == NULL) {
        return ERR_STATE;
    }
    s_ctl_queue = xQueueCreate(N10_LIDAR_CTL_QUEUE_DEPTH, sizeof(uint8_t));
    if (s_ctl_queue == NULL) {
        vSemaphoreDelete(s_lock);
        s_lock = NULL;
        return ERR_STATE;
    }

    rc = uart_rx_start(uart10, NULL, NULL);
    if (rc != ERR_OK) {
        vQueueDelete(s_ctl_queue);
        s_ctl_queue = NULL;
        vSemaphoreDelete(s_lock);
        s_lock = NULL;
        return rc;
    }

    if (xTaskCreate(n10_lidar_task, "n10", N10_LIDAR_TASK_STACK_WORDS, NULL,
                    N10_LIDAR_TASK_PRIORITY, &s_task) != pdPASS) {
        (void)uart_rx_stop(uart10);
        vQueueDelete(s_ctl_queue);
        s_ctl_queue = NULL;
        vSemaphoreDelete(s_lock);
        s_lock = NULL;
        return ERR_STATE;
    }

    s_ready = true;
    return ERR_OK;
}

void n10_lidar_deinit(void)
{
    if (!s_ready) {
        return;
    }
    s_ready = false;

    if (s_task != NULL) {
        vTaskDelete(s_task);
        s_task = NULL;
    }
    if (uart10 != NULL) {
        (void)uart_rx_stop(uart10);
    }
    if (s_ctl_queue != NULL) {
        vQueueDelete(s_ctl_queue);
        s_ctl_queue = NULL;
    }
    if (s_lock != NULL) {
        vSemaphoreDelete(s_lock);
        s_lock = NULL;
    }
}

bool n10_lidar_read(n10_lidar_data_t *out)
{
    bool valid = false;
    uint32_t age_ms = 0xFFFFFFFFu;

    if (out == NULL) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    if (!s_ready || s_lock == NULL) {
        return false;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s_latest;
    if (s_has_frame) {
        age_ms = tick_span_ms(xTaskGetTickCount(), s_last_valid_tick);
    }
    xSemaphoreGive(s_lock);

    valid = out->valid && age_ms <= N10_LIDAR_STALE_MS;
    out->valid = valid;
    return valid;
}

int n10_lidar_get_status(n10_lidar_status_t *out)
{
    uint32_t age_ms = 0xFFFFFFFFu;
    bool valid = false;

    if (out == NULL) {
        return ERR_INVAL;
    }
    memset(out, 0, sizeof(*out));
    if (!s_ready || s_lock == NULL) {
        return ERR_STATE;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    valid = s_latest.valid;
    if (s_has_frame) {
        age_ms = tick_span_ms(xTaskGetTickCount(), s_last_valid_tick);
    }
    xSemaphoreGive(s_lock);

    taskENTER_CRITICAL();
    out->frames_ok = s_parser.frames_ok;
    out->checksum_errors = s_parser.checksum_errors;
    out->format_errors = s_parser.format_errors;
    taskEXIT_CRITICAL();

    out->age_ms = age_ms;
    out->valid = valid && age_ms <= N10_LIDAR_STALE_MS;
    return ERR_OK;
}

int n10_lidar_request_motor(bool run)
{
    uint8_t control = run ? 1u : 0u;

    if (!s_ready || s_ctl_queue == NULL) {
        return ERR_STATE;
    }
    if (xQueueSend(s_ctl_queue, &control, 0) != pdTRUE) {
        return ERR_TIMEOUT;
    }
    return ERR_OK;
}

uint32_t n10_lidar_stack_free_words(void)
{
    return (s_task != NULL) ? (uint32_t)uxTaskGetStackHighWaterMark(s_task)
                            : 0u;
}

int n10_lidar_safety_step(uint32_t now_ms, const n10_safety_motion_t *motion,
                          bool request_clear, n10_safety_output_t *out)
{
    if (out == NULL)
        return ERR_INVAL;
    if (!s_ready || s_lock == NULL) {
        memset(out, 0, sizeof(*out));
        out->state = N10_SAFETY_INIT;
        out->force_stop = true;
        out->nearest_mm = 0xFFFFu;
        out->front_mm = 0xFFFFu;
        out->frame_age_ms = 0xFFFFu;
        out->last_stop_ms = 0xFFFFFFFFu;
        out->last_stop_age_ms = 0xFFFFFFFFu;
        return ERR_STATE;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    n10_safety_evaluate(&s_safety, now_ms, motion, request_clear, out);
    xSemaphoreGive(s_lock);
    return ERR_OK;
}

int n10_lidar_safety_scan(uint16_t bins[N10_SAFETY_SCAN_BINS],
                          uint32_t now_ms, uint32_t max_age_ms)
{
    if (bins == NULL)
        return ERR_INVAL;
    if (!s_ready || s_lock == NULL)
        return ERR_STATE;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    (void)n10_safety_scan(&s_safety, now_ms, bins, max_age_ms);
    xSemaphoreGive(s_lock);
    return ERR_OK;
}

int n10_lidar_safety_get_config(n10_safety_config_t *out)
{
    if (out == NULL)
        return ERR_INVAL;
    if (!s_ready || s_lock == NULL)
        return ERR_STATE;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s_safety.cfg;
    xSemaphoreGive(s_lock);
    return ERR_OK;
}

int n10_lidar_safety_set_orientation(int16_t yaw_offset_cdeg, uint8_t sensor_ccw,
                                     uint32_t now_ms)
{
    bool ok;

    if (!s_ready || s_lock == NULL)
        return ERR_STATE;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    ok = n10_safety_set_orientation(&s_safety, yaw_offset_cdeg, sensor_ccw, now_ms);
    xSemaphoreGive(s_lock);
    return ok ? ERR_OK : ERR_INVAL;
}
