#include "uart_icm42688.h"

#include "log/app_log.h"
#include "uart_base.h"
#include "uart_protocol.h"
#include "uarts.h"

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"

#include <string.h>

/* 任务参数（可在工程编译选项里覆盖）。 */
#ifndef ICM42688_TASK_STACK_WORDS
#define ICM42688_TASK_STACK_WORDS  384u
#endif
#ifndef ICM42688_TASK_PRIORITY
#define ICM42688_TASK_PRIORITY     4u
#endif
#ifndef ICM42688_RX_TIMEOUT_MS
#define ICM42688_RX_TIMEOUT_MS     20u
#endif

/* 超过该时间没收到新帧，就把 valid 清掉，避免上层一直用旧数据。 */
#define ICM42688_STALE_MS   1000u

/* 启动流程延时（毫秒）。软复位后模块重新启动较慢，至少等 500 ms。 */
#ifndef ICM42688_BOOT_DELAY_MS
#define ICM42688_BOOT_DELAY_MS   100u
#endif
#ifndef ICM42688_RESET_DELAY_MS
#define ICM42688_RESET_DELAY_MS  500u
#endif
/* 模块 0x10 静止校准需要约 5 秒，校准完成前的数据不可用。 */
#ifndef ICM42688_CALIB_DELAY_MS
#define ICM42688_CALIB_DELAY_MS  5000u
#endif

static SemaphoreHandle_t s_lock;
static TaskHandle_t s_task;
static bool s_ready;

static icm42688_config_t s_cfg;
static uart_proto_t s_proto;

/* 0x10 校准期间（约 5 秒）收到的帧不可信，直接丢弃。 */
static volatile bool s_calibrating;
static volatile TickType_t s_calib_until;

static icm42688_data_t s_data;
static TickType_t s_last_frame_tick;
static uint8_t s_last_ack_cmd;
static uint8_t s_last_ack_status;
static bool s_has_ack;
static uint32_t s_frame_count;
static uint32_t s_error_count;

/* ------------------------------------------------------------------ */
/* 发送：用统一底层协议组帧后交给 BSP 的异步发送队列                     */
/* ------------------------------------------------------------------ */

static int send_frame(uint8_t cmd, const uint8_t *data, uint8_t len)
{
    uint8_t frame[UART_PROTO_MAX_FRAME];
    uint32_t size;
    int rc;

    if (!s_ready || uart2 == NULL) {
        return ERR_STATE;
    }
    if (len > UART_PROTO_MAX_PAYLOAD || (len > 0u && data == NULL)) {
        return ERR_INVAL;
    }

    /* 601 使用累加和校验（UART_PROTO_CKSUM_SUM）。 */
    size = uart_proto_pack_to(frame, sizeof(frame), s_cfg.device_id,
                              UART_PROTO_CKSUM_SUM, cmd, data, len);
    if (size == 0u) {
        return ERR_INVAL;
    }

    rc = uart_write_async(uart2, frame, size);
    return rc < 0 ? rc : ERR_OK;
}

/* ------------------------------------------------------------------ */
/* 接收解析结果处理                                                     */
/* ------------------------------------------------------------------ */

static void handle_report(const uint8_t *data, uint8_t len)
{
    icm42688_data_t parsed;

    /* 0x10 校准期间（约 5 秒）的数据不可信，直接丢弃。 */
    if (s_calibrating) {
        TickType_t now = xTaskGetTickCount();
        if ((int32_t)(now - s_calib_until) < 0) {
            return;
        }
        s_calibrating = false;
    }

    memset(&parsed, 0, sizeof(parsed));

    if (len == 18u) {
        /* 模式 0：[AccX,AccY,AccZ,GyroX,GyroY,GyroZ,Pitch,Roll,Yaw] */
        parsed.mode = ICM42688_MODE_FULL;
        for (unsigned i = 0u; i < 3u; ++i) {
            parsed.raw_acc[i] = (int16_t)((uint16_t)data[2u * i] |
                                          ((uint16_t)data[2u * i + 1u] << 8));
            parsed.raw_gyro[i] = (int16_t)((uint16_t)data[6u + 2u * i] |
                                           ((uint16_t)data[6u + 2u * i + 1u] << 8));
        }
        parsed.pitch = (float)(int16_t)((uint16_t)data[12] | ((uint16_t)data[13] << 8)) / 100.0f;
        parsed.roll = (float)(int16_t)((uint16_t)data[14] | ((uint16_t)data[15] << 8)) / 100.0f;
        parsed.yaw = (float)(uint16_t)((uint16_t)data[16] | ((uint16_t)data[17] << 8)) / 100.0f;
    } else if (len == 6u) {
        /* 模式 1：[Yaw, Pitch, Roll]（注意 Yaw 在最前面） */
        parsed.mode = ICM42688_MODE_ATTITUDE;
        parsed.yaw = (float)(uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8)) / 100.0f;
        parsed.pitch = (float)(int16_t)((uint16_t)data[2] | ((uint16_t)data[3] << 8)) / 100.0f;
        parsed.roll = (float)(int16_t)((uint16_t)data[4] | ((uint16_t)data[5] << 8)) / 100.0f;
    } else {
        s_error_count++;
        return;
    }

    parsed.valid = true;
    /* Keep the ticks->ms product in 64 bits (same as motor_control ticks_to_ms).
     * The old 32-bit product wrapped after ~71.6 min at 1 kHz, making fresh
     * IMU frames look millions of ms old and disabling heading hold/turn. */
    parsed.timestamp_ms = (uint32_t)(((uint64_t)xTaskGetTickCount() * 1000u) /
                                     (uint32_t)configTICK_RATE_HZ);

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_data = parsed;
    s_last_frame_tick = xTaskGetTickCount();
    s_frame_count++;
    xSemaphoreGive(s_lock);
}

static void handle_frame(uint8_t dev_id, uint8_t cmd,
                         const uint8_t *data, uint8_t len)
{
    (void)dev_id;

    switch (cmd) {
    case ICM42688_CMD_REPORT:
        handle_report(data, len);
        break;

    case ICM42688_CMD_ACK:
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_has_ack = true;
        s_last_ack_cmd = (len >= 1u) ? data[0] : 0u;
        s_last_ack_status = (len >= 2u) ? data[1] : 0u;
        xSemaphoreGive(s_lock);
        break;

    default:
        break;
    }
}

/* ------------------------------------------------------------------ */
/* 解析任务                                                             */
/* ------------------------------------------------------------------ */

static void icm42688_task(void *argument)
{
    uint8_t chunk[32];
    TickType_t last_check;
    TickType_t last_log;

    (void)argument;
    last_check = xTaskGetTickCount();

    /*
     * 启动流程（参考模块例程和协议说明书）：
     *   0x12 软复位 -> 等 500ms（模块重新启动）
     *   0x10 静止校准（模块必须保持静止，约需 5 秒）
     *   0x0B 设置输出模式
     *   （可选）0x14 写入 Yaw 单圈实际角度
     *   0x0A 开始上报
     */
    if (s_cfg.auto_reset) {
        (void)icm42688_soft_reset();
        uart_proto_reset(&s_proto);
        vTaskDelay(pdMS_TO_TICKS(ICM42688_RESET_DELAY_MS));
    } else {
        vTaskDelay(pdMS_TO_TICKS(ICM42688_BOOT_DELAY_MS));
    }

    if (s_cfg.auto_calibrate) {
        (void)icm42688_calibrate();   /* 0x10：上电静止校准，约 5 秒 */
        vTaskDelay(pdMS_TO_TICKS(ICM42688_CALIB_DELAY_MS));
    }

    if (s_cfg.auto_start) {
        (void)icm42688_set_mode(s_cfg.mode);
        vTaskDelay(pdMS_TO_TICKS(20));
        if (s_cfg.yaw_scale_deg > 0.0f) {
            (void)icm42688_cal_yaw_scale(s_cfg.yaw_scale_deg);
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        (void)icm42688_start();
    }

    last_log = xTaskGetTickCount();

    for (;;) {
        int n = uart_read(uart2, chunk, sizeof(chunk), ICM42688_RX_TIMEOUT_MS);

        for (int i = 0; i < n; ++i) {
            uart_proto_status_t status = uart_proto_push(&s_proto, chunk[i]);
            if (status == UART_PROTO_PACKET) {
                handle_frame(s_proto.dev_id, s_proto.cmd, s_proto.payload, s_proto.len);
            } else if (status < 0) {
                s_error_count++;
            }
        }

        TickType_t now = xTaskGetTickCount();

        /* 每 1 秒通过日志输出一次最近姿态，格式与 imu 命令一致。 */
        if ((now - last_log) >= pdMS_TO_TICKS(1000)) {
            last_log = now;

            icm42688_data_t data;
            if (icm42688_read(&data)) {
                const float angles[3] = { data.yaw, data.pitch, data.roll };
                (void)app_log_f32("imu", angles, 3u);
            } else {
                (void)app_log_text("imu", "NODATA");
            }
        }

        if ((now - last_check) >= pdMS_TO_TICKS(200)) {
            last_check = now;
            xSemaphoreTake(s_lock, portMAX_DELAY);
            if (s_data.valid && (now - s_last_frame_tick) > pdMS_TO_TICKS(ICM42688_STALE_MS)) {
                s_data.valid = false;
            }
            xSemaphoreGive(s_lock);
        }
    }
}

/* ------------------------------------------------------------------ */
/* 对外接口                                                             */
/* ------------------------------------------------------------------ */

int icm42688_init(const icm42688_config_t *config)
{
    int rc;

    if (s_ready) {
        return ERR_STATE;
    }
    if (uart2 == NULL) {
        return ERR_STATE; /* 必须在 uart_board_init() 之后调用 */
    }

    s_cfg.device_id = ICM42688_UART_DEV_ID_DEFAULT;
    s_cfg.mode = ICM42688_MODE_ATTITUDE;
    s_cfg.auto_start = true;
    s_cfg.auto_reset = true;
    s_cfg.auto_calibrate = true;
    s_cfg.yaw_scale_deg = 0.0f;
    if (config != NULL) {
        s_cfg = *config;
        if (s_cfg.device_id == ICM42688_UART_DEV_ID_BROADCAST) {
            s_cfg.device_id = ICM42688_UART_DEV_ID_DEFAULT;
        }
    }
    if (s_cfg.mode > ICM42688_MODE_ATTITUDE) {
        return ERR_INVAL;
    }

    memset(&s_data, 0, sizeof(s_data));
    s_has_ack = false;
    s_last_ack_cmd = 0u;
    s_last_ack_status = 0u;
    s_frame_count = 0u;
    s_error_count = 0u;

    /* 601 使用统一底层协议 AA 55 DEV CMD LEN DATA CKSUM，校验为累加和。 */
    const uart_proto_config_t proto_cfg = {
        .device_id = s_cfg.device_id,
        .checksum = UART_PROTO_CKSUM_SUM,
    };
    uart_proto_init(&s_proto, &proto_cfg);

    s_lock = xSemaphoreCreateMutex();
    if (s_lock == NULL) {
        return ERR_STATE;
    }

    rc = uart_rx_start(uart2, NULL, NULL);
    if (rc != ERR_OK) {
        return rc;
    }

    if (xTaskCreate(icm42688_task, "icm42688", ICM42688_TASK_STACK_WORDS, NULL,
                    ICM42688_TASK_PRIORITY, &s_task) != pdPASS) {
        return ERR_STATE;
    }

    s_ready = true;
    return ERR_OK;
}

void icm42688_deinit(void)
{
    if (!s_ready) {
        return;
    }
    s_ready = false;

    if (s_task != NULL) {
        vTaskDelete(s_task);
        s_task = NULL;
    }

    if (uart2 != NULL) {
        (void)uart_rx_stop(uart2);
    }

    if (s_lock != NULL) {
        vSemaphoreDelete(s_lock);
        s_lock = NULL;
    }
}

int icm42688_start(void)
{
    uint8_t data = 0x01u;
    return send_frame(ICM42688_CMD_REPORT_CTRL, &data, 1u);
}

int icm42688_stop(void)
{
    uint8_t data = 0x00u;
    return send_frame(ICM42688_CMD_REPORT_CTRL, &data, 1u);
}

int icm42688_set_mode(uint8_t mode)
{
    if (mode > ICM42688_MODE_ATTITUDE) {
        return ERR_INVAL;
    }
    return send_frame(ICM42688_CMD_SET_MODE, &mode, 1u);
}

int icm42688_calibrate(void)
{
    int rc = send_frame(ICM42688_CMD_CALIB, NULL, 0u);

    /* 校准约需 5 秒；期间把旧数据作废，并丢弃后续帧直到校准结束。 */
    if (rc == ERR_OK && s_lock != NULL) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_calibrating = true;
        s_calib_until = xTaskGetTickCount() + pdMS_TO_TICKS(ICM42688_CALIB_DELAY_MS);
        s_data.valid = false;
        xSemaphoreGive(s_lock);
    }

    return rc;
}

int icm42688_soft_reset(void)
{
    return send_frame(ICM42688_CMD_SOFT_RESET, NULL, 0u);
}

int icm42688_cal_yaw_scale(float measured_deg)
{
    uint8_t data[4];

    memcpy(data, &measured_deg, sizeof(data)); /* Cortex-M7 为小端，直接拷 float32 */
    return send_frame(ICM42688_CMD_YAW_SCALE, data, 4u);
}

bool icm42688_read(icm42688_data_t *out)
{
    bool valid = false;

    if (out == NULL || s_lock == NULL) {
        return false;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);

    if (s_calibrating) {
        if ((int32_t)(xTaskGetTickCount() - s_calib_until) >= 0) {
            s_calibrating = false;
        } else {
            /* 校准还没结束：对上层表现为"无数据"。 */
            memset(out, 0, sizeof(*out));
            xSemaphoreGive(s_lock);
            return false;
        }
    }

    *out = s_data;
    valid = s_data.valid;
    xSemaphoreGive(s_lock);

    return valid;
}

int icm42688_last_ack(uint8_t *cmd, uint8_t *status)
{
    if (s_lock == NULL || !s_has_ack) {
        return ERR_STATE;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (cmd != NULL) {
        *cmd = s_last_ack_cmd;
    }
    if (status != NULL) {
        *status = s_last_ack_status;
    }
    xSemaphoreGive(s_lock);

    return ERR_OK;
}

uint32_t icm42688_frame_count(void)
{
    uint32_t count = 0;
    if (s_lock != NULL) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        count = s_frame_count;
        xSemaphoreGive(s_lock);
    }
    return count;
}

uint32_t icm42688_error_count(void)
{
    uint32_t count = 0;
    if (s_lock != NULL) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        count = s_error_count;
        xSemaphoreGive(s_lock);
    }
    return count;
}

uint32_t icm42688_stack_free_words(void)
{
    return s_task ? (uint32_t)uxTaskGetStackHighWaterMark(s_task) : 0u;
}

void icm42688_clear_counters(void)
{
    if (s_lock != NULL) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_frame_count = 0u;
        s_error_count = 0u;
        xSemaphoreGive(s_lock);
    }
}
