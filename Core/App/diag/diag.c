#include "diag.h"

#include "encoders.h"
#include "log/app_log.h"
#include "motor_control.h"
#include "motors.h"
#include "uart_icm42688.h"

#include "FreeRTOS.h"
#include "task.h"

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

/* ------------------------------------------------------------------ */
/* 电机开环自检                                                        */
/* ------------------------------------------------------------------ */

#define DIAG_MOTOR_MS     2000u    /* 开环持续时间，到时自动停车 */
#define DIAG_ENCODER_CPR  60000.0f /* 与 motor_control.c 一致 */

typedef struct {
    volatile bool active;      /* 电机任务写/读：正在开环驱动 */
    volatile bool pending;     /* comm 任务写、电机任务清 */
    volatile bool cancel;      /* comm 任务写、电机任务清 */
    volatile char side;        /* 'l' | 'r' */
    volatile int32_t duty;     /* -1000..1000 */
    motor_base_t *motor;
    encoder_t *enc;
    int32_t start_count;
    int32_t prev_count;
    TickType_t stop_at;
    TickType_t last_log;
} diag_motor_t;

static diag_motor_t gm;

bool diag_motor_active(void)
{
    return gm.active || gm.pending || gm.cancel;
}

static void diag_motor_apply(void)
{
    gm.motor = (gm.side == 'r') ? motor_r : motor_l;
    gm.enc   = (gm.side == 'r') ? encoder_r : encoder_l;

    encoder_reset(gm.enc);
    gm.start_count = encoder_get_count(gm.enc);
    gm.prev_count  = gm.start_count;

    motor_set_speed(gm.motor, (int32_t)gm.duty);

    gm.stop_at  = xTaskGetTickCount() + pdMS_TO_TICKS(DIAG_MOTOR_MS);
    gm.last_log = xTaskGetTickCount();
    gm.active   = true;

    app_log_text("diag", gm.side == 'r' ? "MOTOR_R_ON" : "MOTOR_L_ON");
}

void diag_motor_tick(void)
{
    if (gm.cancel) {
        gm.cancel = false;
        gm.pending = false;
        if (gm.active) {
            motor_set_speed(gm.motor, 0);
            app_log_text("diag", "MOTOR_CANCEL");
        }
        gm.active = false;
        return;
    }

    if (gm.pending) {
        gm.pending = false;
        diag_motor_apply();
        return; /* 本周期只应用，下一周期再采样 */
    }

    if (!gm.active)
        return;

    encoder_update(gm.enc);
    int32_t c = encoder_get_count(gm.enc);
    int32_t delta = c - gm.prev_count;
    gm.prev_count = c;
    float rpm = 60.0f * (float)delta / (DIAG_ENCODER_CPR * 0.010f);

    TickType_t now = xTaskGetTickCount();
    if ((now - gm.last_log) >= pdMS_TO_TICKS(50u)) {
        gm.last_log = now;
        const float v[2] = { (float)(c - gm.start_count), rpm };
        (void)app_log_f32("diag_enc", v, 2u);
    }

    if (now >= gm.stop_at) {
        motor_set_speed(gm.motor, 0);
        gm.active = false;
        const float v[2] = { (float)(c - gm.start_count), 0.0f };
        (void)app_log_f32("diag_done", v, 2u);
        app_log_text("diag", "MOTOR_STOP");
    }
}

/* ------------------------------------------------------------------ */
/* 子命令                                                              */
/* ------------------------------------------------------------------ */

/* args: "<l|r> <duty>"，如 "l 300"。 */
static int diag_motor(const char *args, size_t len)
{
    if (len < 3u || (args[0] != 'l' && args[0] != 'r') || args[1] != ' ')
        return ERR_INVAL;
    if (gm.active || gm.pending)
        return ERR_STATE; /* 上一个自检未结束；等自动停或先 test:stop */

    char *end = NULL;
    long d = strtol(args + 2, &end, 10);
    if (end == args + 2 || *end != '\0' || d < -1000 || d > 1000)
        return ERR_INVAL;

    gm.side = args[0];
    gm.duty = (int32_t)d;
    gm.pending = true;
    return ERR_OK;
}

/* args: "<deg>"，如 "90"。 */
static int diag_servo(const char *args, size_t len)
{
    char *end = NULL;
    long deg = strtol(args, &end, 10);
    if (end == args || *end != '\0' || deg < 0 || deg > 180)
        return ERR_INVAL;

    int rc = motor_control_servo_set((uint16_t)deg);
    if (rc == ERR_OK)
        app_log_text("diag", "SERVO_OK");
    return rc;
}

static int diag_imu(void)
{
    /* 切全数据模式拿原始加速度/陀螺仪，辅助判断轴向；角度照常可读。 */
    (void)icm42688_set_mode(ICM42688_MODE_FULL);

    icm42688_data_t d;
    if (!icm42688_read(&d)) {
        app_log_text("diag_imu", "NODATA");
        return ERR_OK;
    }

    const float ang[3] = { d.yaw, d.pitch, d.roll };
    (void)app_log_f32("diag_imu", ang, 3u);
    const float acc[3] = { (float)d.raw_acc[0], (float)d.raw_acc[1], (float)d.raw_acc[2] };
    (void)app_log_f32("diag_acc", acc, 3u);
    const float gyr[3] = { (float)d.raw_gyro[0], (float)d.raw_gyro[1], (float)d.raw_gyro[2] };
    (void)app_log_f32("diag_gyro", gyr, 3u);
    return ERR_OK;
}

/* ------------------------------------------------------------------ */
/* 入口                                                                */
/* ------------------------------------------------------------------ */

int diag_handle_test(const char *args, size_t len)
{
    if (len == 0u)
        return ERR_INVAL;

    if (len >= 6u && memcmp(args, "motor", 5u) == 0 && args[5] == ' ')
        return diag_motor(args + 6, len - 6u);
    if (len >= 6u && memcmp(args, "servo", 5u) == 0 && args[5] == ' ')
        return diag_servo(args + 6, len - 6u);
    if (len == 3u && memcmp(args, "imu", 3u) == 0)
        return diag_imu();
    if (len == 4u && memcmp(args, "stop", 4u) == 0) {
        gm.cancel = true;
        app_log_text("diag", "STOP_REQ");
        return ERR_OK;
    }
    return ERR_INVAL;
}
