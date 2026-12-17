#include "comm.h"

#include "uart_icm42688.h"
#include "n10_lidar.h"
#include "motor_control.h"
#include "log/app_log.h"
#include "log/host_protocol.h"
#include "uart_base.h"
#include "uart_protocol.h"
#include "uarts.h"

#include "FreeRTOS.h"
#include "task.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

/* ------------------------------------------------------------------ */
/* 文本命令行：<命令名>[:<参数>]\n                                      */
/* ------------------------------------------------------------------ */

#define COMM_LINE_MAX   64u
#define COMM_READ_MS    10u     /* 上位机口阻塞读取时间，决定指令最大延迟 */

/* 控制台二进制协议：统一帧 AA 55 DEV CMD LEN DATA CKSUM，校验用 CRC8。 */
#define COMM_DEVICE_ID  0x01u

/* 两个口分工：
 *   USART3：上位机二进制指令（0x01 速度、0x02 舵机）及二进制应答；
 *   USART1：调试控制台文本命令（pid/ff/store/dump/stat/imu/cal/help），
 *           文本回显和日志也都从这里出。 */
#define COMM_HOST_UART    uart3
#define COMM_CONSOLE_UART uart1

/* 本模块自己的任务参数（init 中创建）。 */
#ifndef COMM_TASK_STACK_WORDS
#define COMM_TASK_STACK_WORDS 384u
#endif
#ifndef COMM_TASK_PRIORITY
#define COMM_TASK_PRIORITY 4u
#endif

typedef int (*command_handler_t)(const char *args, size_t len);

typedef struct {
    const char *name;
    command_handler_t handler;
} command_entry_t;

static int comm_handle_stat(const char *args, size_t len);
static int comm_handle_help(const char *args, size_t len);
static int comm_handle_imu(const char *args, size_t len);
static int comm_handle_cal(const char *args, size_t len);
static int comm_handle_pid(const char *args, size_t len);
static int comm_handle_ff(const char *args, size_t len);
static int comm_handle_store(const char *args, size_t len);
static int comm_handle_dump(const char *args, size_t len);
static int comm_handle_head(const char *args, size_t len);
static int comm_handle_turn(const char *args, size_t len);
static int comm_handle_stop(const char *args, size_t len);
static int comm_handle_clear(const char *args, size_t len);
static int comm_handle_n10(const char *args, size_t len);
static int comm_handle_safe(const char *args, size_t len);
static void log_safety_snapshot(const n10_safety_output_t *so);

/* 以后加电机/舵机只需加一行表项和处理函数。 */
static const command_entry_t commands[] = {
    {"stat", comm_handle_stat},
    {"help", comm_handle_help},
    {"imu", comm_handle_imu},
    {"cal", comm_handle_cal},
    {"pid", comm_handle_pid},
    {"ff", comm_handle_ff},
    {"store", comm_handle_store},
    {"dump", comm_handle_dump},
    {"head", comm_handle_head},
    {"turn", comm_handle_turn},
    {"stop", comm_handle_stop},
    {"clear", comm_handle_clear},
    {"n10", comm_handle_n10},
    {"safe", comm_handle_safe},
};

/* ------------------------------------------------------------------ */
/* 二进制协议（统一底层协议 uart_protocol）：只在上位机口 USART3 上解析   */
/* ------------------------------------------------------------------ */

enum {
    COMM_PKT_VEL_CMD = HOST_CMD_VELOCITY,
    COMM_PKT_SERVO_CMD = HOST_CMD_SERVO,
    COMM_PKT_ESTOP = HOST_CMD_ESTOP,
    COMM_PKT_CLEAR_ESTOP = HOST_CMD_CLEAR_ESTOP,
    COMM_PKT_TELEMETRY_CFG = HOST_CMD_TELEMETRY_CFG,
    COMM_PKT_YAW_HOLD = HOST_CMD_YAW_HOLD,
    COMM_PKT_YAW_RELEASE = HOST_CMD_YAW_RELEASE,
    COMM_PKT_TURN = HOST_CMD_TURN,
    COMM_PKT_UNKNOWN = HOST_CMD_ERROR,
};

/* 控制台二进制协议实例：设备 ID 0x01，校验方式 CRC8。 */
static const uart_proto_config_t proto_config = {
    .device_id = COMM_DEVICE_ID,
    .checksum = UART_PROTO_CKSUM_CRC8,
};

static char line[COMM_LINE_MAX];
static size_t used;
static bool discard;

/* 上位机口只有二进制帧，不需要文本模式标志。 */
static uart_proto_t proto;
static TaskHandle_t s_comm_task;

/* 坏帧日志限速：最多每秒一条 ERR；被合并的次数在下次放行时报告。 */
static bool s_proto_logged;
static TickType_t s_proto_last_log_tick;
static uint32_t s_proto_error_total;
static uint32_t s_proto_error_suppressed;

static void log_proto_error(void)
{
    TickType_t now = xTaskGetTickCount();

    s_proto_error_total++;
    if (!s_proto_logged ||
        (now - s_proto_last_log_tick) >= pdMS_TO_TICKS(1000u)) {
        (void)app_log_text("proto", "ERR");
        if (s_proto_error_suppressed != 0u) {
            const uint32_t count = s_proto_error_suppressed;
            (void)app_log_u32("proto_suppressed", &count, 1u);
            s_proto_error_suppressed = 0u;
        }
        s_proto_logged = true;
        s_proto_last_log_tick = now;
    } else {
        s_proto_error_suppressed++;
    }
}

/* ------------------------------------------------------------------ */
/* 发送辅助：二进制帧经 BSP 异步发送队列（多发送者安全）                 */
/* ------------------------------------------------------------------ */

static void send_packet(uint8_t cmd, const uint8_t *payload, uint32_t len)
{
    uint8_t frame[UART_PROTO_MAX_FRAME];
    uint8_t dev = proto.dev_id;

    if (dev == 0u || dev == UART_PROTO_DEV_ID_BROADCAST)
        dev = COMM_DEVICE_ID;

    uint32_t size = uart_proto_pack_to(frame, sizeof(frame), dev,
                                       UART_PROTO_CKSUM_CRC8, cmd, payload, len);
    if (size)
        (void)uart_write_async(COMM_HOST_UART, frame, size);
}

static void handle_packet(uint8_t cmd, const uint8_t *payload, uint32_t len)
{
    bool handled = false;

    switch (cmd) {
    case COMM_PKT_VEL_CMD:
        /* 交给控制模块校验并投递；本层不阻塞、不碰硬件。 */
        handled = (motor_control_handle_velocity(payload, len) == ERR_OK);
        break;

    case COMM_PKT_SERVO_CMD:
        handled = (motor_control_handle_servo(payload, len) == ERR_OK);
        break;

    case COMM_PKT_ESTOP:
        handled = (len == 0u && motor_control_handle_estop() == ERR_OK);
        break;

    case COMM_PKT_CLEAR_ESTOP:
        handled = (len == 0u && motor_control_handle_clear_estop() == ERR_OK);
        break;

    case COMM_PKT_TELEMETRY_CFG:
        handled = (motor_control_handle_telemetry_config(payload, len) == ERR_OK);
        break;

    case COMM_PKT_YAW_HOLD:
        handled = (motor_control_handle_yaw_hold(payload, len) == ERR_OK);
        break;

    case COMM_PKT_YAW_RELEASE:
        handled = (len == 0u && motor_control_handle_yaw_release() == ERR_OK);
        break;

    case COMM_PKT_TURN:
        handled = (motor_control_handle_yaw_turn(payload, len) == ERR_OK);
        break;

    default:
        break;
    }

    if (!handled) {
        uint8_t bad = cmd;
        send_packet(COMM_PKT_UNKNOWN, &bad, 1u);
    }
}

/* ------------------------------------------------------------------ */
/* 文本命令处理函数（只做参数校验/转发，重活交给各模块自己的任务）       */
/* ------------------------------------------------------------------ */

static int comm_handle_stat(const char *args, size_t len)
{
    static const char *const tags[3] = { "uart1", "uart3", "uart10" };
    uart_base_t *const ports[3] = {
        COMM_CONSOLE_UART, COMM_HOST_UART, uart10,
    };

    (void)args;
    if (len)
        return ERR_INVAL;

    for (unsigned i = 0; i < 3u; ++i) {
        uart_stats_t st;
        int rc = uart_get_stats(ports[i], &st);
        if (rc != ERR_OK)
            return rc;

        const uint32_t values[8] = {
            st.rx_bytes, st.rx_errors, st.rx_dropped,
            st.tx_bytes, st.tx_queued, st.tx_dropped,
            st.tx_timeouts, st.tx_errors,
        };
        (void)app_log_u32(tags[i], values, 8u);
    }

    {
        const uint32_t values[3] = {
            icm42688_frame_count(),
            icm42688_error_count(),
            icm42688_stack_free_words(),
        };
        (void)app_log_u32("imu_stats", values, 3u);
    }

    {
        n10_lidar_status_t n10;
        if (n10_lidar_get_status(&n10) == ERR_OK) {
            const uint32_t values[6] = {
                n10.valid ? 1u : 0u, n10.age_ms,
                n10.frames_ok, n10.checksum_errors, n10.format_errors,
                n10_lidar_stack_free_words(),
            };
            (void)app_log_u32("n10_stats", values, 6u);
        }
    }

    {
        app_log_stats_t log_st;
        if (app_log_get_stats(&log_st) == ERR_OK) {
            const uint32_t values[4] = {
                log_st.enqueued, log_st.dropped,
                log_st.format_errors, log_st.send_errors,
            };
            (void)app_log_u32("log_stats", values, 4u);
        }
    }

    {
        motor_control_health_t health;
        if (motor_control_get_health(&health) == ERR_OK) {
            const uint32_t values[8] = {
                health.control_cycles, health.overruns, health.ctrl_max_late_ms,
                health.estop_count, health.telemetry_sequence, health.telemetry_tx_drops,
                health.estop_latched, health.watchdog_enabled,
            };
            (void)app_log_u32("ctrl_stats", values, 8u);
            const uint32_t cause = health.reset_cause;
            (void)app_log_u32("reset_cause", &cause, 1u);
            const uint32_t stack[4] = {
                health.stack_free_words,
                app_log_stack_free_words(),
                (uint32_t)uxTaskGetStackHighWaterMark(s_comm_task),
                icm42688_stack_free_words(),
            };
            (void)app_log_u32("task_stack", stack, 4u);
            const uint32_t heap[2] = {
                (uint32_t)xPortGetFreeHeapSize(),
                (uint32_t)xPortGetMinimumEverFreeHeapSize(),
            };
            (void)app_log_u32("heap_stats", heap, 2u);
        }
    }

    {
        n10_safety_output_t so;
        if (motor_control_get_safety(&so) == ERR_OK)
            log_safety_snapshot(&so);
    }

    {
        const uint32_t values[2] = {
            s_proto_error_total, s_proto_error_suppressed,
        };
        (void)app_log_u32("proto_stats", values, 2u);
    }
    return ERR_OK;
}

static int comm_handle_help(const char *args, size_t len)
{
    (void)args;
    if (len)
        return ERR_INVAL;

    app_log_text("help", "stat imu cal n10 dump help stop clear");
    app_log_text("help", "pid:<0|1>,<kp>,<ki>,<kd> ff:<0|1>,<kff>,<db>");
    app_log_text("help", "store:<0 load|1 save|2 default>");
    app_log_text("help", "head:<kp>,<ki>,<wmax>[,<kd>]  heading RAM tune (DIRECT only)");
    app_log_text("help", "turn:<ccw_cdeg>  firmware in-place turn from standstill (0x07 releases)");
    app_log_text("help", "bin:01=vel 02=servo 03=estop 04=clear 05=hz 06=yawhold 07=yawrel 08=turn");
    app_log_text("help", "text: USART1   bin+telem: USART3");
    app_log_text("help", "n10[:stat|start|stop]  USART10 230400 8N1");
    app_log_text("help", "safe[:stat|scan|yaw:<cdeg>|mirror:<0|1>]  N10 collision safety");
    return ERR_OK;
}

/* 调试用：打印 601 模块最近一帧姿态角；数据由 icm42688 任务持续更新。 */
static int comm_handle_imu(const char *args, size_t len)
{
    icm42688_data_t data;

    (void)args;
    if (len)
        return ERR_INVAL;

    if (!icm42688_read(&data)) {
        app_log_text("imu", "NODATA");
        return ERR_OK;
    }

    const float angles[3] = { data.yaw, data.pitch, data.roll };
    app_log_f32("imu", angles, 3u);
    return ERR_OK;
}

/* 手动触发 601 的 0x10 静止校准（调用时模块必须保持静止）。 */
static int comm_handle_cal(const char *args, size_t len)
{
    (void)args;
    if (len)
        return ERR_INVAL;

    int rc = icm42688_calibrate();
    app_log_text("cal", rc == ERR_OK ? "OK" : "FAIL");
    return rc;
}

/* 底盘参数：只做解析和转发，改参数/PID 由电机模块负责。 */
static int comm_handle_pid(const char *args, size_t len)
{
    return motor_control_handle_text(MOTOR_TEXT_PID, args, len);
}

static int comm_handle_ff(const char *args, size_t len)
{
    return motor_control_handle_text(MOTOR_TEXT_FF, args, len);
}

static int comm_handle_store(const char *args, size_t len)
{
    return motor_control_handle_text(MOTOR_TEXT_STORE, args, len);
}

static int comm_handle_dump(const char *args, size_t len)
{
    return motor_control_handle_text(MOTOR_TEXT_DUMP, args, len);
}

static int comm_handle_head(const char *args, size_t len)
{
    return motor_control_handle_text(MOTOR_TEXT_HEADING, args, len);
}

static int comm_handle_turn(const char *args, size_t len)
{
    return motor_control_handle_text(MOTOR_TEXT_TURN, args, len);
}

static int comm_handle_stop(const char *args, size_t len)
{
    (void)args;
    if (len != 0u)
        return ERR_INVAL;
    return motor_control_handle_estop();
}

static int comm_handle_clear(const char *args, size_t len)
{
    (void)args;
    if (len != 0u)
        return ERR_INVAL;
    return motor_control_handle_clear_estop();
}

/* ------------------------------------------------------------------ */
/* N10 激光雷达（USART1 文本诊断）                                       */
/* ------------------------------------------------------------------ */

static void n10_log_status(const n10_lidar_status_t *status)
{
    const uint32_t values[6] = {
        status->valid ? 1u : 0u, status->age_ms,
        status->frames_ok, status->checksum_errors, status->format_errors,
        n10_lidar_stack_free_words(),
    };
    (void)app_log_u32("n10_stats", values, 6u);
}

static int comm_handle_n10(const char *args, size_t len)
{
    n10_lidar_status_t status;

    if (len == 0u) {
        int rc = n10_lidar_get_status(&status);
        if (rc != ERR_OK) {
            return rc;
        }
        n10_log_status(&status);

        n10_lidar_data_t data;
        if (n10_lidar_read(&data)) {
            uint32_t min_dist = 0u;
            uint32_t min_index = 0u;
            uint32_t min_intensity = 0u;

            /* 只用于诊断摘要：跳过 0xFFFF 无效点和 0 距离。 */
            for (uint32_t i = 0u; i < N10_POINTS_PER_FRAME; ++i) {
                uint32_t d = data.frame.points[i].distance_mm;
                if (d == 0u || d == N10_INVALID_DISTANCE_MM) {
                    continue;
                }
                if (min_dist == 0u || d < min_dist) {
                    min_dist = d;
                    min_index = i;
                    min_intensity = data.frame.points[i].intensity;
                }
            }

            const uint32_t frame[7] = {
                data.frame.speed_us,
                data.frame.start_angle_cdeg,
                data.frame.end_angle_cdeg,
                n10_frame_scan_hz_x100(&data.frame),
                min_dist, min_index, min_intensity,
            };
            (void)app_log_u32("n10_frame", frame, 7u);
        } else {
            (void)app_log_text("n10_frame", "NODATA");
        }
        return ERR_OK;
    }

    if (len == 4u && memcmp(args, "stat", 4u) == 0) {
        int rc = n10_lidar_get_status(&status);
        if (rc == ERR_OK) {
            n10_log_status(&status);
        }
        return rc;
    }
    if (len == 3u && memcmp(args, "raw", 3u) == 0) {
        /* 诊断：把最近一帧原样打印成 5 行（每行 ≤8 个值），供主机采样分析
         * 0 距离/0xFFFF/强度等真实点云特性。不参与控制。 */
        n10_lidar_data_t data;
        if (!n10_lidar_read(&data)) {
            (void)app_log_text("n10_raw", "NODATA");
            return ERR_OK;
        }
        const uint32_t hdr[4] = {
            data.sequence, data.frame.start_angle_cdeg,
            data.frame.end_angle_cdeg, data.frame.speed_us,
        };
        (void)app_log_u32("n10_raw_hdr", hdr, 4u);
        for (unsigned half = 0u; half < 2u; ++half) {
            uint32_t d[8];
            uint32_t inten[8];
            for (unsigned j = 0u; j < 8u; ++j) {
                const n10_point_t *p = &data.frame.points[half * 8u + j];
                d[j] = p->distance_mm;
                inten[j] = p->intensity;
            }
            (void)app_log_u32(half == 0u ? "n10_raw_d0" : "n10_raw_d1", d, 8u);
            (void)app_log_u32(half == 0u ? "n10_raw_i0" : "n10_raw_i1", inten, 8u);
        }
        return ERR_OK;
    }
    if (len == 5u && memcmp(args, "start", 5u) == 0) {
        return n10_lidar_request_motor(true);
    }
    if (len == 4u && memcmp(args, "stop", 4u) == 0) {
        return n10_lidar_request_motor(false);
    }
    return ERR_INVAL;
}

/* ------------------------------------------------------------------ */
/* N10 碰撞安全层（USART1 文本诊断/标定）                                */
/* ------------------------------------------------------------------ */

static uint32_t comm_now_ms(void)
{
    return (uint32_t)(((uint64_t)xTaskGetTickCount() * 1000u) /
                      (uint32_t)configTICK_RATE_HZ);
}

static void log_safety_snapshot(const n10_safety_output_t *so)
{
    const uint32_t values[8] = {
        (uint32_t)so->state, (uint32_t)so->reason,
        (uint32_t)so->coverage_pct, (uint32_t)so->fresh_sectors,
        (uint32_t)so->nearest_mm, (uint32_t)so->front_mm,
        (uint32_t)so->frame_age_ms, (uint32_t)so->latch_count,
    };
    (void)app_log_u32("safe_stats", values, 8u);
    const uint32_t detail[4] = {
        (uint32_t)so->max_latency_ms, so->last_stop_age_ms,
        so->last_stop_ms, (uint32_t)(int32_t)so->nearest_angle_cdeg,
    };
    (void)app_log_u32("safe_detail", detail, 4u);
}

static void log_safety_orientation(const n10_safety_config_t *cfg)
{
    const uint32_t values[6] = {
        (uint32_t)(int32_t)cfg->yaw_offset_cdeg, (uint32_t)cfg->sensor_ccw,
        cfg->body_length_mm, cfg->body_width_mm, cfg->stop_margin_mm,
        cfg->max_range_mm,
    };
    (void)app_log_u32("safe_orient", values, 6u);
}

static bool parse_long_arg(const char *args, size_t len, long *out)
{
    char buf[24];
    char *end = NULL;
    long value;

    if (!args || len == 0u || len >= sizeof(buf) || !out)
        return false;
    memcpy(buf, args, len);
    buf[len] = '\0';
    value = strtol(buf, &end, 10);
    if (end == buf || *end != '\0')
        return false;
    *out = value;
    return true;
}

static int comm_handle_safe(const char *args, size_t len)
{
    n10_safety_config_t cfg;
    n10_safety_output_t so;

    if (len == 0u || (len == 4u && memcmp(args, "stat", 4u) == 0)) {
        int rc = motor_control_get_safety(&so);
        if (rc != ERR_OK)
            return rc;
        log_safety_snapshot(&so);
        if (n10_lidar_safety_get_config(&cfg) == ERR_OK)
            log_safety_orientation(&cfg);
        return ERR_OK;
    }

    if (len == 4u && memcmp(args, "scan", 4u) == 0) {
        uint16_t bins[N10_SAFETY_SCAN_BINS];
        uint32_t values[N10_SAFETY_SCAN_BINS];
        int rc = n10_lidar_safety_scan(bins, comm_now_ms(), 500u);
        if (rc != ERR_OK)
            return rc;
        for (unsigned i = 0u; i < N10_SAFETY_SCAN_BINS; ++i)
            values[i] = bins[i];
        (void)app_log_u32("safe_scan0", values, 6u);
        (void)app_log_u32("safe_scan1", values + 6u, 6u);
        return ERR_OK;
    }

    if (len > 4u && memcmp(args, "yaw:", 4u) == 0) {
        long yaw;
        if (!parse_long_arg(args + 4u, len - 4u, &yaw) ||
            yaw < -18000 || yaw > 18000)
            return ERR_INVAL;
        if (n10_lidar_safety_get_config(&cfg) != ERR_OK)
            return ERR_STATE;
        if (n10_lidar_safety_set_orientation((int16_t)yaw, cfg.sensor_ccw,
                                             comm_now_ms()) != ERR_OK)
            return ERR_STATE;
        (void)n10_lidar_safety_get_config(&cfg);
        log_safety_orientation(&cfg);
        return ERR_OK;
    }

    if (len > 7u && memcmp(args, "mirror:", 7u) == 0) {
        long mirror;
        if (!parse_long_arg(args + 7u, len - 7u, &mirror) ||
            (mirror != 0 && mirror != 1))
            return ERR_INVAL;
        if (n10_lidar_safety_get_config(&cfg) != ERR_OK)
            return ERR_STATE;
        if (n10_lidar_safety_set_orientation(cfg.yaw_offset_cdeg, (uint8_t)mirror,
                                             comm_now_ms()) != ERR_OK)
            return ERR_STATE;
        (void)n10_lidar_safety_get_config(&cfg);
        log_safety_orientation(&cfg);
        return ERR_OK;
    }

    return ERR_INVAL;
}

/* ------------------------------------------------------------------ */
/* 文本分发                                                             */
/* ------------------------------------------------------------------ */

static void dispatch_line(void)
{
    if (discard || used == 0u)
        return;

    size_t length = used;

    /* 去掉行尾的 CR/LF 以及空白。 */
    while (length > 0u &&
           (line[length - 1u] == '\r' || line[length - 1u] == ' ' ||
            line[length - 1u] == '\t'))
        --length;
    if (length == 0u)
        return;

    /* 找到第一个 ':'（没有冒号则整行都是命令名，参数长度为 0）。 */
    size_t name_len = length;
    const char *args = line + length;
    size_t args_len = 0u;
    for (size_t i = 0; i < length; ++i) {
        if (line[i] == ':') {
            name_len = i;
            args = line + i + 1u;
            args_len = length - i - 1u;
            break;
        }
    }

    for (size_t c = 0; c < sizeof(commands) / sizeof(commands[0]); ++c) {
        size_t cmd_len = strlen(commands[c].name);
        if (cmd_len == name_len && memcmp(line, commands[c].name, cmd_len) == 0) {
            int rc = commands[c].handler(args, args_len);
            if (rc != ERR_OK)
                app_log_text("console", "ERR");
            return;
        }
    }

    app_log_text("console", "UNKNOWN");
}

/* ------------------------------------------------------------------ */
/* 字节流解析：文本行 / 二进制帧二选一，按字节自动切换                   */
/* ------------------------------------------------------------------ */

/* 上位机口：交给 uart_protocol 状态机；非法帧由它自己重新同步。 */
static void host_feed(uint8_t byte)
{
    uart_proto_status_t status = uart_proto_push(&proto, byte);

    if (status == UART_PROTO_PACKET) {
        handle_packet(proto.cmd, proto.payload, proto.len);
    } else if (status < 0) {
        log_proto_error();
    }
}

/* 调试口：拼以 \n 结尾的文本行。 */
static void console_feed(uint8_t byte)
{
    if (byte == '\n') {
        dispatch_line();
        used = 0u;
        discard = false;
    } else if (byte != '\r') {
        if (used < sizeof(line)) {
            line[used++] = (char)byte;
        } else {
            discard = true; /* 超长行整行丢弃，等下一个换行重新同步 */
        }
    }
}

/* ------------------------------------------------------------------ */
/* 对外接口                                                             */
/* ------------------------------------------------------------------ */

int comm_init(void)
{
    int rc;

    /* 缓冲模式：BSP 内部环形缓冲 + uart_read()。 */
    rc = uart_rx_start(COMM_HOST_UART, NULL, NULL);
    if (rc != ERR_OK)
        return rc;

    rc = uart_rx_start(COMM_CONSOLE_UART, NULL, NULL);
    if (rc != ERR_OK)
        return rc;

    uart_proto_init(&proto, &proto_config);

    /* 通信任务由本模块自己创建。 */
    if (xTaskCreate(comm_run, "comm", COMM_TASK_STACK_WORDS, NULL,
                    COMM_TASK_PRIORITY, &s_comm_task) != pdPASS)
        return ERR_STATE;

    return ERR_OK;
}

void comm_run(void *argument)
{
    uint8_t chunk[32];

    (void)argument;

    for (;;) {
        /* 上位机口用短阻塞读，保证 50 Hz 指令的延迟可控。 */
        int n = uart_read(COMM_HOST_UART, chunk, sizeof(chunk), COMM_READ_MS);
        if (n > 0) {
            for (int i = 0; i < n; ++i)
                host_feed(chunk[i]);
        } else if (n < 0) {
            app_log_text("comm", "HOST_RXERR");
        }

        /* 调试口按轮询读，不额外阻塞控制节奏。 */
        n = uart_read(COMM_CONSOLE_UART, chunk, sizeof(chunk), 0);
        if (n > 0) {
            for (int i = 0; i < n; ++i)
                console_feed(chunk[i]);
        } else if (n < 0) {
            app_log_text("comm", "CON_RXERR");
        }
    }
}
