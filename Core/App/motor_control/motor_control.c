#include "motor_control.h"

#include "diag.h"
#include "encoders.h"
#include "log/app_log.h"
#include "motor_servo.h"
#include "motors.h"
#include "pid.h"
#include "storage.h"
#include "tim.h"

#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"

#include <math.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

/* ------------------------------------------------------------------ */
/* 机械参数：按实车测量值改                                            */
/* ------------------------------------------------------------------ */

#define WHEEL_D_M          0.047f   /* 轮子直径，米（含履带，实测 4.7 cm） */
#define TRACK_M            0.177f   /* 左右履带接地中心距，米（实测 17.7 cm） */
/* 输出轴转一圈的编码器计数：500 线 × 4 倍频 × 30 减速比 = 60000。 */
#define COUNTS_PER_REV     60000.0f

/* ------------------------------------------------------------------ */
/* 控制参数                                                            */
/* ------------------------------------------------------------------ */

#define CTRL_PERIOD_MS     10u      /* 控制周期，毫秒 */
#define CTRL_DT_S          0.010f
#define MOTOR_TASK_PRIORITY 5u
#define MOTOR_TASK_STACK_WORDS 512u

#define CMD_TIMEOUT_MS     300u     /* 超过该时间没有新指令就停车 */
#define MAX_V_MPS          1.0f     /* 线速度限幅 */
#define MAX_W_RPS          3.0f     /* 角速度限幅 */
#define MAX_RPM            400.0f   /* 单轮转速限幅 */
#define RPM_SLEW           1500.0f  /* 目标转速斜坡，rpm/s */

#define MEAS_ALPHA         0.4f     /* 转速测量一阶低通系数，越小越平滑、滞后越大 */

#define TRIM_LIMIT         400.0f   /* PID 补偿量限幅，PWM */
#define KICK_CYCLES        15u      /* 起步补偿持续多少个控制周期（15×10ms=150ms） */

/* 默认参数（Flash 里没有记录时使用）。 */
#define DEF_KP             3.0f
#define DEF_KI             12.0f
#define DEF_KD             0.0f
#define DEF_FF             3.0f
#define DEF_DEADBAND       80.0f

/* 参数合法范围：超出视为非法，拒绝写入并保护电机。 */
#define KP_MAX             20.0f
#define KI_MAX             200.0f
#define KD_MAX             1.0f
#define FF_MAX             10.0f
#define DEADBAND_MAX       300.0f

/* 日志频率：控制 100 Hz，50 Hz 日志即每 2 个周期打印一次。 */
#define LOG_HZ             50u
#define LOG_EVERY          (1000u / (CTRL_PERIOD_MS * LOG_HZ))

#define PI_F               3.14159265358979f

/* 参数记录版本：改结构体布局时要 +1。 */
#define PARAMS_VERSION     0x4D01u

/* 舵机：0~180° 映射到 0.5~2.5 ms，TIM4_CH1 已按 50 Hz 配置。
 * 上电先回到中位，避免直接甩到 0° 撞机械限位。 */
#define SERVO_INIT_DEG     90u
#define SERVO_MAX_DEG      180u

/* 需要停车后才执行的 Flash 操作请求。 */
enum {
    REQ_NONE = 0,
    REQ_LOAD = 1,
    REQ_SAVE = 2,
    REQ_DEFAULT = 3,
};

/* ------------------------------------------------------------------ */

/* 下标 = 命令里的 loop 参数：0 = 左轮，1 = 右轮。 */
enum {
    WHEEL_LEFT = 0,
    WHEEL_RIGHT = 1,
    WHEEL_COUNT = 2,
};

/* 单个轮子的参数。 */
typedef struct {
    float kp;
    float ki;
    float kd;
    float ff;          /* 前馈增益，PWM / rpm */
    float deadband;    /* 起步静摩擦补偿，PWM */
} wheel_params_t;

/* 按轮存放：params.wheel[WHEEL_LEFT] / params.wheel[WHEEL_RIGHT]。 */
typedef struct {
    wheel_params_t wheel[WHEEL_COUNT];
} motor_params_t;

typedef struct {
    motor_base_t *motor;
    encoder_t *enc;
    struct pid_controller pid;

    float target;     /* PID 目标（斜坡后的 rpm），绑定给 setpoint */
    float cmd;        /* 运动学算出的目标 rpm（斜坡前） */
    float meas;       /* 实测 rpm，绑定给 input */
    float trim;       /* PID 输出，绑定给 output */
    float duty;       /* 前馈 + 补偿后的最终 PWM，-1000..1000 */
    float ff;         /* 前馈增益，PWM / rpm */
    float deadband;   /* 起步静摩擦补偿，PWM */

    int32_t count;    /* 累计计数，仅用于日志/标定 */
    bool pid_on;      /* PID 是否处于自动模式 */
    uint8_t kick;     /* 起步静摩擦补偿剩余周期数 */
} wheel_t;

typedef struct {
    float v_mps;
    float w_rps;
    TickType_t tick;
} vel_cmd_t;

static motor_params_t params;
static wheel_t wheel_l;
static wheel_t wheel_r;
static motor_servo_t servo;

static QueueHandle_t cmd_queue;
static vel_cmd_t cmd;   /* 控制任务私有的最新指令快照 */

static volatile uint8_t req;      /* 通信任务写、控制任务清 */
static TickType_t req_tick;

/* ------------------------------------------------------------------ */
/* 参数                                                                */
/* ------------------------------------------------------------------ */

static bool in_range(float v, float lo, float hi)
{
    return isfinite(v) && v >= lo && v <= hi;
}

static bool params_valid(const motor_params_t *p)
{
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        const wheel_params_t *w = &p->wheel[i];
        if (!in_range(w->kp, 0.0f, KP_MAX) ||
            !in_range(w->ki, 0.0f, KI_MAX) ||
            !in_range(w->kd, 0.0f, KD_MAX) ||
            !in_range(w->ff, 0.0f, FF_MAX) ||
            !in_range(w->deadband, 0.0f, DEADBAND_MAX))
            return false;
    }
    return true;
}

static void params_defaults(void)
{
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        wheel_params_t *w = &params.wheel[i];
        w->kp = DEF_KP;
        w->ki = DEF_KI;
        w->kd = DEF_KD;
        w->ff = DEF_FF;
        w->deadband = DEF_DEADBAND;
    }
}

static wheel_t *wheel_of(uint8_t loop)
{
    return loop == WHEEL_RIGHT ? &wheel_r : &wheel_l;
}

static void wheel_apply(uint8_t loop)
{
    wheel_t *w = wheel_of(loop);
    const wheel_params_t *p = &params.wheel[loop];

    w->ff = p->ff;
    w->deadband = p->deadband;
    pid_tune(&w->pid, p->kp, p->ki, p->kd);
}

static void params_apply_all(void)
{
    wheel_apply(WHEEL_LEFT);
    wheel_apply(WHEEL_RIGHT);
}

/* 上电：先默认值，再尝试用 Flash 里的记录覆盖。 */
static void params_boot(void)
{
    motor_params_t tmp;

    params_defaults();

    if (storage_init() != ERR_OK) {
        app_log_text("param", "STORAGE_FAIL");
        return;
    }

    int rc = storage_load(PARAMS_VERSION, &tmp, sizeof(tmp));
    if (rc == ERR_OK && params_valid(&tmp)) {
        params = tmp;
        app_log_text("param", "LOADED");
    } else if (rc == STORAGE_NO_RECORD) {
        app_log_text("param", "DEFAULT");
    } else {
        app_log_text("param", "LOAD_FAIL");
    }
}

/* ------------------------------------------------------------------ */
/* 工具                                                                */
/* ------------------------------------------------------------------ */

static float clampf(float x, float lo, float hi)
{
    if (x < lo)
        return lo;
    if (x > hi)
        return hi;
    return x;
}

/* 解析 "a,b,c" 形式的固定个数浮点数；格式或数量不对返回 false。 */
static bool parse_floats(const char *args, size_t len, float *out, unsigned want)
{
    char buf[64];

    if (!args || len == 0u || len >= sizeof(buf) || want == 0u)
        return false;

    memcpy(buf, args, len);
    buf[len] = '\0';

    char *p = buf;
    for (unsigned i = 0; i < want; ++i) {
        char *end;
        float v = strtof(p, &end);
        if (end == p || !isfinite(v))
            return false;
        out[i] = v;
        p = end;
        if (i + 1u < want) {
            if (*p != ',')
                return false;
            ++p;
        } else if (*p != '\0') {
            return false;
        }
    }
    return true;
}

/* ------------------------------------------------------------------ */
/* 控制                                                                */
/* ------------------------------------------------------------------ */

static int wheel_setup(wheel_t *w, motor_base_t *motor, encoder_t *enc, uint8_t idx)
{
    memset(w, 0, sizeof(*w));
    w->motor = motor;
    w->enc = enc;

    const wheel_params_t *p = &params.wheel[idx];
    w->ff = p->ff;
    w->deadband = p->deadband;

    const pid_init_config_t cfg = {
        .input = &w->meas,
        .output = &w->trim,
        .setpoint = &w->target,
        .kp = p->kp,
        .ki = p->ki,
        .kd = p->kd,
        .min_output = -TRIM_LIMIT,
        .max_output = TRIM_LIMIT,
        .sample_time = CTRL_PERIOD_MS,
        .direction = E_PID_DIRECT,
        .form = E_PID_INCREMENTAL,
    };

    if (pid_init(&w->pid, &cfg) != ERR_OK)
        return ERR_STATE;

    /* pid_init 会进入自动模式；上电先停住，收到第一帧指令后再启用。 */
    pid_manual(&w->pid);
    w->pid_on = false;
    return ERR_OK;
}

/* 读编码器并换算成 rpm。 */
static void wheel_sample(wheel_t *w)
{
    int32_t prev = encoder_get_count(w->enc);

    if (encoder_update(w->enc) != ERR_OK)
        return;

    int32_t now = encoder_get_count(w->enc);
    float rpm = 60.0f * (float)(now - prev) / (COUNTS_PER_REV * CTRL_DT_S);

    w->meas += MEAS_ALPHA * (rpm - w->meas);
    /* 指数衰减会停在非规格化数上，日志里显示成 -1.4e-45；接近 0 时直接归零。 */
    if (fabsf(w->meas) < 0.01f)
        w->meas = 0.0f;
    w->count = now;
}

/* 斜坡 + PID + 前馈 + 起步补偿 + 输出。 */
static void wheel_run(wheel_t *w, float cmd_rpm)
{
    const float step = RPM_SLEW * CTRL_DT_S;

    w->cmd = clampf(cmd_rpm, -MAX_RPM, MAX_RPM);

    if (w->target < w->cmd)
        w->target = fminf(w->target + step, w->cmd);
    else
        w->target = fmaxf(w->target - step, w->cmd);

    /* 目标为 0：退出手动、清补偿量、刹车。 */
    if (fabsf(w->target) < 1.0f) {
        if (w->pid_on) {
            pid_manual(&w->pid);
            w->pid_on = false;
        }
        w->trim = 0.0f;
        w->duty = 0.0f;
        w->kick = 0u;
        motor_set_speed(w->motor, 0);
        return;
    }

    float duty;

    /* 起步：先开环给前馈 + 死区补偿，帮助突破静摩擦；这段时间不跑 PID，
     * 避免目标还在斜坡上升时积分被大误差灌满（windup）。 */
    if (!w->pid_on && w->kick == 0u) {
        pid_manual(&w->pid);
        w->kick = KICK_CYCLES;
    }

    if (!w->pid_on) {
        duty = w->ff * w->target + copysignf(w->deadband, w->cmd);
        if (--w->kick == 0u) {
            w->trim = 0.0f;
            pid_auto(&w->pid);
            w->pid_on = true;
        }
    } else {
        pid_compute(&w->pid);
        duty = w->ff * w->target + w->trim;
    }
    duty = clampf(duty, -1000.0f, 1000.0f);

    w->duty = duty;
    motor_set_speed(w->motor, (int32_t)lroundf(duty));
}

static void log_wheels(void)
{
    const float l[5] = {
        wheel_l.target, wheel_l.meas, wheel_l.trim, wheel_l.duty, (float)wheel_l.count,
    };
    const float r[5] = {
        wheel_r.target, wheel_r.meas, wheel_r.trim, wheel_r.duty, (float)wheel_r.count,
    };

    (void)app_log_f32("pid_l", l, 5u);
    (void)app_log_f32("pid_r", r, 5u);
}

static void log_params(void)
{
    const wheel_params_t *lp = &params.wheel[WHEEL_LEFT];
    const wheel_params_t *rp = &params.wheel[WHEEL_RIGHT];
    const float l[5] = { lp->kp, lp->ki, lp->kd, lp->ff, lp->deadband };
    const float r[5] = { rp->kp, rp->ki, rp->kd, rp->ff, rp->deadband };

    (void)app_log_f32("param_l", l, 5u);
    (void)app_log_f32("param_r", r, 5u);
}

static bool chassis_stopped(void)
{
    return fabsf(wheel_l.target) < 1.0f && fabsf(wheel_r.target) < 1.0f &&
           fabsf(wheel_l.meas) < 5.0f && fabsf(wheel_r.meas) < 5.0f;
}

/* Flash 读写几十毫秒：只在停车（或等待超时）后由控制任务执行，
 * 避免通信任务被卡住，也避免运动中丢控制。 */
static void service_request(TickType_t now)
{
    uint8_t r = req;

    if (r == REQ_NONE)
        return;
    if (!chassis_stopped() && (now - req_tick) < pdMS_TO_TICKS(2000u))
        return;

    req = REQ_NONE;

    if (r == REQ_LOAD) {
        motor_params_t tmp;
        int rc = storage_load(PARAMS_VERSION, &tmp, sizeof(tmp));
        if (rc == ERR_OK && params_valid(&tmp)) {
            params = tmp;
            params_apply_all();
            app_log_text("param", "LOADED");
        } else {
            app_log_text("param", "LOAD_FAIL");
        }
    } else if (r == REQ_SAVE) {
        int rc = storage_save(PARAMS_VERSION, &params, sizeof(params));
        app_log_text("param", rc == ERR_OK ? "SAVED" : "SAVE_FAIL");
    } else if (r == REQ_DEFAULT) {
        params_defaults();
        params_apply_all();
        app_log_text("param", "DEFAULT");
    }
}

/* ------------------------------------------------------------------ */
/* 任务                                                                */
/* ------------------------------------------------------------------ */

static void motor_control_task(void *argument)
{
    TickType_t last = xTaskGetTickCount();
    uint32_t divider = 0u;

    (void)argument;

    for (;;) {
        /* 硬件自检（diag）期间跳过正常闭环，让开环命令独占电机。 */
        if (diag_motor_active()) {
            diag_motor_tick();
            vTaskDelayUntil(&last, pdMS_TO_TICKS(CTRL_PERIOD_MS));
            continue;
        }

        vel_cmd_t latest;

        /* 指令用“覆盖写”队列，永远只保留最新一帧。 */
        while (xQueueReceive(cmd_queue, &latest, 0) == pdTRUE)
            cmd = latest;

        TickType_t now = xTaskGetTickCount();
        bool fresh = (now - cmd.tick) <= pdMS_TO_TICKS(CMD_TIMEOUT_MS);
        float v = fresh ? cmd.v_mps : 0.0f;
        float w = fresh ? cmd.w_rps : 0.0f;

        wheel_sample(&wheel_l);
        wheel_sample(&wheel_r);

        service_request(now);

        /* 差速运动学：v_l = v - w*B/2，v_r = v + w*B/2 */
        const float half = TRACK_M * 0.5f;
        const float rpm_per_mps = 60.0f / (PI_F * WHEEL_D_M);

        wheel_run(&wheel_l, (v - w * half) * rpm_per_mps);
        wheel_run(&wheel_r, (v + w * half) * rpm_per_mps);

        if (++divider >= LOG_EVERY) {
            divider = 0u;
            log_wheels();
        }

        vTaskDelayUntil(&last, pdMS_TO_TICKS(CTRL_PERIOD_MS));
    }
}

int motor_control_init(void)
{
    int rc;

    if (cmd_queue)
        return ERR_STATE;

    params_boot();

    rc = encoder_board_init();
    if (rc != ERR_OK)
        return rc;

    rc = motor_board_init();
    if (rc != ERR_OK)
        return rc;

    rc = wheel_setup(&wheel_l, motor_l, encoder_l, WHEEL_LEFT);
    if (rc != ERR_OK)
        return rc;

    rc = wheel_setup(&wheel_r, motor_r, encoder_r, WHEEL_RIGHT);
    if (rc != ERR_OK)
        return rc;

    rc = motor_servo_init(&servo, "servo", &htim4, TIM_CHANNEL_1);
    if (rc != ERR_OK)
        return rc;
    (void)motor_set_position(&servo.base, SERVO_INIT_DEG);

    cmd_queue = xQueueCreate(1u, sizeof(vel_cmd_t));
    if (!cmd_queue)
        return ERR_STATE;

    if (xTaskCreate(motor_control_task, "motor", MOTOR_TASK_STACK_WORDS, NULL,
                    MOTOR_TASK_PRIORITY, NULL) != pdPASS) {
        vQueueDelete(cmd_queue);
        cmd_queue = NULL;
        return ERR_STATE;
    }

    return ERR_OK;
}

int motor_control_handle_velocity(const uint8_t *payload, uint32_t len)
{
    if (!payload || len < 4u || !cmd_queue)
        return ERR_INVAL;

    int16_t v_mm_s = (int16_t)((uint16_t)payload[0] | ((uint16_t)payload[1] << 8));
    int16_t w_mrad_s = (int16_t)((uint16_t)payload[2] | ((uint16_t)payload[3] << 8));

    const vel_cmd_t latest = {
        .v_mps = clampf((float)v_mm_s / 1000.0f, -MAX_V_MPS, MAX_V_MPS),
        .w_rps = clampf((float)w_mrad_s / 1000.0f, -MAX_W_RPS, MAX_W_RPS),
        .tick = xTaskGetTickCount(),
    };

    return xQueueOverwrite(cmd_queue, &latest) == pdPASS ? ERR_OK : ERR_TIMEOUT;
}

int motor_control_servo_set(uint16_t deg)
{
    int rc = motor_set_position(&servo.base, (uint16_t)deg);
    if (rc == ERR_OK) {
        const uint32_t value = (uint32_t)deg;
        (void)app_log_u32("servo", &value, 1u);
    }
    return rc;
}

int motor_control_handle_servo(const uint8_t *payload, uint32_t len)
{
    if (!payload || len < 2u)
        return ERR_INVAL;

    int16_t deg = (int16_t)((uint16_t)payload[0] | ((uint16_t)payload[1] << 8));
    if (deg < 0)
        deg = 0;
    if (deg > (int16_t)SERVO_MAX_DEG)
        deg = (int16_t)SERVO_MAX_DEG;

    return motor_control_servo_set((uint16_t)deg);
}

int motor_control_handle_text(motor_text_cmd_t cmd_id, const char *args, size_t len)
{
    float v[4];

    switch (cmd_id) {
    case MOTOR_TEXT_PID: {
        if (!parse_floats(args, len, v, 4u))
            return ERR_INVAL;

        uint8_t loop = (v[0] == 0.0f) ? WHEEL_LEFT : WHEEL_RIGHT;
        if (v[0] != (float)loop ||
            !in_range(v[1], 0.0f, KP_MAX) ||
            !in_range(v[2], 0.0f, KI_MAX) ||
            !in_range(v[3], 0.0f, KD_MAX))
            return ERR_INVAL;

        params.wheel[loop].kp = v[1];
        params.wheel[loop].ki = v[2];
        params.wheel[loop].kd = v[3];
        wheel_apply(loop);
        app_log_text("param", "PID_OK");
        return ERR_OK;
    }

    case MOTOR_TEXT_FF: {
        if (!parse_floats(args, len, v, 3u))
            return ERR_INVAL;

        uint8_t loop = (v[0] == 0.0f) ? WHEEL_LEFT : WHEEL_RIGHT;
        if (v[0] != (float)loop ||
            !in_range(v[1], 0.0f, FF_MAX) ||
            !in_range(v[2], 0.0f, DEADBAND_MAX))
            return ERR_INVAL;

        params.wheel[loop].ff = v[1];
        params.wheel[loop].deadband = v[2];
        wheel_apply(loop);
        app_log_text("param", "FF_OK");
        return ERR_OK;
    }

    case MOTOR_TEXT_STORE: {
        if (!parse_floats(args, len, v, 1u))
            return ERR_INVAL;
        if (v[0] < 0.0f || v[0] > 2.0f || v[0] != (float)(int)v[0])
            return ERR_INVAL;

        req = (uint8_t)((int)v[0] + REQ_LOAD);   /* 0→LOAD 1→SAVE 2→DEFAULT */
        req_tick = xTaskGetTickCount();
        app_log_text("param", "REQ");
        return ERR_OK;
    }

    case MOTOR_TEXT_DUMP:
        if (len != 0u && !parse_floats(args, len, v, 1u))
            return ERR_INVAL;
        log_params();
        return ERR_OK;

    default:
        return ERR_INVAL;
    }
}
