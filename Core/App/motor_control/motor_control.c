#include "motor_control.h"

#include "encoders.h"
#include "heading_control.h"
#include "log/app_log.h"
#include "log/host_protocol.h"
#include "motor_servo.h"
#include "motors.h"
#include "n10_lidar.h"
#include "pid.h"
#include "storage.h"
#include "tim.h"
#include "uart_protocol.h"
#include "uarts.h"
#include "watchdog.h"
#include "uart_icm42688.h"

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
#define RPM_PER_MPS        (60.0f / (PI_F * WHEEL_D_M))

/*
 * 600 mm/s 地面整定（2026-12-18）：主机阶跃 0->600 mm/s 时，等速双轮目标
 * 无法消除两履带起步牵引差；把线速度上升包络限制为 0.75 m/s^2 后，起步
 * 偏航冲量显著降低且 duty 峰值远离饱和。只限制"向目标加速"的一侧；松令、
 * 减速和换向命令立即生效，不拖慢刹车。直接模式和航向保持都使用该包络。
 */
#define CMD_V_RISE_MPS2    0.75f

/*
 * 航向保持的停车收尾：零速后先做 heading_braking 主动制动；车真正停稳后，
 * 若仍有停车残余偏航，就在原地用同一个 100 Hz 航向环做小幅回中。进入/退出
 * 用不同门限形成滞回，避免在 0.01° 量化噪声上反复启停；超时则放弃修角。
 */
#define HEADING_TRIM_ENTER_DEG    0.25f
#define HEADING_TRIM_EXIT_DEG     0.08f
#define HEADING_TRIM_TIMEOUT_MS   2500u

/* 正式原地转向动作（0x08 / 文本 turn:）：到带内并连续驻留后自动 DONE；
 * 超时或 IMU 故障为 FAILED；两种终态都清速度、回 mode0 并保持结果标志。 */
#define HEADING_TURN_DONE_BAND_DEG    0.5f
#define HEADING_TURN_DONE_DWELL_MS    600u
#define HEADING_TURN_TIMEOUT_MS       12000u
#define HEADING_TURN_KD_RAD_S_PER_DEG_S 0.004f  /* original in-place damping; mode1 keeps .012 */
#define HEADING_TURN_W_MAX_RAD_S         1.00f   /* after coupling repair: 90deg was 3.68s to band at .80 */

/* 参数记录版本：改结构体布局时要 +1。 */
#define PARAMS_VERSION     0x4D01u

/* 舵机：0~180° 映射到 0.5~2.5 ms，TIM4_CH1 已按 50 Hz 配置。
 * 上电先回到中位，避免直接甩到 0° 撞机械限位。 */
#define SERVO_INIT_DEG     90u
#define SERVO_MAX_DEG      180u

/* 指令队列深度。速度和舵机走普通队列，急停/解除走独立队列，避免被速度流挤掉。 */
#define CMD_QUEUE_DEPTH       8u
#define URGENT_QUEUE_DEPTH    8u

/* 控制周期迟到超过该值（tick）记一次 overrun；1 tick 的调度抖动属正常。 */
#define CTRL_OVERRUN_TICKS    2

/* 解除急停时判定"静止"的实测轮速门限（rpm，低通后的绝对值）。 */
#define ESTOP_CLEAR_MAX_RPM   5.0f

/* WDG 名义超时。仅在控制任务每个周期喂一次；任何卡死都将停止喂狗。 */
#define WATCHDOG_TIMEOUT_MS   2000u

/* 遥测里的 IMU 有效门限；超过它即使驱动 valid 未及时清也判无效。 */
#define TELEMETRY_IMU_MAX_AGE_MS 1000u

/* 航向外环默认增益/包络在 heading_control.h。
 * 601 实测约 104 Hz（stat frame_count 差值），失效门限收紧到 80 ms。 */
#define HEADING_IMU_MAX_AGE_MS 80u
/* 601 yaw：车头左转(CCW)时 yaw 数值减小，因此 CCW 转角 = -(Δyaw)。 */
#define HEADING_CCW_SIGN (-1.0f)

/* 需要停车后才执行的 Flash 操作请求。 */
enum {
    REQ_NONE = 0,
    REQ_LOAD = 1,
    REQ_SAVE = 2,
    REQ_DEFAULT = 3,
};

typedef struct {
    float v_mps;
    float w_rps;
    TickType_t tick;
} vel_cmd_t;

typedef enum {
    MOTOR_CMD_VELOCITY = 1,
    MOTOR_CMD_SERVO,
    MOTOR_CMD_PID,
    MOTOR_CMD_FF,
    MOTOR_CMD_STORE,
    MOTOR_CMD_DUMP,
    MOTOR_CMD_TELEMETRY,
    MOTOR_CMD_YAW_HOLD,
    MOTOR_CMD_YAW_RELEASE,
    MOTOR_CMD_HEADING_TUNE,
    MOTOR_CMD_YAW_TURN,
} motor_cmd_kind_t;

typedef struct {
    motor_cmd_kind_t kind;
    union {
        vel_cmd_t vel;
        int16_t servo_deg;
        struct {
            uint8_t loop;
            float value[4];
        } tune;
        float store_value;
        uint8_t telemetry_hz;
        int16_t yaw_delta_cdeg;
    } u;
} motor_cmd_t;

typedef enum {
    MOTOR_URGENT_ESTOP = 1,
    MOTOR_URGENT_CLEAR,
} motor_urgent_kind_t;

typedef struct {
    motor_urgent_kind_t kind;
} motor_urgent_t;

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

static motor_params_t params;
static wheel_t wheel_l;
static wheel_t wheel_r;
static motor_servo_t servo;

static QueueHandle_t cmd_queue;
static QueueHandle_t urgent_queue;
static TaskHandle_t motor_task_handle;
static vel_cmd_t cmd;   /* 控制任务私有的最新指令快照 */
static bool cmd_received; /* 本次上电/解除后是否真的收到过上位机速度帧 */

/* 以下状态全部由 motor 任务独占写；get_health() 在临界区里只读拷贝。 */
static bool estop_latched;
static bool watchdog_running;
static uint8_t pending_store = REQ_NONE;
static TickType_t pending_store_tick;
static uint8_t telemetry_hz = HOST_TELEMETRY_HZ_DEFAULT;
static bool telemetry_started;
static TickType_t telemetry_last_tick;
static uint32_t telemetry_sequence;
static uint32_t telemetry_tx_drops;
static uint32_t control_cycles;
static uint32_t overruns;
static uint32_t ctrl_max_late_ticks;
static uint32_t estop_entries;
static uint32_t reset_cause;

/* 航向保持状态：仅 motor 任务写；0=直接模式 1=航向保持 2=IMU故障。 */
static uint8_t heading_mode;
static float heading_ref_yaw_deg;      /* 使能瞬间的原始 yaw */
static float heading_target_ccw_deg;   /* 相对基准期望的CCW转角逐度 */
static heading_config_t heading_cfg;   /* 仅 motor 任务写；RAM 调参不落 Flash */
static heading_state_t heading_state;  /* 仅 motor 任务写；get 不到，遥测快照会带出 */
static float v_track_mps;              /* 加速包络后的线速度指令（有符号） */
static bool heading_braking;            /* 航向保持收到零速后的主动制动阶段 */
static float heading_brake_base_mps;    /* 制动阶段的合成基础速度（有符号） */
static bool heading_trimming;           /* 停车后原地回中（仅 mode1 零速） */
static uint32_t heading_trim_ticks;     /* 回中持续时间，100 Hz tick 计数 */
static bool heading_trim_completed;      /* 本次停车只回中一次，不在阈值附近反复起停 */
static bool heading_has_driven;          /* 本次mode1是否真正下发过非零线速度；禁止使能前预转 */
static uint32_t heading_turn_ticks;      /* mode3 本次动作已运行 tick */
static uint32_t heading_turn_in_band;    /* mode3 连续在 DONE 带内 tick */
static bool turn_done_latched;           /* flags.TURN_DONE，直到下一次转向 */
static bool turn_failed_latched;         /* flags.TURN_FAILED，直到下一次转向 */

/* N10 碰撞安全层状态（仅 motor 任务写；get_safety 临界区拷贝）。 */
static n10_safety_output_t safety_snapshot;
static uint8_t safety_state_cache = N10_SAFETY_INIT;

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

/* 软件急停专用：不经过斜坡/PID，直接清空状态并让 TB6612 输出零占空比刹车。 */
static void wheel_force_stop(wheel_t *w)
{
    pid_manual(&w->pid);
    w->pid_on = false;
    w->cmd = 0.0f;
    w->target = 0.0f;
    w->trim = 0.0f;
    w->duty = 0.0f;
    w->kick = 0u;
    (void)motor_set_speed(w->motor, 0);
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

    const float h[4] = {
        heading_cfg.kp_rad_s_per_deg, heading_cfg.ki_rad_s_per_deg_s,
        heading_cfg.w_max_rad_s, heading_cfg.kd_rad_s_per_deg_s,
    };
    (void)app_log_f32("head_param", h, 4u);
}

static bool chassis_stopped(void)
{
    return fabsf(wheel_l.target) < 1.0f && fabsf(wheel_r.target) < 1.0f &&
           fabsf(wheel_l.meas) < 5.0f && fabsf(wheel_r.meas) < 5.0f;
}

/* 通信任务投递命令；队列已存在后只由 motor 任务消费。 */
static int submit_command(const motor_cmd_t *command)
{
    if (!command || !cmd_queue)
        return ERR_STATE;
    return xQueueSend(cmd_queue, command, 0) == pdTRUE ? ERR_OK : ERR_TIMEOUT;
}

static uint32_t ticks_to_ms(TickType_t ticks)
{
    return (uint32_t)(((uint64_t)ticks * 1000u) / (uint32_t)configTICK_RATE_HZ);
}

static float wrap_deg_180(float angle)
{
    while (angle > 180.0f)
        angle -= 360.0f;
    while (angle <= -180.0f)
        angle += 360.0f;
    return angle;
}

/* 航向环只接受最近250 ms内实际更新的601姿态。 */
static bool heading_read_fresh_imu(TickType_t now, icm42688_data_t *imu)
{
    if (!imu || !icm42688_read(imu))
        return false;
    uint32_t age = (uint32_t)(ticks_to_ms(now) - imu->timestamp_ms);
    return age <= HEADING_IMU_MAX_AGE_MS;
}

static void heading_invalidate_velocity(TickType_t now)
{
    cmd.v_mps = 0.0f;
    cmd.w_rps = 0.0f;
    cmd.tick = now - (TickType_t)pdMS_TO_TICKS(CMD_TIMEOUT_MS + 1u);
    cmd_received = false;
}

static void motion_envelope_reset(void)
{
    v_track_mps = 0.0f;
    heading_braking = false;
    heading_brake_base_mps = 0.0f;
    heading_trimming = false;
    heading_trim_ticks = 0u;
    heading_trim_completed = false;
    heading_has_driven = false;
}

static void heading_enter_fault(void)
{
    if (heading_mode == HOST_MODE_YAW_TURN) {
        turn_failed_latched = true;
        turn_done_latched = false;
    }
    heading_mode = HOST_MODE_YAW_FAULT;
    heading_state_reset(&heading_state);
    heading_target_ccw_deg = 0.0f;
    motion_envelope_reset();
}

static void heading_apply_hold(TickType_t now, float delta_ccw_deg)
{
    icm42688_data_t imu;

    if (!heading_read_fresh_imu(now, &imu)) {
        heading_enter_fault();
        heading_invalidate_velocity(now);
        (void)app_log_text("yawhold", "FAULT_NO_IMU");
        return;
    }

    heading_ref_yaw_deg = imu.yaw;
    heading_target_ccw_deg = delta_ccw_deg;
    heading_state_reset(&heading_state);
    heading_mode = HOST_MODE_YAW_HOLD;
    heading_invalidate_velocity(now);
    motion_envelope_reset();
    turn_done_latched = false;
    turn_failed_latched = false;
    const float log_values[2] = {delta_ccw_deg, imu.yaw};
    (void)app_log_f32("yawhold", log_values, 2u);
}

/*
 * Firmware-local in-place turn (experimental): same heading controller as
 * 0x06 but with v=0 and a synthetic v used ONLY to obtain the full w envelope.
 * The wheel targets then become (-w*half, +w*half) and N10 still evaluates the
 * real rotation command.  Must be entered from standstill; 0x07 releases.
 */
static void heading_apply_turn(TickType_t now, float delta_ccw_deg)
{
    icm42688_data_t imu;

    if (!heading_read_fresh_imu(now, &imu)) {
        heading_enter_fault();
        heading_invalidate_velocity(now);
        (void)app_log_text("yawturn", "FAULT_NO_IMU");
        return;
    }

    heading_ref_yaw_deg = imu.yaw;
    heading_target_ccw_deg = delta_ccw_deg;
    heading_state_reset(&heading_state);
    heading_mode = HOST_MODE_YAW_TURN;
    heading_invalidate_velocity(now);
    motion_envelope_reset();
    heading_turn_ticks = 0u;
    heading_turn_in_band = 0u;
    turn_done_latched = false;
    turn_failed_latched = false;
    const float log_values[2] = {delta_ccw_deg, imu.yaw};
    (void)app_log_f32("yawturn", log_values, 2u);
}

static void heading_apply_release(TickType_t now)
{
    heading_mode = HOST_MODE_DIRECT;
    heading_state_reset(&heading_state);
    heading_target_ccw_deg = 0.0f;
    heading_invalidate_velocity(now);
    motion_envelope_reset();
    (void)app_log_text("yawhold", "RELEASED");
}

static void apply_estop(TickType_t now)
{
    /* 先让硬件输出归零，再做日志/计数。 */
    heading_mode = HOST_MODE_DIRECT;
    heading_state_reset(&heading_state);
    heading_target_ccw_deg = 0.0f;
    heading_invalidate_velocity(now);
    motion_envelope_reset();
    wheel_force_stop(&wheel_l);
    wheel_force_stop(&wheel_r);

    if (!estop_latched) {
        estop_latched = true;
        estop_entries++;
        (void)app_log_text("estop", "LATCHED");
    }
}

static void measured_motion(float *v_mps, float *w_rps)
{
    const float vl = wheel_l.meas * PI_F * WHEEL_D_M / 60.0f;
    const float vr = wheel_r.meas * PI_F * WHEEL_D_M / 60.0f;

    if (v_mps)
        *v_mps = (vl + vr) * 0.5f;
    if (w_rps)
        *w_rps = (vr - vl) / TRACK_M;
}

static void apply_clear(TickType_t now)
{
    motor_cmd_t discarded;
    const bool estop_active = estop_latched;
    const bool safety_active = (safety_state_cache == N10_SAFETY_RISK_LATCHED ||
                                safety_state_cache == N10_SAFETY_FAULT_LATCHED);

    if (!estop_active && !safety_active) {
        (void)app_log_text("estop", "ALREADY_CLEAR");
        return;
    }
    if (!chassis_stopped()) {
        (void)app_log_text("estop", "CLEAR_REJECT");
        return;
    }

    /*
     * 安全层锁存：只有传感器重新健康、覆盖完整且车已静止时才接受解除。
     * 解除成功不会恢复旧速度；下面统一清空队列并要求上位机重新发 0x01。
     */
    if (safety_active) {
        n10_safety_motion_t motion = { 0.0f, 0.0f, 0.0f, 0.0f };
        n10_safety_output_t so;
        int rc;

        measured_motion(&motion.v_meas_mps, &motion.w_meas_rps);
        rc = n10_lidar_safety_step(ticks_to_ms(now), &motion, true, &so);
        if (rc == ERR_OK)
            safety_snapshot = so;
        if (rc != ERR_OK || so.state != N10_SAFETY_READY) {
            (void)app_log_text("estop", "CLEAR_REJECT");
            return;
        }
        safety_state_cache = so.state;
    }

    /*
     * 解除时丢弃此前积压的运动/配置命令。新速度必须在解除生效之后重新发送，
     * 这样急停前的指令绝不会在解除后“复活”。
     */
    while (xQueueReceive(cmd_queue, &discarded, 0) == pdTRUE) {
    }
    heading_invalidate_velocity(now);
    motion_envelope_reset();
    if (estop_active)
        estop_latched = false;
    (void)app_log_text("estop", "CLEARED");
}

static void process_urgent_commands(TickType_t now)
{
    motor_urgent_t urgent;

    while (xQueueReceive(urgent_queue, &urgent, 0) == pdTRUE) {
        if (urgent.kind == MOTOR_URGENT_ESTOP)
            apply_estop(now);
        else if (urgent.kind == MOTOR_URGENT_CLEAR)
            apply_clear(now);
    }
}

static void apply_pid_command(const motor_cmd_t *command)
{
    uint8_t loop = command->u.tune.loop;
    params.wheel[loop].kp = command->u.tune.value[0];
    params.wheel[loop].ki = command->u.tune.value[1];
    params.wheel[loop].kd = command->u.tune.value[2];
    wheel_apply(loop);
    (void)app_log_text("param", "PID_OK");
}

static void apply_ff_command(const motor_cmd_t *command)
{
    uint8_t loop = command->u.tune.loop;
    params.wheel[loop].ff = command->u.tune.value[0];
    params.wheel[loop].deadband = command->u.tune.value[1];
    wheel_apply(loop);
    (void)app_log_text("param", "FF_OK");
}

static void process_motor_commands(TickType_t now)
{
    motor_cmd_t command;

    while (xQueueReceive(cmd_queue, &command, 0) == pdTRUE) {
        switch (command.kind) {
        case MOTOR_CMD_VELOCITY:
            /* 急停/安全层锁存/安全层未就绪/航向IMU故障期间不接收新速度。 */
            if (!estop_latched && safety_state_cache == N10_SAFETY_READY &&
                heading_mode != HOST_MODE_YAW_FAULT) {
                cmd = command.u.vel;
                cmd_received = true;
            }
            break;

        case MOTOR_CMD_SERVO:
            if (!estop_latched) {
                int rc = motor_set_position(&servo.base, (uint16_t)command.u.servo_deg);
                if (rc == ERR_OK) {
                    const uint32_t value = (uint32_t)command.u.servo_deg;
                    (void)app_log_u32("servo", &value, 1u);
                }
            }
            break;

        case MOTOR_CMD_PID:
            apply_pid_command(&command);
            break;

        case MOTOR_CMD_FF:
            apply_ff_command(&command);
            break;

        case MOTOR_CMD_STORE:
            pending_store = (uint8_t)((int)command.u.store_value + REQ_LOAD);
            pending_store_tick = now;
            (void)app_log_text("param", "REQ");
            break;

        case MOTOR_CMD_DUMP:
            log_params();
            break;

        case MOTOR_CMD_TELEMETRY:
            telemetry_hz = command.u.telemetry_hz;
            telemetry_started = false;
            break;

        case MOTOR_CMD_YAW_HOLD:
            if (!estop_latched && safety_state_cache == N10_SAFETY_READY)
                heading_apply_hold(now, (float)command.u.yaw_delta_cdeg / 100.0f);
            break;

        case MOTOR_CMD_YAW_TURN:
            turn_done_latched = false;
            turn_failed_latched = false;
            if (!estop_latched && safety_state_cache == N10_SAFETY_READY &&
                chassis_stopped())
                heading_apply_turn(now, (float)command.u.yaw_delta_cdeg / 100.0f);
            else
                (void)app_log_text("yawturn", "REJECT");
            break;

        case MOTOR_CMD_YAW_RELEASE:
            if (!estop_latched)
                heading_apply_release(now);
            break;

        case MOTOR_CMD_HEADING_TUNE:
            /* RAM 调参：只允许 DIRECT 模式，静止时才改外环增益；不落 Flash。 */
            if (heading_mode == HOST_MODE_DIRECT && !estop_latched &&
                chassis_stopped()) {
                heading_cfg.kp_rad_s_per_deg = command.u.tune.value[0];
                heading_cfg.ki_rad_s_per_deg_s = command.u.tune.value[1];
                heading_cfg.w_max_rad_s = command.u.tune.value[2];
                heading_cfg.kd_rad_s_per_deg_s = command.u.tune.value[3];
                log_params();
                (void)app_log_text("param", "HEAD_OK");
            } else {
                (void)app_log_text("param", "HEAD_REJECT");
            }
            break;

        default:
            break;
        }
    }
}

/* Flash 读写几十毫秒：只在停车（或等待超时）后由控制任务执行，
 * 避免通信任务被卡住，也避免运动中丢控制。 */
static void service_store_request(TickType_t now)
{
    uint8_t r = pending_store;

    if (r == REQ_NONE)
        return;
    if (!chassis_stopped() &&
        (now - pending_store_tick) < pdMS_TO_TICKS(2000u))
        return;

    pending_store = REQ_NONE;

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

static int16_t clamp_i16(float value)
{
    if (value > 32767.0f)
        return 32767;
    if (value < -32768.0f)
        return -32768;
    return (int16_t)lroundf(value);
}

static void telemetry_service(TickType_t now, float v, float w, bool fresh)
{
    static uint8_t frame[UART_PROTO_MAX_FRAME];
    uint8_t payload[HOST_TELEMETRY_PAYLOAD_SIZE];
    uint16_t flags = 0u;
    icm42688_data_t imu;
    bool imu_valid;
    uint16_t imu_age_ms = 0xFFFFu;
    uint32_t period_ticks;

    if (telemetry_hz == 0u || !uart3)
        return;

    period_ticks = pdMS_TO_TICKS(1000u / telemetry_hz);
    if (period_ticks == 0u)
        period_ticks = 1u;
    if (telemetry_started && (TickType_t)(now - telemetry_last_tick) < period_ticks)
        return;
    telemetry_started = true;
    telemetry_last_tick = now;

    memset(&imu, 0, sizeof(imu));
    imu_valid = icm42688_read(&imu);
    uint32_t uptime_ms = ticks_to_ms(now);

    if (imu_valid) {
        uint32_t age = (uint32_t)(uptime_ms - imu.timestamp_ms);
        if (age <= TELEMETRY_IMU_MAX_AGE_MS) {
            flags |= HOST_FLAG_IMU_VALID;
            imu_age_ms = (uint16_t)age;
        } else {
            imu_valid = false;
        }
    }

    if (estop_latched)
        flags |= HOST_FLAG_ESTOP_LATCHED;
    if (fresh && !estop_latched)
        flags |= HOST_FLAG_CMD_FRESH;
    if (watchdog_running)
        flags |= HOST_FLAG_WATCHDOG_ENABLED;
    if (watchdog_reset_caused_by_iwdg(reset_cause))
        flags |= HOST_FLAG_RESET_WATCHDOG;
    if (wheel_l.pid_on)
        flags |= HOST_FLAG_LEFT_PID_ON;
    if (wheel_r.pid_on)
        flags |= HOST_FLAG_RIGHT_PID_ON;
    if (heading_mode == HOST_MODE_YAW_HOLD)
        flags |= HOST_FLAG_YAW_HOLD;
    else if (heading_mode == HOST_MODE_YAW_FAULT)
        flags |= HOST_FLAG_YAW_FAULT;
    if (heading_braking)
        flags |= HOST_FLAG_HEADING_BRAKING;
    if (heading_trimming)
        flags |= HOST_FLAG_HEADING_TRIMMING;
    if (turn_done_latched)
        flags |= HOST_FLAG_TURN_DONE;
    if (turn_failed_latched)
        flags |= HOST_FLAG_TURN_FAILED;

    const float vl_mps = wheel_l.meas * PI_F * WHEEL_D_M / 60.0f;
    const float vr_mps = wheel_r.meas * PI_F * WHEEL_D_M / 60.0f;
    const host_telemetry_t status = {
        .version = HOST_TELEMETRY_VERSION,
        .flags = flags,
        .mode = heading_mode,
        .sequence = telemetry_sequence,
        .uptime_ms = uptime_ms,
        .estop_count = estop_entries,
        .ctrl_overruns = overruns,
        .ctrl_max_late_ms = (uint16_t)(ctrl_max_late_ticks > 0xFFFFu
                                           ? 0xFFFFu
                                           : ctrl_max_late_ticks),
        .telemetry_hz = telemetry_hz,
        .cmd_v_mm_s = clamp_i16(v * 1000.0f),
        .cmd_w_mrad_s = clamp_i16(w * 1000.0f),
        .meas_v_mm_s = clamp_i16((vl_mps + vr_mps) * 0.5f * 1000.0f),
        .meas_w_mrad_s = clamp_i16((vr_mps - vl_mps) / TRACK_M * 1000.0f),
        .meas_rpm_left = wheel_l.meas,
        .meas_rpm_right = wheel_r.meas,
        .target_rpm_left = clamp_i16(wheel_l.target),
        .target_rpm_right = clamp_i16(wheel_r.target),
        .duty_left = clamp_i16(wheel_l.duty),
        .duty_right = clamp_i16(wheel_r.duty),
        .yaw_deg = imu_valid ? imu.yaw : 0.0f,
        .imu_age_ms = imu_age_ms,
        .telemetry_drops = (uint16_t)(telemetry_tx_drops > 0xFFFFu
                                          ? 0xFFFFu
                                          : telemetry_tx_drops),
        .yaw_target_cdeg = clamp_i16(heading_target_ccw_deg * 100.0f),
        .yaw_error_cdeg = clamp_i16(heading_state.error_deg * 100.0f),
        .yaw_cmd_mrad_s = (heading_mode == HOST_MODE_YAW_HOLD ||
                           heading_mode == HOST_MODE_YAW_TURN)
                              ? clamp_i16(w * 1000.0f)
                              : 0,
        .reserved = 0u,
        .safety_state = safety_snapshot.state,
        .safety_coverage_pct = safety_snapshot.coverage_pct,
        .safety_fresh_sectors = safety_snapshot.fresh_sectors,
        .safety_flags = (safety_snapshot.state == N10_SAFETY_RISK_LATCHED ||
                         safety_snapshot.state == N10_SAFETY_FAULT_LATCHED)
                            ? 1u
                            : 0u,
        .safety_reason = safety_snapshot.reason,
        .safety_nearest_mm = safety_snapshot.nearest_mm,
        .safety_nearest_angle_cdeg = safety_snapshot.nearest_angle_cdeg,
        .safety_front_mm = safety_snapshot.front_mm,
        .safety_frame_age_ms = safety_snapshot.frame_age_ms,
        .safety_latch_count = safety_snapshot.latch_count,
        .safety_max_latency_ms = safety_snapshot.max_latency_ms,
        .safety_last_brake_ms = safety_snapshot.last_stop_ms,
        .safety_last_brake_age_ms = (uint16_t)(safety_snapshot.last_stop_age_ms > 0xFFFFu
                                                   ? 0xFFFFu
                                                   : safety_snapshot.last_stop_age_ms),
        .heading_i_mrad_s = clamp_i16(heading_state.integral_rad_s * 1000.0f),
        .heading_w_limit_mrad_s = clamp_i16(heading_state.w_limit_rad_s * 1000.0f),
    };

    size_t payload_len = host_telemetry_pack(payload, sizeof(payload), &status);
    if (payload_len != HOST_TELEMETRY_PAYLOAD_SIZE) {
        telemetry_tx_drops++;
    } else {
        uint32_t size = uart_proto_pack_to(frame, sizeof(frame), HOST_DEVICE_ID,
                                           UART_PROTO_CKSUM_CRC8, HOST_CMD_TELEMETRY,
                                           payload, (uint32_t)payload_len);
        if (size == 0u || uart_write_async(uart3, frame, size) < 0)
            telemetry_tx_drops++;
    }
    telemetry_sequence++;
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
        TickType_t now = xTaskGetTickCount();
        int32_t late_ticks = (int32_t)(now - last);

        control_cycles++;
        if (late_ticks > 0 && (uint32_t)late_ticks > ctrl_max_late_ticks)
            ctrl_max_late_ticks = (uint32_t)late_ticks;
        if (late_ticks >= CTRL_OVERRUN_TICKS)
            overruns++;

        /* 急停/解除优先于普通命令；解除会清空尚未执行的运动命令。 */
        process_urgent_commands(now);
        process_motor_commands(now);

        bool fresh = !estop_latched && cmd_received &&
                     (now - cmd.tick) <= pdMS_TO_TICKS(CMD_TIMEOUT_MS);
        float v = fresh ? cmd.v_mps : 0.0f;
        float w = fresh ? cmd.w_rps : 0.0f;

        if (heading_mode == HOST_MODE_YAW_HOLD) {
            icm42688_data_t imu;
            if (!heading_read_fresh_imu(now, &imu)) {
                heading_enter_fault();
                heading_invalidate_velocity(now);
                fresh = false;
                v = 0.0f;
                w = 0.0f;
                (void)app_log_text("yawhold", "IMU_LOST");
            } else {
                const float turned_ccw = HEADING_CCW_SIGN *
                    wrap_deg_180(imu.yaw - heading_ref_yaw_deg);
                const float error = wrap_deg_180(heading_target_ccw_deg - turned_ccw);
                const float rise_step = CMD_V_RISE_MPS2 * CTRL_DT_S;
                const float target_v = fresh ? cmd.v_mps : 0.0f;

                if (fabsf(target_v) >= 0.0001f) {
                    /* 有新的非零主机速度：结束（或取消）制动，按 0.75 m/s^2
                     * 包络向目标加速。减速/换向立即交给原有轮目标斜坡。 */
                    heading_braking = false;
                    heading_brake_base_mps = 0.0f;
                    heading_trimming = false;
                    heading_trim_ticks = 0u;
                    heading_trim_completed = false;
                    heading_has_driven = true;
                    if (target_v * v_track_mps < 0.0f)
                        v_track_mps = 0.0f;
                    if (fabsf(target_v) <= fabsf(v_track_mps)) {
                        v_track_mps = target_v;
                    } else {
                        v_track_mps += copysignf(fminf(rise_step, fabsf(target_v) - fabsf(v_track_mps)),
                                                 target_v);
                    }
                    v = v_track_mps;
                    /* F1-F4 在 heading_control.c：可行 w 包络、按 w_lim 的条件积分、
                     * 无速度授权清积分、只在新 IMU 帧按时间戳 dt 更新。 */
                    w = heading_update(&heading_state, &heading_cfg, true, fabsf(v), error,
                                       imu.timestamp_ms);
                } else {
                    /* 主机给零（或超时）后不立刻丢航向：先把当前轮目标均值
                     * 作为合成基础速度，按原 RPM_SLEW 同步下降；期间仍用 IMU
                     * 误差产生差速，主动补偿两履带制动不一致造成的停车偏航。
                     * 只续航向保持；0x07/急停/安全锁存/IMU故障立即退出。 */
                    if (!heading_braking && v_track_mps != 0.0f) {
                        const float avg_rpm = 0.5f * (fabsf(wheel_l.target) + fabsf(wheel_r.target));
                        const float base = avg_rpm / RPM_PER_MPS;
                        if (base >= 0.02f) {
                            heading_brake_base_mps = copysignf(base, v_track_mps);
                            heading_braking = true;
                        }
                    }
                    v_track_mps = 0.0f;
                    if (heading_braking && fabsf(heading_brake_base_mps) >= 0.02f) {
                        const float dec_step = (RPM_SLEW / RPM_PER_MPS) * CTRL_DT_S;
                        v = heading_brake_base_mps;
                        w = heading_update(&heading_state, &heading_cfg, true, fabsf(v), error,
                                           imu.timestamp_ms);
                        if (fabsf(heading_brake_base_mps) <= dec_step)
                            heading_brake_base_mps = 0.0f;
                        else
                            heading_brake_base_mps -= copysignf(dec_step, heading_brake_base_mps);
                    } else {
                        heading_braking = false;
                        heading_brake_base_mps = 0.0f;
                        v = 0.0f;
                        const float abs_error = fabsf(error);

                        /* 制动包络结束后轮子仍会因惯性滑行一小段；必须等
                         * 编码器也确认停稳，才在原地把残余偏航修回目标。 */
                        if (!heading_trimming && !heading_trim_completed && heading_has_driven &&
                            chassis_stopped() &&
                            abs_error > HEADING_TRIM_ENTER_DEG) {
                            heading_trimming = true;
                            heading_trim_ticks = 0u;
                        }
                        if (heading_trimming) {
                            if (abs_error <= HEADING_TRIM_EXIT_DEG ||
                                heading_trim_ticks >= (HEADING_TRIM_TIMEOUT_MS / CTRL_PERIOD_MS)) {
                                heading_trimming = false;
                                heading_trim_ticks = 0u;
                                heading_trim_completed = true;
                                w = heading_update(&heading_state, &heading_cfg, fresh, 0.0f, error,
                                                   imu.timestamp_ms);
                            } else {
                                const float v_authority = heading_cfg.w_max_rad_s * TRACK_M * 0.5f +
                                                         heading_cfg.v_inner_min_mps + 0.001f;
                                w = heading_update(&heading_state, &heading_cfg, true, v_authority,
                                                   error, imu.timestamp_ms);
                                heading_trim_ticks++;
                                v = 0.0f;
                            }
                        } else {
                            w = heading_update(&heading_state, &heading_cfg, fresh, 0.0f, error,
                                               imu.timestamp_ms);
                        }
                    }
                }
            }
        } else if (heading_mode == HOST_MODE_YAW_TURN) {
            icm42688_data_t imu;
            if (!heading_read_fresh_imu(now, &imu)) {
                heading_enter_fault();
                heading_invalidate_velocity(now);
                fresh = false;
                v = 0.0f;
                w = 0.0f;
                (void)app_log_text("yawturn", "IMU_LOST");
            } else {
                const float turned_ccw = HEADING_CCW_SIGN *
                    wrap_deg_180(imu.yaw - heading_ref_yaw_deg);
                const float error = wrap_deg_180(heading_target_ccw_deg - turned_ccw);
                /* Synthetic v only to open the F1 envelope to w_max: the
                 * actual v used for wheel mixing below is forced to zero. */
                heading_config_t turn_cfg = heading_cfg;
                turn_cfg.kd_rad_s_per_deg_s = HEADING_TURN_KD_RAD_S_PER_DEG_S;
                turn_cfg.w_max_rad_s = HEADING_TURN_W_MAX_RAD_S;
                const float v_authority = turn_cfg.w_max_rad_s * TRACK_M * 0.5f +
                                         turn_cfg.v_inner_min_mps + 0.001f;
                heading_turn_ticks++;
                if (fabsf(error) <= HEADING_TURN_DONE_BAND_DEG)
                    heading_turn_in_band++;
                else
                    heading_turn_in_band = 0u;

                if (heading_turn_in_band >= (HEADING_TURN_DONE_DWELL_MS / CTRL_PERIOD_MS)) {
                    turn_done_latched = true;
                    turn_failed_latched = false;
                    heading_mode = HOST_MODE_DIRECT;
                    heading_state_reset(&heading_state);
                    heading_target_ccw_deg = 0.0f;
                    heading_invalidate_velocity(now);
                    motion_envelope_reset();
                    fresh = false;
                    v = 0.0f;
                    w = 0.0f;
                    (void)app_log_text("yawturn", "DONE");
                } else if (heading_turn_ticks >= (HEADING_TURN_TIMEOUT_MS / CTRL_PERIOD_MS)) {
                    turn_done_latched = false;
                    turn_failed_latched = true;
                    heading_mode = HOST_MODE_DIRECT;
                    heading_state_reset(&heading_state);
                    heading_target_ccw_deg = 0.0f;
                    heading_invalidate_velocity(now);
                    motion_envelope_reset();
                    fresh = false;
                    v = 0.0f;
                    w = 0.0f;
                    (void)app_log_text("yawturn", "TIMEOUT");
                } else {
                    w = heading_update(&heading_state, &turn_cfg, true, v_authority,
                                       error, imu.timestamp_ms);
                    v = 0.0f;
                }
            }
        } else if (heading_mode == HOST_MODE_DIRECT) {
            /* 直接模式的线速度加速包络；w 仍由 0x01 原样直通。 */
            const float rise_step = CMD_V_RISE_MPS2 * CTRL_DT_S;
            const float target_v = fresh ? cmd.v_mps : 0.0f;
            if (target_v * v_track_mps < 0.0f)
                v_track_mps = 0.0f;
            if (fabsf(target_v) <= fabsf(v_track_mps)) {
                v_track_mps = target_v;
            } else {
                v_track_mps += copysignf(fminf(rise_step, fabsf(target_v) - fabsf(v_track_mps)),
                                         target_v);
            }
            v = v_track_mps;
        }

        wheel_sample(&wheel_l);
        wheel_sample(&wheel_r);

        /*
         * N10 碰撞安全层：每个控制周期用最新的扇区图 + 本周期实际运动需求
         * （含航向外环输出）和编码器实测速度做碰撞预测。RISK/FAULT 一经成立
         * 立即绕过斜坡强制刹车并锁存；INIT（未取得完整覆盖）也禁止运动。
         */
        {
            n10_safety_motion_t motion = { 0.0f, 0.0f, 0.0f, 0.0f };
            n10_safety_output_t so;
            int rc;

            motion.v_cmd_mps = v;
            motion.w_cmd_rps = w;
            measured_motion(&motion.v_meas_mps, &motion.w_meas_rps);
            rc = n10_lidar_safety_step(ticks_to_ms(now), &motion, false, &so);
            if (rc != ERR_OK) {
                /* 安全模块不可用按故障锁存处理（fail-safe）。 */
                memset(&so, 0, sizeof(so));
                so.state = N10_SAFETY_FAULT_LATCHED;
                so.reason = N10_SAFETY_REASON_NO_DATA;
                so.force_stop = true;
                so.nearest_mm = 0xFFFFu;
                so.front_mm = 0xFFFFu;
                so.frame_age_ms = 0xFFFFu;
                so.last_stop_ms = ticks_to_ms(now);
                so.last_stop_age_ms = 0u;
            }
            safety_snapshot = so;

            if (so.force_stop) {
                if (safety_state_cache != so.state) {
                    const uint32_t code = (uint32_t)so.reason;
                    (void)app_log_text("safe", so.state == N10_SAFETY_RISK_LATCHED
                                                  ? "RISK_LATCHED"
                                                  : "FAULT_LATCHED");
                    (void)app_log_u32("safe_reason", &code, 1u);
                }
                safety_state_cache = so.state;
                heading_mode = HOST_MODE_DIRECT;
                heading_state_reset(&heading_state);
                heading_target_ccw_deg = 0.0f;
                heading_invalidate_velocity(now);
                motion_envelope_reset();
                fresh = false;
                v = 0.0f;
                w = 0.0f;
                wheel_force_stop(&wheel_l);
                wheel_force_stop(&wheel_r);
            } else {
                safety_state_cache = so.state;
                if (so.state != N10_SAFETY_READY &&
                    (fresh || v != 0.0f || w != 0.0f)) {
                    heading_invalidate_velocity(now);
                    motion_envelope_reset();
                    fresh = false;
                    v = 0.0f;
                    w = 0.0f;
                }
            }
        }

        service_store_request(now);

        /* 差速运动学：v_l = v - w*B/2，v_r = v + w*B/2 */
        const float half = TRACK_M * 0.5f;
        const float rpm_per_mps = 60.0f / (PI_F * WHEEL_D_M);

        wheel_run(&wheel_l, (v - w * half) * rpm_per_mps);
        wheel_run(&wheel_r, (v + w * half) * rpm_per_mps);

        if (++divider >= LOG_EVERY) {
            divider = 0u;
            log_wheels();
        }

        telemetry_service(now, v, w, fresh);
        watchdog_feed();
        vTaskDelayUntil(&last, pdMS_TO_TICKS(CTRL_PERIOD_MS));
    }
}

int motor_control_init(void)
{
    int rc;

    if (cmd_queue)
        return ERR_STATE;

    reset_cause = watchdog_capture_reset_cause();
    heading_config_defaults(&heading_cfg);
    heading_state_reset(&heading_state);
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

    cmd_queue = xQueueCreate(CMD_QUEUE_DEPTH, sizeof(motor_cmd_t));
    urgent_queue = xQueueCreate(URGENT_QUEUE_DEPTH, sizeof(motor_urgent_t));
    if (!cmd_queue || !urgent_queue) {
        if (cmd_queue)
            vQueueDelete(cmd_queue);
        if (urgent_queue)
            vQueueDelete(urgent_queue);
        cmd_queue = NULL;
        urgent_queue = NULL;
        return ERR_STATE;
    }

    if (xTaskCreate(motor_control_task, "motor", MOTOR_TASK_STACK_WORDS, NULL,
                    MOTOR_TASK_PRIORITY, &motor_task_handle) != pdPASS) {
        vQueueDelete(cmd_queue);
        vQueueDelete(urgent_queue);
        cmd_queue = NULL;
        urgent_queue = NULL;
        return ERR_STATE;
    }

    /* 任务创建成功后、调度器启动前启动看门狗。之后只有 motor 任务喂狗。 */
    rc = watchdog_init(WATCHDOG_TIMEOUT_MS);
    if (rc != ERR_OK)
        return rc;
    watchdog_running = watchdog_is_enabled();

    return ERR_OK;
}

int motor_control_handle_velocity(const uint8_t *payload, uint32_t len)
{
    if (!payload || len != 4u)
        return ERR_INVAL;

    int16_t v_mm_s = (int16_t)((uint16_t)payload[0] | ((uint16_t)payload[1] << 8));
    int16_t w_mrad_s = (int16_t)((uint16_t)payload[2] | ((uint16_t)payload[3] << 8));

    motor_cmd_t command = { .kind = MOTOR_CMD_VELOCITY };
    command.u.vel = (vel_cmd_t) {
        .v_mps = clampf((float)v_mm_s / 1000.0f, -MAX_V_MPS, MAX_V_MPS),
        .w_rps = clampf((float)w_mrad_s / 1000.0f, -MAX_W_RPS, MAX_W_RPS),
        .tick = xTaskGetTickCount(),
    };
    return submit_command(&command);
}

int motor_control_handle_servo(const uint8_t *payload, uint32_t len)
{
    if (!payload || len != 2u)
        return ERR_INVAL;

    int16_t deg = (int16_t)((uint16_t)payload[0] | ((uint16_t)payload[1] << 8));
    if (deg < 0)
        deg = 0;
    if (deg > (int16_t)SERVO_MAX_DEG)
        deg = (int16_t)SERVO_MAX_DEG;

    motor_cmd_t command = { .kind = MOTOR_CMD_SERVO };
    command.u.servo_deg = deg;
    return submit_command(&command);
}

int motor_control_handle_estop(void)
{
    if (!urgent_queue)
        return ERR_STATE;
    const motor_urgent_t urgent = { .kind = MOTOR_URGENT_ESTOP };
    return xQueueSend(urgent_queue, &urgent, 0) == pdTRUE ? ERR_OK : ERR_TIMEOUT;
}

int motor_control_handle_clear_estop(void)
{
    if (!urgent_queue)
        return ERR_STATE;
    const motor_urgent_t urgent = { .kind = MOTOR_URGENT_CLEAR };
    return xQueueSend(urgent_queue, &urgent, 0) == pdTRUE ? ERR_OK : ERR_TIMEOUT;
}

int motor_control_handle_telemetry_config(const uint8_t *payload, uint32_t len)
{
    if (!payload || len != 1u || payload[0] > HOST_TELEMETRY_HZ_MAX)
        return ERR_INVAL;

    motor_cmd_t command = { .kind = MOTOR_CMD_TELEMETRY };
    command.u.telemetry_hz = payload[0];
    return submit_command(&command);
}

int motor_control_handle_yaw_hold(const uint8_t *payload, uint32_t len)
{
    if (!payload || len != 2u)
        return ERR_INVAL;
    int16_t delta_cdeg = (int16_t)((uint16_t)payload[0] |
                                   ((uint16_t)payload[1] << 8));
    if (delta_cdeg < -18000 || delta_cdeg > 18000)
        return ERR_INVAL;

    motor_cmd_t command = { .kind = MOTOR_CMD_YAW_HOLD };
    command.u.yaw_delta_cdeg = delta_cdeg;
    return submit_command(&command);
}

int motor_control_handle_yaw_release(void)
{
    const motor_cmd_t command = { .kind = MOTOR_CMD_YAW_RELEASE };
    return submit_command(&command);
}

int motor_control_handle_yaw_turn(const uint8_t *payload, uint32_t len)
{
    if (!payload || len != 2u)
        return ERR_INVAL;
    int16_t delta_cdeg = (int16_t)((uint16_t)payload[0] |
                                   ((uint16_t)payload[1] << 8));
    if (delta_cdeg < -18000 || delta_cdeg > 18000)
        return ERR_INVAL;

    motor_cmd_t command = { .kind = MOTOR_CMD_YAW_TURN };
    command.u.yaw_delta_cdeg = delta_cdeg;
    return submit_command(&command);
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

        motor_cmd_t command = { .kind = MOTOR_CMD_PID };
        command.u.tune.loop = loop;
        command.u.tune.value[0] = v[1];
        command.u.tune.value[1] = v[2];
        command.u.tune.value[2] = v[3];
        return submit_command(&command);
    }

    case MOTOR_TEXT_FF: {
        if (!parse_floats(args, len, v, 3u))
            return ERR_INVAL;

        uint8_t loop = (v[0] == 0.0f) ? WHEEL_LEFT : WHEEL_RIGHT;
        if (v[0] != (float)loop ||
            !in_range(v[1], 0.0f, FF_MAX) ||
            !in_range(v[2], 0.0f, DEADBAND_MAX))
            return ERR_INVAL;

        motor_cmd_t command = { .kind = MOTOR_CMD_FF };
        command.u.tune.loop = loop;
        command.u.tune.value[0] = v[1];
        command.u.tune.value[1] = v[2];
        return submit_command(&command);
    }

    case MOTOR_TEXT_STORE: {
        if (!parse_floats(args, len, v, 1u))
            return ERR_INVAL;
        if (v[0] < 0.0f || v[0] > 2.0f || v[0] != (float)(int)v[0])
            return ERR_INVAL;

        motor_cmd_t command = { .kind = MOTOR_CMD_STORE };
        command.u.store_value = v[0];
        return submit_command(&command);
    }

    case MOTOR_TEXT_DUMP:
        if (len != 0u && !parse_floats(args, len, v, 1u))
            return ERR_INVAL;
        else {
            const motor_cmd_t command = { .kind = MOTOR_CMD_DUMP };
            return submit_command(&command);
        }

    case MOTOR_TEXT_HEADING: {
        /* head:<kp>,<ki>,<wmax>[,<kd>]  仅 RAM；kd 省略=0（保持旧命令语义）。 */
        if (!parse_floats(args, len, v, 4u)) {
            if (!parse_floats(args, len, v, 3u))
                return ERR_INVAL;
            v[3] = 0.0f;
        }
        if (!in_range(v[0], 0.0f, 0.30f) ||
            !in_range(v[1], 0.0f, 0.10f) ||
            !in_range(v[2], 0.05f, HEADING_W_MAX_DEFAULT_RAD_S) ||
            !in_range(v[3], 0.0f, HEADING_KD_MAX_RAD_S_PER_DEG_S))
            return ERR_INVAL;
        motor_cmd_t command = { .kind = MOTOR_CMD_HEADING_TUNE };
        command.u.tune.value[0] = v[0];
        command.u.tune.value[1] = v[1];
        command.u.tune.value[2] = v[2];
        command.u.tune.value[3] = v[3];
        return submit_command(&command);
    }

    case MOTOR_TEXT_TURN: {
        /* turn:<ccw_cdeg>  (integer, -18000..18000) -> firmware-local in-place turn */
        if (!parse_floats(args, len, v, 1u))
            return ERR_INVAL;
        if (!(v[0] >= -18000.0f && v[0] <= 18000.0f) ||
            v[0] != (float)(int)v[0])
            return ERR_INVAL;
        motor_cmd_t command = { .kind = MOTOR_CMD_YAW_TURN };
        command.u.yaw_delta_cdeg = (int16_t)v[0];
        return submit_command(&command);
    }

    default:
        return ERR_INVAL;
    }
}

int motor_control_get_health(motor_control_health_t *out)
{
    if (!out)
        return ERR_INVAL;
    if (!motor_task_handle)
        return ERR_STATE;

    taskENTER_CRITICAL();
    out->control_cycles = control_cycles;
    out->overruns = overruns;
    out->estop_count = estop_entries;
    out->telemetry_sequence = telemetry_sequence;
    out->telemetry_tx_drops = telemetry_tx_drops;
    out->reset_cause = reset_cause;
    out->ctrl_max_late_ms = (uint16_t)(ctrl_max_late_ticks > 0xFFFFu
                                           ? 0xFFFFu
                                           : ctrl_max_late_ticks);
    out->telemetry_hz = telemetry_hz;
    out->estop_latched = estop_latched ? 1u : 0u;
    out->watchdog_enabled = watchdog_running ? 1u : 0u;
    taskEXIT_CRITICAL();

    out->stack_free_words = (uint32_t)uxTaskGetStackHighWaterMark(motor_task_handle);
    return ERR_OK;
}

int motor_control_get_safety(n10_safety_output_t *out)
{
    if (!out)
        return ERR_INVAL;
    if (!motor_task_handle)
        return ERR_STATE;
    taskENTER_CRITICAL();
    *out = safety_snapshot;
    taskEXIT_CRITICAL();
    return ERR_OK;
}
