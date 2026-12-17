#ifndef HEADING_CONTROL_H
#define HEADING_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

/*
 * 航向外环（heading hold）纯 C 核心。
 *
 * 输入是“已经换成 CCW 正方向的航向误差 error_deg”和本周期的主机速度授权
 * （velocity_fresh + v_mps）；本模块不读 IMU/HAL，所有时间都由 IMU 的
 * timestamp_ms 驱动，因此可以在 host 上直接做单元测试。
 *
 * 规则（与 reports/转向与航向保持真实落地收敛方案.md 的 F1-F4 一致）：
 *   F1 可行角速度包络：w_lim = clamp((|v| - v_inner_min) / (B/2), 0, w_max)。
 *      内侧轮目标因此不低于 v_inner_min，不进入 wheel_run 的 <1 rpm 刹车/kick 区。
 *   F2 以 w_lim 为上界做条件积分：输出同号饱和时不积分，反号时允许退饱和；
 *      积分同时被 i_limit 和当前 w_lim 限制。
 *   F3 没有速度授权（!velocity_fresh 或 w_lim<=0）时清积分并输出 0，不冻结。
 *   F4 只在一个新的 IMU 帧（timestamp 改变）上更新 P/I；dt 取相邻 IMU 时间戳差值，
 *      异常 dt 回退到 nominal_dt_s。帧间保持上一拍的 w（仅按当前 w_lim 再夹一次）。
 *
 * 所有角度为度，时间为秒；w/integral 为 rad/s（CCW 正）。
 */

/* 2026-12-17 地面整定结果（100 mm/s，1.5m×2.5m 中心区；见 reports/转向航向保持落地验收记录.md） */
#define HEADING_KP_DEFAULT_RAD_S_PER_DEG    0.200f
#define HEADING_KI_DEFAULT_RAD_S_PER_DEG_S  0.050f
#define HEADING_KD_DEFAULT_RAD_S_PER_DEG_S  0.004f
#define HEADING_I_LIMIT_DEFAULT_RAD_S       0.25f
#define HEADING_W_MAX_DEFAULT_RAD_S         0.80f
#define HEADING_V_INNER_MIN_DEFAULT_MPS     0.020f
#define HEADING_NOMINAL_DT_S                0.010f
#define HEADING_MAX_DT_S                    0.100f
#define HEADING_RATE_TAU_DEFAULT_S          0.040f  /* low-pass on yaw-rate estimate */
#define HEADING_KD_MAX_RAD_S_PER_DEG_S      0.020f

typedef struct {
    float kp_rad_s_per_deg;       /* (rad/s) / deg */
    float ki_rad_s_per_deg_s;     /* (rad/s) / (deg*s) */
    float i_limit_rad_s;          /* integral clamp, rad/s */
    float w_max_rad_s;            /* outer authority cap, rad/s */
    float v_inner_min_mps;        /* inner-wheel floor, m/s */
    float half_track_m;           /* B/2, m */
    float nominal_dt_s;           /* dt used for the first/invalid IMU frame */
    float kd_rad_s_per_deg_s;     /* damping: w += Kd * d(error)/dt */
    float rate_tau_s;             /* low-pass time constant for the derivative */
} heading_config_t;

typedef struct {
    float integral_rad_s;
    float w_rad_s;                /* output used for differential mixing */
    float error_deg;              /* last error seen (for telemetry) */
    float w_limit_rad_s;          /* effective authority for this tick */
    uint32_t last_imu_ts_ms;
    bool have_imu_ts;
    float last_error_deg;
    float rate_deg_s;             /* filtered d(error)/dt, deg/s */
    bool have_last_error;
} heading_state_t;

void heading_config_defaults(heading_config_t *cfg);
void heading_state_reset(heading_state_t *st);

/* F1: feasible w magnitude for a commanded v (>=0). */
float heading_w_limit(const heading_config_t *cfg, float v_mps);

/* One 10 ms motor-control tick. Returns the w (rad/s, CCW positive) to use.
 * imu_ts_ms must be the timestamp of the most recent valid IMU sample
 * (icm42688_data_t.timestamp_ms). */
float heading_update(heading_state_t *st, const heading_config_t *cfg,
                     bool velocity_fresh, float v_mps, float error_deg,
                     uint32_t imu_ts_ms);

#endif /* HEADING_CONTROL_H */
