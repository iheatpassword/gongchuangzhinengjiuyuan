#include "heading_control.h"

#include <math.h>

static float clampf(float x, float lo, float hi)
{
    if (x < lo)
        return lo;
    if (x > hi)
        return hi;
    return x;
}

void heading_config_defaults(heading_config_t *cfg)
{
    if (!cfg)
        return;
    cfg->kp_rad_s_per_deg = HEADING_KP_DEFAULT_RAD_S_PER_DEG;
    cfg->ki_rad_s_per_deg_s = HEADING_KI_DEFAULT_RAD_S_PER_DEG_S;
    cfg->i_limit_rad_s = HEADING_I_LIMIT_DEFAULT_RAD_S;
    cfg->w_max_rad_s = HEADING_W_MAX_DEFAULT_RAD_S;
    cfg->v_inner_min_mps = HEADING_V_INNER_MIN_DEFAULT_MPS;
    cfg->half_track_m = 0.0885f; /* TRACK_M=0.177 in motor_control.c */
    cfg->nominal_dt_s = HEADING_NOMINAL_DT_S;
}

void heading_state_reset(heading_state_t *st)
{
    if (!st)
        return;
    st->integral_rad_s = 0.0f;
    st->w_rad_s = 0.0f;
    st->error_deg = 0.0f;
    st->w_limit_rad_s = 0.0f;
    st->last_imu_ts_ms = 0u;
    st->have_imu_ts = false;
}

float heading_w_limit(const heading_config_t *cfg, float v_mps)
{
    float limit;

    if (!cfg || cfg->half_track_m <= 0.0f || cfg->w_max_rad_s <= 0.0f)
        return 0.0f;

    limit = (fabsf(v_mps) - cfg->v_inner_min_mps) / cfg->half_track_m;
    if (limit < 0.0f)
        limit = 0.0f;
    if (limit > cfg->w_max_rad_s)
        limit = cfg->w_max_rad_s;
    return limit;
}

float heading_update(heading_state_t *st, const heading_config_t *cfg,
                     bool velocity_fresh, float v_mps, float error_deg,
                     uint32_t imu_ts_ms)
{
    bool new_sample = false;
    float dt = HEADING_NOMINAL_DT_S;
    float w_limit;
    float p;
    float unsat;
    bool sat_hi;
    bool sat_lo;

    if (!st || !cfg)
        return 0.0f;

    if (!st->have_imu_ts) {
        st->have_imu_ts = true;
        st->last_imu_ts_ms = imu_ts_ms;
        new_sample = true;
    } else if (imu_ts_ms != st->last_imu_ts_ms) {
        const uint32_t delta_ms = imu_ts_ms - st->last_imu_ts_ms;

        st->last_imu_ts_ms = imu_ts_ms;
        new_sample = true;
        if (delta_ms > 0u && delta_ms <= (uint32_t)(HEADING_MAX_DT_S * 1000.0f))
            dt = (float)delta_ms * 0.001f;
        else
            dt = cfg->nominal_dt_s; /* counter wrap or a gap: do not over-integrate */
    }

    st->error_deg = error_deg;
    w_limit = heading_w_limit(cfg, velocity_fresh ? v_mps : 0.0f);
    st->w_limit_rad_s = w_limit;

    /* F3: no host velocity authority -> drop the integral, do not freeze it. */
    if (!velocity_fresh || w_limit <= 0.0f) {
        st->integral_rad_s = 0.0f;
        st->w_rad_s = 0.0f;
        return 0.0f;
    }

    /* An integral bigger than the authority can never be used; trim it. */
    if (st->integral_rad_s > w_limit)
        st->integral_rad_s = w_limit;
    else if (st->integral_rad_s < -w_limit)
        st->integral_rad_s = -w_limit;

    /* F4: no new IMU sample -> hold the last command, only honour a changed limit. */
    if (!new_sample) {
        st->w_rad_s = clampf(st->w_rad_s, -w_limit, w_limit);
        return st->w_rad_s;
    }

    p = cfg->kp_rad_s_per_deg * error_deg;
    unsat = p + st->integral_rad_s;

    /* F2: conditional integration against the real (v-dependent) w_lim. */
    sat_hi = (unsat >= w_limit) && (error_deg > 0.0f);
    sat_lo = (unsat <= -w_limit) && (error_deg < 0.0f);
    if (!sat_hi && !sat_lo) {
        st->integral_rad_s += cfg->ki_rad_s_per_deg_s * error_deg * dt;
        if (st->integral_rad_s > cfg->i_limit_rad_s)
            st->integral_rad_s = cfg->i_limit_rad_s;
        else if (st->integral_rad_s < -cfg->i_limit_rad_s)
            st->integral_rad_s = -cfg->i_limit_rad_s;
        /* Also never let the integrator alone exceed the current authority. */
        st->integral_rad_s = clampf(st->integral_rad_s, -w_limit, w_limit);
    }

    st->w_rad_s = clampf(cfg->kp_rad_s_per_deg * error_deg + st->integral_rad_s,
                         -w_limit, w_limit);
    return st->w_rad_s;
}
