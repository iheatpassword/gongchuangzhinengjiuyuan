/* Host-side unit tests for the pure-C heading outer-loop core (F1-F4). */
#include "heading_control.h"

#include <math.h>
#include <stdio.h>

static int g_checks;
static int g_failures;

#define CHECK(cond)                                                            \
    do {                                                                       \
        g_checks++;                                                            \
        if (!(cond)) {                                                         \
            g_failures++;                                                      \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);             \
        }                                                                      \
    } while (0)

#define CHECK_NEAR(actual, expected, tol)                                      \
    do {                                                                       \
        const float a_ = (float)(actual);                                      \
        const float e_ = (float)(expected);                                    \
        g_checks++;                                                            \
        if (fabsf(a_ - e_) > (float)(tol)) {                                   \
            g_failures++;                                                      \
            printf("FAIL %s:%d: %s=%.6f expected %.6f (tol %.6f)\n",           \
                   __FILE__, __LINE__, #actual, a_, e_, (double)(tol));       \
        }                                                                      \
    } while (0)

static void test_defaults_and_limits(void)
{
    heading_config_t c;
    heading_state_t s;

    heading_config_defaults(&c);
    CHECK_NEAR(c.kp_rad_s_per_deg, 0.200f, 1e-7f);
    CHECK_NEAR(c.ki_rad_s_per_deg_s, 0.050f, 1e-7f);
    CHECK_NEAR(c.i_limit_rad_s, 0.25f, 1e-7f);
    CHECK_NEAR(c.w_max_rad_s, 0.80f, 1e-7f);
    CHECK_NEAR(c.v_inner_min_mps, 0.020f, 1e-7f);
    CHECK_NEAR(c.half_track_m, 0.0885f, 1e-7f);
    CHECK_NEAR(c.nominal_dt_s, 0.010f, 1e-7f);
    CHECK_NEAR(c.kd_rad_s_per_deg_s, 0.012f, 1e-7f);
    CHECK_NEAR(c.rate_tau_s, 0.040f, 1e-7f);

    /* F1: v=100mm/s allows the full 0.80; 60/50/30 mm/s are derated. */
    CHECK_NEAR(heading_w_limit(&c, 0.100f), 0.80f, 1e-6f);
    CHECK_NEAR(heading_w_limit(&c, 0.300f), 0.80f, 1e-6f);
    CHECK_NEAR(heading_w_limit(&c, 0.060f), (0.060f - 0.020f) / 0.0885f, 1e-5f);
    CHECK_NEAR(heading_w_limit(&c, 0.050f), (0.050f - 0.020f) / 0.0885f, 1e-5f);
    CHECK_NEAR(heading_w_limit(&c, 0.030f), (0.030f - 0.020f) / 0.0885f, 1e-5f);
    CHECK_NEAR(heading_w_limit(&c, 0.020f), 0.0f, 1e-7f);
    CHECK_NEAR(heading_w_limit(&c, 0.0f), 0.0f, 1e-7f);
    CHECK_NEAR(heading_w_limit(&c, -0.100f), 0.80f, 1e-6f); /* reverse uses |v| */
    CHECK_NEAR(heading_w_limit(&c, 0.0601f), 0.4531f, 1e-3f);

    c.w_max_rad_s = 0.40f;
    CHECK_NEAR(heading_w_limit(&c, 0.100f), 0.40f, 1e-6f);
    CHECK_NEAR(heading_w_limit(&c, 0.050f), 0.3390f, 1e-3f);

    heading_state_reset(&s);
    CHECK_NEAR(s.integral_rad_s, 0.0f, 1e-7f);
    CHECK_NEAR(s.w_rad_s, 0.0f, 1e-7f);
    CHECK(!s.have_imu_ts);
}

static void test_sign_first_frame_and_same_frame_hold(void)
{
    heading_config_t c;
    heading_state_t s;
    float w;

    heading_config_defaults(&c);
    c.kp_rad_s_per_deg = 0.020f;      /* behaviour cases below use the pre-tuning gains */
    c.ki_rad_s_per_deg_s = 0.005f;
    c.kd_rad_s_per_deg_s = 0.0f;
    heading_state_reset(&s);

    /* First valid frame: dt falls back to nominal 10 ms, I += Ki*e*dt. */
    w = heading_update(&s, &c, true, 0.100f, 10.0f, 1000u);
    CHECK_NEAR(s.w_limit_rad_s, 0.80f, 1e-6f);
    CHECK_NEAR(s.integral_rad_s, 0.0005f, 1e-6f);
    CHECK_NEAR(w, 0.2005f, 1e-5f);
    CHECK_NEAR(s.w_rad_s, w, 1e-7f);
    CHECK(s.have_imu_ts && s.last_imu_ts_ms == 1000u);
    CHECK_NEAR(s.error_deg, 10.0f, 1e-6f);

    /* Same timestamp -> no new sample: P, I and w must not change. */
    w = heading_update(&s, &c, true, 0.100f, 10.0f, 1000u);
    CHECK_NEAR(s.integral_rad_s, 0.0005f, 1e-6f);
    CHECK_NEAR(w, 0.2005f, 1e-5f);
    CHECK_NEAR(s.w_rad_s, 0.2005f, 1e-5f);

    /* Negative error -> negative w (CCW positive convention). */
    heading_state_reset(&s);
    w = heading_update(&s, &c, true, 0.100f, -10.0f, 2000u);
    CHECK(w < 0.0f);
    CHECK_NEAR(w, -0.2005f, 1e-5f);

    /* A zero error with live authority holds (does not clear) the integral. */
    heading_state_reset(&s);
    (void)heading_update(&s, &c, true, 0.100f, 10.0f, 3000u);
    (void)heading_update(&s, &c, true, 0.100f, 10.0f, 4010u); /* +10ms */
    {
        const float i_before = s.integral_rad_s;
        (void)heading_update(&s, &c, true, 0.100f, 0.0f, 4020u);
        CHECK_NEAR(s.integral_rad_s, i_before, 1e-7f);
        CHECK_NEAR(s.w_rad_s, i_before, 1e-6f);
    }
}

static void test_dt_from_imu_timestamp(void)
{
    heading_config_t c;
    heading_state_t s;

    heading_config_defaults(&c);
    c.kp_rad_s_per_deg = 0.020f;
    c.ki_rad_s_per_deg_s = 0.005f;
    c.kd_rad_s_per_deg_s = 0.0f;
    /* Isolate the integral: no P term. */
    c.kp_rad_s_per_deg = 0.0f;
    heading_state_reset(&s);

    (void)heading_update(&s, &c, true, 0.100f, 10.0f, 1000u); /* first: 10ms */
    CHECK_NEAR(s.integral_rad_s, 0.0005f, 1e-6f);

    (void)heading_update(&s, &c, true, 0.100f, 10.0f, 1021u); /* 21 ms */
    CHECK_NEAR(s.integral_rad_s, 0.0005f + 0.005f * 10.0f * 0.021f, 1e-6f);

    (void)heading_update(&s, &c, true, 0.100f, 10.0f, 1021u); /* duplicate */
    CHECK_NEAR(s.integral_rad_s, 0.0005f + 0.005f * 10.0f * 0.021f, 1e-6f);

    {
        const float before = s.integral_rad_s;
        /* A 200 ms gap is implausible for one sample step -> fallback 10 ms. */
        (void)heading_update(&s, &c, true, 0.100f, 10.0f, 1221u);
        CHECK_NEAR(s.integral_rad_s, before + 0.005f * 10.0f * 0.010f, 1e-6f);
    }
}

static void test_saturation_against_v_dependent_limit(void)
{
    heading_config_t c;
    heading_state_t s;
    float w;

    heading_config_defaults(&c);
    c.kp_rad_s_per_deg = 0.020f;
    c.ki_rad_s_per_deg_s = 0.005f;
    c.kd_rad_s_per_deg_s = 0.0f;
    heading_state_reset(&s);

    /* v=100: e=100° -> P=2.0 saturates at 0.8; integrator must NOT wind up. */
    w = heading_update(&s, &c, true, 0.100f, 100.0f, 1000u);
    CHECK_NEAR(w, 0.80f, 1e-6f);
    CHECK_NEAR(s.integral_rad_s, 0.0f, 1e-7f);
    (void)heading_update(&s, &c, true, 0.100f, 100.0f, 1010u);
    (void)heading_update(&s, &c, true, 0.100f, 100.0f, 1020u);
    CHECK_NEAR(s.integral_rad_s, 0.0f, 1e-7f);
    CHECK_NEAR(s.w_rad_s, 0.80f, 1e-6f);

    /* v=50: w_lim=0.339. e=30° -> P=0.6 would exceed it; I must stay 0. */
    heading_state_reset(&s);
    w = heading_update(&s, &c, true, 0.050f, 30.0f, 2000u);
    CHECK_NEAR(s.w_limit_rad_s, (0.050f - 0.020f) / 0.0885f, 1e-5f);
    CHECK_NEAR(w, s.w_limit_rad_s, 1e-6f);
    CHECK_NEAR(s.integral_rad_s, 0.0f, 1e-7f);

    /* While saturated high, a negative error is allowed to integrate (unwind). */
    {
        float wneg;
        /* Give it a positive integral first at a non-saturated error. */
        heading_state_reset(&s);
        (void)heading_update(&s, &c, true, 0.100f, 5.0f, 3000u);  /* p=.1, I=.00025 */
        (void)heading_update(&s, &c, true, 0.100f, 5.0f, 3010u);
        {
            const float ib = s.integral_rad_s;
            (void)heading_update(&s, &c, true, 0.100f, 5.0f, 3020u);
            CHECK(s.integral_rad_s > ib);
        }
        /* Drive it into the high limit, then request a negative correction. */
        for (uint32_t ts = 3030u; ts <= 3600u; ts += 10u)
            (void)heading_update(&s, &c, true, 0.100f, 40.0f, ts);
        CHECK_NEAR(s.w_rad_s, 0.80f, 1e-6f);
        CHECK(s.integral_rad_s > 0.0f);
        {
            const float ib = s.integral_rad_s;
            wneg = heading_update(&s, &c, true, 0.100f, -20.0f, 3610u);
            CHECK(wneg < 0.80f); /* output below saturation now */
            CHECK(s.integral_rad_s < ib);
        }
    }

    /* An existing integral above a newly lowered w_lim is trimmed. */
    heading_state_reset(&s);
    s.integral_rad_s = 0.25f;
    s.have_imu_ts = true;
    s.last_imu_ts_ms = 5000u;
    w = heading_update(&s, &c, true, 0.030f, 5.0f, 5010u); /* w_lim=0.113 */
    CHECK_NEAR(s.w_limit_rad_s, (0.030f - 0.020f) / 0.0885f, 1e-5f);
    CHECK(s.integral_rad_s <= s.w_limit_rad_s + 1e-6f);
    CHECK_NEAR(w, s.w_limit_rad_s, 1e-6f);
}

static void test_no_authority_clears_integral(void)
{
    heading_config_t c;
    heading_state_t s;
    float w;

    heading_config_defaults(&c);
    c.kp_rad_s_per_deg = 0.020f;
    c.ki_rad_s_per_deg_s = 0.005f;
    c.kd_rad_s_per_deg_s = 0.0f;
    heading_state_reset(&s);

    /* Build some integral at v=100. */
    (void)heading_update(&s, &c, true, 0.100f, 10.0f, 1000u);
    (void)heading_update(&s, &c, true, 0.100f, 10.0f, 1010u);
    CHECK(s.integral_rad_s > 0.0f);

    /* Host stops sending v -> no authority: clear, do not freeze. */
    w = heading_update(&s, &c, false, 0.100f, 10.0f, 1020u);
    CHECK_NEAR(w, 0.0f, 1e-7f);
    CHECK_NEAR(s.w_rad_s, 0.0f, 1e-7f);
    CHECK_NEAR(s.integral_rad_s, 0.0f, 1e-7f);
    CHECK_NEAR(s.w_limit_rad_s, 0.0f, 1e-7f);

    /* Fresh v but below the inner-wheel floor -> w_lim=0 -> also cleared. */
    (void)heading_update(&s, &c, true, 0.100f, 10.0f, 2000u);
    CHECK(s.integral_rad_s > 0.0f);
    w = heading_update(&s, &c, true, 0.019f, 10.0f, 2010u);
    CHECK_NEAR(w, 0.0f, 1e-7f);
    CHECK_NEAR(s.integral_rad_s, 0.0f, 1e-7f);
    CHECK_NEAR(s.w_limit_rad_s, 0.0f, 1e-7f);

    /* After authority returns, the integral restarts from 0 (no stale bias). */
    w = heading_update(&s, &c, true, 0.100f, 10.0f, 3000u);
    CHECK_NEAR(w, 0.2000f + 0.0005f, 1e-5f);
    CHECK_NEAR(s.integral_rad_s, 0.0005f, 1e-6f);
}

static void test_limit_change_between_samples(void)
{
    heading_config_t c;
    heading_state_t s;
    float w;

    heading_config_defaults(&c);
    c.kp_rad_s_per_deg = 0.020f;
    c.ki_rad_s_per_deg_s = 0.005f;
    c.kd_rad_s_per_deg_s = 0.0f;
    heading_state_reset(&s);

    /* Saturate the output at v=100. */
    w = heading_update(&s, &c, true, 0.100f, 100.0f, 1000u);
    CHECK_NEAR(w, 0.80f, 1e-6f);

    /* Host drops v to 60 mm/s without a new IMU frame: w must be re-clamped. */
    w = heading_update(&s, &c, true, 0.060f, 100.0f, 1000u);
    CHECK_NEAR(w, (0.060f - 0.020f) / 0.0885f, 1e-5f);
    CHECK_NEAR(s.w_rad_s, w, 1e-7f);
    CHECK_NEAR(s.integral_rad_s, 0.0f, 1e-7f);
}

static void test_derivative_damping(void)
{
    heading_config_t c;
    heading_state_t s;
    float w0, w1, w2;

    heading_config_defaults(&c);
    c.kp_rad_s_per_deg = 0.060f;
    c.ki_rad_s_per_deg_s = 0.0f;       /* isolate P + D */
    c.kd_rad_s_per_deg_s = 0.002f;      /* (rad/s)/(deg/s) */
    heading_state_reset(&s);

    /* First frame must not produce a derivative kick (rate history starts here). */
    w0 = heading_update(&s, &c, true, 0.100f, 1.0f, 1000u);
    CHECK_NEAR(w0, 0.060f, 1e-5f);
    CHECK_NEAR(s.rate_deg_s, 0.0f, 1e-7f);

    /* error 1.0 -> 0.9 over 10 ms: raw rate -10 deg/s; alpha=.01/(.04+.01)=.2
     * -> filtered rate -2 deg/s -> D=-0.004 rad/s; P=0.054 -> w=0.050. */
    w1 = heading_update(&s, &c, true, 0.100f, 0.9f, 1010u);
    CHECK_NEAR(s.rate_deg_s, -2.0f, 1e-4f);
    CHECK_NEAR(w1, 0.050f, 1e-4f);
    CHECK(w1 < 0.054f); /* damping opposes the approaching correction */

    /* same raw rate again: rate filter moves to -3.6; D=-0.0072; P=0.048. */
    w2 = heading_update(&s, &c, true, 0.100f, 0.8f, 1020u);
    CHECK_NEAR(s.rate_deg_s, -3.6f, 1e-3f);
    CHECK_NEAR(w2, 0.0408f, 1e-4f);

    /* Losing velocity authority clears the derivative history (no stale rate). */
    (void)heading_update(&s, &c, false, 0.100f, 0.8f, 1030u);
    w1 = heading_update(&s, &c, true, 0.100f, 1.0f, 1040u);
    CHECK_NEAR(s.rate_deg_s, 0.0f, 1e-7f);
    CHECK_NEAR(w1, 0.060f, 1e-5f);

    /* With kd=0 the legacy P-only result is unchanged by this feature. */
    c.kd_rad_s_per_deg_s = 0.0f;
    heading_state_reset(&s);
    (void)heading_update(&s, &c, true, 0.100f, 1.0f, 2000u);
    w1 = heading_update(&s, &c, true, 0.100f, 0.9f, 2010u);
    CHECK_NEAR(w1, 0.054f, 1e-5f);
}

int main(void)
{
    test_defaults_and_limits();
    test_sign_first_frame_and_same_frame_hold();
    test_dt_from_imu_timestamp();
    test_saturation_against_v_dependent_limit();
    test_no_authority_clears_integral();
    test_limit_change_between_samples();
    test_derivative_damping();

    printf("heading_control tests: %d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
