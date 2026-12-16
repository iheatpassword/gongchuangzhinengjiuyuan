/* Host-side unit tests for the pure-C N10 safety core. */
#include "n10_safety.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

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

#define CHECK_EQ_U(a, b)                                                       \
    do {                                                                       \
        unsigned long long va_ = (unsigned long long)(a);                      \
        unsigned long long vb_ = (unsigned long long)(b);                      \
        g_checks++;                                                            \
        if (va_ != vb_) {                                                      \
            g_failures++;                                                      \
            printf("FAIL %s:%d: %s=%llu expected %s=%llu\n", __FILE__,         \
                   __LINE__, #a, va_, #b, vb_);                                \
        }                                                                      \
    } while (0)

#define CDEG(x) ((x) * 100)

typedef struct {
    int center_cdeg;
    int half_cdeg;
    uint16_t dist_mm;
} obstacle_t;

typedef struct {
    const obstacle_t *obs;
    unsigned n_obs;
    uint16_t bg_mm;
    int room;            /* 1: 矩形场地墙，按射线求交 */
    int half_len_mm;     /* 纵向半长（车体中心为原点） */
    int half_wid_mm;     /* 横向半宽 */
    int sensor_fwd_mm;   /* 雷达在车体中心前方多少 mm */
} scene_t;

static int angle_within(uint32_t ang, int center, int half)
{
    int d = (int)ang - center;
    while (d > 18000)
        d -= 36000;
    while (d < -18000)
        d += 36000;
    if (d < 0)
        d = -d;
    return d <= half;
}

static uint16_t scene_dist(const scene_t *scene, uint32_t ang)
{
    uint32_t best = scene->bg_mm;
    if (scene->room) {
        const float pi = 3.14159265358979f;
        float rad = (float)ang * (pi / 18000.0f);
        float s = sinf(rad), c = cosf(rad);
        float dmin = 1.0e9f;
        if (fabsf(s) > 1.0e-4f)
            dmin = fminf(dmin, (float)scene->half_wid_mm / fabsf(s));
        if (c > 1.0e-4f)
            dmin = fminf(dmin, ((float)scene->half_len_mm - (float)scene->sensor_fwd_mm) / c);
        if (c < -1.0e-4f)
            dmin = fminf(dmin, ((float)scene->half_len_mm + (float)scene->sensor_fwd_mm) / (-c));
        if (dmin < (float)best)
            best = (uint32_t)(dmin + 0.5f);
    }
    for (unsigned i = 0; i < scene->n_obs; ++i) {
        if (angle_within(ang, scene->obs[i].center_cdeg, scene->obs[i].half_cdeg) &&
            scene->obs[i].dist_mm < best)
            best = scene->obs[i].dist_mm;
    }
    return (uint16_t)best;
}

/* Simulate 10 rev/s: one frame every 3 ms covering 12 deg (30 frames/rev). */
static void feed_frames(n10_safety_t *s, uint32_t *seq, uint32_t *now,
                        uint32_t *rot, unsigned count, const scene_t *scene)
{
    for (unsigned n = 0; n < count; ++n) {
        n10_frame_t f;
        uint32_t start = *rot;
        memset(&f, 0, sizeof(f));
        f.speed_us = 4166u;
        f.start_angle_cdeg = (uint16_t)start;
        f.end_angle_cdeg = (uint16_t)((start + 1200u) % 36000u);
        for (unsigned i = 0; i < N10_POINTS_PER_FRAME; ++i) {
            uint32_t ang = (start + i * 1200u / 15u) % 36000u;
            f.points[i].distance_mm = scene_dist(scene, ang);
            f.points[i].intensity = 150u;
        }
        *rot = (start + 1200u) % 36000u;
        *now += 3u;
        n10_safety_on_frame(s, &f, ++(*seq), *now);
    }
}

static void feed_rev(n10_safety_t *s, uint32_t *seq, uint32_t *now,
                     uint32_t *rot, const scene_t *scene)
{
    feed_frames(s, seq, now, rot, 30u, scene);
}

static n10_safety_config_t default_cfg(void)
{
    n10_safety_config_t c;
    n10_safety_config_default(&c);
    return c;
}

/* Synthetic frames below are generated in sensor coordinates equal to vehicle
 * coordinates (0 deg = forward, CCW positive), so override the field-calibrated
 * mounting orientation for the geometry unit tests. The compiled default itself
 * is checked once in test_config_and_init(). */
static void init_test(n10_safety_t *s, uint32_t now)
{
    n10_safety_config_t c = default_cfg();
    c.yaw_offset_cdeg = 0;
    c.sensor_ccw = 1u;
    n10_safety_init(s, &c, now);
}

static void test_config_and_init(void)
{
    n10_safety_config_t c = default_cfg();
    CHECK(n10_safety_config_valid(&c));
    CHECK_EQ_U(c.yaw_offset_cdeg, 250);
    CHECK_EQ_U(c.sensor_ccw, 0u);
    c.body_length_mm = 10u;
    CHECK(!n10_safety_config_valid(&c));
    c = default_cfg();
    c.yaw_offset_cdeg = 18001;
    CHECK(!n10_safety_config_valid(&c));
    c = default_cfg();
    c.sensor_ccw = 2u;
    CHECK(!n10_safety_config_valid(&c));

    n10_safety_t s;
    init_test(&s, 1000u);
    n10_safety_output_t out;
    const n10_safety_motion_t stopped = {0.0f, 0.0f, 0.0f, 0.0f};
    n10_safety_evaluate(&s, 1000u, &stopped, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_INIT);
    CHECK(!out.force_stop);
    CHECK_EQ_U(out.coverage_pct, 0u);
    CHECK_EQ_U(out.nearest_mm, 0xFFFFu);
    CHECK_EQ_U(out.front_mm, 0xFFFFu);
    CHECK_EQ_U(out.frame_age_ms, 0xFFFFu);
    CHECK_EQ_U(out.last_stop_ms, 0xFFFFFFFFu);

    /* A motion request in INIT must never be allowed (force_stop false, but
     * motor layer gates on state==READY). State stays INIT with no data. */
    const n10_safety_motion_t moving = {0.2f, 0.0f, 0.0f, 0.0f};
    n10_safety_evaluate(&s, 1010u, &moving, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_INIT);
    CHECK_EQ_U(out.latch_count, 0u);
}

static void test_acquire_and_clear_room(void)
{
    n10_safety_t s;
    init_test(&s, 1000u);
    uint32_t seq = 0u, now = 1000u, rot = 0u;
    const scene_t room = {NULL, 0u, 2500u};
    feed_rev(&s, &seq, &now, &rot, &room);
    n10_safety_output_t out;
    const n10_safety_motion_t stopped = {0.0f, 0.0f, 0.0f, 0.0f};
    n10_safety_evaluate(&s, now, &stopped, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_READY);
    CHECK_EQ_U(out.fresh_sectors, 72u);
    CHECK_EQ_U(out.coverage_pct, 100u);
    CHECK(out.nearest_mm >= 2400u && out.nearest_mm <= 2500u);
    CHECK(out.front_mm >= 2400u && out.front_mm <= 2500u);
    CHECK(out.frame_age_ms <= 5u);
    CHECK(!out.force_stop);
    CHECK_EQ_U(out.reason, 0u);

    /* Clear room, forward 200 mm/s -> no latch. */
    const n10_safety_motion_t fwd200 = {0.2f, 0.0f, 0.0f, 0.0f};
    n10_safety_evaluate(&s, now, &fwd200, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_READY);
    CHECK(!out.force_stop);
}

static void test_front_risk_latch_and_latched_semantics(void)
{
    n10_safety_t s;
    init_test(&s, 1000u);
    uint32_t seq = 0u, now = 1000u, rot = 0u;
    const obstacle_t front = {CDEG(0), CDEG(20), 80u};
    const scene_t blocked = {&front, 1u, 2500u};
    const scene_t clear = {NULL, 0u, 2500u};
    feed_rev(&s, &seq, &now, &rot, &clear);

    n10_safety_output_t out;
    const n10_safety_motion_t stopped = {0.0f, 0.0f, 0.0f, 0.0f};
    const n10_safety_motion_t fwd200 = {0.2f, 0.0f, 0.0f, 0.0f};
    n10_safety_evaluate(&s, now, &fwd200, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_READY);
    CHECK(out.front_mm > 2000u);

    /* Obstacle at 80 mm directly ahead appears while moving at 200 mm/s. */
    feed_rev(&s, &seq, &now, &rot, &blocked);
    n10_safety_evaluate(&s, now, &fwd200, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_RISK_LATCHED);
    CHECK(out.force_stop);
    CHECK((out.reason & N10_SAFETY_REASON_RISK_FRONT) != 0u);
    CHECK(out.front_mm <= 120u);
    CHECK_EQ_U(out.latch_count, 1u);
    CHECK_EQ_U(out.last_stop_ms, now);
    CHECK_EQ_U(out.last_stop_age_ms, 0u);

    /* Risk removed, motion dropped to zero: must NOT auto-recover. */
    feed_rev(&s, &seq, &now, &rot, &clear);
    n10_safety_evaluate(&s, now, &stopped, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_RISK_LATCHED);
    CHECK(out.force_stop);
    CHECK_EQ_U(out.latch_count, 1u);

    /* Clear request with residual commanded motion is rejected. */
    feed_rev(&s, &seq, &now, &rot, &clear);
    n10_safety_evaluate(&s, now, &fwd200, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_RISK_LATCHED);
    n10_safety_evaluate(&s, now, &fwd200, true, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_RISK_LATCHED);
    CHECK(out.clear_rejected);
    CHECK(!out.clear_accepted);

    /* Clear with a healthy full-coverage sensor and zero motion succeeds. */
    n10_safety_evaluate(&s, now, &stopped, true, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_READY);
    CHECK(out.clear_accepted);
    CHECK_EQ_U(out.reason, 0u);
    CHECK(!out.force_stop);

    /* A new command after clear is evaluated again from scratch. */
    n10_safety_evaluate(&s, now, &fwd200, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_READY);
    feed_rev(&s, &seq, &now, &rot, &blocked);
    n10_safety_evaluate(&s, now, &fwd200, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_RISK_LATCHED);
    CHECK_EQ_U(out.latch_count, 2u);
}

static void test_clearance_threshold_speed_dependence(void)
{
    n10_safety_t s;
    init_test(&s, 1000u);
    uint32_t seq = 0u, now = 1000u, rot = 0u;
    const obstacle_t front = {CDEG(0), CDEG(20), 200u};
    const scene_t scene = {&front, 1u, 2500u};
    feed_rev(&s, &seq, &now, &rot, &scene);
    n10_safety_output_t out;
    const n10_safety_motion_t fwd100 = {0.1f, 0.0f, 0.0f, 0.0f};
    const n10_safety_motion_t fwd300 = {0.3f, 0.0f, 0.0f, 0.0f};
    /* v=100: 100*0.15 + 100^2/(2*500) + 120 = 145 mm (+dilation) -> 200 safe */
    n10_safety_evaluate(&s, now, &fwd100, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_READY);
    /* v=300: 45 + 90 + 120 = 255 mm (+dilation) -> 200 mm is RISK */
    n10_safety_evaluate(&s, now, &fwd300, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_RISK_LATCHED);
    CHECK((out.reason & N10_SAFETY_REASON_RISK_FRONT) != 0u);
}

static void test_side_and_rear_geometry(void)
{
    n10_safety_t s;
    n10_safety_output_t out;
    uint32_t seq = 0u, now = 1000u, rot = 0u;
    const n10_safety_motion_t stopped = { 0.0f, 0.0f, 0.0f, 0.0f };

    /* Obstacle 300 mm to the left (90 deg) is outside forward corridor. */
    init_test(&s, 1000u);
    const obstacle_t left = {CDEG(90), CDEG(8), 300u};
    const scene_t side = {&left, 1u, 2500u};
    feed_rev(&s, &seq, &now, &rot, &side);
    const n10_safety_motion_t fwd200 = {0.2f, 0.0f, 0.0f, 0.0f};
    n10_safety_evaluate(&s, now, &fwd200, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_READY);
    CHECK(out.nearest_mm <= 340u && out.nearest_mm >= 280u);
    CHECK(out.front_mm > 2000u);
    /* But rotating in place sweeps that side obstacle. */
    const n10_safety_motion_t rotl = {0.0f, 0.3f, 0.0f, 0.0f};
    n10_safety_evaluate(&s, now, &rotl, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_RISK_LATCHED);
    CHECK((out.reason & N10_SAFETY_REASON_RISK_ROT) != 0u);

    /* Straight command with small measured yaw-rate ripple (left/right wheel
     * acceleration asymmetry) must NOT be treated as in-place rotation: the
     * 300 mm side obstacle is outside the forward corridor. */
    init_test(&s, 1000u);
    seq = 0u; now = 1000u; rot = 0u;
    feed_rev(&s, &seq, &now, &rot, &side);
    const n10_safety_motion_t straight_ripple = {0.1f, 0.0f, 0.08f, 0.06f};
    n10_safety_evaluate(&s, now, &straight_ripple, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_READY);
    /* With no translation demand at all, an encoder-measured spin must persist
     * for N10_SAFETY_SPIN_CONFIRM_MS (straight braking can cause a brief
     * differential ripple); a single transient sample does not latch. */
    const n10_safety_motion_t coast_spin = {0.0f, 0.0f, 0.0f, 0.2f};
    n10_safety_evaluate(&s, now, &coast_spin, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_READY);
    n10_safety_evaluate(&s, now, &stopped, false, &out); /* timer reset */
    for (int r = 0; r < 5 && out.state == N10_SAFETY_READY; ++r) {
        feed_rev(&s, &seq, &now, &rot, &side);
        n10_safety_evaluate(&s, now, &coast_spin, false, &out);
    }
    CHECK_EQ_U(out.state, N10_SAFETY_RISK_LATCHED);
    CHECK((out.reason & N10_SAFETY_REASON_RISK_ROT) != 0u);

    /* Rear obstacle: 250 mm behind -> reverse 200 mm/s latches REAR, forward
     * 200 mm/s does not (it is outside the forward swept band). */
    init_test(&s, 1000u);
    seq = 0u; now = 1000u; rot = 0u;
    const obstacle_t rear = {CDEG(180), CDEG(8), 250u};
    const scene_t behind = {&rear, 1u, 2500u};
    feed_rev(&s, &seq, &now, &rot, &behind);
    n10_safety_evaluate(&s, now, &fwd200, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_READY);
    const n10_safety_motion_t rev200 = {-0.2f, 0.0f, 0.0f, 0.0f};
    n10_safety_evaluate(&s, now, &rev200, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_RISK_LATCHED);
    CHECK((out.reason & N10_SAFETY_REASON_RISK_REAR) != 0u);
    CHECK((out.reason & N10_SAFETY_REASON_RISK_FRONT) == 0u);

    /* Rear obstacle 500 mm behind: gap from rear edge = 290 mm > 190 mm. */
    init_test(&s, 1000u);
    seq = 0u; now = 1000u; rot = 0u;
    const obstacle_t far_rear = {CDEG(180), CDEG(8), 500u};
    const scene_t far_behind = {&far_rear, 1u, 2500u};
    feed_rev(&s, &seq, &now, &rot, &far_behind);
    n10_safety_evaluate(&s, now, &rev200, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_READY);
}

static void test_coasting_measured_velocity(void)
{
    n10_safety_t s;
    init_test(&s, 1000u);
    uint32_t seq = 0u, now = 1000u, rot = 0u;
    const obstacle_t front = {CDEG(0), CDEG(20), 80u};
    const scene_t scene = {&front, 1u, 2500u};
    feed_rev(&s, &seq, &now, &rot, &scene);
    n10_safety_output_t out;
    /* cmd already zero, but encoder still measures +0.16 m/s forward coasting */
    const n10_safety_motion_t coast = {0.0f, 0.0f, 0.16f, 0.0f};
    n10_safety_evaluate(&s, now, &coast, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_RISK_LATCHED);
    CHECK((out.reason & N10_SAFETY_REASON_RISK_FRONT) != 0u);

    /* Command and measured in opposite directions: both must be checked. */
    init_test(&s, 1000u);
    seq = 0u; now = 1000u; rot = 0u;
    const obstacle_t rear = {CDEG(180), CDEG(8), 250u};
    const scene_t behind = {&rear, 1u, 2500u};
    feed_rev(&s, &seq, &now, &rot, &behind);
    const n10_safety_motion_t conflict = {0.2f, 0.0f, -0.16f, 0.0f};
    n10_safety_evaluate(&s, now, &conflict, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_RISK_LATCHED);
    CHECK((out.reason & N10_SAFETY_REASON_RISK_REAR) != 0u);
}

static void test_nodata_fault_and_clear_rules(void)
{
    n10_safety_t s;
    init_test(&s, 1000u);
    uint32_t seq = 0u, now = 1000u, rot = 0u;
    const scene_t clear = {NULL, 0u, 2500u};
    feed_rev(&s, &seq, &now, &rot, &clear);
    n10_safety_output_t out;
    const n10_safety_motion_t stopped = {0.0f, 0.0f, 0.0f, 0.0f};
    n10_safety_evaluate(&s, now, &stopped, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_READY);

    /* No new frames for > stale (150 ms) -> FAULT_LATCHED / NO_DATA. */
    n10_safety_evaluate(&s, now + 200u, &stopped, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_FAULT_LATCHED);
    CHECK(out.force_stop);
    CHECK((out.reason & N10_SAFETY_REASON_NO_DATA) != 0u);
    CHECK_EQ_U(out.latch_count, 1u);
    CHECK(out.frame_age_ms >= 200u);

    /* Clear while data still stale is rejected. */
    n10_safety_evaluate(&s, now + 210u, &stopped, true, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_FAULT_LATCHED);
    CHECK(out.clear_rejected);
    CHECK(!out.clear_accepted);

    /* Data comes back -> still latched until explicit clear. */
    feed_rev(&s, &seq, &now, &rot, &clear);
    n10_safety_evaluate(&s, now, &stopped, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_FAULT_LATCHED);
    CHECK(out.force_stop);
    CHECK_EQ_U(out.latch_count, 1u);

    /* Clear with fresh complete data and no motion succeeds. */
    n10_safety_evaluate(&s, now, &stopped, true, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_READY);
    CHECK(out.clear_accepted);
    CHECK_EQ_U(out.reason, 0u);

    /* After clear, a stale epoch faults again. */
    n10_safety_evaluate(&s, now + 250u, &stopped, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_FAULT_LATCHED);
    CHECK((out.reason & N10_SAFETY_REASON_NO_DATA) != 0u);
}

static void test_coverage_gap_fault(void)
{
    n10_safety_t s;
    init_test(&s, 1000u);
    uint32_t seq = 0u, now = 1000u, rot = 0u;
    const scene_t clear = {NULL, 0u, 2500u};
    feed_rev(&s, &seq, &now, &rot, &clear);
    n10_safety_output_t out;
    const n10_safety_motion_t stopped = {0.0f, 0.0f, 0.0f, 0.0f};
    n10_safety_evaluate(&s, now, &stopped, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_READY);

    /* Only look at the same 12-degree wedge for 360 ms: frames stay fresh,
     * but most sectors exceed coverage_max_age_ms. */
    for (int i = 0; i < 120; ++i) {
        uint32_t stuck_rot = 0u; /* every frame starts at the same wedge */
        feed_frames(&s, &seq, &now, &stuck_rot, 1u, &clear);
    }
    n10_safety_evaluate(&s, now, &stopped, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_FAULT_LATCHED);
    CHECK((out.reason & N10_SAFETY_REASON_COVERAGE) != 0u);
    CHECK(out.fresh_sectors < 72u);
    CHECK(out.frame_age_ms <= 5u);

    /* Restore full rotation: stays latched, then clear succeeds. */
    uint32_t restore_rot = 0u;
    feed_rev(&s, &seq, &now, &restore_rot, &clear);
    n10_safety_evaluate(&s, now, &stopped, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_FAULT_LATCHED);
    n10_safety_evaluate(&s, now, &stopped, true, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_READY);
    CHECK_EQ_U(out.fresh_sectors, 72u);
}

static void test_quality_faults(void)
{
    n10_safety_t s;
    init_test(&s, 1000u);
    uint32_t seq = 0u, now = 1000u, rot = 0u;
    const scene_t clear = {NULL, 0u, 2500u};
    n10_safety_note_parse(&s, 0u, 9u, now);
    feed_rev(&s, &seq, &now, &rot, &clear);
    n10_safety_output_t out;
    const n10_safety_motion_t stopped = {0.0f, 0.0f, 0.0f, 0.0f};
    n10_safety_evaluate(&s, now, &stopped, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_READY);
    n10_safety_note_parse(&s, 0u, 9u, now); /* unchanged baseline -> ok */
    n10_safety_evaluate(&s, now, &stopped, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_READY);

    /* A new checksum error while READY latches a fault. */
    n10_safety_note_parse(&s, 1u, 9u, now);
    n10_safety_evaluate(&s, now, &stopped, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_FAULT_LATCHED);
    CHECK((out.reason & N10_SAFETY_REASON_QUALITY) != 0u);
    n10_safety_evaluate(&s, now, &stopped, true, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_READY);
    CHECK(out.clear_accepted);

    /* Frame sequence gaps beyond the 1 s budget latch QUALITY too. */
    uint32_t fake_seq = seq;
    for (int i = 0; i < 4; ++i) {
        fake_seq += 5u;
        uint32_t start = (now * 7u) % 36000u;
        n10_frame_t f;
        memset(&f, 0, sizeof(f));
        f.speed_us = 4166u;
        f.start_angle_cdeg = (uint16_t)start;
        f.end_angle_cdeg = (uint16_t)((start + 1200u) % 36000u);
        for (unsigned j = 0; j < N10_POINTS_PER_FRAME; ++j) {
            uint32_t ang = (start + j * 80u) % 36000u;
            f.points[j].distance_mm = scene_dist(&clear, ang);
            f.points[j].intensity = 150u;
        }
        now += 3u;
        n10_safety_on_frame(&s, &f, fake_seq, now);
    }
    n10_safety_evaluate(&s, now, &stopped, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_FAULT_LATCHED);
    CHECK((out.reason & N10_SAFETY_REASON_QUALITY) != 0u);
    CHECK_EQ_U(out.latch_count, 2u);
}

static void test_orientation_and_scan(void)
{
    n10_safety_t s;
    init_test(&s, 1000u);
    uint32_t seq = 0u, now = 1000u, rot = 0u;
    const obstacle_t side = {CDEG(90), CDEG(6), 400u};
    const scene_t scene = {&side, 1u, 2500u};
    feed_rev(&s, &seq, &now, &rot, &scene);
    uint16_t bins[N10_SAFETY_SCAN_BINS];
    CHECK_EQ_U(n10_safety_scan(&s, now, bins, 500u), 12u);
    CHECK(bins[3] < 500u && bins[3] >= 350u); /* default mapping: sensor 90 -> bin 3 */
    CHECK(bins[0] >= 2000u);

    /* yaw offset 180 deg: sensor 90 -> vehicle 270 -> bin 9 */
    CHECK(n10_safety_set_orientation(&s, 18000, 1u, now));
    feed_rev(&s, &seq, &now, &rot, &scene);
    CHECK_EQ_U(n10_safety_scan(&s, now, bins, 500u), 12u);
    CHECK(bins[9] < 500u && bins[9] >= 350u);
    CHECK(bins[3] >= 2000u);

    /* mirrored sensor: vehicle = offset - sensor => 90 -> -90 = 270 -> bin 9 */
    CHECK(n10_safety_set_orientation(&s, 0, 0u, now));
    feed_rev(&s, &seq, &now, &rot, &scene);
    CHECK_EQ_U(n10_safety_scan(&s, now, bins, 500u), 12u);
    CHECK(bins[9] < 500u && bins[9] >= 350u);
    CHECK(bins[3] >= 2000u);

    /* Invalid orientation rejected. */
    CHECK(!n10_safety_set_orientation(&s, 20000, 1u, now));
}

static void test_out_of_range_zero_and_intensity(void)
{
    n10_safety_t s;
    init_test(&s, 1000u);
    uint32_t seq = 0u, now = 1000u, rot = 0u;
    const scene_t far = {NULL, 0u, 0xFFFFu};
    feed_rev(&s, &seq, &now, &rot, &far);
    n10_safety_output_t out;
    const n10_safety_motion_t fwd300 = {0.3f, 0.0f, 0.0f, 0.0f};
    n10_safety_evaluate(&s, now, &fwd300, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_READY);
    CHECK_EQ_U(out.nearest_mm, 6000u);

    /* Distance 0 is treated as an obstacle at 0 -> latches on motion. */
    init_test(&s, 1000u);
    seq = 0u; now = 1000u; rot = 0u;
    const obstacle_t zero = {CDEG(0), CDEG(20), 0u};
    const scene_t zero_scene = {&zero, 1u, 2500u};
    feed_rev(&s, &seq, &now, &rot, &zero_scene);
    n10_safety_evaluate(&s, now, &fwd300, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_RISK_LATCHED);
    CHECK_EQ_U(out.front_mm, 0u);

    /* Weak zero-distance returns (measured noise: intensity 5..7) are dropped:
     * they neither create a 0 mm obstacle nor make the sector look dangerous. */
    init_test(&s, 1000u);
    seq = 0u; now = 1000u; rot = 0u;
    for (unsigned r = 0; r < 30u; ++r) {
        n10_frame_t wf;
        uint32_t start = rot;
        memset(&wf, 0, sizeof(wf));
        wf.speed_us = 4166u;
        wf.start_angle_cdeg = (uint16_t)start;
        wf.end_angle_cdeg = (uint16_t)((start + 1200u) % 36000u);
        for (unsigned i = 0; i < N10_POINTS_PER_FRAME; ++i) {
            wf.points[i].distance_mm = 2500u;
            wf.points[i].intensity = 150u;
        }
        /* one weak zero return per frame, like the real noise captures */
        wf.points[3].distance_mm = 0u;
        wf.points[3].intensity = 5u;
        rot = (rot + 1200u) % 36000u;
        now += 3u;
        n10_safety_on_frame(&s, &wf, ++seq, now);
    }
    n10_safety_evaluate(&s, now, &fwd300, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_READY);
    CHECK(out.nearest_mm >= 2400u);
    CHECK(out.front_mm >= 2400u);

    /* Intensity filter: weak echo ignored only when min_intensity > 0. */
    n10_safety_config_t cfg = default_cfg();
    cfg.min_intensity = 100u;
    n10_safety_init(&s, &cfg, 1000u);
    seq = 0u; now = 1000u; rot = 0u;
    n10_frame_t f;
    memset(&f, 0, sizeof(f));
    f.speed_us = 4166u;
    f.start_angle_cdeg = 0u;
    f.end_angle_cdeg = 1200u;
    for (unsigned i = 0; i < N10_POINTS_PER_FRAME; ++i) {
        f.points[i].distance_mm = 100u;
        f.points[i].intensity = 20u; /* below min_intensity */
    }
    /* Only feeds a partial circle: not READY, but nearest reflects ignored. */
    for (unsigned r = 0; r < 30; ++r) {
        f.start_angle_cdeg = (uint16_t)(r * 1200u);
        f.end_angle_cdeg = (uint16_t)((r * 1200u + 1200u) % 36000u);
        now += 3u;
        n10_safety_on_frame(&s, &f, ++seq, now);
    }
    n10_safety_evaluate(&s, now, &fwd300, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_READY);
    CHECK_EQ_U(out.nearest_mm, 6000u);
}

static void test_field_boundary_and_max_speed(void)
{
    /* 1.5 x 2.5 m field, centered start: walls at +/-1250 mm longitudinal and
     * +/-750 mm lateral (from center). Sensor is 105 mm ahead of center. */
    n10_safety_t s;
    init_test(&s, 1000u);
    uint32_t seq = 0u, now = 1000u, rot = 0u;
    const scene_t field = {NULL, 0u, 2500u, 1, 1250, 750, 105};
    feed_rev(&s, &seq, &now, &rot, &field);
    n10_safety_output_t out;
    const n10_safety_motion_t fwd300 = {0.3f, 0.0f, 0.0f, 0.0f};
    n10_safety_evaluate(&s, now, &fwd300, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_READY);
    CHECK(out.front_mm <= 1150u && out.front_mm >= 1050u);
    CHECK(out.nearest_mm <= 760u && out.nearest_mm >= 700u);

    /* A wall 300 mm ahead at 300 mm/s is inside the 255 mm envelope. */
    const obstacle_t close_wall = {CDEG(0), CDEG(180), 300u};
    const scene_t near_front = {&close_wall, 1u, 2500u, 1, 1250, 750, 105};
    init_test(&s, 1000u);
    seq = 0u; now = 1000u; rot = 0u;
    feed_rev(&s, &seq, &now, &rot, &near_front);
    n10_safety_evaluate(&s, now, &fwd300, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_RISK_LATCHED);
    CHECK((out.reason & N10_SAFETY_REASON_RISK_FRONT) != 0u);

    /* Rotating inside the field at the center: every wall is > 360 mm from
     * the vehicle center, so the rotation envelope is clear. */
    init_test(&s, 1000u);
    seq = 0u; now = 1000u; rot = 0u;
    feed_rev(&s, &seq, &now, &rot, &field);
    const n10_safety_motion_t spin = {0.0f, 0.5f, 0.0f, 0.0f};
    n10_safety_evaluate(&s, now, &spin, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_READY);

    /* Near the front wall (center only 300 mm behind it) rotation is unsafe. */
    init_test(&s, 1000u);
    seq = 0u; now = 1000u; rot = 0u;
    const scene_t narrow = {NULL, 0u, 2500u, 1, 350, 750, 105};
    feed_rev(&s, &seq, &now, &rot, &narrow);
    n10_safety_evaluate(&s, now, &spin, false, &out);
    CHECK_EQ_U(out.state, N10_SAFETY_RISK_LATCHED);
    CHECK((out.reason & N10_SAFETY_REASON_RISK_ROT) != 0u);
}

int main(void)
{
    test_config_and_init();
    test_acquire_and_clear_room();
    test_front_risk_latch_and_latched_semantics();
    test_clearance_threshold_speed_dependence();
    test_side_and_rear_geometry();
    test_coasting_measured_velocity();
    test_nodata_fault_and_clear_rules();
    test_coverage_gap_fault();
    test_quality_faults();
    test_orientation_and_scan();
    test_out_of_range_zero_and_intensity();
    test_field_boundary_and_max_speed();

    printf("n10_safety tests: %d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
