#include "n10_safety.h"

#include <math.h>
#include <string.h>

#define SAFETY_PI_F              3.14159265358979f
#define SAFETY_SAME_PASS_MS      20u   /* 同一扇区同一圈内多点取最小；下一圈约100ms后重置 */
/* sin(2.5°) = 0.043619…：扇区中心角与实际点角度最大偏差 2.5° 的横向位移系数 */
#define SAFETY_WEDGE_SIN         0.04362f

static uint16_t sat_u16(uint32_t v)
{
    return (uint16_t)(v > 0xFFFFu ? 0xFFFFu : v);
}

static void build_tables(n10_safety_t *s)
{
    for (unsigned k = 0; k < N10_SAFETY_SECTORS; ++k) {
        /* 扇区中心角（车辆坐标 CCW，0=正前） */
        uint32_t center_cdeg = k * N10_SAFETY_SECTOR_CDEG + N10_SAFETY_SECTOR_CDEG / 2u;
        float rad = (float)center_cdeg * (SAFETY_PI_F / 18000.0f);
        s->sector_sin[k] = sinf(rad);
        s->sector_cos[k] = cosf(rad);
        s->sector_mm[k] = 0xFFFFu;
        s->sector_seen_ms[k] = 0u;
        s->sector_seen[k] = 0u;
    }
}

void n10_safety_config_default(n10_safety_config_t *cfg)
{
    if (!cfg)
        return;
    cfg->body_length_mm = N10_SAFETY_DEFAULT_BODY_LENGTH_MM;
    cfg->body_width_mm = N10_SAFETY_DEFAULT_BODY_WIDTH_MM;
    cfg->sensor_forward_mm = N10_SAFETY_DEFAULT_SENSOR_FORWARD_MM;
    cfg->side_margin_mm = N10_SAFETY_DEFAULT_SIDE_MARGIN_MM;
    cfg->stop_margin_mm = N10_SAFETY_DEFAULT_STOP_MARGIN_MM;
    cfg->max_range_mm = N10_SAFETY_DEFAULT_MAX_RANGE_MM;
    cfg->reaction_ms = N10_SAFETY_DEFAULT_REACTION_MS;
    cfg->decel_mm_s2 = N10_SAFETY_DEFAULT_DECEL_MM_S2;
    cfg->stale_ms = N10_SAFETY_DEFAULT_STALE_MS;
    cfg->coverage_max_age_ms = N10_SAFETY_DEFAULT_COVERAGE_AGE_MS;
    cfg->quality_gap_limit = N10_SAFETY_DEFAULT_GAP_LIMIT;
    cfg->yaw_offset_cdeg = N10_SAFETY_DEFAULT_YAW_OFFSET_CDEG;
    cfg->sensor_ccw = N10_SAFETY_DEFAULT_SENSOR_CCW;
    cfg->min_intensity = N10_SAFETY_DEFAULT_MIN_INTENSITY;
}

bool n10_safety_config_valid(const n10_safety_config_t *cfg)
{
    if (!cfg)
        return false;
    if (cfg->body_length_mm < 50u || cfg->body_length_mm > 1000u)
        return false;
    if (cfg->body_width_mm < 50u || cfg->body_width_mm > 1000u)
        return false;
    if (cfg->sensor_forward_mm > cfg->body_length_mm)
        return false;
    if (cfg->side_margin_mm > 1000u || cfg->stop_margin_mm > 2000u)
        return false;
    if (cfg->max_range_mm < 500u || cfg->max_range_mm > 30000u)
        return false;
    if (cfg->reaction_ms < 10u || cfg->reaction_ms > 2000u)
        return false;
    if (cfg->decel_mm_s2 < 50u || cfg->decel_mm_s2 > 5000u)
        return false;
    if (cfg->stale_ms < 20u || cfg->stale_ms > 1000u)
        return false;
    if (cfg->coverage_max_age_ms < 20u || cfg->coverage_max_age_ms > 2000u)
        return false;
    if (cfg->quality_gap_limit > 1000u)
        return false;
    if (cfg->yaw_offset_cdeg < -18000 || cfg->yaw_offset_cdeg > 18000)
        return false;
    if (cfg->sensor_ccw > 1u)
        return false;
    return true;
}

void n10_safety_init(n10_safety_t *s, const n10_safety_config_t *cfg,
                     uint32_t now_ms)
{
    n10_safety_config_t defaults;

    if (!s)
        return;
    memset(s, 0, sizeof(*s));
    if (!cfg) {
        n10_safety_config_default(&defaults);
        cfg = &defaults;
    }
    s->cfg = *cfg;
    if (!n10_safety_config_valid(&s->cfg))
        n10_safety_config_default(&s->cfg);
    build_tables(s);
    s->state = N10_SAFETY_INIT;
    s->last_stop_ms = 0xFFFFFFFFu;
    s->gap_window_start_ms = now_ms;
    (void)now_ms;
}

static void reset_tracking(n10_safety_t *s, uint32_t now_ms)
{
    s->last_seq = 0u;
    s->gap_window_start_ms = now_ms;
    s->gap_window_missing = 0u;
    s->pending_quality = false;
    s->parse_baseline_valid = false;
    s->spin_active = false;
}

bool n10_safety_set_orientation(n10_safety_t *s, int16_t yaw_offset_cdeg,
                                uint8_t sensor_ccw, uint32_t now_ms)
{
    if (!s)
        return false;
    if (yaw_offset_cdeg < -18000 || yaw_offset_cdeg > 18000 || sensor_ccw > 1u)
        return false;
    s->cfg.yaw_offset_cdeg = yaw_offset_cdeg;
    s->cfg.sensor_ccw = sensor_ccw;
    /* 角度映射变了：旧扇区图作废，重新等完整覆盖。锁存状态保持。 */
    build_tables(s);
    if (s->state == N10_SAFETY_READY)
        s->state = N10_SAFETY_INIT;
    reset_tracking(s, now_ms);
    return true;
}

void n10_safety_note_parse(n10_safety_t *s, uint32_t checksum_errors,
                           uint32_t format_errors, uint32_t now_ms)
{
    (void)now_ms;
    if (!s)
        return;
    if (!s->parse_baseline_valid) {
        s->last_checksum_errors = checksum_errors;
        s->last_format_errors = format_errors;
        s->parse_baseline_valid = true;
        return;
    }
    if (checksum_errors != s->last_checksum_errors ||
        format_errors != s->last_format_errors) {
        s->last_checksum_errors = checksum_errors;
        s->last_format_errors = format_errors;
        s->parse_events_total++;
        if (s->state == N10_SAFETY_READY)
            s->pending_quality = true;
    }
}

void n10_safety_on_frame(n10_safety_t *s, const n10_frame_t *frame,
                         uint32_t sequence, uint32_t now_ms)
{
    const n10_safety_config_t *c;

    if (!s || !frame)
        return;
    c = &s->cfg;

    if (s->last_seq != 0u) {
        if (sequence > s->last_seq + 1u) {
            uint32_t missing = sequence - s->last_seq - 1u;
            if ((now_ms - s->gap_window_start_ms) >= 1000u) {
                s->gap_window_start_ms = now_ms;
                s->gap_window_missing = 0u;
            }
            s->gap_window_missing += missing;
            s->seq_gaps_total += missing;
            if (s->state == N10_SAFETY_READY &&
                s->gap_window_missing > c->quality_gap_limit)
                s->pending_quality = true;
        } else if (sequence <= s->last_seq && s->state == N10_SAFETY_READY) {
            s->pending_quality = true; /* 重复/乱序帧序号 */
        }
    } else {
        s->gap_window_start_ms = now_ms;
        s->gap_window_missing = 0u;
    }
    s->last_seq = sequence;

    for (uint8_t i = 0u; i < N10_POINTS_PER_FRAME; ++i) {
        int32_t angle_s = n10_frame_point_angle_cdeg(frame, i);
        uint16_t raw = frame->points[i].distance_mm;
        uint16_t cand;

        if (angle_s < 0)
            continue;

        /* 实测零距离只与弱强度(5..7)同时出现，是噪声；丢弃该点、保留该扇区
         * 之前的观测与帧龄。强回波的 0 距离仍按最近障碍处理。 */
        if (raw == 0u &&
            frame->points[i].intensity <= N10_SAFETY_ZERO_NOISE_MAX_INTENSITY)
            continue;

        int32_t angle_v = c->sensor_ccw
                              ? (int32_t)c->yaw_offset_cdeg + angle_s
                              : (int32_t)c->yaw_offset_cdeg - angle_s;
        angle_v %= 36000;
        if (angle_v < 0)
            angle_v += 36000;
        uint32_t k = (uint32_t)angle_v / N10_SAFETY_SECTOR_CDEG;
        if (k >= N10_SAFETY_SECTORS)
            k = N10_SAFETY_SECTORS - 1u;

        if (raw == N10_INVALID_DISTANCE_MM || raw > c->max_range_mm ||
            (c->min_intensity != 0u && frame->points[i].intensity < c->min_intensity)) {
            cand = c->max_range_mm; /* 该量程内无障碍/弱回波忽略 */
        } else {
            cand = raw; /* 0 距离保留为 0：按最近障碍处理（保守） */
        }

        if (!s->sector_seen[k] ||
            (now_ms - s->sector_seen_ms[k]) > SAFETY_SAME_PASS_MS) {
            s->sector_mm[k] = cand;
        } else if (cand < s->sector_mm[k]) {
            s->sector_mm[k] = cand;
        }
        s->sector_seen[k] = 1u;
        s->sector_seen_ms[k] = now_ms;
    }

    s->last_frame_ms = now_ms;
    s->have_frame = true;
    s->frames_seen++;
}

static float stop_distance_mm(float speed_mm_s, const n10_safety_config_t *c)
{
    if (!(speed_mm_s > 0.0f))
        return 0.0f;
    float v = speed_mm_s;
    if (v > 5000.0f)
        v = 5000.0f;
    return v * (float)c->reaction_ms / 1000.0f +
           (v * v) / (2.0f * (float)c->decel_mm_s2) +
           (float)c->stop_margin_mm;
}

/*
 * 返回本周期存在的风险位。READY 且确有运动需求时顺带记录最坏“最新帧年龄”。
 * 这里只看扇区图；帧是否过期/覆盖是否完整由 evaluate 另外判断。
 */
static uint16_t risk_check(n10_safety_t *s, const n10_safety_motion_t *m,
                           uint32_t now_ms)
{
    const n10_safety_config_t *c = &s->cfg;
    uint16_t reason = 0u;

    if (!m)
        return 0u;

    const float v_cmd = m->v_cmd_mps;
    const float v_meas = m->v_meas_mps;
    const float w_cmd = m->w_cmd_rps;
    const float w_meas = m->w_meas_rps;

    const float vf_mm = fmaxf(0.0f, fmaxf(v_cmd, v_meas)) * 1000.0f;
    const float vr_mm = fmaxf(0.0f, fmaxf(-v_cmd, -v_meas)) * 1000.0f;
    const bool fwd = vf_mm > N10_SAFETY_V_EPS_MM_S;
    const bool rev = vr_mm > N10_SAFETY_V_EPS_MM_S;
    /*
     * 旋转扫掠圆盘（车体中心为圆心）的触发条件：
     *   - 指令确实要求旋转(|w_cmd|>门限，原地转或弧线都算，弧线按更保守的
     *     整圈圆盘处理)；或
     *   - 没有任何平移需求（指令/实测都≈0）但编码器实测仍在自转(|w_meas|)。
     * 纯直线前进/后退(w_cmd=0)时，左右轮在起步瞬间的微小转速差会表现为
     * w_meas 瞬时 >0.03rad/s；此时用平移走廊判断，不把车当成原地旋转，
     * 否则架空台架上距离车体中心 43cm 的侧面物体也会造成误锁存
     * （2026-12-17 实测到该误触发）。实测轮速差仍然参与前后走廊判断。
     */
    const bool rot_cmd = fabsf(w_cmd) > N10_SAFETY_W_EPS_RAD_S;
    bool rot = false;
    if (rot_cmd) {
        s->spin_active = false;
        rot = true;
    } else {
        const bool inplace = !fwd && !rev &&
                             fabsf(w_meas) > N10_SAFETY_W_EPS_RAD_S;
        if (!inplace) {
            s->spin_active = false;
        } else {
            if (!s->spin_active) {
                s->spin_active = true;
                s->spin_since_ms = now_ms;
            }
            if ((uint32_t)(now_ms - s->spin_since_ms) >=
                N10_SAFETY_SPIN_CONFIRM_MS)
                rot = true;
        }
    }

    if (!fwd && !rev && !rot)
        return 0u;

    if (s->state == N10_SAFETY_READY && s->have_frame) {
        uint32_t age = now_ms - s->last_frame_ms;
        uint16_t a16 = sat_u16(age);
        if (a16 > s->max_latency_ms)
            s->max_latency_ms = a16;
    }

    const float sf = stop_distance_mm(vf_mm, c);
    const float sr = stop_distance_mm(vr_mm, c);
    const float half_l = (float)c->body_length_mm * 0.5f;
    const float half_w = (float)c->body_width_mm * 0.5f;
    const float sensor_f = (float)c->sensor_forward_mm;
    const float xw = half_w + (float)c->side_margin_mm;
    const float diag = sqrtf((half_w + (float)c->side_margin_mm) *
                                 (half_w + (float)c->side_margin_mm) +
                             (half_l + (float)c->side_margin_mm) *
                                 (half_l + (float)c->side_margin_mm));
    const float turn_r = diag + (float)c->stop_margin_mm;

    for (unsigned k = 0u; k < N10_SAFETY_SECTORS; ++k) {
        if (!s->sector_seen[k])
            continue;
        const float d = (float)s->sector_mm[k];
        const float x = d * s->sector_sin[k];
        const float yc = d * s->sector_cos[k] + sensor_f;
        const float dil = d * SAFETY_WEDGE_SIN + 1.0f;

        if (fwd) {
            if (fabsf(x) <= xw + dil && yc >= -half_l - dil &&
                yc <= half_l + sf + dil)
                reason |= N10_SAFETY_REASON_RISK_FRONT;
        }
        if (rev) {
            if (fabsf(x) <= xw + dil && yc >= -half_l - sr - dil &&
                yc <= half_l + dil)
                reason |= N10_SAFETY_REASON_RISK_REAR;
        }
        if (rot) {
            const float rr = turn_r + dil;
            if (x * x + yc * yc <= rr * rr)
                reason |= N10_SAFETY_REASON_RISK_ROT;
        }
        if ((reason & N10_SAFETY_REASON_MASK_RISK) ==
            N10_SAFETY_REASON_MASK_RISK)
            break;
    }
    return reason;
}

static bool motion_stopped(const n10_safety_motion_t *m)
{
    if (!m)
        return true;
    return fabsf(m->v_cmd_mps) <= 0.005f && fabsf(m->w_cmd_rps) <= 0.030f &&
           fabsf(m->v_meas_mps) <= 0.020f && fabsf(m->w_meas_rps) <= 0.060f;
}

void n10_safety_evaluate(n10_safety_t *s, uint32_t now_ms,
                         const n10_safety_motion_t *motion,
                         bool request_clear, n10_safety_output_t *out)
{
    uint32_t age = 0xFFFFFFFFu;
    unsigned fresh = 0u;
    uint16_t nearest = 0xFFFFu;
    uint32_t nearest_k = 0u;
    uint16_t front = 0xFFFFu;

    if (!out)
        return;
    memset(out, 0, sizeof(*out));
    if (!s) {
        out->state = N10_SAFETY_INIT;
        out->force_stop = true;
        out->nearest_mm = 0xFFFFu;
        out->front_mm = 0xFFFFu;
        out->frame_age_ms = 0xFFFFu;
        out->last_stop_ms = 0xFFFFFFFFu;
        out->last_stop_age_ms = 0xFFFFFFFFu;
        return;
    }
    const n10_safety_config_t *c = &s->cfg;

    if (s->have_frame)
        age = now_ms - s->last_frame_ms;

    for (unsigned k = 0u; k < N10_SAFETY_SECTORS; ++k) {
        if (!s->sector_seen[k])
            continue;
        uint32_t sage = now_ms - s->sector_seen_ms[k];
        if (sage <= (uint32_t)c->coverage_max_age_ms)
            fresh++;
        if (s->sector_mm[k] < nearest) {
            nearest = s->sector_mm[k];
            nearest_k = k;
        }
        /* 车头 ±45°：扇区中心 0..4500cdeg 或 31500..36000cdeg */
        if (k <= 8u || k >= 63u) {
            if (s->sector_mm[k] < front)
                front = s->sector_mm[k];
        }
    }

    const bool frame_ok = s->have_frame && age <= (uint32_t)c->stale_ms;
    const bool coverage_ok = fresh == N10_SAFETY_SECTORS;

    if (s->state == N10_SAFETY_INIT) {
        if (frame_ok && coverage_ok && !s->pending_quality) {
            s->state = N10_SAFETY_READY;
            s->reason = 0u;
            s->gap_window_start_ms = now_ms;
            s->gap_window_missing = 0u;
            s->pending_quality = false;
        }
    }
    if (s->state == N10_SAFETY_READY) {
        uint16_t r = risk_check(s, motion, now_ms);
        if (!frame_ok)
            r |= N10_SAFETY_REASON_NO_DATA;
        else if (!coverage_ok)
            r |= N10_SAFETY_REASON_COVERAGE;
        if (s->pending_quality)
            r |= N10_SAFETY_REASON_QUALITY;

        if (r != 0u) {
            s->state = (r & N10_SAFETY_REASON_MASK_FAULT) != 0u
                           ? N10_SAFETY_FAULT_LATCHED
                           : N10_SAFETY_RISK_LATCHED;
            s->reason = r;
            s->latch_count++;
            s->last_stop_ms = now_ms;
            s->pending_quality = false;
            if (s->have_frame && age < 0xFFFFu && age > s->max_latency_ms)
                s->max_latency_ms = (uint16_t)age;
        }
    } else if (s->state == N10_SAFETY_RISK_LATCHED ||
               s->state == N10_SAFETY_FAULT_LATCHED) {
        /* 已锁存：持续累积新的原因，不自动恢复。 */
        uint16_t r = risk_check(s, motion, now_ms);
        if (!frame_ok)
            r |= N10_SAFETY_REASON_NO_DATA;
        else if (!coverage_ok)
            r |= N10_SAFETY_REASON_COVERAGE;
        s->reason |= r;

        if (request_clear) {
            if (frame_ok && coverage_ok && !s->pending_quality &&
                motion_stopped(motion)) {
                s->state = N10_SAFETY_READY;
                s->reason = 0u;
                s->pending_quality = false;
                s->gap_window_start_ms = now_ms;
                s->gap_window_missing = 0u;
                s->spin_active = false;
                out->clear_accepted = true;
            } else {
                out->clear_rejected = true;
            }
        }
    }

    out->state = s->state;
    out->reason = s->reason;
    out->warning = 0u;
    out->force_stop = (s->state == N10_SAFETY_RISK_LATCHED ||
                       s->state == N10_SAFETY_FAULT_LATCHED);
    out->nearest_mm = nearest;
    if (nearest != 0xFFFFu) {
        int32_t center = (int32_t)(nearest_k * N10_SAFETY_SECTOR_CDEG +
                                   N10_SAFETY_SECTOR_CDEG / 2u);
        out->nearest_angle_cdeg = (int16_t)(center > 18000 ? center - 36000 : center);
    }
    out->front_mm = front;
    out->frame_age_ms = sat_u16(age);
    out->fresh_sectors = (uint8_t)fresh;
    out->coverage_pct = (uint8_t)((fresh * 100u) / N10_SAFETY_SECTORS);
    out->latch_count = s->latch_count;
    out->last_stop_ms = s->last_stop_ms;
    out->last_stop_age_ms =
        (s->last_stop_ms == 0xFFFFFFFFu) ? 0xFFFFFFFFu : (now_ms - s->last_stop_ms);
    out->max_latency_ms = s->max_latency_ms;
}

unsigned n10_safety_scan(const n10_safety_t *s, uint32_t now_ms,
                         uint16_t *bins, uint32_t max_age_ms)
{
    if (!s || !bins)
        return 0u;
    for (unsigned b = 0u; b < N10_SAFETY_SCAN_BINS; ++b) {
        uint16_t min = 0xFFFFu;
        uint32_t first = b * N10_SAFETY_SCAN_BIN_SECTORS;
        for (unsigned j = 0u; j < N10_SAFETY_SCAN_BIN_SECTORS; ++j) {
            unsigned k = first + j;
            if (!s->sector_seen[k])
                continue;
            if ((now_ms - s->sector_seen_ms[k]) > max_age_ms)
                continue;
            if (s->sector_mm[k] < min)
                min = s->sector_mm[k];
        }
        bins[b] = min;
    }
    return N10_SAFETY_SCAN_BINS;
}
