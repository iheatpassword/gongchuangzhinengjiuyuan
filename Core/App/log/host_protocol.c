#include "host_protocol.h"

#include <stdbool.h>
#include <string.h>

static void put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static void put_f32(uint8_t *p, float v)
{
    uint32_t bits;
    memcpy(&bits, &v, sizeof(bits));
    put_u32(p, bits);
}

size_t host_telemetry_pack(uint8_t *out, size_t capacity,
                           const host_telemetry_t *t)
{
    size_t required;

    if (!out || !t || t->version < 1u || t->version > HOST_TELEMETRY_VERSION)
        return 0u;
    if (t->version == 1u)
        required = HOST_TELEMETRY_V1_SIZE;
    else if (t->version == 2u)
        required = HOST_TELEMETRY_V2_SIZE;
    else if (t->version == 3u)
        required = HOST_TELEMETRY_V3_SIZE;
    else
        required = HOST_TELEMETRY_V4_SIZE;
    if (capacity < required)
        return 0u;

    out[0] = t->version;
    put_u16(&out[1], t->flags);
    out[3] = t->mode;
    put_u32(&out[4], t->sequence);
    put_u32(&out[8], t->uptime_ms);
    put_u32(&out[12], t->estop_count);
    put_u32(&out[16], t->ctrl_overruns);
    put_u16(&out[20], t->ctrl_max_late_ms);
    put_u16(&out[22], t->telemetry_hz);
    put_u16(&out[24], (uint16_t)t->cmd_v_mm_s);
    put_u16(&out[26], (uint16_t)t->cmd_w_mrad_s);
    put_u16(&out[28], (uint16_t)t->meas_v_mm_s);
    put_u16(&out[30], (uint16_t)t->meas_w_mrad_s);
    put_f32(&out[32], t->meas_rpm_left);
    put_f32(&out[36], t->meas_rpm_right);
    put_u16(&out[40], (uint16_t)t->target_rpm_left);
    put_u16(&out[42], (uint16_t)t->target_rpm_right);
    put_u16(&out[44], (uint16_t)t->duty_left);
    put_u16(&out[46], (uint16_t)t->duty_right);
    put_f32(&out[48], t->yaw_deg);
    put_u16(&out[52], t->imu_age_ms);
    put_u16(&out[54], t->telemetry_drops);
    if (t->version >= 2u) {
        put_u16(&out[56], (uint16_t)t->yaw_target_cdeg);
        put_u16(&out[58], (uint16_t)t->yaw_error_cdeg);
        put_u16(&out[60], (uint16_t)t->yaw_cmd_mrad_s);
        put_u16(&out[62], 0u);
    }
    if (t->version >= 3u) {
        out[64] = t->safety_state;
        out[65] = t->safety_coverage_pct;
        out[66] = t->safety_fresh_sectors;
        out[67] = t->safety_flags;
        put_u16(&out[68], t->safety_reason);
        put_u16(&out[70], t->safety_nearest_mm);
        put_u16(&out[72], (uint16_t)t->safety_nearest_angle_cdeg);
        put_u16(&out[74], t->safety_front_mm);
        put_u16(&out[76], t->safety_frame_age_ms);
        put_u16(&out[78], t->safety_latch_count);
        put_u16(&out[80], t->safety_max_latency_ms);
        put_u32(&out[82], t->safety_last_brake_ms);
        put_u16(&out[86], t->safety_last_brake_age_ms);
    }
    if (t->version >= 4u) {
        put_u16(&out[88], (uint16_t)t->heading_i_mrad_s);
        put_u16(&out[90], (uint16_t)t->heading_w_limit_mrad_s);
    }
    return required;
}
