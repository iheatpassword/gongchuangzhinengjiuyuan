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
    const bool v2 = t && t->version == HOST_TELEMETRY_VERSION;
    const size_t required = v2 ? HOST_TELEMETRY_PAYLOAD_SIZE : HOST_TELEMETRY_V1_SIZE;
    if (!out || !t || t->version < 1u || t->version > HOST_TELEMETRY_VERSION ||
        capacity < required)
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
    if (v2) {
        put_u16(&out[56], (uint16_t)t->yaw_target_cdeg);
        put_u16(&out[58], (uint16_t)t->yaw_error_cdeg);
        put_u16(&out[60], (uint16_t)t->yaw_cmd_mrad_s);
        put_u16(&out[62], 0u);
    }
    return required;
}
