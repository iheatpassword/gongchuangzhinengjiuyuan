#include "n10_protocol.h"

#include <string.h>

static uint16_t read_be16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

uint8_t n10_checksum(const uint8_t *data, size_t length)
{
    uint8_t sum = 0u;

    if (data == NULL) {
        return 0u;
    }
    for (size_t i = 0u; i < length; ++i) {
        sum = (uint8_t)(sum + data[i]);
    }
    return sum;
}

/*
 * 丢掉当前窗口里不可能成为帧头/长度的前导字节，直到：
 *   - 窗口为空；或
 *   - 窗口以 A5 5A 3A 开头；或
 *   - 窗口太短（可能是半个帧头），等更多字节。
 * 丢弃的字节计入 format_errors。返回本次丢弃的字节数。
 */
static uint8_t parser_compact(n10_parser_t *parser)
{
    uint8_t dropped_total = 0u;

    while (parser->length > 0u) {
        uint8_t skip = 0u;

        if (parser->buffer[0] != N10_FRAME_HEADER_0) {
            skip = 1u;
            while (skip < parser->length &&
                   parser->buffer[skip] != N10_FRAME_HEADER_0) {
                ++skip;
            }
        } else if (parser->length >= 2u &&
                   parser->buffer[1] != N10_FRAME_HEADER_1) {
            skip = 1u;
            while (skip < parser->length &&
                   parser->buffer[skip] != N10_FRAME_HEADER_0) {
                ++skip;
            }
        } else if (parser->length >= 3u &&
                   parser->buffer[2] != N10_FRAME_LENGTH) {
            skip = 1u;
            while (skip < parser->length &&
                   parser->buffer[skip] != N10_FRAME_HEADER_0) {
                ++skip;
            }
        } else {
            break; /* 合法前缀，或长度不足 3 的候选帧头 */
        }

        memmove(parser->buffer, parser->buffer + skip,
                (size_t)(parser->length - skip));
        parser->length = (uint8_t)(parser->length - skip);
        dropped_total = (uint8_t)(dropped_total + skip);
    }

    parser->format_errors += dropped_total;
    return dropped_total;
}

void n10_parser_init(n10_parser_t *parser)
{
    if (parser != NULL) {
        memset(parser, 0, sizeof(*parser));
    }
}

bool n10_frame_decode(const uint8_t raw[N10_FRAME_SIZE], n10_frame_t *frame)
{
    if (raw == NULL || frame == NULL) {
        return false;
    }
    if (raw[0] != N10_FRAME_HEADER_0 || raw[1] != N10_FRAME_HEADER_1 ||
        raw[2] != N10_FRAME_LENGTH) {
        return false;
    }
    if (raw[N10_CHECKSUM_OFFSET] !=
        n10_checksum(raw, (size_t)N10_CHECKSUM_OFFSET)) {
        return false;
    }

    memset(frame, 0, sizeof(*frame)); /* 未使用的结构体填充字节也确定化 */
    frame->speed_us = read_be16(&raw[3]);
    frame->start_angle_cdeg = read_be16(&raw[5]);
    for (uint32_t i = 0u; i < N10_POINTS_PER_FRAME; ++i) {
        const uint8_t *p =
            &raw[N10_DATA_OFFSET + i * N10_POINT_SIZE];
        frame->points[i].distance_mm = read_be16(p);
        frame->points[i].intensity = p[2];
    }
    frame->end_angle_cdeg = read_be16(&raw[N10_END_ANGLE_OFFSET]);
    return true;
}

n10_parse_event_t n10_parser_push(n10_parser_t *parser, uint8_t byte,
                                  n10_frame_t *frame)
{
    if (parser == NULL) {
        return N10_PARSE_BAD_FORMAT;
    }

    /* length 永远 <= N10_FRAME_SIZE；满帧在下面立即处理并清零。 */
    if (parser->length >= N10_FRAME_SIZE) {
        parser->length = 0u;
    }
    parser->buffer[parser->length++] = byte;

    uint8_t dropped = parser_compact(parser);

    if (parser->length < N10_FRAME_SIZE) {
        return dropped > 0u ? N10_PARSE_BAD_FORMAT : N10_PARSE_NONE;
    }

    /* 走到这里窗口头一定是 A5 5A 3A，且正好 58 字节。 */
    if (parser->buffer[N10_CHECKSUM_OFFSET] !=
        n10_checksum(parser->buffer, (size_t)N10_CHECKSUM_OFFSET)) {
        parser->checksum_errors++;

        /* 丢掉这个假/坏帧的首字节，然后在剩余字节里重新找帧头；
         * 这样错帧载荷里如果藏着下一帧的帧头也不会被一起吞掉。 */
        memmove(parser->buffer, parser->buffer + 1u,
                (size_t)(parser->length - 1u));
        parser->length--;
        (void)parser_compact(parser);
        return N10_PARSE_BAD_CHECKSUM;
    }

    bool ok = (frame == NULL) ? true
                              : n10_frame_decode(parser->buffer, frame);
    if (!ok) {
        parser->format_errors++;
        parser->length = 0u;
        return N10_PARSE_BAD_FORMAT;
    }

    parser->length = 0u;
    parser->frames_ok++;
    if (frame == NULL) {
        /* 调用者只关心计数时也返回 FRAME；但协议上要求 frame 非空才写入。 */
        return N10_PARSE_FRAME;
    }
    return N10_PARSE_FRAME;
}

int32_t n10_frame_point_angle_cdeg(const n10_frame_t *frame, uint8_t index)
{
    if (frame == NULL || index >= N10_POINTS_PER_FRAME ||
        frame->start_angle_cdeg >= N10_FULL_TURN_CDEG ||
        frame->end_angle_cdeg >= N10_FULL_TURN_CDEG) {
        return -1;
    }

    int32_t span = (int32_t)frame->end_angle_cdeg -
                   (int32_t)frame->start_angle_cdeg;
    if (span < 0) {
        span += (int32_t)N10_FULL_TURN_CDEG;
    }

    uint32_t angle = (uint32_t)frame->start_angle_cdeg +
                     ((uint32_t)span * (uint32_t)index) /
                         (N10_POINTS_PER_FRAME - 1u);
    angle %= N10_FULL_TURN_CDEG;
    return (int32_t)angle;
}

uint32_t n10_frame_scan_hz_x100(const n10_frame_t *frame)
{
    if (frame == NULL || frame->speed_us == 0u) {
        return 0u;
    }

    /* 1e6 us/s / (speed_us*24齿) * 100 = 1e8 / (24*speed_us) */
    return (uint32_t)(100000000ULL /
                      (24ULL * (uint64_t)frame->speed_us));
}
