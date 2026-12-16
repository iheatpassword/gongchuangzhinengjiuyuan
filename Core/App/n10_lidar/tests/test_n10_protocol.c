/*
 * N10 协议解析器主机单测（不依赖 HAL/RTOS，可用 MSVC cl 或 gcc 编译运行）。
 *
 * 测试向量取自 WHEELTEC 资料包《STM32读取镭神雷达数据说明.pdf》第 4 页
 * 的真实抓包；期望值按《N10数据输出协议V1.1》手工/脚本核对。
 */

#include "../n10_protocol.h"

#include <stdio.h>
#include <string.h>

static int s_checks;
static int s_failures;

#define CHECK(cond)                                                         \
    do {                                                                    \
        ++s_checks;                                                         \
        if (!(cond)) {                                                      \
            ++s_failures;                                                   \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);          \
        }                                                                   \
    } while (0)

static const uint8_t k_golden[N10_FRAME_SIZE] = {
    0xA5, 0x5A, 0x3A, 0x10, 0x5D, 0x17, 0x0E,
    0x01, 0x55, 0x3F, 0x01, 0x44, 0x2C, 0x01, 0xC6, 0x2C,
    0x01, 0xD6, 0x0F, 0x01, 0xC6, 0x32, 0x01, 0xC6, 0x6F,
    0x01, 0xC6, 0x8E, 0x01, 0xC6, 0x88, 0x01, 0x55, 0x41,
    0x01, 0xC6, 0x4C, 0x01, 0xC6, 0x57, 0x01, 0xC6, 0x9B,
    0x01, 0xC6, 0x93, 0x01, 0xC6, 0x85, 0x01, 0xC6, 0x76,
    0x01, 0xC6, 0x68, 0x1B, 0xBA, 0x8E,
};

static const uint16_t k_distances[N10_POINTS_PER_FRAME] = {
    341, 324, 454, 470, 454, 454, 454, 454,
    341, 454, 454, 454, 454, 454, 454, 454,
};

static const uint8_t k_intensities[N10_POINTS_PER_FRAME] = {
    63, 44, 44, 15, 50, 111, 142, 136,
    65, 76, 87, 155, 147, 133, 118, 104,
};

static bool frames_equal(const n10_frame_t *a, const n10_frame_t *b)
{
    return a->speed_us == b->speed_us &&
           a->start_angle_cdeg == b->start_angle_cdeg &&
           a->end_angle_cdeg == b->end_angle_cdeg &&
           memcmp(a->points, b->points, sizeof(a->points)) == 0;
}

static void test_decode_golden(void)
{
    n10_frame_t frame;

    memset(&frame, 0xA5, sizeof(frame));
    CHECK(n10_checksum(k_golden, N10_CHECKSUM_OFFSET) == 0x8E);
    CHECK(n10_frame_decode(k_golden, &frame));

    CHECK(frame.speed_us == 0x105D);
    CHECK(frame.start_angle_cdeg == 0x170E);
    CHECK(frame.end_angle_cdeg == 0x1BBA);
    for (uint32_t i = 0u; i < N10_POINTS_PER_FRAME; ++i) {
        CHECK(frame.points[i].distance_mm == k_distances[i]);
        CHECK(frame.points[i].intensity == k_intensities[i]);
    }

    CHECK(n10_frame_scan_hz_x100(&frame) == 994u); /* 9.94Hz */

    CHECK(n10_frame_point_angle_cdeg(&frame, 0) == 5902);
    CHECK(n10_frame_point_angle_cdeg(&frame, 1) == 5981);
    CHECK(n10_frame_point_angle_cdeg(&frame, 7) == 6460);
    CHECK(n10_frame_point_angle_cdeg(&frame, 15) == 7098);
    CHECK(n10_frame_point_angle_cdeg(&frame, 16) == -1);
    CHECK(n10_frame_point_angle_cdeg(NULL, 0) == -1);

    /* 360 -> 0 回绕：359.02° .. 10.98°，跨度 11.96°。 */
    n10_frame_t wrap = frame;
    wrap.start_angle_cdeg = 35902u;
    wrap.end_angle_cdeg = 1098u;
    CHECK(n10_frame_point_angle_cdeg(&wrap, 0) == 35902);
    CHECK(n10_frame_point_angle_cdeg(&wrap, 1) == 35981);
    CHECK(n10_frame_point_angle_cdeg(&wrap, 8) == 539);
    CHECK(n10_frame_point_angle_cdeg(&wrap, 15) == 1098);

    /* 4166us * 24 = 100ms -> 10.00Hz；0 表示无有效转速。 */
    n10_frame_t speed = frame;
    speed.speed_us = 4166u;
    CHECK(n10_frame_scan_hz_x100(&speed) == 1000u);
    speed.speed_us = 0u;
    CHECK(n10_frame_scan_hz_x100(&speed) == 0u);
    CHECK(n10_frame_scan_hz_x100(NULL) == 0u);

    wrap.end_angle_cdeg = 36000u;
    CHECK(n10_frame_point_angle_cdeg(&wrap, 0) == -1);
}

static void test_decode_rejects_bad_frames(void)
{
    uint8_t raw[N10_FRAME_SIZE];
    n10_frame_t frame;

    memcpy(raw, k_golden, sizeof(raw));
    raw[57] ^= 0x01u;
    CHECK(!n10_frame_decode(raw, &frame));

    memcpy(raw, k_golden, sizeof(raw));
    raw[0] = 0x00u;
    CHECK(!n10_frame_decode(raw, &frame));

    memcpy(raw, k_golden, sizeof(raw));
    raw[2] = 0x3Bu;
    CHECK(!n10_frame_decode(raw, &frame));

    raw[2] = k_golden[2];
    CHECK(!n10_frame_decode(raw, NULL));
    CHECK(!n10_frame_decode(NULL, &frame));
    CHECK(n10_checksum(NULL, 57u) == 0u);
}

static void test_parser_frame_by_frame(void)
{
    n10_parser_t parser;
    n10_frame_t expected;
    n10_frame_t out;
    int emitted = 0;

    n10_parser_init(&parser);
    CHECK(n10_frame_decode(k_golden, &expected));

    for (uint32_t i = 0u; i < N10_FRAME_SIZE; ++i) {
        n10_parse_event_t ev = n10_parser_push(&parser, k_golden[i], &out);
        if (i + 1u < N10_FRAME_SIZE) {
            CHECK(ev == N10_PARSE_NONE);
        } else {
            CHECK(ev == N10_PARSE_FRAME);
            ++emitted;
            CHECK(frames_equal(&out, &expected));
        }
    }
    CHECK(emitted == 1);
    CHECK(parser.frames_ok == 1u);
    CHECK(parser.checksum_errors == 0u);
    CHECK(parser.format_errors == 0u);
    CHECK(parser.length == 0u);

    /* 连续两帧、无间隔。 */
    n10_parser_init(&parser);
    emitted = 0;
    for (uint32_t f = 0u; f < 2u; ++f) {
        for (uint32_t i = 0u; i < N10_FRAME_SIZE; ++i) {
            if (n10_parser_push(&parser, k_golden[i], &out) ==
                N10_PARSE_FRAME) {
                ++emitted;
                CHECK(frames_equal(&out, &expected));
            }
        }
    }
    CHECK(emitted == 2);
    CHECK(parser.frames_ok == 2u);
    CHECK(parser.checksum_errors == 0u);
    CHECK(parser.format_errors == 0u);
    CHECK(parser.length == 0u);
}

static void test_parser_resync_after_garbage(void)
{
    n10_parser_t parser;
    n10_frame_t out;
    int emitted = 0;
    const uint8_t garbage[] = {
        0x00, 0xFF, 0xA5, 0x00, 0xA5, 0x5A, 0x00,
    };

    n10_parser_init(&parser);
    for (uint32_t i = 0u; i < sizeof(garbage); ++i) {
        if (n10_parser_push(&parser, garbage[i], &out) == N10_PARSE_FRAME) {
            ++emitted;
        }
    }
    for (uint32_t i = 0u; i < N10_FRAME_SIZE; ++i) {
        if (n10_parser_push(&parser, k_golden[i], &out) == N10_PARSE_FRAME) {
            ++emitted;
        }
    }
    CHECK(emitted == 1);
    CHECK(parser.frames_ok == 1u);
    CHECK(parser.checksum_errors == 0u);
    CHECK(parser.format_errors == 7u); /* 7 个垃圾字节全部被丢弃并计数 */
    CHECK(parser.length == 0u);
}

static void test_parser_resync_after_bad_checksum(void)
{
    n10_parser_t parser;
    n10_frame_t expected;
    n10_frame_t out;
    uint8_t corrupt[N10_FRAME_SIZE];
    n10_parse_event_t ev = N10_PARSE_NONE;

    n10_parser_init(&parser);
    CHECK(n10_frame_decode(k_golden, &expected));
    memcpy(corrupt, k_golden, sizeof(corrupt));
    corrupt[57] ^= 0x01u; /* 只破坏校验字节 */

    for (uint32_t i = 0u; i < N10_FRAME_SIZE; ++i) {
        ev = n10_parser_push(&parser, corrupt[i], &out);
    }
    CHECK(ev == N10_PARSE_BAD_CHECKSUM);
    CHECK(parser.frames_ok == 0u);
    CHECK(parser.checksum_errors == 1u);
    CHECK(parser.format_errors == N10_FRAME_SIZE - 1u);
    CHECK(parser.length == 0u); /* 坏帧里没有下一帧帧头 */

    for (uint32_t i = 0u; i < N10_FRAME_SIZE; ++i) {
        ev = n10_parser_push(&parser, k_golden[i], &out);
    }
    CHECK(ev == N10_PARSE_FRAME);
    CHECK(frames_equal(&out, &expected));
    CHECK(parser.frames_ok == 1u);
    CHECK(parser.checksum_errors == 1u);
    CHECK(parser.format_errors == N10_FRAME_SIZE - 1u);
    CHECK(parser.length == 0u);
}

static void test_parser_keeps_header_inside_bad_frame(void)
{
    n10_parser_t parser;
    n10_frame_t expected;
    n10_frame_t out;
    uint8_t fake[10] = {
        0xA5, 0x5A, 0x3A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    };
    uint8_t stream[sizeof(fake) + N10_FRAME_SIZE];
    int emitted = 0;
    int bad_checksum = 0;

    memcpy(stream, fake, sizeof(fake));
    memcpy(stream + sizeof(fake), k_golden, N10_FRAME_SIZE);
    n10_parser_init(&parser);
    CHECK(n10_frame_decode(k_golden, &expected));

    for (uint32_t i = 0u; i < sizeof(stream); ++i) {
        n10_parse_event_t ev = n10_parser_push(&parser, stream[i], &out);
        if (ev == N10_PARSE_FRAME) {
            ++emitted;
            CHECK(frames_equal(&out, &expected));
        } else if (ev == N10_PARSE_BAD_CHECKSUM) {
            ++bad_checksum;
        }
    }
    /* 假帧的 58B = 10B 假头 + 好帧前 48B；校验失败后不能把好帧一起丢掉。 */
    CHECK(bad_checksum == 1);
    CHECK(emitted == 1);
    CHECK(parser.frames_ok == 1u);
    CHECK(parser.checksum_errors == 1u);
    CHECK(parser.format_errors == sizeof(fake) - 1u);
    CHECK(parser.length == 0u);
}

static void test_parser_keeps_second_a5(void)
{
    n10_parser_t parser;
    n10_frame_t out;
    n10_parse_event_t ev = N10_PARSE_NONE;

    n10_parser_init(&parser);
    /* 第一个 A5 后紧跟新的 A5 5A 3A，解析器应把后一个当成真正帧头。 */
    CHECK(n10_parser_push(&parser, 0xA5u, &out) == N10_PARSE_NONE);
    for (uint32_t i = 0u; i < N10_FRAME_SIZE; ++i) {
        ev = n10_parser_push(&parser, k_golden[i], &out);
    }
    CHECK(ev == N10_PARSE_FRAME);
    CHECK(parser.frames_ok == 1u);
    CHECK(parser.format_errors == 1u);
    CHECK(parser.checksum_errors == 0u);
    CHECK(parser.length == 0u);
}

int main(void)
{
    test_decode_golden();
    test_decode_rejects_bad_frames();
    test_parser_frame_by_frame();
    test_parser_resync_after_garbage();
    test_parser_resync_after_bad_checksum();
    test_parser_keeps_header_inside_bad_frame();
    test_parser_keeps_second_a5();

    printf("test_n10_protocol: %d checks, %d failures\n",
           s_checks, s_failures);
    return s_failures == 0 ? 0 : 1;
}
