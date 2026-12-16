#ifndef N10_PROTOCOL_H
#define N10_PROTOCOL_H

/*
 * 镭神 N10 串口点云协议 V1.1（纯 C，不依赖 HAL/RTOS，可在主机上单测）。
 *
 * 串口：230400 8N1，无流控。雷达上电自动输出。
 * 一帧 58 字节，所有多字节字段为大端：
 *   Byte 0..1   A5 5A               帧头
 *   Byte 2      3A                  整帧长度（58 字节，含校验）
 *   Byte 3..4   speed               转速：一个码盘齿的时间，单位 us
 *   Byte 5..6   start_angle         起始角，单位 0.01 deg
 *   Byte 7..54  16 x (distance, intensity)
 *                                     distance 为 mm，intensity 为 1 字节 PEAK
 *   Byte 55..56 end_angle           结束角，单位 0.01 deg
 *   Byte 57     checksum            Byte0..Byte56 的 8 位累加和（不是 CRC8）
 *
 * 注意：手册里把校验字节叫 CRC，但算法就是逐字节相加取低 8 位。
 * 原始帧只包含起始/结束角；n10_frame_point_angle_cdeg() 按官方 ROS 驱动的
 * 线性插值方式（i * span / 15）给出 16 个点的估算角度，仅作便利接口。
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define N10_FRAME_HEADER_0          0xA5u
#define N10_FRAME_HEADER_1          0x5Au
#define N10_FRAME_LENGTH            0x3Au  /* 58 = 从帧头到校验字节 */
#define N10_FRAME_SIZE              58u
#define N10_POINTS_PER_FRAME        16u
#define N10_POINT_SIZE              3u
#define N10_DATA_OFFSET             7u
#define N10_END_ANGLE_OFFSET        55u
#define N10_CHECKSUM_OFFSET         57u
#define N10_FULL_TURN_CDEG          36000u /* 360.00 deg */
#define N10_INVALID_DISTANCE_MM     0xFFFFu /* 官方 ROS 驱动按无效点跳过 */

typedef struct {
    uint16_t distance_mm; /* 0xFFFF 为无效点；0/过小值是否有效由上层按场景判断 */
    uint8_t intensity;    /* PEAK，原始 0..255 */
} n10_point_t;

typedef struct {
    uint16_t speed_us;         /* 一个码盘齿时间(us)，整圈 = speed_us * 24 */
    uint16_t start_angle_cdeg; /* 0.01 deg */
    uint16_t end_angle_cdeg;   /* 0.01 deg；过 360->0 时会小于起始角 */
    n10_point_t points[N10_POINTS_PER_FRAME];
} n10_frame_t;

typedef enum {
    N10_PARSE_NONE = 0,       /* 还需要更多字节 */
    N10_PARSE_FRAME = 1,      /* 收到并校验通过一整帧，frame 已填好 */
    N10_PARSE_BAD_CHECKSUM = 2, /* 收满 58B 但累加和不对，已重同步 */
    N10_PARSE_BAD_FORMAT = 3,   /* 帧头/长度不符，丢弃了格式不符的字节 */
} n10_parse_event_t;

typedef struct {
    uint8_t buffer[N10_FRAME_SIZE]; /* 重同步用滑动窗口 */
    uint8_t length;                 /* 当前窗口内字节数 */
    uint32_t frames_ok;             /* 校验成功并输出的帧数 */
    uint32_t checksum_errors;       /* 收满帧但校验失败的次数 */
    uint32_t format_errors;         /* 帧头/长度不符或校验失败后重同步丢弃的字节数 */
} n10_parser_t;

/* 初始化解析器（清零全部状态，包括计数）。 */
void n10_parser_init(n10_parser_t *parser);

/*
 * 逐字节喂入解析器（单生产者，非线程安全）。
 * 返回 N10_PARSE_FRAME 时 frame 非空则写入解析结果；
 * 其它返回值不会修改 frame。解析器遇到错帧会滑动重同步，不丢弃后续好帧。
 */
n10_parse_event_t n10_parser_push(n10_parser_t *parser, uint8_t byte,
                                  n10_frame_t *frame);

/* 对一段完整原始帧做校验+解析；成功返回 true。不修改解析器或计数。 */
bool n10_frame_decode(const uint8_t raw[N10_FRAME_SIZE], n10_frame_t *frame);

/* Byte0..Byte56 的 8 位累加和。 */
uint8_t n10_checksum(const uint8_t *data, size_t length);

/*
 * 第 index(0..15) 个点的估算角度，单位 0.01 deg，范围 0..35999。
 * 原始帧只有起始/结束角；这里按官方 ROS 驱动做法在二者之间均匀插值并处理
 * 360 度回绕。index 越界或 frame 为 NULL 返回 -1。
 */
int32_t n10_frame_point_angle_cdeg(const n10_frame_t *frame, uint8_t index);

/*
 * 由码盘齿时间换算扫描频率，返回 0.01 Hz 为单位的值（例：4166us -> 1000，
 * 即 10.00Hz；整圈 24 齿）。speed_us 为 0 时返回 0。
 */
uint32_t n10_frame_scan_hz_x100(const n10_frame_t *frame);

#ifdef __cplusplus
}
#endif

#endif /* N10_PROTOCOL_H */
