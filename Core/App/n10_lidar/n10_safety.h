#ifndef N10_SAFETY_H
#define N10_SAFETY_H

/*
 * N10 碰撞安全核心（纯 C，不依赖 HAL/RTOS，可在 PC 上单测/重放）。
 *
 * 数据流：
 *   n10 任务每收到一帧合法点云 -> n10_safety_on_frame()
 *   解析器错误计数变化         -> n10_safety_note_parse()
 *   motor 任务每 10 ms         -> n10_safety_evaluate() -> force_stop / 状态
 *
 * 扇区图：72 个 5° 扇区（车体坐标，0°=车头正前，角度逆时针增大）。
 * 每转一圈（约 100 ms @10 rev/s）每个扇区会被重新观测；每帧 16 点插值后
 * 落入对应扇区，记录该次经过时的最小有效距离。0xFFFF/超量程按“最远量程内无
 * 障碍”处理，0 距离按最近的障碍处理（保守）。
 *
 * 碰撞预测（保守几何，全部包含传感器原点，因此沿任一条射线危险区是 [0,d_exit]）：
 *   - 前进/后退：以车体中心为原点的走廊矩形，前后按 速度*反应时间 + v^2/(2a)
 *     + stop_margin 延伸，左右加 side_margin；
 *   - 旋转（|w| 超过门限）：以车体中心为圆心的扫掠圆盘（半对角线+裕量）。
 *   扇区最小距离按扇区中心角检验，并把 hazard 放大 d*sin(2.5°)+1mm 补偿角度
 *   离散误差，因此只会偏保守（可能多停，不会漏掉已观测到的点）。
 *
 * 状态机：
 *   INIT  上电/重新定向后等待“帧新鲜 + 72 扇区覆盖完整”；此状态禁止运动。
 *   READY 数据健康且当前运动学包络内无风险；允许运动。
 *   RISK_LATCHED  预测会碰撞 -> 锁存停车。
 *   FAULT_LATCHED 无数据/过期/覆盖缺口/解析质量异常 -> 锁存停车。
 *   锁存后只有 n10_safety_evaluate(request_clear=true) 且传感器已重新健康、
 *   覆盖完整、本周期没有运动需求时才回到 READY；清除不会恢复任何旧速度。
 */

#include "n10_protocol.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define N10_SAFETY_SECTORS          72u
#define N10_SAFETY_SECTOR_CDEG      (36000u / N10_SAFETY_SECTORS) /* 500 = 5° */
#define N10_SAFETY_SCAN_BINS        12u /* 每 30° 一个方向，供标定/诊断 */
#define N10_SAFETY_SCAN_BIN_SECTORS (N10_SAFETY_SECTORS / N10_SAFETY_SCAN_BINS)

typedef enum {
    N10_SAFETY_INIT = 0,          /* 尚未取得完整覆盖，禁止运动（未锁存） */
    N10_SAFETY_READY = 1,         /* 传感器健康、包络内无风险 */
    N10_SAFETY_RISK_LATCHED = 2,  /* 预测碰撞，锁存停车 */
    N10_SAFETY_FAULT_LATCHED = 3, /* 传感器/覆盖/质量故障，锁存停车 */
} n10_safety_state_t;

#define N10_SAFETY_REASON_RISK_FRONT (1u << 0)
#define N10_SAFETY_REASON_RISK_REAR  (1u << 1)
#define N10_SAFETY_REASON_RISK_ROT   (1u << 2)
#define N10_SAFETY_REASON_NO_DATA    (1u << 3)
#define N10_SAFETY_REASON_COVERAGE   (1u << 4)
#define N10_SAFETY_REASON_QUALITY    (1u << 5)

#define N10_SAFETY_REASON_MASK_RISK  0x0007u
#define N10_SAFETY_REASON_MASK_FAULT 0x0038u

typedef struct {
    uint16_t body_length_mm;      /* 车体前后总长（沿运动方向） */
    uint16_t body_width_mm;       /* 车体左右总宽 */
    uint16_t sensor_forward_mm;   /* 车体旋转中心 -> 雷达的向前偏距（装在车头=半车长） */
    uint16_t side_margin_mm;      /* 侧向额外裕量 */
    uint16_t stop_margin_mm;      /* 纵向额外停车裕量（含测距/地面误差） */
    uint16_t max_range_mm;        /* 超过该距离/0xFFFF 都视为“该量程内无障” */
    uint16_t reaction_ms;         /* 感知+通信+执行反应时间 */
    uint16_t decel_mm_s2;         /* 保守假设的制动减速度 */
    uint16_t stale_ms;            /* 最新合法帧超过该年龄 -> NO_DATA */
    uint16_t coverage_max_age_ms; /* 扇区超过该年龄未更新 -> 覆盖缺口 */
    uint16_t quality_gap_limit;   /* 1 s 窗口内允许的丢帧数，超出 -> QUALITY */
    int16_t yaw_offset_cdeg;      /* 传感器 0° 射线在车体坐标里的 CCW 角，(-18000,18000] */
    uint8_t sensor_ccw;           /* 1: 传感器角度增大方向为俯视逆时针(CCW) */
    uint8_t min_intensity;        /* 0=所有强度有效；>0 时弱回波按“无障碍”处理 */
} n10_safety_config_t;

typedef struct {
    float v_cmd_mps;   /* 本周期实际要执行的运动学指令（已含航向外环） */
    float w_cmd_rps;
    float v_meas_mps;  /* 编码器低通实测 */
    float w_meas_rps;
} n10_safety_motion_t;

typedef struct {
    uint8_t state;                    /* n10_safety_state_t */
    uint16_t reason;                  /* 当前锁存/告警原因位图 */
    uint16_t warning;                 /* 预留：非锁存告警位（当前恒 0） */
    bool force_stop;                  /* true: 本周期必须立即强制停车并保持锁存 */
    bool clear_accepted;              /* 本周期 request_clear 被接受 */
    bool clear_rejected;              /* 本周期 request_clear 被拒绝 */
    uint16_t nearest_mm;              /* 全向最近有效距离；无数据 0xFFFF */
    int16_t nearest_angle_cdeg;       /* 最近点所在扇区中心，车体坐标，(-18000,18000] */
    uint16_t front_mm;                /* 车头 ±45° 内最小距离；无数据 0xFFFF */
    uint16_t frame_age_ms;            /* 最新合法帧年龄；从未收到 0xFFFF */
    uint8_t fresh_sectors;            /* 年龄在 coverage_max_age_ms 内的扇区数 */
    uint8_t coverage_pct;             /* fresh_sectors*100/72 */
    uint16_t latch_count;             /* 上电以来进入锁存的次数 */
    uint32_t last_stop_ms;            /* 最近一次安全层强制制动的 uptime_ms；无则 0xFFFFFFFF */
    uint32_t last_stop_age_ms;        /* 距最近制动；无则 0xFFFFFFFF */
    uint16_t max_latency_ms;          /* READY 且运动时观测到的最大“最新帧年龄” */
} n10_safety_output_t;

/* 内核只读状态（调用方静态分配，约 2 KB）。字段视为私有。 */
typedef struct {
    n10_safety_config_t cfg;
    float sector_sin[N10_SAFETY_SECTORS];
    float sector_cos[N10_SAFETY_SECTORS];
    uint16_t sector_mm[N10_SAFETY_SECTORS];
    uint32_t sector_seen_ms[N10_SAFETY_SECTORS];
    uint8_t sector_seen[N10_SAFETY_SECTORS];
    uint32_t last_frame_ms;
    uint32_t last_seq;
    bool have_frame;
    uint32_t gap_window_start_ms;
    uint32_t gap_window_missing;
    uint32_t last_checksum_errors;
    uint32_t last_format_errors;
    bool parse_baseline_valid;
    bool pending_quality;
    uint8_t state;
    uint16_t reason;
    uint16_t latch_count;
    uint32_t last_stop_ms;
    uint16_t max_latency_ms;
    bool spin_active;          /* 正在计时“无平移需求但实测自转” */
    uint32_t spin_since_ms;
    uint32_t frames_seen;
    uint32_t seq_gaps_total;
    uint32_t parse_events_total;
} n10_safety_t;

/* 实车几何默认值（2026-12-17 用户确认）：车长 210 mm、宽 230 mm，N10 装在
 * 车头最前方正中央、离地 210 mm；雷达旋转中心按车体中心计算（sensor_forward=105）。
 * 量程/裕量/反应时间/减速度是保守初值，须由落地制动实测复核。 */
#define N10_SAFETY_DEFAULT_BODY_LENGTH_MM   210u
#define N10_SAFETY_DEFAULT_BODY_WIDTH_MM    230u
#define N10_SAFETY_DEFAULT_SENSOR_FORWARD_MM 105u
#define N10_SAFETY_DEFAULT_SIDE_MARGIN_MM   60u
#define N10_SAFETY_DEFAULT_STOP_MARGIN_MM   120u
#define N10_SAFETY_DEFAULT_MAX_RANGE_MM     6000u
#define N10_SAFETY_DEFAULT_REACTION_MS      150u
#define N10_SAFETY_DEFAULT_DECEL_MM_S2      500u
#define N10_SAFETY_DEFAULT_STALE_MS         150u
#define N10_SAFETY_DEFAULT_COVERAGE_AGE_MS  300u
#define N10_SAFETY_DEFAULT_GAP_LIMIT        15u
/*
 * 安装角标定（2026-12-17 实车架空，USART1 safe:scan + 遥测 v3）：
 *   - 障碍物置于车头正前方约40cm：默认映射(0°,CCW)读到扇区中心 +2.5°（0..5°），
 *     说明传感器正前≈车头正前；
 *   - 同一障碍物移到车左侧：默认映射读到 -57.5°（车体右侧方向），说明传感器
 *     角度增大方向是俯视顺时针；因此 sensor_ccw=0（vehicle = offset - sensor）。
 *   - 取 offset=+250 cdeg(2.5°) 补偿扇区量化；标定后左侧障碍读到 +62.5°（左侧），
 *     与车体坐标 +CCW/左 一致。数值量化误差 ≤ 半个扇区(2.5°)，侧向裕量 60mm 覆盖。
 */
#define N10_SAFETY_DEFAULT_YAW_OFFSET_CDEG  250
#define N10_SAFETY_DEFAULT_SENSOR_CCW       0u
#define N10_SAFETY_DEFAULT_MIN_INTENSITY    0u

/* 运动门限：小于该值视为静止，不做该方向碰撞预测。 */
#define N10_SAFETY_V_EPS_MM_S   5.0f
#define N10_SAFETY_W_EPS_RAD_S  0.030f
/* 无平移需求时编码器测得原地旋转需持续该时间才按旋转风险处理：
 * 直线刹车末段左右轮速差会短暂 >0.03 rad/s，250 ms 持续门限避免误锁存。 */
#define N10_SAFETY_SPIN_CONFIRM_MS 250u

/*
 * 实测（2026-12-17，架空静止、288 帧/4608 点）：距离 0 的原始点只出现 2 次，
 * 强度分别为 5、7（其余点强度 5..202，没有 <500 mm 的近距离回波）。因此把
 * “0 距离且强度 ≤ 本阈值”的弱回波视为噪声点丢弃（不更新扇区，也不当作近障）；
 * 若 0 距离回波强度更高，仍在安全逻辑里按 0 mm 障碍保守处理。
 */
#define N10_SAFETY_ZERO_NOISE_MAX_INTENSITY 20u

void n10_safety_config_default(n10_safety_config_t *cfg);
bool n10_safety_config_valid(const n10_safety_config_t *cfg);

/* 初始化（按默认配置或给定配置），重算扇区三角表并清空扇区图。 */
void n10_safety_init(n10_safety_t *s, const n10_safety_config_t *cfg,
                     uint32_t now_ms);

/* 喂入一帧合法点云（sequence 为驱动层上电后递增的合法帧序号）。 */
void n10_safety_on_frame(n10_safety_t *s, const n10_frame_t *frame,
                         uint32_t sequence, uint32_t now_ms);

/* 告知解析器累计错误计数（上电起）；READY 后计数增长记为质量异常。 */
void n10_safety_note_parse(n10_safety_t *s, uint32_t checksum_errors,
                           uint32_t format_errors, uint32_t now_ms);

/* 每个控制周期调用：更新新鲜度/覆盖/质量/碰撞判断并返回决策。 */
void n10_safety_evaluate(n10_safety_t *s, uint32_t now_ms,
                         const n10_safety_motion_t *motion,
                         bool request_clear, n10_safety_output_t *out);

/* 标定用：修改安装角映射（RAM），清空扇区图；已锁存状态不会被清除。 */
bool n10_safety_set_orientation(n10_safety_t *s, int16_t yaw_offset_cdeg,
                                uint8_t sensor_ccw, uint32_t now_ms);

/*
 * 标定/诊断：按车体角度 0..360° 每 30° 一格，输出该格内最新观测到的最小距离。
 * 超过 max_age_ms 未更新或从未观测的格子输出 0xFFFF。返回写入的格数(12)。
 */
unsigned n10_safety_scan(const n10_safety_t *s, uint32_t now_ms,
                         uint16_t *bins, uint32_t max_age_ms);

#ifdef __cplusplus
}
#endif

#endif /* N10_SAFETY_H */
