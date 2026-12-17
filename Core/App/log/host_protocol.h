#ifndef HOST_PROTOCOL_H
#define HOST_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

/*
 * 上位机二进制协议（USART3，115200 8N1）。
 *
 * 所有命令沿用 BSP 的 uart_protocol 帧：
 *   AA 55 | DEV=01 | CMD | LEN | PAYLOAD[LEN] | CRC-8/SMBUS(DEV..PAYLOAD)
 *
 * 下行命令：
 *   0x01 速度       LEN=4   int16 v_mm_s, int16 w_mrad_s
 *   0x02 舵机角度   LEN=2   int16 angle_deg (0..180)
 *   0x03 软件急停   LEN=0   锁存；控制任务下个周期制动，直到显式解除
 *   0x04 解除急停   LEN=0   仅车辆静止时生效；不恢复旧速度
 *   0x05 遥测频率   LEN=1   uint8 hz，0=关闭，1..50 开启
 *   0x06 航向保持   LEN=2   int16 delta_cedeg：相对开启瞬间的期望左转角（+逆时针/左），±18000
 *   0x07 退出航向   LEN=0   回直接速度模式；清旧速度，必须重新发0x01
 *   0x08 原地转向   LEN=2   int16 delta_cedeg：静止时固件100Hz原地转，自动DONE/TIMEOUT
 *
 * 上行命令：
 *   0x81 周期遥测   v4 LEN=92（兼容解析v3 LEN=88 / v2 LEN=64 / v1 LEN=56），布局见 host_telemetry_pack()
 *   0xFF 未知/非法命令应答，LEN=1，payload 为原命令码
 */

#define HOST_DEVICE_ID          0x01u
#define HOST_CMD_VELOCITY       0x01u
#define HOST_CMD_SERVO          0x02u
#define HOST_CMD_ESTOP          0x03u
#define HOST_CMD_CLEAR_ESTOP    0x04u
#define HOST_CMD_TELEMETRY_CFG  0x05u
#define HOST_CMD_YAW_HOLD       0x06u
#define HOST_CMD_YAW_RELEASE    0x07u
#define HOST_CMD_TURN           0x08u
#define HOST_CMD_TELEMETRY      0x81u
#define HOST_CMD_ERROR          0xFFu

#define HOST_TELEMETRY_VERSION      4u
#define HOST_TELEMETRY_V4_SIZE      92u
#define HOST_TELEMETRY_V3_SIZE      88u
#define HOST_TELEMETRY_V2_SIZE      64u
#define HOST_TELEMETRY_PAYLOAD_SIZE HOST_TELEMETRY_V4_SIZE
#define HOST_TELEMETRY_V1_SIZE      56u
#define HOST_TELEMETRY_HZ_DEFAULT   20u
#define HOST_TELEMETRY_HZ_MAX       50u

/* 遥测 flags。未定义位必须视为 0，解析端不要因为未知位拒绝。 */
#define HOST_FLAG_ESTOP_LATCHED     (1u << 0)
#define HOST_FLAG_CMD_FRESH         (1u << 1)
#define HOST_FLAG_IMU_VALID         (1u << 2)
#define HOST_FLAG_WATCHDOG_ENABLED  (1u << 3)
#define HOST_FLAG_RESET_WATCHDOG    (1u << 4)
#define HOST_FLAG_LEFT_PID_ON       (1u << 5)
#define HOST_FLAG_RIGHT_PID_ON      (1u << 6)
#define HOST_FLAG_YAW_HOLD          (1u << 7)
#define HOST_FLAG_YAW_FAULT         (1u << 8)
#define HOST_FLAG_HEADING_BRAKING   (1u << 9)  /* mode1 active controlled stop; cmd_v is synthetic */
#define HOST_FLAG_HEADING_TRIMMING  (1u << 10) /* mode1 standstill residual-heading trim */
#define HOST_FLAG_TURN_DONE         (1u << 11) /* last mode3 request reached band+dwell */
#define HOST_FLAG_TURN_FAILED       (1u << 12) /* last mode3 request timed out / IMU fault */

/* 遥测 mode 字段。 */
#define HOST_MODE_DIRECT 0u
#define HOST_MODE_YAW_HOLD 1u
#define HOST_MODE_YAW_FAULT 2u
#define HOST_MODE_YAW_TURN 3u  /* firmware local in-place turn (text command turn:<ccw_cdeg>) */

typedef struct {
    uint8_t version;      /* 写入快照的协议版本：1、2、3 或 4 */
    uint16_t flags;
    uint8_t mode;
    uint32_t sequence;
    uint32_t uptime_ms;
    uint32_t estop_count;
    uint32_t ctrl_overruns;
    uint16_t ctrl_max_late_ms;
    uint16_t telemetry_hz;
    int16_t cmd_v_mm_s;
    int16_t cmd_w_mrad_s;
    int16_t meas_v_mm_s;
    int16_t meas_w_mrad_s;
    float meas_rpm_left;
    float meas_rpm_right;
    int16_t target_rpm_left;
    int16_t target_rpm_right;
    int16_t duty_left;
    int16_t duty_right;
    float yaw_deg;
    uint16_t imu_age_ms;
    uint16_t telemetry_drops;
    /* v2 新增长度 8 字节：航向环观测。v1 发送时这 8 字节不存在。 */
    int16_t yaw_target_cdeg; /* 相对开启yaw的期望CCW角，+左转，度*100 */
    int16_t yaw_error_cdeg;  /* wrap到(-180,180]的CCW航向误差，度*100 */
    int16_t yaw_cmd_mrad_s;  /* 航向外环输出（已限幅）；直接模式为0 */
    uint16_t reserved;
    /* v3 新增 24 字节（offset 64..87）：N10 碰撞安全层观测。v1/v2 发送时不存在。 */
    uint8_t safety_state;            /* 0 INIT 1 READY 2 RISK_LATCHED 3 FAULT_LATCHED */
    uint8_t safety_coverage_pct;     /* 新鲜扇区百分比 0..100 */
    uint8_t safety_fresh_sectors;    /* 新鲜扇区数 0..72 */
    uint8_t safety_flags;            /* bit0=安全层锁存中 */
    uint16_t safety_reason;          /* 锁存/告警原因位图 */
    uint16_t safety_nearest_mm;      /* 全向最近有效距离；无数据 0xFFFF */
    int16_t safety_nearest_angle_cdeg; /* 最近扇区中心角，车体坐标 +CCW/左 */
    uint16_t safety_front_mm;        /* 车头±45°最小距离；无数据 0xFFFF */
    uint16_t safety_frame_age_ms;    /* 最新合法帧年龄；从未收到 0xFFFF */
    uint16_t safety_latch_count;     /* 上电以来安全层锁存次数 */
    uint16_t safety_max_latency_ms;  /* READY且运动时最坏最新帧年龄 */
    uint32_t safety_last_brake_ms;   /* 最近一次安全层强制制动时的 uptime_ms；无=0xFFFFFFFF */
    uint16_t safety_last_brake_age_ms; /* 距最近制动毫秒；无=0xFFFF */
    /* v4 新增 4 字节（offset 88..91）：航向外环调试量。v1/v2/v3 发送时不存在。 */
    int16_t heading_i_mrad_s;        /* 航向积分项，rad/s*1000，CCW 正 */
    int16_t heading_w_limit_mrad_s;  /* 当前 v 下可行的 |w| 上限，rad/s*1000 */
} host_telemetry_t;

/*
 * 将快照按 t->version 编码为 v1 56 / v2 64 / v3 88 / v4 92 字节小端 payload（不含帧/CRC）。
 * 返回写入字节数；容量不足或参数为空返回 0。纯 C，无 RTOS/硬件依赖。
 */
size_t host_telemetry_pack(uint8_t *out, size_t capacity,
                           const host_telemetry_t *telemetry);

#endif /* HOST_PROTOCOL_H */
