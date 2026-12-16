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
 *
 * 上行命令：
 *   0x81 周期遥测   LEN=56，布局见 host_telemetry_pack()
 *   0xFF 未知/非法命令应答，LEN=1，payload 为原命令码
 */

#define HOST_DEVICE_ID          0x01u
#define HOST_CMD_VELOCITY       0x01u
#define HOST_CMD_SERVO          0x02u
#define HOST_CMD_ESTOP          0x03u
#define HOST_CMD_CLEAR_ESTOP    0x04u
#define HOST_CMD_TELEMETRY_CFG  0x05u
#define HOST_CMD_TELEMETRY      0x81u
#define HOST_CMD_ERROR          0xFFu

#define HOST_TELEMETRY_VERSION      1u
#define HOST_TELEMETRY_PAYLOAD_SIZE 56u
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

/* 当前只有直接速度模式；后续运动原语在此扩展。 */
#define HOST_MODE_DIRECT 0u

typedef struct {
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
} host_telemetry_t;

/*
 * 将快照编码为 56 字节小端 payload（不包含帧头、CMD、LEN、CRC）。
 * 返回写入字节数；容量不足或参数为空返回 0。纯 C，无 RTOS/硬件依赖。
 */
size_t host_telemetry_pack(uint8_t *out, size_t capacity,
                           const host_telemetry_t *telemetry);

#endif /* HOST_PROTOCOL_H */
