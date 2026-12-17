#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <stdint.h>
#include <stddef.h>

#include "err_codes.h"
#include "n10_safety.h"

/*
 * 底盘运动学分解 + 双轮速度闭环。
 *
 * USART3 二进制协议（命令码/遥测布局见 log/host_protocol.h）。
 * 本模块的 motor 任务是电机、舵机、调参参数和存储请求的唯一拥有者：
 * comm 任务只做解析/校验，然后投递命令，不直接改共享状态或写硬件。
 *
 * USART1 文本命令：
 *   pid:<0|1>,<kp>,<ki>,<kd>      0=左轮 1=右轮；入队后由电机任务生效
 *   ff:<0|1>,<kff>,<deadband>     前馈增益与起步补偿；入队后生效
 *   store:<0|1|2>                 0=从 Flash 加载 1=保存 2=恢复默认
 *   dump[:0]                      由电机任务打印当前参数
 *   head:<kp>,<ki>,<wmax>[,<kd>]  航向外环 RAM 调参（Kd 为 yaw-rate 阻尼；不落 Flash；仅 DIRECT 且静止生效）
 *   turn:<ccw_cdeg>               固件本地原地转向（同二进制0x08；自动DONE/TIMEOUT；0x07/停止退出）
 *   stop                          锁存软件急停（等同二进制 0x03）
 *   clear                         解除急停（静止时才生效，等同 0x04）
 *
 * B 批航向保持（USART3 0x06/0x07）：
 *   0x06 int16 delta_cdeg：记录当前 yaw 为基准，期望相对车体逆时针转 delta_cdeg/100°。
 *        使能后忽略 0x01 的 w，由 IMU yaw 外环输出 w；只在该速度帧新鲜时修正。
 *        IMU 无效/年龄>250ms → 进入 YAW_FAULT、撤销旧速度并受控减速，0x01 被忽略。
 *   0x07 退出航向保持回直接模式，清旧速度；必须重新发 0x01。
 *   急停同样退回直接模式；遥测 mode=1保持/2故障，v2 带 target/error/w。
 *
 * 急停是锁存的软件状态：进入后立即输出 0 目标/0 占空比，并丢弃速度与舵机
 * 运动命令；解除不会恢复旧速度。软件急停不是独立安全回路，不能代替断电。
 * 本模块只做轮速闭环，不含 IMU 航向融合。
 */

typedef enum {
    MOTOR_TEXT_PID = 0,
    MOTOR_TEXT_FF,
    MOTOR_TEXT_STORE,
    MOTOR_TEXT_DUMP,
    MOTOR_TEXT_HEADING,
    MOTOR_TEXT_TURN,
} motor_text_cmd_t;

typedef struct {
    uint32_t control_cycles;
    uint32_t overruns;
    uint32_t estop_count;
    uint32_t telemetry_sequence;
    uint32_t telemetry_tx_drops;
    uint32_t reset_cause;
    uint32_t stack_free_words;
    uint16_t ctrl_max_late_ms;
    uint16_t telemetry_hz;
    uint8_t estop_latched;
    uint8_t watchdog_enabled;
} motor_control_health_t;

int motor_control_init(void);

/* 通信层调用：校验并投递一帧 0x01 速度指令。返回 ERR_OK 表示已入队。 */
int motor_control_handle_velocity(const uint8_t *payload, uint32_t len);

/* 通信层调用：0x02 舵机角度指令（int16 度，0~180）。 */
int motor_control_handle_servo(const uint8_t *payload, uint32_t len);

/* 通信层调用：0x03 锁存急停 / 0x04 解除急停。返回 ERR_OK 表示已入急停队列。 */
int motor_control_handle_estop(void);
int motor_control_handle_clear_estop(void);

/* 通信层调用：0x05 遥测频率，payload[0]=Hz（0=关闭，最大 50）。 */
int motor_control_handle_telemetry_config(const uint8_t *payload, uint32_t len);

/* 通信层调用：0x06 航向保持（int16 相对CCW角度，单位0.01°）；0x07 退出航向保持。 */
int motor_control_handle_yaw_hold(const uint8_t *payload, uint32_t len);
int motor_control_handle_yaw_release(void);

/* 通信层调用：0x08 固件本地原地转向（int16 相对CCW角度，单位0.01°）。
 * 仅静止、READY、IMU新鲜且AUTO模式时受理；自动在容差带驻留后DONE，
 * 或超时/IMU故障进入FAILED，均回直接模式并清速度。 */
int motor_control_handle_yaw_turn(const uint8_t *payload, uint32_t len);

/* 通信层调用：文本调参命令。args 指向 ':' 之后的内容，不带换行。 */
int motor_control_handle_text(motor_text_cmd_t cmd, const char *args, size_t len);

/*
 * 供 stat/诊断读取的一致快照。仅由控制任务写业务状态，这里用短临界区拷贝。
 * stack_free_words 为电机任务的剩余栈（单位：word，越大越空闲）。
 */
int motor_control_get_health(motor_control_health_t *out);

/* 读取最近一个控制周期的 N10 碰撞安全层快照（临界区拷贝，诊断/控制台用）。 */
int motor_control_get_safety(n10_safety_output_t *out);

#endif /* MOTOR_CONTROL_H */
