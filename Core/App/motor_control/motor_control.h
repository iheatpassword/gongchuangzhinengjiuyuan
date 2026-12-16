#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <stdint.h>
#include <stddef.h>

#include "err_codes.h"

/*
 * 底盘运动学分解 + 双轮速度闭环。
 *
 * 下行（暂时走 USART1 的控制台协议，之后换专用上位机串口时只改通信层）：
 *   CMD 0x01，payload = int16 v_mm_s, int16 w_mrad_s（小端，4 字节）
 *     v：小车前进为正，单位 mm/s
 *     w：逆时针（左转）为正，单位 mrad/s
 *   CMD 0x02，payload = int16 angle_deg（小端，2 字节）
 *     舵机角度，0~180°，超出范围按端点钳位
 *
 * 上行（日志，供串口助手 / VOFA+ 调参）：
 *   pid_l:<target_rpm>,<meas_rpm>,<trim>,<duty>,<count>
 *   pid_r:<target_rpm>,<meas_rpm>,<trim>,<duty>,<count>
 *
 * 文本调参（VOFA+ MotorParams 控件可直接发）：
 *   pid:<0|1>,<kp>,<ki>,<kd>      0=左轮 1=右轮，立即生效
 *   ff:<0|1>,<kff>,<deadband>     前馈增益与起步补偿
 *   store:<0|1|2>                 0=从 Flash 加载 1=保存 2=恢复默认
 *   dump[:0]                      打印当前参数
 *
 * 参数在停车时保存到 W25Q128；上电自动加载，没有记录则用默认值。
 * 本模块只做轮速闭环，不含 IMU 航向融合。
 */

typedef enum {
    MOTOR_TEXT_PID = 0,
    MOTOR_TEXT_FF,
    MOTOR_TEXT_STORE,
    MOTOR_TEXT_DUMP,
} motor_text_cmd_t;

int motor_control_init(void);

/* 通信层调用：校验并投递一帧 0x01 速度指令。返回 ERR_OK 表示已接受。 */
int motor_control_handle_velocity(const uint8_t *payload, uint32_t len);

/* 通信层调用：0x02 舵机角度指令（int16 度，0~180）。 */
int motor_control_handle_servo(const uint8_t *payload, uint32_t len);

/* 直接设置舵机角度（0~180°），供自检/其他模块复用。 */
int motor_control_servo_set(uint16_t deg);

/* 通信层调用：文本调参命令。args 指向 ':' 之后的内容，不带换行。 */
int motor_control_handle_text(motor_text_cmd_t cmd, const char *args, size_t len);

#endif /* MOTOR_CONTROL_H */
