#ifndef DIAG_H
#define DIAG_H

#include <stdbool.h>
#include <stddef.h>

/*
 * 硬件自检模块（仅测试用，验证完可整体删除本目录）。
 *
 * 控制台命令 test:<sub>，注册在 comm.c：
 *   test:motor <l|r> <duty>   单轮开环，duty -1000..1000，2 s 自动停
 *   test:servo <deg>          舵机 0..180°
 *   test:imu                  切全数据模式，读角度 + 原始加速度/陀螺仪
 *   test:stop                 立即停止开环电机
 *
 * 电机开环由电机控制任务执行（diag_motor_tick），不绕过任务所有权。
 */

/* comm 任务调用：解析并投递自检请求。 */
int diag_handle_test(const char *args, size_t len);

/* 电机控制任务调用：是否有待处理/进行中的开环自检。 */
bool diag_motor_active(void);

/* 电机控制任务调用：应用请求、采样编码器、到时自动停止。 */
void diag_motor_tick(void);

#endif /* DIAG_H */
