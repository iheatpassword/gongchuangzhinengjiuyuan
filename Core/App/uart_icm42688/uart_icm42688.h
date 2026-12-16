#ifndef ICM42688_H
#define ICM42688_H

/*
 * 汇电籽-601 姿态模块（板载 ICM42688）的 App 层支持模块。
 *
 * 架构（方案 A）：BSP 只提供通用 USART2 实例 uart2；本模块在 App 层
 * 创建自己的任务，用 uart_read()/uart_write_async() 收发，并复用 BSP
 * 的统一底层协议 uart_protocol 完成组帧/解析。
 *
 * 协议（详见模块资料《汇电籽-601通信协议说明书》）：
 *   帧格式： 0xAA 0x55 | DevID | CMD | LEN | DATA[LEN] | CKSUM
 *   校验和： CKSUM = (DevID + CMD + LEN + DATA 各字节之和) & 0xFF
 *            （统一协议支持 SUM / CRC8 两种，601 使用 SUM）
 *   字节序： 小端（低字节在前）
 *   串口：   115200 8N1，无流控
 */

#include "err_codes.h"

#include <stdbool.h>
#include <stdint.h>

#define ICM42688_UART_DEV_ID_DEFAULT   0x60u   /* 模块默认设备 ID（十进制 96） */
#define ICM42688_UART_DEV_ID_BROADCAST 0xFFu   /* 广播地址，不能作为模块 ID */
#define ICM42688_UART_BAUDRATE         115200u

/* 指令码 */
#define ICM42688_CMD_REPORT       0x01u   /* 模块上报数据（0x01） */
#define ICM42688_CMD_ACK          0xF0u   /* 通用指令应答 */
#define ICM42688_CMD_REPORT_CTRL  0x0Au   /* 启动/停止上报 */
#define ICM42688_CMD_SET_MODE     0x0Bu   /* 设置输出模式 */
#define ICM42688_CMD_CALIB        0x10u   /* 重新校准 */
#define ICM42688_CMD_SOFT_RESET   0x12u   /* 软复位 */
#define ICM42688_CMD_YAW_SCALE    0x14u   /* Yaw 单圈比例校准 */

/* 输出模式 */
#define ICM42688_MODE_FULL        0u      /* 全数据：加速度/陀螺仪/姿态角，LEN=18 */
#define ICM42688_MODE_ATTITUDE    1u      /* 仅姿态：Yaw/Pitch/Roll，LEN=6 */

/* 最近一帧解析结果。角度单位：度；加速度/陀螺仪为模块原始 int16 值。 */
typedef struct {
    bool valid;             /* 最近是否收到过有效数据帧（超时后自动清 false） */
    uint8_t mode;           /* 该帧对应的输出模式（0 全数据 / 1 仅姿态） */
    uint32_t timestamp_ms;  /* 解析到该帧时的系统 tick（ms） */
    float yaw;              /* 0.00 ~ 360.00（uint16 / 100） */
    float pitch;            /* -180.00 ~ +180.00（int16 / 100） */
    float roll;             /* -180.00 ~ +180.00（int16 / 100） */
    int16_t raw_acc[3];     /* 原始加速度（仅全数据模式有效） */
    int16_t raw_gyro[3];    /* 原始角速度（仅全数据模式有效） */
} icm42688_data_t;

/* 初始化配置；传 NULL 使用默认值。 */
typedef struct {
    uint8_t device_id;      /* 默认 0x60 */
    uint8_t mode;           /* 上电默认输出模式：0 全数据 / 1 仅姿态，默认 1 */
    bool auto_start;        /* 任务启动后自动设模式并发“开始上报”，默认 true */
    bool auto_reset;        /* 上电先发 0x12 软复位，默认 true */
    bool auto_calibrate;    /* 复位后发 0x10 静止校准（模块必须静止），默认 true */
    float yaw_scale_deg;    /* >0 时发 0x14 写入 Yaw 单圈实际角度；0 表示跳过 */
} icm42688_config_t;

/*
 * 初始化模块：启动 USART2 接收，创建解析任务。
 * 要求先调用 uart_board_init()（BSP 已绑定 CubeMX 的 huart2），
 * 在调度器启动前（MX_FREERTOS_Init）调用一次。
 */
int icm42688_init(const icm42688_config_t *config);

/* 停止任务、关闭 USART2 接收（一般在运行时不再使用该模块时调用）。 */
void icm42688_deinit(void);

/* 控制指令（返回 ERR_OK 表示已入发送队列）。 */
int icm42688_start(void);                              /* 0x0A 01 开始上报 */
int icm42688_stop(void);                               /* 0x0A 00 停止上报 */
int icm42688_set_mode(uint8_t mode);                   /* 0x0B 设置输出模式 */
int icm42688_calibrate(void);                          /* 0x10 重新校准，约需 5 秒，期间数据无效 */
int icm42688_soft_reset(void);                         /* 0x12 软复位 */
int icm42688_cal_yaw_scale(float measured_deg);        /* 0x14 Yaw 比例校准 */

/*
 * 读取最近一帧数据（任务上下文调用）。
 * 返回 true 表示数据有效且已复制到 out；false 表示还没收到过数据/已超时。
 */
bool icm42688_read(icm42688_data_t *out);

/* 读取最近一次 0xF0 应答的“被应答指令码”和状态字节；无应答返回 ERR_STATE。 */
int icm42688_last_ack(uint8_t *cmd, uint8_t *status);

/* 统计：收到并解析成功的帧数 / 校验或帧格式错误数。 */
uint32_t icm42688_frame_count(void);
uint32_t icm42688_error_count(void);
/* 解析任务剩余栈（word）；供 stat 诊断。 */
uint32_t icm42688_stack_free_words(void);
void icm42688_clear_counters(void);

#endif /* ICM42688_H */
