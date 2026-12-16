#ifndef N10_LIDAR_H
#define N10_LIDAR_H

/*
 * 镭神 N10 激光雷达 App 层驱动（USART10，PE2=RX / PE3=TX，230400 8N1）。
 *
 * 架构与 uart_icm42688 相同：BSP 只提供通用 uart10 实例；本模块启动自己的
 * 解析任务，用 uart_read() 取字节，用 n10_protocol 的滑动窗口状态机拼帧，
 * 校验成功后只保留“最近一帧”快照供其它任务查询。
 *
 * 雷达上电会自动输出 58 字节点云帧，默认不需要 MCU 发任何命令。
 * 手册里的 188 字节启停指令由 n10_lidar_request_motor() 投递给本模块任务，
 * 再由该任务通过 uart10 的同步发送分两段发出（TX 引脚不接也不影响接收）。
 */

#include "err_codes.h"
#include "n10_protocol.h"

#include <stdbool.h>
#include <stdint.h>

#define N10_LIDAR_BAUDRATE       230400u
/* 超过该时间没收到新的合法帧就认为数据失效；N10 典型 10Hz。 */
#define N10_LIDAR_STALE_MS       500u

/* 最近一帧快照。angle 单位均为 0.01 deg，距离 mm。 */
typedef struct {
    bool valid;             /* 已收到合法帧且未超时 */
    uint32_t sequence;      /* 上电后成功帧序号，从 1 开始 */
    uint32_t timestamp_ms;  /* 收到该帧时的系统 tick（ms） */
    n10_frame_t frame;
} n10_lidar_data_t;

typedef struct {
    bool valid;                 /* 最近数据是否新鲜（未超时） */
    uint32_t age_ms;            /* 距最近合法帧的毫秒数；从未收到过为 0xFFFFFFFF */
    uint32_t frames_ok;         /* 校验成功帧数 */
    uint32_t checksum_errors;   /* 收满帧但校验和错的次数 */
    uint32_t format_errors;     /* 帧头/长度不符或校验失败后重同步丢弃的字节数 */
} n10_lidar_status_t;

/*
 * 启动 USART10 中断接收并创建 n10 解析任务（栈 384 words，优先级 4）。
 * 必须在 uart_board_init() 之后、调度器启动前调用一次。
 */
int n10_lidar_init(void);

/* 停止任务并关闭 USART10 接收；一般在运行时不再使用该模块时调用。 */
void n10_lidar_deinit(void);

/*
 * 读取最近一帧（任务上下文）。返回 true 时 out 有效且未超时；
 * 返回 false 表示还没收到/已超时，此时 out 内 valid=false（若 out 非空）。
 */
bool n10_lidar_read(n10_lidar_data_t *out);

/* 读取状态/计数快照。模块未初始化返回 ERR_STATE。 */
int n10_lidar_get_status(n10_lidar_status_t *out);

/*
 * 请求雷达电机启动(run=true)或停转(run=false)。只做非阻塞入队，
 * 真正发送 188 字节指令的是 n10 任务；串口无应答，ERR_OK 只表示已受理。
 * 指令按 V1.1 手册 Byte184=0x01、Byte185=0/1、Byte186/187=FA FB。
 */
int n10_lidar_request_motor(bool run);

/* n10 任务剩余栈（word），供诊断。 */
uint32_t n10_lidar_stack_free_words(void);

#endif /* N10_LIDAR_H */
