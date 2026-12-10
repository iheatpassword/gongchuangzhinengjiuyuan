#ifndef COMM_H
#define COMM_H

#include "err_codes.h"

/* 初始化通信层：启动串口缓冲接收，并创建通信任务（comm_run）。
 * 返回 ERR_OK 后任务会在调度器启动时开始运行。 */
int comm_init(void);

/* 通信任务主体（由 comm_init 创建，无需手动调用）：
 * 从 BSP 环形缓冲取字节，拼行/收二进制帧并分发给各模块。 */
void comm_run(void *argument);

#endif
