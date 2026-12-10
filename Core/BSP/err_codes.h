#ifndef ERR_CODES_H
#define ERR_CODES_H

/*
 * 设备对象层（uart / led 等）统一返回码约定：
 *   >= 0 : 成功。对 uart_send / uart_recv 而言是实际处理的字节数。
 *   <  0 : 失败，取值见下面各宏。
 * "字节数"与"错误"因此不会互相混淆。
 */
#define ERR_OK       0
#define ERR_INVAL   (-1)   /* 参数非法：空指针 / 未初始化 */
#define ERR_NOSYS   (-2)   /* 子类未实现该操作 */
#define ERR_IO      (-3)   /* 底层 IO 失败 */
#define ERR_TIMEOUT (-4)   /* 超时 */
#define ERR_STATE   (-5)   /* 当前状态不允许该操作 */

#endif /* ERR_CODES_H */
