#ifndef BSP_STORAGE_H
#define BSP_STORAGE_H

#include <stddef.h>
#include <stdint.h>
#include "err_codes.h"

/* 保存一份带版本的应用参数。两个副本占用 W25Q128 末尾 8 KiB。 */
#define STORAGE_MAX_PAYLOAD 240u
#define STORAGE_NO_RECORD   1  /* 尚无完整记录，或最新记录与请求的版本、长度不符 */

/* 在 MX_OCTOSPI1_Init() 之后调用。只探测器件，成功返回 ERR_OK。 */
int storage_init(void);

/* 检查预留的两个完整扇区，发现非空字节返回 STORAGE_OCCUPIED。 */
#define STORAGE_OCCUPIED 2
int storage_check_blank(void);

#ifdef W25Q128_SELFTEST
const char *storage_boot_test(void);
#endif

/* 仅供主循环或任务调用。version 表示数据布局版本，size 是有效字节数。
 * 返回 ERR_OK 表示成功，负数见 err_codes.h。并发占用时返回 ERR_STATE。
 * load 还可返回 STORAGE_NO_RECORD；仅在成功时改写目标缓冲区。
 */
int storage_load(uint16_t version, void *data, size_t size);
int storage_save(uint16_t version, const void *data, size_t size);

#endif
