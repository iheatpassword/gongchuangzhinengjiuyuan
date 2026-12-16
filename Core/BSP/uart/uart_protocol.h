#ifndef UART_PROTOCOL_H
#define UART_PROTOCOL_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

/*
 * 与平台无关的通用数据包解析/组包层（BSP 底层协议）。
 * 不依赖 FreeRTOS / uart_base，只用标准 C，可在 PC 上单独编译测试。
 *
 * 统一帧格式（与汇电籽-601 一致）：
 *
 *   +------+------+------+------+------+-----------------+--------+
 *   | 0xAA | 0x55 | DEV  | CMD  | LEN  |   PAYLOAD[LEN]  |  CKSUM |
 *   +------+------+------+------+------+-----------------+--------+
 *     帧头1  帧头2  设备ID  命令   长度      数据(LEN字节)    校验
 *
 * 校验方式可选（每个实例单独配置）：
 *   UART_PROTO_CKSUM_SUM  : (DEV + CMD + LEN + PAYLOAD 各字节之和) & 0xFF
 *                           —— 汇电籽-601 使用这种
 *   UART_PROTO_CKSUM_CRC8 : CRC-8/SMBUS，poly=0x07，init=0x00，
 *                           覆盖 DEV + CMD + LEN + PAYLOAD
 *                           —— 控制台的二进制协议默认使用这种
 *
 * 设备 ID：
 *   - 实例配置的 device_id 用于本机发出的帧；
 *   - 接收时接受 DEV == 本机 device_id 的帧，也接受 DEV == 0xFF 的广播帧；
 *   - 若 device_id 配置成 0xFF（监听所有设备），则接受任意 DEV。
 *
 * 设计约束：
 *   - 无动态分配、无阻塞、无全局状态（状态都在 uart_proto_t 里）；
 *   - 逐字节喂入，可跨多次调用（适合从 uart_read 一块一块取数据）；
 *   - 长度非法 / 校验失败 / 设备 ID 不匹配时自动重新同步，并计入诊断计数；
 *   - 允许 LEN = 0（空负载）。
 */

#define UART_PROTO_SOF0         0xAAu    /* 帧头第 1 字节 */
#define UART_PROTO_SOF1         0x55u    /* 帧头第 2 字节 */
#define UART_PROTO_DEV_ID_BROADCAST 0xFFu /* 广播地址，不能作为设备自身 ID */
#define UART_PROTO_MAX_PAYLOAD  96u      /* 单个包最大数据长度（v3 遥测 88B） */
#define UART_PROTO_CRC8_POLY    0x07u    /* CRC-8 生成多项式 */
#define UART_PROTO_CRC8_INIT    0x00u    /* CRC-8 初值 */
#define UART_PROTO_OVERHEAD     6u       /* AA 55 DEV CMD LEN CKSUM(1) */
#define UART_PROTO_MAX_FRAME    (UART_PROTO_OVERHEAD + UART_PROTO_MAX_PAYLOAD)

#if UART_PROTO_MAX_PAYLOAD > 255u
#error "UART_PROTO_MAX_PAYLOAD 不能超过 255：长度字段只有 1 字节"
#endif

/* 校验方式 */
typedef enum {
    UART_PROTO_CKSUM_SUM  = 0,   /* 累加和：汇电籽-601 协议 */
    UART_PROTO_CKSUM_CRC8 = 1,   /* CRC-8/SMBUS */
} uart_proto_checksum_t;

/* 每个字节流实例的配置 */
typedef struct {
    uint8_t device_id;               /* 本机设备 ID；0xFF 表示监听任意 DEV */
    uart_proto_checksum_t checksum;  /* 本字节流使用的校验方式 */
} uart_proto_config_t;

/* uart_proto_push() 的返回状态 */
typedef enum {
    UART_PROTO_NEED_MORE = 0,   /* 还没凑够一个包，继续喂字节 */
    UART_PROTO_PACKET    = 1,   /* 收到完整且校验正确的包 */
    UART_PROTO_ERR_LEN   = -1,  /* 长度字段非法，已重新同步 */
    UART_PROTO_ERR_CKSUM = -2,  /* 校验失败，已重新同步 */
    UART_PROTO_ERR_ARG   = -3,  /* 参数为空 */
    UART_PROTO_ERR_DEV   = -4,  /* 设备 ID 不匹配，已重新同步 */
} uart_proto_status_t;

typedef enum {
    UART_PROTO_ST_SOF0 = 0,
    UART_PROTO_ST_SOF1,
    UART_PROTO_ST_DEV,
    UART_PROTO_ST_CMD,
    UART_PROTO_ST_LEN,
    UART_PROTO_ST_PAYLOAD,
    UART_PROTO_ST_CKSUM,
} uart_proto_state_t;

typedef struct {
    /* ---- 配置 ---- */
    uart_proto_config_t cfg;

    /* ---- 状态机 ---- */
    uart_proto_state_t state;
    uint8_t  dev_id;                         /* 本包收到的 DEV（可能是 0xFF） */
    uint8_t  cmd;                            /* 本包命令字节 */
    uint8_t  len;                            /* 本包数据长度（来自 LEN 字段） */
    uint8_t  idx;                            /* 已收到的数据字节数 */
    uint8_t  ck_calc;                        /* 本地累计的校验值 */
    uint8_t  ck_rx;                          /* 从帧里收到的校验值 */
    uint8_t  payload[UART_PROTO_MAX_PAYLOAD];

    /* ---- 诊断计数（可选，用于排查线路问题） ---- */
    uint32_t pkt_ok;                         /* 成功解出的包数 */
    uint32_t err_len;                        /* 长度非法次数 */
    uint32_t err_cksum;                      /* 校验失败次数 */
    uint32_t err_dev;                        /* 设备 ID 不匹配次数 */
    uint32_t byte_drop;                      /* 找包头期间丢弃的字节数 */
} uart_proto_t;

/*
 * 初始化。config 为 NULL 时使用默认值 { device_id = 0x60, checksum = SUM }。
 * 该函数清零整个实例（包括诊断计数），并进入等待帧头的状态。
 *
 *   uart_proto_t parser;
 *   const uart_proto_config_t cfg = { 0x01, UART_PROTO_CKSUM_CRC8 };
 *   uart_proto_init(&parser, &cfg);
 */
void uart_proto_init(uart_proto_t *p, const uart_proto_config_t *config);

/* CRC-8（poly=0x07，init=0x00） */
uint8_t uart_proto_crc8(const uint8_t *data, uint32_t len);

/* 按指定方式计算校验：SUM 或 CRC8。发送端组包也用它，保证收发一致。 */
uint8_t uart_proto_checksum(const uint8_t *data, uint32_t len,
                            uart_proto_checksum_t checksum);

/*
 * 逐字节喂入。返回 UART_PROTO_PACKET 时，可从
 * p->dev_id / p->cmd / p->payload / p->len 取数据。
 * 返回错误码表示该帧已作废、状态机已重新同步，调用方继续喂即可。
 */
uart_proto_status_t uart_proto_push(uart_proto_t *p, uint8_t byte);

/*
 * 便捷封装：一次喂一整块，每解出一个包就回调一次。
 * 回调里 payload 指向解析器内部缓冲，只在回调期间有效。
 */
typedef void (*uart_proto_on_packet_fn)(void *ctx, uint8_t dev_id, uint8_t cmd,
                                        const uint8_t *payload, uint32_t len);
void uart_proto_feed(uart_proto_t *p, const uint8_t *buf, uint32_t len,
                     uart_proto_on_packet_fn on_packet, void *ctx);

/* 复位状态机（丢弃半截帧）。诊断计数不清零。 */
void uart_proto_reset(uart_proto_t *p);

/*
 * 组包：AA 55 | dev_id | cmd | len | payload | checksum。
 * 成功返回帧长度（= len + UART_PROTO_OVERHEAD），buf 太小或参数非法返回 0。
 */
uint32_t uart_proto_pack_to(uint8_t *buf, uint32_t cap, uint8_t dev_id,
                            uart_proto_checksum_t checksum, uint8_t cmd,
                            const uint8_t *payload, uint32_t len);

/*
 * 组包便捷版：使用实例里配置的 device_id 和 checksum。
 * buf 至少要有 len + UART_PROTO_OVERHEAD 字节。
 */
uint32_t uart_proto_pack(uint8_t *buf, uint32_t cap, const uart_proto_t *p,
                         uint8_t cmd, const uint8_t *payload, uint32_t len);

#endif /* UART_PROTOCOL_H */
