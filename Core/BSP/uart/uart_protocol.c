#include "uart_protocol.h"

/* ---------------- CRC-8（poly 0x07，init 0x00） ---------------- */

static uint8_t crc8_update(uint8_t crc, uint8_t byte)
{
    crc ^= byte;
    for (uint8_t i = 0; i < 8; i++) {
        if (crc & 0x80u)
            crc = (uint8_t)((crc << 1) ^ UART_PROTO_CRC8_POLY);
        else
            crc = (uint8_t)(crc << 1);
    }
    return crc;
}

uint8_t uart_proto_crc8(const uint8_t *data, uint32_t len)
{
    uint8_t crc = UART_PROTO_CRC8_INIT;

    if (!data && len)
        return 0;

    for (uint32_t i = 0; i < len; i++)
        crc = crc8_update(crc, data[i]);

    return crc;
}

uint8_t uart_proto_checksum(const uint8_t *data, uint32_t len,
                            uart_proto_checksum_t checksum)
{
    if (!data && len)
        return 0;

    if (checksum == UART_PROTO_CKSUM_CRC8)
        return uart_proto_crc8(data, len);

    uint8_t sum = 0;
    for (uint32_t i = 0; i < len; i++)
        sum = (uint8_t)(sum + data[i]);
    return sum;
}

/* ---------------- 校验值累计 ---------------- */

static uint8_t ck_init(const uart_proto_t *p)
{
    return (p->cfg.checksum == UART_PROTO_CKSUM_CRC8) ? UART_PROTO_CRC8_INIT : 0u;
}

static uint8_t ck_update(uart_proto_t *p, uint8_t byte)
{
    if (p->cfg.checksum == UART_PROTO_CKSUM_CRC8)
        p->ck_calc = crc8_update(p->ck_calc, byte);
    else
        p->ck_calc = (uint8_t)(p->ck_calc + byte);

    return p->ck_calc;
}

/* ---------------- 状态机 ---------------- */

static bool dev_accept(const uart_proto_t *p, uint8_t dev)
{
    /* 本机是"监听所有设备"模式，或者对方发给本机，或者对方是广播 */
    return (p->cfg.device_id == UART_PROTO_DEV_ID_BROADCAST) ||
           (dev == p->cfg.device_id) ||
           (dev == UART_PROTO_DEV_ID_BROADCAST);
}

void uart_proto_init(uart_proto_t *p, const uart_proto_config_t *config)
{
    if (!p)
        return;

    *p = (uart_proto_t){0};

    if (config != NULL) {
        p->cfg = *config;
    } else {
        p->cfg.device_id = 0x60u;
        p->cfg.checksum = UART_PROTO_CKSUM_SUM;
    }

    p->state = UART_PROTO_ST_SOF0;
    p->ck_calc = ck_init(p);
}

void uart_proto_reset(uart_proto_t *p)
{
    if (!p)
        return;

    p->state   = UART_PROTO_ST_SOF0;
    p->dev_id  = 0;
    p->cmd     = 0;
    p->len     = 0;
    p->idx     = 0;
    p->ck_calc = ck_init(p);
    p->ck_rx   = 0;
}

/*
 * 长度非法 / 设备 ID 不匹配时重新同步：此时这一帧根本不成立，没有可信的帧边界，
 * 如果"闯祸"的字节本身就是帧头第 1 字节 0xAA，可以把它当作新帧的候选。
 *
 * 校验失败时不能用这个函数：LEN 已经给出自洽边界，把帧尾字节再当帧头会导致
 * 跨帧错位。
 */
static void proto_resync_reuse_byte(uart_proto_t *p, uint8_t byte)
{
    uart_proto_reset(p);

    if (byte == UART_PROTO_SOF0)
        p->state = UART_PROTO_ST_SOF1;
}

uart_proto_status_t uart_proto_push(uart_proto_t *p, uint8_t byte)
{
    if (!p)
        return UART_PROTO_ERR_ARG;

    switch (p->state) {
    case UART_PROTO_ST_SOF0:
        if (byte == UART_PROTO_SOF0) {
            p->state = UART_PROTO_ST_SOF1;
        } else {
            p->byte_drop++;
        }
        return UART_PROTO_NEED_MORE;

    case UART_PROTO_ST_SOF1:
        if (byte == UART_PROTO_SOF1) {
            p->state = UART_PROTO_ST_DEV;
        } else if (byte != UART_PROTO_SOF0) {
            p->state = UART_PROTO_ST_SOF0;
            p->byte_drop++;
        }
        return UART_PROTO_NEED_MORE;

    case UART_PROTO_ST_DEV:
        p->dev_id = byte;
        if (!dev_accept(p, byte)) {
            p->err_dev++;
            proto_resync_reuse_byte(p, byte);
            return UART_PROTO_ERR_DEV;
        }
        p->ck_calc = ck_init(p);
        (void)ck_update(p, byte);           /* DEV 参与校验 */
        p->state = UART_PROTO_ST_CMD;
        return UART_PROTO_NEED_MORE;

    case UART_PROTO_ST_CMD:
        p->cmd = byte;
        (void)ck_update(p, byte);           /* CMD 参与校验 */
        p->state = UART_PROTO_ST_LEN;
        return UART_PROTO_NEED_MORE;

    case UART_PROTO_ST_LEN:
        if (byte > UART_PROTO_MAX_PAYLOAD) {
            p->err_len++;
            proto_resync_reuse_byte(p, byte);
            return UART_PROTO_ERR_LEN;
        }
        p->len = byte;
        p->idx = 0;
        (void)ck_update(p, byte);           /* LEN 参与校验 */
        p->state = (byte == 0u) ? UART_PROTO_ST_CKSUM : UART_PROTO_ST_PAYLOAD;
        return UART_PROTO_NEED_MORE;

    case UART_PROTO_ST_PAYLOAD:
        p->payload[p->idx++] = byte;
        (void)ck_update(p, byte);           /* PAYLOAD 参与校验 */
        if (p->idx >= p->len)
            p->state = UART_PROTO_ST_CKSUM;
        return UART_PROTO_NEED_MORE;

    case UART_PROTO_ST_CKSUM:
        p->ck_rx = byte;
        p->state = UART_PROTO_ST_SOF0;
        if (p->ck_rx == p->ck_calc) {
            p->pkt_ok++;
            return UART_PROTO_PACKET;
        }
        p->err_cksum++;
        uart_proto_reset(p);
        return UART_PROTO_ERR_CKSUM;

    default:
        uart_proto_reset(p);
        return UART_PROTO_ERR_ARG;
    }
}

void uart_proto_feed(uart_proto_t *p, const uint8_t *buf, uint32_t len,
                     uart_proto_on_packet_fn on_packet, void *ctx)
{
    if (!p || !buf)
        return;

    for (uint32_t i = 0; i < len; i++) {
        if (uart_proto_push(p, buf[i]) == UART_PROTO_PACKET && on_packet)
            on_packet(ctx, p->dev_id, p->cmd, p->payload, p->len);
    }
}

/* ---------------- 组包（发送端） ---------------- */

uint32_t uart_proto_pack_to(uint8_t *buf, uint32_t cap, uint8_t dev_id,
                            uart_proto_checksum_t checksum, uint8_t cmd,
                            const uint8_t *payload, uint32_t len)
{
    uint32_t n = 0;

    if (!buf || (len && !payload) || len > UART_PROTO_MAX_PAYLOAD)
        return 0;
    if (cap < len + UART_PROTO_OVERHEAD)
        return 0;

    buf[n++] = UART_PROTO_SOF0;
    buf[n++] = UART_PROTO_SOF1;
    buf[n++] = dev_id;
    buf[n++] = cmd;
    buf[n++] = (uint8_t)len;
    for (uint32_t i = 0; i < len; i++)
        buf[n++] = payload[i];

    /* 校验覆盖 DEV + CMD + LEN + PAYLOAD（从 buf[2] 开始的 len + 3 字节） */
    buf[n++] = uart_proto_checksum(&buf[2], len + 3u, checksum);

    return n;
}

uint32_t uart_proto_pack(uint8_t *buf, uint32_t cap, const uart_proto_t *p,
                         uint8_t cmd, const uint8_t *payload, uint32_t len)
{
    if (!p)
        return 0;

    return uart_proto_pack_to(buf, cap, p->cfg.device_id, p->cfg.checksum,
                              cmd, payload, len);
}
