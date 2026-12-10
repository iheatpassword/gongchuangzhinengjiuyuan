#include "uart_stm32.h"

#include "err_codes.h"

#include "FreeRTOS.h"
#include "message_buffer.h"
#include "semphr.h"
#include "task.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

/* ------------------------------------------------------------------ */
/* 句柄 → 实例 注册表                                                   */
/* HAL 的接收回调只给 UART_HandleTypeDef*，靠这张表找回应用登记的实例。 */
/* ------------------------------------------------------------------ */
#define UART_STM32_MAX_INSTANCES 4u

static struct {
    UART_HandleTypeDef *huart;
    uart_stm32_t *me;
} s_bindings[UART_STM32_MAX_INSTANCES];

static uart_stm32_t *find_instance(UART_HandleTypeDef *huart)
{
    for (unsigned i = 0; i < UART_STM32_MAX_INSTANCES; ++i) {
        if (s_bindings[i].huart == huart)
            return s_bindings[i].me;
    }
    return NULL;
}

static bool register_instance(uart_stm32_t *me)
{
    for (unsigned i = 0; i < UART_STM32_MAX_INSTANCES; ++i) {
        if (s_bindings[i].me == NULL) {
            s_bindings[i].huart = me->huart;
            s_bindings[i].me = me;
            return true;
        }
    }
    return false;
}

static void unregister_instance(uart_stm32_t *me)
{
    for (unsigned i = 0; i < UART_STM32_MAX_INSTANCES; ++i) {
        if (s_bindings[i].me == me) {
            s_bindings[i].huart = NULL;
            s_bindings[i].me = NULL;
        }
    }
}

/* ------------------------------------------------------------------ */
/* 接收中断：收字节 → 重挂 → 入环形缓冲（或回调），唤醒读取任务          */
/* ------------------------------------------------------------------ */

static bool rx_push(uart_stm32_t *me, uint8_t byte)
{
    uint32_t tail = me->rx_tail;

    if ((uint32_t)(tail - me->rx_head) >= UART_STM32_RX_BUFFER_SIZE) {
        me->stats.rx_dropped++;
        return false;
    }

    me->rx_buf[tail % UART_STM32_RX_BUFFER_SIZE] = byte;
    me->rx_tail = tail + 1u;
    return true;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    uart_stm32_t *me = find_instance(huart);

    if (!me || !me->rx_enabled)
        return;

    uint8_t byte = me->rx_byte;
    me->stats.rx_bytes++;

    /* 先重新挂起，再分发：分发期间还能继续收下一字节。 */
    if (HAL_UART_Receive_IT(huart, &me->rx_byte, 1u) != HAL_OK) {
        me->stats.rx_errors++;
        me->rx_enabled = false;
        return;
    }

    if (me->buffered_rx) {
        if (!rx_push(me, byte))
            return;

        BaseType_t wake = pdFALSE;
        TaskHandle_t waiter = (TaskHandle_t)me->rx_waiter;
        if (waiter != NULL)
            vTaskNotifyGiveFromISR(waiter, &wake);
        portYIELD_FROM_ISR(wake);
    } else if (me->rx_cb) {
        me->rx_cb(me->rx_ctx, byte);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    uart_stm32_t *me = find_instance(huart);

    if (!me || !me->rx_enabled)
        return;

    me->stats.rx_errors++;

    /* ORE / RTO 这类阻塞错误会让 HAL 结束本次接收并把 RxState 收回 READY，
     * 中断接收被关掉，必须重新挂起；PE / FE / NE 这类非阻塞错误 HAL 会继续接收。 */
    if (huart->RxState == HAL_UART_STATE_READY &&
        HAL_UART_Receive_IT(huart, &me->rx_byte, 1u) != HAL_OK) {
        me->rx_enabled = false;
    }
}

/* ------------------------------------------------------------------ */
/* 发送：同步发送与异步发送共用一把互斥锁，保证帧不交错                  */
/* ------------------------------------------------------------------ */

static uint32_t uart_timeout_ms(const uart_stm32_t *me, uint16_t len)
{
    uint32_t timeout_ms = UART_STM32_TX_TIMEOUT_MS;
    uint32_t baud = me->huart->Init.BaudRate;

    if (baud > 0u) {
        uint32_t wire_ms =
            (uint32_t)(((uint64_t)len * 11u * 1000u + baud - 1u) / baud);
        wire_ms += 25u;
        if (wire_ms > timeout_ms)
            timeout_ms = wire_ms;
    }

    return timeout_ms;
}

static int uart_status_to_error(HAL_StatusTypeDef status)
{
    if (status == HAL_OK)
        return ERR_OK;
    if (status == HAL_BUSY)
        return ERR_STATE;
    if (status == HAL_TIMEOUT)
        return ERR_TIMEOUT;
    return ERR_IO;
}

static int tx_transmit_locked(uart_stm32_t *me, const uint8_t *data,
                              uint32_t len)
{
    HAL_StatusTypeDef status;

    if (!me->started || !me->huart || !me->tx_mutex)
        return ERR_STATE;
    if (!data || len > UART_STM32_TX_MAX_FRAME)
        return ERR_INVAL;
    if (len == 0u)
        return 0;

    (void)xSemaphoreTake((SemaphoreHandle_t)me->tx_mutex, portMAX_DELAY);
    status = HAL_UART_Transmit(me->huart, data, (uint16_t)len,
                               uart_timeout_ms(me, (uint16_t)len));
    (void)xSemaphoreGive((SemaphoreHandle_t)me->tx_mutex);

    if (status == HAL_OK) {
        me->stats.tx_bytes += len;
        return (int)len;
    }

    me->stats.tx_errors++;
    if (status == HAL_TIMEOUT)
        me->stats.tx_timeouts++;
    return uart_status_to_error(status);
}

/* 由 BSP 发送任务串行发出队列里的整帧。 */
static void uart_tx_task(void *argument)
{
    uart_stm32_t *me = argument;
    uint8_t frame[UART_STM32_TX_MAX_FRAME];

    for (;;) {
        size_t size = xMessageBufferReceive((MessageBufferHandle_t)me->tx_queue,
                                            frame, sizeof(frame),
                                            portMAX_DELAY);
        if (size == 0u)
            continue;
        (void)tx_transmit_locked(me, frame, (uint32_t)size);
    }
}

/* ------------------------------------------------------------------ */
/* 原有工具函数                                                         */
/* ------------------------------------------------------------------ */

static uart_stm32_t *from_base(uart_base_t *base)
{
    return container_of(base, uart_stm32_t, base);
}

static int stm32_send(uart_base_t *base, const uint8_t *data, uint32_t len)
{
    uart_stm32_t *me = from_base(base);
    int rc = tx_transmit_locked(me, data, len);

    return rc;
}

static int stm32_recv(uart_base_t *base, uint8_t *buf, uint32_t len,
                      uint32_t timeout)
{
    uart_stm32_t *me = from_base(base);
    uint32_t received = 0u;

    if (!me->started || !me->huart || !buf)
        return ERR_STATE;
    /* 中断接收/缓冲模式下，HAL 的接收状态机已被中断路径占用，不能再轮询。 */
    if (me->rx_enabled)
        return ERR_STATE;
    if (len == 0u)
        return 0;
    if (len > UINT16_MAX)
        return ERR_INVAL;

    while (received < len) {
        uint32_t wait_ms = (received == 0u) ? timeout : 0u;
        HAL_StatusTypeDef status = HAL_UART_Receive(me->huart, &buf[received], 1u, wait_ms);
        if (status != HAL_OK) {
            int error = uart_status_to_error(status);
            if (status == HAL_TIMEOUT && me->huart->ErrorCode != HAL_UART_ERROR_NONE)
                error = ERR_IO;
            if (error != ERR_TIMEOUT)
                me->stats.rx_errors++;
            if (received == 0u)
                return error;
            break;
        }
        received++;
    }

    me->stats.rx_bytes += received;
    return (int)received;
}

static int stm32_flush_input(uart_base_t *base)
{
    uart_stm32_t *me = from_base(base);
    int rc = ERR_OK;

    if (!me->started || !me->huart)
        return ERR_STATE;

    if (HAL_UART_AbortReceive(me->huart) != HAL_OK)
        rc = ERR_IO;

    /* 丢弃环形缓冲里尚未被取走的数据。 */
    me->rx_head = me->rx_tail = 0u;

    /* 中断接收模式下 abort 会停掉接收，必须重新挂起。 */
    if (me->rx_enabled &&
        HAL_UART_Receive_IT(me->huart, &me->rx_byte, 1u) != HAL_OK) {
        me->stats.rx_errors++;
        me->rx_enabled = false;
        rc = ERR_IO;
    }

    return rc;
}

static int stm32_ctl(uart_base_t *base, uint32_t cmd, void *arg)
{
    uart_stm32_t *me = from_base(base);

    if (cmd == UART_STM32_CTL_GET_STATS) {
        if (!arg)
            return ERR_INVAL;
        *(uart_stm32_stats_t *)arg = me->stats;
        return ERR_OK;
    }

    if (cmd == UART_STM32_CTL_CLEAR_STATS) {
        memset(&me->stats, 0, sizeof(me->stats));
        return ERR_OK;
    }

    return ERR_NOSYS;
}

static int stm32_read(uart_base_t *base, uint8_t *buf, uint32_t len,
                      uint32_t timeout_ms)
{
    uart_stm32_t *me = from_base(base);

    if (!me->started || !me->huart || !buf)
        return ERR_STATE;
    if (!me->buffered_rx)
        return ERR_STATE;
    if (len == 0u)
        return 0;

    TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms);

    for (;;) {
        uint32_t head = me->rx_head;
        uint32_t tail = me->rx_tail;
        uint32_t copied = 0u;

        while (head != tail && copied < len) {
            buf[copied++] = me->rx_buf[head % UART_STM32_RX_BUFFER_SIZE];
            ++head;
        }
        me->rx_head = head;

        if (copied > 0u)
            return (int)copied;

        if (timeout_ms == 0u)
            return 0;

        /* 先登记 waiter，再复查缓冲，避免“检查为空之后、睡眠之前”丢唤醒。 */
        me->rx_waiter = (void *)xTaskGetCurrentTaskHandle();
        if (me->rx_head != me->rx_tail) {
            me->rx_waiter = NULL;
            continue;
        }

        TickType_t remaining = deadline - xTaskGetTickCount();
        if ((int32_t)remaining <= 0) {
            me->rx_waiter = NULL;
            return 0;
        }

        (void)ulTaskNotifyTake(pdTRUE, remaining);
        me->rx_waiter = NULL;
    }
}

static int stm32_write_async(uart_base_t *base, const uint8_t *data,
                             uint32_t len)
{
    uart_stm32_t *me = from_base(base);
    size_t queued;

    if (!me->started || !me->huart)
        return ERR_STATE;
    if (!data || len > UART_STM32_TX_MAX_FRAME)
        return ERR_INVAL;
    if (len == 0u)
        return 0;
    if (!me->queued_tx || !me->tx_queue)
        return ERR_NOSYS;

    queued = xMessageBufferSend((MessageBufferHandle_t)me->tx_queue,
                                data, len, 0);
    if (queued != len) {
        me->stats.tx_dropped++;
        return ERR_TIMEOUT;
    }

    me->stats.tx_queued++;
    return (int)len;
}

/* ------------------------------------------------------------------ */
/* 接收中断的开关                                                       */
/* ------------------------------------------------------------------ */

static int stm32_rx_start(uart_base_t *base, uart_rx_byte_fn cb, void *ctx)
{
    uart_stm32_t *me = from_base(base);

    if (!me->started || !me->huart)
        return ERR_STATE;
    if (me->rx_enabled)
        return ERR_STATE;

    if (cb == NULL) {
        /* 缓冲模式 */
        me->buffered_rx = true;
        me->rx_cb = NULL;
        me->rx_ctx = NULL;
        me->rx_head = me->rx_tail = 0u;
    } else {
        /* 回调模式 */
        me->buffered_rx = false;
        me->rx_cb = cb;
        me->rx_ctx = ctx;
    }
    me->rx_waiter = NULL;
    me->rx_enabled = true;

    if (HAL_UART_Receive_IT(me->huart, &me->rx_byte, 1u) != HAL_OK) {
        me->rx_enabled = false;
        me->rx_cb = NULL;
        me->rx_ctx = NULL;
        return ERR_IO;
    }
    return ERR_OK;
}

static int stm32_rx_stop(uart_base_t *base)
{
    uart_stm32_t *me = from_base(base);

    if (!me->started || !me->huart)
        return ERR_STATE;
    if (!me->rx_enabled)
        return ERR_OK;

    me->rx_enabled = false;
    me->rx_cb = NULL;
    me->rx_ctx = NULL;
    me->rx_head = me->rx_tail = 0u;

    /* 叫醒可能阻塞在 uart_read() 里的任务。 */
    TaskHandle_t waiter = (TaskHandle_t)me->rx_waiter;
    me->rx_waiter = NULL;
    if (waiter != NULL)
        (void)xTaskNotifyGive(waiter);

    (void)HAL_UART_AbortReceive(me->huart);
    return ERR_OK;
}

static const uart_ops_t stm32_ops = {
    .send = stm32_send,
    .recv = stm32_recv,
    .flush_input = stm32_flush_input,
    .ctl = stm32_ctl,
    .rx_start = stm32_rx_start,
    .rx_stop = stm32_rx_stop,
    .read = stm32_read,
    .write_async = stm32_write_async,
};

int uart_stm32_init(uart_stm32_t *me, const char *name,
                    UART_HandleTypeDef *huart,
                    const uart_stm32_config_t *config)
{
    int rc;
    bool buffered_rx = true;
    bool queued_tx = true;
    uint32_t tx_priority = UART_STM32_TX_TASK_PRIORITY;

    if (!me || !name || !huart)
        return ERR_INVAL;

    if (config) {
        buffered_rx = config->buffered_rx;
        queued_tx = config->queued_tx;
        if (config->tx_task_priority != 0u)
            tx_priority = config->tx_task_priority;
    }

    memset(me, 0, sizeof(*me));
    me->huart = huart;
    me->buffered_rx = buffered_rx;

    rc = uart_base_init(&me->base, name, &stm32_ops);
    if (rc != ERR_OK)
        return rc;

    /* 同步发送和异步发送共用一把互斥锁，保证整帧不被交错。 */
    me->tx_mutex = xSemaphoreCreateMutex();
    if (!me->tx_mutex)
        return ERR_STATE;

    if (queued_tx) {
        me->tx_queue = xMessageBufferCreate(UART_STM32_TX_QUEUE_BYTES);
        if (!me->tx_queue) {
            vSemaphoreDelete((SemaphoreHandle_t)me->tx_mutex);
            me->tx_mutex = NULL;
            return ERR_STATE;
        }
        if (xTaskCreate(uart_tx_task, "uarttx", UART_STM32_TX_TASK_STACK,
                        me, tx_priority, (TaskHandle_t *)&me->tx_task) != pdPASS) {
            vMessageBufferDelete((MessageBufferHandle_t)me->tx_queue);
            vSemaphoreDelete((SemaphoreHandle_t)me->tx_mutex);
            me->tx_queue = NULL;
            me->tx_mutex = NULL;
            return ERR_STATE;
        }
        me->queued_tx = true;
    }

    me->started = true;

    if (!register_instance(me)) {
        me->started = false;
        return ERR_STATE;
    }

    return ERR_OK;
}

void uart_stm32_stop(uart_stm32_t *me)
{
    if (!me)
        return;

    me->rx_enabled = false;
    me->rx_cb = NULL;
    me->rx_ctx = NULL;
    me->rx_waiter = NULL;
    me->started = false;
    if (me->huart) {
        (void)HAL_UART_Abort(me->huart);
        (void)HAL_UART_AbortReceive(me->huart);
    }
}

void uart_stm32_deinit(uart_stm32_t *me)
{
    if (!me)
        return;

    uart_stm32_stop(me);

    if (me->tx_task) {
        vTaskDelete((TaskHandle_t)me->tx_task);
        me->tx_task = NULL;
    }
    if (me->tx_queue) {
        vMessageBufferDelete((MessageBufferHandle_t)me->tx_queue);
        me->tx_queue = NULL;
    }
    if (me->tx_mutex) {
        vSemaphoreDelete((SemaphoreHandle_t)me->tx_mutex);
        me->tx_mutex = NULL;
    }

    unregister_instance(me);
    memset(me, 0, sizeof(*me));
}
