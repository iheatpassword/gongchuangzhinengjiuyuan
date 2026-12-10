# 串口通信与日志子系统

`Core/App/log/` 负责"命令行输入 + 日志输出"这一整条链路。

## 分层

```
USART3（上位机，PD8/PD9）中断 ─┐
USART1（调试控制台）中断     ─┴─ 字节写入 BSP 环形缓冲（256 B/实例）
   └─ comm 任务 (comm.c)：uart_read() 分别取两个口的字节
        ├─ USART3 → uart_protocol 状态机 → 二进制命令（0x01 速度 / 0x02 舵机）
        └─ USART1 → 文本行 → 命令表（stat/imu/cal/pid/ff/store/dump/help）
             └─ 各模块处理函数：校验参数后入自己的队列，由模块任务执行
                  └─ 模块任务（如电机控制任务）：执行实时逻辑
                       └─ app_log 入队
                            └─ log 任务 (app_log.c)：格式化后 uart_write_async()
                                 └─ BSP 发送任务 (uart_stm32.c)：从消息队列逐帧发送
```

- **USART3**：上位机口，只解析二进制帧；二进制应答（如 `0xFF` 未知命令）也从这里回。
- **USART1**：调试控制台 + 日志口，文本命令从这里进，文本回显和周期日志都从这里出。
- 两个口各有一个接收环形缓冲，由同一个 `comm` 任务轮询读取，避免多任务并发改参数。

- **BSP**：环形接收缓冲、接收中断、消息队列 + 发送任务 + 互斥锁，保证多个任务同时发送时帧不交错。
- **comm**：唯一负责解析字节流和分发命令的任务；只做"解析 + 校验 + 入队"，**不执行耗时操作**。
- **各模块**：在自己的 `xxx_init()` 里创建任务/队列；耗时逻辑（Flash、PID 等）都在模块任务里做。
- **app_log**：唯一的日志格式化/发送出口；调用方只入队，不阻塞。

> 完整的"模块 init 创建任务、如何新增控制台"约定见 [`Core/App/README.md`](../README.md)。

## 文本命令

每行以 `\n`（可带 `\r`）结尾，格式 `命令名[:参数]`：

| 命令 | 示例 | 说明 |
|---|---|---|
| `stat` | `stat` | 打印串口统计：`uart:rx_bytes,rx_errors,rx_dropped,tx_bytes,tx_queued,tx_dropped,tx_timeouts,tx_errors` |
| `imu` | `imu` | 打印 601 模块最近一帧姿态角：`imu:yaw,pitch,roll`（无数据时 `imu:NODATA`） |
| `cal` | `cal` | 触发 601 模块的 `0x10` 静止校准（调用时模块必须静止，约 5 秒），回 `cal:OK` / `cal:FAIL` |
| `pid` | `pid:0,4,15,0` | 设置某轮 PID：`loop(0左/1右), kp, ki, kd`，立即生效，回 `param:PID_OK` |
| `ff` | `ff:0,3.2,90` | 设置某轮前馈与起步补偿：`loop, kff, deadband`，回 `param:FF_OK` |
| `store` | `store:1` | `0`=从 Flash 加载、`1`=保存、`2`=恢复默认；停车后执行，回 `param:LOADED/SAVED/DEFAULT` |
| `dump` | `dump` | 打印当前参数：`param_l:kp,ki,kd,ff,db`、`param_r:...` |
| `help` | `help` | 打印可用命令 |

- 未知命令 / 不支持的命令名：回 `console:UNKNOWN`
- 处理函数返回错误：回 `console:ERR`
- 超过 64 字节的行整行丢弃，等下一个换行重新同步。

### 新增一个文本命令

1. 在 `comm.c` 里写处理函数：`int xxx_handle(const char *args, size_t len)`；
2. 在 `commands[]` 里加一行 `{"xxx", xxx_handle}`。

## 二进制协议（统一底层协议 `uart_protocol.c`）

与汇电籽-601 使用同一套帧格式：

```
+------+------+------+------+------+-----------------+--------+
| 0xAA | 0x55 | DEV  | CMD  | LEN  |   PAYLOAD[LEN]  | CKSUM  |
+------+------+------+------+------+-----------------+--------+
 帧头1  帧头2  设备ID  命令   0~64      数据            校验
```

- 校验方式可选：`UART_PROTO_CKSUM_SUM`（累加和，601 使用）或
  `UART_PROTO_CKSUM_CRC8`（CRC-8/SMBUS，控制台二进制默认使用）；
  校验覆盖 `DEV + CMD + LEN + PAYLOAD`。
- 控制台设备 ID：`0x01`；接收时也接受广播地址 `0xFF`。
- 串口是**文本/二进制自动识别**的：文本命令都是 ASCII，不会出现 `0xAA`；
  收到 `0xAA` 即进入二进制帧模式，帧结束/校验失败/停顿超过 50 ms 自动回到文本模式。
- 当前没有已实现的下行命令（原来的 LED 测试命令已随 `led_console` 一起删除）。
  任何未知命令统一回 `0xFF` + 原命令码；后续电机等命令在 `comm.c` 的 `handle_packet()`
  里按 `cmd` 分发。

### 新增一个二进制命令

1. 在 `comm.c` 的枚举里加命令码；
2. 在 `handle_packet()` 的 `switch` 里处理，需要应答时调用 `send_packet(cmd, payload, len)`。

## 可调参数（均在 `Core/BSP/uart/uart_stm32.h`）

| 宏 | 默认值 | 含义 |
|---|---|---|
| `UART_STM32_RX_BUFFER_SIZE` | 256 | 每实例接收环形缓冲字节数 |
| `UART_STM32_TX_QUEUE_BYTES` | 640 | 发送消息队列容量（含每条消息长度开销） |
| `UART_STM32_TX_TASK_STACK` | 256 words | 发送任务栈 |
| `UART_STM32_TX_TASK_PRIORITY` | 3 | 发送任务优先级 |

## 约束

- 一个串口实例**只允许一个任务**调用 `uart_read()`（单消费者）；多任务需要各自分流时请在上层拆多个 UART 或加分发任务。
- `uart_write_async()` 是非阻塞的，队列满返回 `ERR_TIMEOUT`；`app_log` 会自动回退到同步发送。
- 同一次上电内文本与二进制可以混用，但**二进制帧中间不要插入文本字节**（会按校验失败处理并重新同步）。
