# 串口通信与日志子系统（A 批更新）

`Core/App/log/` 负责文本控制台、USART3 二进制通信和文本日志。**USART3 与 USART1 分工固定，不再有文本/二进制自动识别或同口混用。**

```
USART3（上位机，PD8/PD9）中断 ─ 256 B 环形缓冲 ─▶ comm 任务：只解析二进制帧
USART1（调试台，PA9/PA10）中断 ─ 256 B 环形缓冲 ─▶ comm 任务：只拼文本行
                         │
                         ├─ 解析/校验/入队 → 对应模块任务（motor / icm42688 等）
                         ├─ 错帧：USART3 回 0xFF 错帧；proto:ERR 日志最多 1 条/秒
└─ app_log_*() → 队列(16) → log 任务 → USART1 异步 TX
motor 任务 → host_protocol.c 编码 v1 遥测 → uart_write_async(USART3) → USART3 TX
```

- **USART3**：115200 8N1，DEV=01，CRC-8/SMBUS。只收 `0x01` 速度、`0x02` 舵机、`0x03` 急停、`0x04` 解除、`0x05` 遥测频率、`0x06/0x07` 航向保持/退出；只发 `0x81` 遥测（B1固件为v2 LEN64/线上70B，Python仍可解码旧v1）和 `0xFF` 错帧。完整字段、示例及 Python 工具见 [tools/host/README.md](../../../tools/host/README.md)；C 命令码/遥测编码在 [host_protocol.h](host_protocol.h)。
- **USART1**：115200 8N1，只收 ASCII 文本行，只发文本回显/日志。命令表见 [motor_control README](../motor_control/README.md) 与顶层 README §5。
- 所有共享业务状态归模块任务所有；comm 只做解析/校验/入队，不写参数、不碰电机。

## 文本控制台

每行 `\n` 结尾（可带 `\r`），`命令名[:参数]`，最长 64 B，超长整行丢弃到下一个换行。当前命令：`stat imu cal pid ff store dump stop clear help`。

- `stat`：打印 `uart1`、`uart3` 两行原统计，再打印 `imu_stats/log_stats/ctrl_stats/reset_cause/task_stack/heap_stats/proto_stats`（字段见顶层 README §5.4）。
- `imu`/`cal`：601 观测与重新静止校准；`cal` 不会停车。
- `pid/ff/dump/store`：通信任务解析校验后入 motor 普通队列，由 motor 任务执行，回显异步（`param:PID_OK/FF_OK/REQ/...`）。
- `stop/clear`：入 motor 的独立紧急队列，分别锁存急停、静止后解除；回显 `estop:LATCHED/CLEARED/CLEAR_REJECT/ALREADY_CLEAR`。语义详见 [motor_control README §4](../motor_control/README.md)。
- 参数非法或入队失败：`console:ERR`；未知命令：`console:UNKNOWN`。命令“入队成功”不等于任务已执行完，以对应模块的回显/遥测为准。

### 新增文本命令

在 `comm.c` 的 `commands[]` 加一行并实现 `int fn(const char *args,size_t len)`。耗时操作必须入队转交拥有者任务，不在 comm 里阻塞。

## 二进制协议

统一 `uart_protocol` 帧：

```
AA 55 | DEV | CMD | LEN(0..64) | PAYLOAD[LEN] | CKSUM
```

- CRC-8/SMBUS，poly 0x07，init 0，覆盖 `DEV..PAYLOAD`；多字节小端。
- USART3 配置 `DEV=0x01`，解析端也接受广播 `0xFF`；发送使用 0x01。
- 非法 DEV/LEN/CRC 丢帧，USART3 不回错帧（可能回协议层 0xFF 仅限合法帧但命令不支持/长度不符）；USART3 的 `0xFF` 错误帧 payload=原命令码。坏帧只在 USART1 记日志并按秒限速。
- 新命令：在 `host_protocol.h` 定义码/载荷、`comm.c` 的 `handle_packet()` 校验并转 motor，同步改 Python 协议库和测试。新遥测字段同时改 C 编码器和 Python 解码器，版本/长度变化必须升版本。

## 日志与诊断

- `app_log_*()` 复制进深度 **16** 的队列（A 批从 8 扩容），满则返回 `ERR_TIMEOUT`（调用方保留 `(void)`）；不阻塞实时任务。log 任务优先级 1，格式化后优先 `uart_write_async(USART1)`，失败退回同步发送。
- A 批加入计数器：`app_log_get_stats()` → `enqueued/dropped/format_errors/send_errors`，由 `stat` 的 `log_stats` 输出；`app_log_stack_free_words()` 给 `task_stack`。扩容后最终台架多轮 `stat` 突发 `dropped=0`，`heap_stats=6872,6872`；极端洪泛仍可能丢，但不再不可见。
- `proto:ERR` 每秒钟最多一条；期间被合并的条数在下次放行时加一行 `proto_suppressed:<n>`。`proto_stats:<total>,<当前被合并>` 可在 `stat` 查看。
- 遥测走 USART3 自带 TX 队列，与文本日志独立；发送失败由 motor 任务计入 `ctrl_stats` 的遥测失败数及遥测 `telemetry_drops`。

## 组合根 / FreeRTOS

`Core/Src/freertos.c` 只做 init；A 批开启 `configCHECK_FOR_STACK_OVERFLOW=2`，`vApplicationStackOverflowHook` 只做最小安全动作：关中断、尝试通过 BSP 写两轮零输出、点 LED3、循环等 IWDG 复位，不做日志/动态分配。`Error_Handler()` 同样点亮 LED3（无串口打印）。
