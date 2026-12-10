# 上位机运动控制说明（motor_control）

本文说明上位机如何给底盘发运动指令、指令的字节格式、下位机的响应，以及调参和日志。对应代码在 `Core/App/motor_control/`。

---

## 1. 模块职责

```
上位机 ──USART3──▶ comm 任务（comm.c）
                     │  0x01 二进制帧 → motor_control_handle_velocity()
                     ▼
              motor 任务（10 ms，优先级 5）
                 ├─ encoder_update() → 实测 rpm
                 ├─ 差速运动学 v,w → 左右轮目标 rpm
                 ├─ 双轮 PID（前馈 + 补偿）
                 └─ motor_set_speed() → PWM
```

- 只做轮速闭环，**不含 IMU 航向融合**。
- 上电默认停车，收到第一帧有效 `0x01` 才开始动。
- 300 ms 没有新指令自动停车（fail-safe）。

---

## 2. 通信链路

| 项目 | 当前值 |
|---|---|
| 上位机串口 | **USART3**（PD8/PD9），115200 8N1，`comm` 任务从这里收指令 |
| 日志串口 | USART1（控制台），`pid_l`/`pid_r`/`imu`/`param:` 等只从这里输出 |
| 设备 ID | `DEV = 0x01`（也接受广播 `0xFF`） |
| 校验 | CRC-8/SMBUS，poly=0x07，init=0x00，覆盖 `DEV + CMD + LEN + PAYLOAD` |

**具体哪些流量走哪个口：**

| 方向 | 内容 | 串口 |
|---|---|---|
| 上位机 → 板 | 二进制 `0x01`（速度）、`0x02`（舵机） | **USART3** |
| 板 → 上位机 | 二进制应答，目前只有 `0xFF`（未知命令/校验失败） | **USART3** |
| 调试台 → 板 | 文本命令 `pid` / `ff` / `store` / `dump` / `stat` / `imu` / `cal` / `help` | **USART1** |
| 板 → 调试台 | 全部文本日志与回显：`pid_l`/`pid_r`（50 Hz）、`imu`（1 Hz）、`servo:`、`param:*`、`help:`、`stat:`、`console:ERR` | **USART1** |

也就是：**二进制指令走上位机口 USART3，文本命令和它们的回显走调试口 USART1，周期日志也走 USART1。**

---

## 3. 帧格式

```
+------+------+------+-----+-----+----------------+-------+
| 0xAA | 0x55 | DEV  | CMD | LEN |   PAYLOAD[LEN] | CKSUM |
+------+------+------+-----+-----+----------------+-------+
```

- 多字节字段**小端**（低字节在前）。
- `LEN` 最大 64。
- 校验覆盖从 `DEV` 到最后一个 payload 字节。

---

## 4. `0x01` 速度指令

| 字段 | 类型 | 说明 |
|---|---|---|
| `v` | `int16` | 线速度，mm/s，前进为正 |
| `w` | `int16` | 角速度，mrad/s，逆时针（左转）为正 |

- `LEN = 4`。
- 固件限幅：`|v| ≤ 1000 mm/s`（1 m/s）、`|w| ≤ 3000 mrad/s`（3 rad/s），超出的部分直接截断，不报错。
- **必须持续发送**：建议 50 Hz；超过 300 ms 没有新帧，目标自动归零并刹车。所以"发一帧就走一下"只会动 0.3 s 左右。

### 示例帧（可直接用串口助手按 HEX 发）

| 动作 | 帧 |
|---|---|
| 停车 | `AA 55 01 01 04 00 00 00 00 79` |
| 前进 200 mm/s | `AA 55 01 01 04 C8 00 00 00 63` |
| 后退 200 mm/s | `AA 55 01 01 04 38 FF 00 00 4B` |
| 原地左转 1000 mrad/s | `AA 55 01 01 04 00 00 E8 03 9B` |
| 原地右转 1000 mrad/s | `AA 55 01 01 04 00 00 18 FC 7C` |
| 前进+左转 | `AA 55 01 01 04 2C 01 F4 01 73` |

> 这些帧只够动约 0.3 s（超时保护）。连续运动请用脚本按 50 Hz 重发。

### 错误应答

解析失败（CRC/长度/DEV 不对）或未知命令时，下位机回：

```
AA 55 01 FF 01 <原 CMD> CRC8
```

`0x01` 的 payload 长度不足 4 字节也按未知命令处理。

### `0x02` 舵机角度

| 字段 | 类型 | 说明 |
|---|---|---|
| `angle` | `int16` | 舵机角度，0~180°，超出范围按端点钳位 |

- `LEN = 2`。
- 执行后日志回显 `servo:<角度>`，便于上位机确认。
- 上电默认转到 90°（中位），避免直接甩到 0° 撞限位。
- TIM4_CH1（PD12）已按 50 Hz 配置，脉宽映射：0° = 0.5 ms，180° = 2.5 ms。

| 动作 | 帧 |
|---|---|
| 舵机 0° | `AA 55 01 02 02 00 00 98` |
| 舵机 45° | `AA 55 01 02 02 2D 00 DF` |
| 舵机 90° | `AA 55 01 02 02 5A 00 16` |
| 舵机 135° | `AA 55 01 02 02 87 00 45` |
| 舵机 180° | `AA 55 01 02 02 B4 00 83` |

---

## 5. 文本调参命令（与二进制共用同一串口）

ASCII 行，`\n` 结尾，单行不超过 64 字节。VOFA+ 的 MotorParams 控件可直接发。

| 命令 | 格式 | 例子 | 回显 |
|---|---|---|---|
| `pid` | `pid:<loop>,<kp>,<ki>,<kd>` | `pid:0,4,15,0` | `param:PID_OK` |
| `ff` | `ff:<loop>,<kff>,<deadband>` | `ff:0,3.2,90` | `param:FF_OK` |
| `store` | `store:<0\|1\|2>` | `store:1` | `param:LOADED/SAVED/DEFAULT` |
| `dump` | `dump`（参数可省略） | `dump` | `param_l:...` / `param_r:...` |

- `loop`：`0` = 左轮，`1` = 右轮（与 `motor_params_t` 的数组下标一致）。
- 范围：`kp ≤ 20`、`ki ≤ 200`、`kd ≤ 1`、`kff ≤ 10`、`deadband ≤ 300`；越界或格式错误回 `console:ERR`。
- `pid`/`ff` **立即生效**；`store` 在停车后执行（最多等 2 s），避免运动中擦写 Flash。
- 参数存 W25Q128（版本 `0x4D01` + CRC），上电自动加载；无记录用默认值 `kp=3, ki=12, kd=0, kff=3, deadband=80`。

`dump` 输出：

```
param_l:<kp>,<ki>,<kd>,<kff>,<deadband>
param_r:<kp>,<ki>,<kd>,<kff>,<deadband>
```

---

## 6. 上行日志

| 日志 | 频率 | 字段 |
|---|---|---|
| `pid_l` | 50 Hz | `target_rpm, meas_rpm, trim, duty, count` |
| `pid_r` | 50 Hz | 同上 |
| `param_l` / `param_r` | 按需（`dump`） | `kp,ki,kd,kff,deadband` |
| `param:<状态>` | 事件 | `LOADED/DEFAULT/SAVED/LOAD_FAIL/SAVE_FAIL/REQ` |

- `target` 是斜坡后的目标，`meas` 是一阶低通后的实测，`trim` 是 PID 补偿，`duty` 是最终 PWM（±1000 = ±100%），`count` 是累计编码器计数（60000 = 输出轴 1 圈）。
- 50 Hz × 2 行约 3.5 kB/s，115200 下够用；日志是文本，带 `pid_l:` 前缀。

---

## 7. 运动学与参数

```
v_l = v − w·B/2        v_r = v + w·B/2
rpm = v_wheel · 60 / (π·D)
```

| 参数 | 当前值 | 说明 |
|---|---:|---|
| `WHEEL_D_M` | 0.047 m | 履带有效滚动直径 |
| `TRACK_M` | 0.177 m | 左右履带接地中心距 |
| `COUNTS_PER_REV` | 60000 | 500 线 × 4 倍频 × 30 减速比 |

速度上限约 `400 rpm × π × 0.047 / 60 ≈ 0.98 m/s`，所以 `v` 实用范围 ±1000 mm/s。

---

## 8. 行为与安全

- **起步**：目标按 1500 rpm/s 斜坡上升；前 150 ms 开环叠加 80 PWM 克服静摩擦，然后切闭环。
- **停车**：目标 <1 rpm 时 PID 退出手动模式，PWM 归零（TB6612 刹车）。
- **超时**：300 ms 无新帧 → 目标归零 → 刹车。
- **限幅**：`v`、`w`、单轮 rpm、PID 补偿、最终 PWM 全部有限幅。

---

## 9. Python 发送示例

```python
import struct, time, serial

def crc8(data):
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c

def vel(v_mm_s, w_mrad_s):
    body = bytes([0x01, 0x01, 0x04]) + struct.pack('<hh', v_mm_s, w_mrad_s)
    return b'\xAA\x55' + body + bytes([crc8(body)])

ser = serial.Serial('COM7', 115200, timeout=0.1)   # 上位机接 USART3 的串口
ser.write(vel(0, 0))
try:
    while True:               # 50 Hz 持续发送，否则 300 ms 后自动停车
        ser.write(vel(200, 0))
        time.sleep(0.02)
except KeyboardInterrupt:
    for _ in range(5):
        ser.write(vel(0, 0))
        time.sleep(0.02)
```

---

## 10. 常见问题

| 现象 | 排查 |
|---|---|
| 完全不动 | 帧的 DEV 是否为 `0x01`、LEN 是否为 4、CRC 是否覆盖 `DEV..payload`；是否 300 ms 内没重发 |
| 动一下就停 | 只发了一帧，超时保护生效；改成 50 Hz 循环 |
| 速度比预期慢/快 | 检查 `WHEEL_D_M`；用"直线定距"复核 |
| 转向角度不对 | 检查 `TRACK_M`，用"原地转 360°"复核 |
| 串口回 `console:ERR` | 文本命令参数个数/范围不对 |
| 想换回控制台调试 | 改 `comm.c` 里的 `#define COMM_UART uart3` 即可（一行） |
