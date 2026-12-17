# 固件本地原地转向（`turn:` / mode 3）突破：90° 用时 3.35 s、过冲 ≤0.07°（S3b）

日期：2026-12-17。前提：默认激进航向增益 `.200/.050/.004/.80` 已烧录（见 [高速航向突破_S3a_600可用.md](高速航向突破_S3a_600可用.md)）。
此前宿主 20 Hz `pivot_turn.py`（直接 `0x01 w` 开关）的 90° 要 5–20 s，低速细调会 ±20–30° 振荡；本轮改为固件 100 Hz 本地控制。

## 固件改动（提交后随报告一起入库）

- 新文本命令（COM30/USART1）：`turn:<ccw_cdeg>`（整数 −18000…18000；正=CCW/左，负=CW/右，相对发令瞬间的 yaw）。
  位置：`comm.c` 命令表 `turn` → `motor_control_handle_text(MOTOR_TEXT_TURN)`；`motor_control.c` 新增 `MOTOR_CMD_YAW_TURN`、`heading_apply_turn()`；`motor_control.h` 新枚举。
- 新遥测 **mode=3 (HOST_MODE_YAW_TURN)**；`host_protocol.h` 增加 `HOST_MODE_YAW_TURN 3`，Python protocol 增加 `MODE_YAW_TURN=3`（v4 payload 不变）。
- 控制律：进入时记录 `heading_ref_yaw_deg` 与目标；**v 强制 0**，但给 `heading_update()` 一个合成授权 `v_authority = w_max·(TRACK_M/2)+v_inner_min+0.001 = 0.0918 m/s`，使 F1 的 `w_lim` 打开到 0.80 rad/s；误差公式仍是
  `turned_ccw=-wrap(yaw-ref)`、`error=wrap(target−turned)`；输出 w 经现有差速混合变成左/右轮反向目标。
  全闭环 100 Hz 本地：P `.200`、I `.050`、D `.004`（yaw 差分 τ=40 ms）、积分限幅；IMU 失效→mode2；安全层用实际 `w_cmd` 做旋转圆盘判据。
- 进入条件：无急停、安全状态 READY、`chassis_stopped()`；否则文本 `yawturn:REJECT`。进入会清旧速度（同 0x06）。
  退出：`0x07`（yaw_release_frame）或急停/安全 force_stop → mode0；**尚未实现自动 DONE/超时**（本轮由宿主读 telemetry 后发 0x07 释放）。
  `0x06` v=0 语义未改；`turn` 是独立的实验能力。

## 实测（默认增益，20 Hz telemetry，CSV 完整）

### 1) 原地右转 90°：`fw_turn_right90_clean_run1.csv`

- 起始 yaw 0.60°，mode0、safety1、near 522 mm。
- 发 `turn:-9000` 后约 0.07 s 进入 mode3；**3.35 s** 首次进入 ±1° 并保持；最终 yaw **90.61°**（右转 90.01°）。
- 误差序列从 0（首帧）→ −90°（进入控制）→ 0；**最大过冲 0.00°**；max\|w\|=800 mrad/s；I 范围 −33…0 mrad/s。
- trial 共 201 行（pre19、turn162、post20），sequence 连号、safety 全程1、latches0、overrun0、无急停。
- 3.35 s 后至 8 s 释放前一直停在 90.57–90.61°（±0.02°），**无低速来回摆动**；期间 I 从 −27 缓慢到 −33 mrad/s、w 约 −33…−39 mrad/s（轮端小幅占空比试探但未动），说明存在“静摩擦区间积分缓慢爬升”的尾部现象，但 8 s 内未造成可见移动，释放后残余误差 0。

### 2) 原地左转 90°（回原航向）：`fw_turn_left90_clean_run1.csv`

- 起始 yaw 90.73°；`turn:9000` → **3.35 s** 进 ±1° 并保持；最终 yaw 0.68°（左转 90.05°，回到原点朝向 ±0.08°）。
- 最大反号过冲 **0.07°**；mode3 162 行，safety1、latches0、overruns0、无缺口；max\|w\|=800。释放后 mode0、yaw 0.68，最终遥测 `safety=1、latches=0、ovr=0、near540/front827 mm`。

### 与旧宿主方案对比

| 指标 | 旧宿主 pivot（路径测试） | 新固件 `turn:` |
|---|---:|---:|
| 右90° | 19.9 s（含微调，曾多次摆动） | **3.35 s，过冲 0.00°** |
| 左90° | 6.0 s（一次粗调后修 0.69°） | **3.35 s，过冲 0.07°** |
| 小修正 | ±20–30° 摆动、25.9 s | 未单独测（本轮只测 90°） |
| 控制位置/周期 | 宿主 20 Hz + WCH 延迟 | **固件本地 100 Hz（不受 WCH 延迟影响）** |

## 结论与边界

- **原地 90° 转向已从 20–29 s / 数十度过调，改善为 3.35 s / 过冲 ≤0.07°、残余 ≤0.08°**，左右对称、全程安全层 READY、无锁存；且 100 Hz 本地闭环不受 WCH 遥测停顿影响。这一项达到 V2 的 90° ≤3.5 s、过冲≤1.5° 门限（3.35 s 是贴线）。
- 尚未验证：30°/45°/小角度原地转（目标来自旧宿主的问题）、连续/重复 3 次、大角度 180°/跨零、自动完成与超时退出、静摩擦区间长期保持的积分爬升。默认增益只在 100/400/600 直行与 600 +10° 阶跃、100 +10° 阶跃和本轮 90° 原地转上测过。
- 600 mm/s 仍是临界：duty 峰值/稳态 93–97%，起步瞬态和停车后残余（+3.05°）仍在；需后续将停车后残余用 `turn:` 精修或限制可用档。
- 现在车在原点附近、朝向 yaw≈0.7°、`mode=0、estop=0、safety=1、latches=0、overruns=0、rpm=0`。host Python 44 项通过；固件编译烧录 Verified OK（FLASH 134368 B）。
