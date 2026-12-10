# 编码器驱动使用说明

STM32 定时器在编码器模式下对 A、B 相信号做 4 倍频计数。应用层每次调用 `encoder_update()`，驱动读取一次硬件计数器，把相对上次采样的有符号增量累加到 `count`，并记录这段时间的净运动方向。速度环用相邻两次采样之间的计数差计算转速。

## 当前板级配置

| 实例 | 定时器 | A 相 | B 相 | 模式 | ARR | 软件方向取反 |
|---|---|---|---|---|---|---|
| `encoder_l` | TIM2 | PA0 / TIM2_CH1 | PA1 / TIM2_CH2 | `TIM_ENCODERMODE_TI12` | 65535 | **开** |
| `encoder_r` | TIM3 | PC6 / TIM3_CH1 | PC7 / TIM3_CH2 | `TIM_ENCODERMODE_TI12` | 65535 | 关 |

- `main.c` 已调用 `MX_TIM2_Init()` / `MX_TIM3_Init()`；编码器模式、ARR 和 GPIO 复用都在那里配置。
- 应用层要在其后调用一次 `encoder_board_init()`（计划由 `motor_control_init()` 调用），成功后才能使用 `encoder_l` / `encoder_r`。
- 板级初始化会启动编码器通道，把当时的硬件计数作为起点，并把软件累计计数清零。

## 极性（实车实测，2026-12-10）

判定标准：**轮子朝小车前进方向转 → 计数增加、`rpm` 为正**。用临时打印在静止/手转两种状态下实测：

| 轮 | 前进时原始计数 | 结论 |
|---|---|---|
| 左轮（TIM2） | 减小 | `invert_direction = true`，已反相 |
| 右轮（TIM3） | 增加 | `invert_direction = false`，保持原样 |

所以现在两轮的符号约定一致，速度环里可以直接用带符号的 `rpm`，不需要再在控制层补负号。更换编码器、重新接线或重装电机后要复测一次。

## 接口

| 接口 | 作用 |
|---|---|
| `encoder_board_init()` | 初始化板级实例并绑定 `encoder_l` / `encoder_r`。重复调用会重新建立计数起点。 |
| `encoder_update(enc)` | 采样硬件，更新累计计数和方向。由应用层周期调用。 |
| `encoder_get_count(enc)` | 返回上次更新后的有符号累计计数，类型为 `int32_t`，单位为计数。 |
| `encoder_get_direction(enc)` | 返回上次采样区间的净方向：计数增加 `ENCODER_DIR_UP`，减少 `ENCODER_DIR_DOWN`，净增量为零 `ENCODER_DIR_STOP`。 |
| `encoder_reset(enc)` | 将硬件计数器和软件累计计数清零，重新读取采样基准，方向设为 `ENCODER_DIR_STOP`。 |

初始化、更新和复位成功时返回 `ERR_OK`。空实例指针返回 `ERR_INVAL`；实例缺少定时器句柄或 ARR 非法返回 `ERR_STATE`。两个读取接口直接访问实例字段，传入有效指针即可。

## 在速度环里使用

```c
#include "encoders.h"
#include "err_codes.h"

/* 每个控制周期调用一次。dt_s 是距上次采样的实际秒数，
 * counts_per_rev 是轮轴（减速后输出轴）每转一圈对应的定时器计数。
 * 返回值就是写进轮速 PID 测量变量的 rpm。 */
int wheel_feedback_sample(encoder_t *me, float dt_s,
                          float counts_per_rev, float *rpm)
{
    if (!me || !rpm || dt_s <= 0.0f || counts_per_rev <= 0.0f)
        return ERR_INVAL;

    int32_t previous = encoder_get_count(me);
    int rc = encoder_update(me);
    if (rc != ERR_OK)
        return rc;

    int64_t delta = (int64_t)encoder_get_count(me) - previous;
    *rpm = 60.0f * (float)delta / (counts_per_rev * dt_s);
    return ERR_OK;
}
```

左右轮分别使用 `encoder_l` / `encoder_r`，各配一个控制周期内的采样基准（不要共用 `previous`）。

## 每转计数（CPR）

`counts_per_rev` 必须是**输出轴**转一圈的计数，已经包含 4 倍频和减速比，不要按电机编码器的标称 PPR 直接算。

1. 用手把轮子完整转 N 圈（比如 10 圈），记录 `encoder_get_count()` 的变化量；
2. `counts_per_rev = |Δcount| / N`。

例：实测 10 圈变化 15600，则 `counts_per_rev = 1560`；10 ms 内增加 20 个计数，轮速为 `60 × 20 / (1560 × 0.01) ≈ 77 rpm`。

## 回绕与采样间隔

硬件计数范围是 0～65535，驱动按半周期（32768）判方向。**相邻两次采样之间的净变化绝对值必须小于 32768**，否则会误判方向。10 ms 采样时允许的最高转速约为：

```
rpm_max = 32768 / (counts_per_rev × 0.01) × 60
```

以 `counts_per_rev = 1560` 为例约为 12600 rpm，远高于实际轮速，10 ms 采样足够。

运行中若修改 ARR，下次 `encoder_update()` 会重新记录硬件计数、保留原有累计值，并把本次方向设为停止。测速只用相邻采样差，不需要每周期复位；如果应用层调用了 `encoder_reset()`，要同步重建自己的采样基准。

## 注意事项

- TIM2 / TIM3 的输入引脚当前配置为 `GPIO_NOPULL`。编码器若是开漏输出，需要外部上拉（或改成 `GPIO_PULLUP`），否则静止时计数可能抖动。
- 静止时连续采样，`delta` 应恒为 0。若不为 0，先查接线、共地和上拉，不要直接去调 PID。
- `encoder_update()` 不是线程安全的：只在一个任务（控制任务）里调用，其他任务读 `encoder_get_count()` 的快照。
