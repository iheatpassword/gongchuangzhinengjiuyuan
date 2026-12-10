# PID 控制器使用说明

每个控制回路使用一个 `struct pid_controller`，绑定测量值、目标值和输出变量。初始化时必须显式选择计算形式。两种形式最终都会把限幅后的完整控制量写入输出变量，可直接交给执行器。

| 计算形式 | 配置值 | 每周期的计算方式 |
|---|---|---|
| 位置式 | `E_PID_POSITIONAL` | 将当前比例项、累计积分项和微分项相加 |
| 增量式 | `E_PID_INCREMENTAL` | 在上次输出上，加上比例项和微分项的变化量，以及本周期的积分增量 |

## 初始化一个速度环

下面以 10 ms 采样周期、−1000～1000 的双向 PWM 指令为例。增益仅用于演示接口，实际数值需按电机和速度单位整定。

```c
#include "pid.h"

static struct pid_controller wheel_pid;
static float measured_rpm;
static float target_rpm;
static float pwm_command;

int wheel_pid_init(void)
{
    const pid_init_config_t config = {
        .input = &measured_rpm,
        .output = &pwm_command,
        .setpoint = &target_rpm,
        .kp = 1.0f,
        .ki = 0.0f,
        .kd = 0.0f,
        .min_output = -1000.0f,
        .max_output = 1000.0f,
        .sample_time = 10u,
        .direction = E_PID_DIRECT,
        .form = E_PID_INCREMENTAL,
    };
    return pid_init(&wheel_pid, &config);
}
```

`pid_init()` 每次初始化第一个参数指定的实例。若有左右两个轮速环，分别调用 `pid_init(&left_pid, &left_config)` 和 `pid_init(&right_pid, &right_config)`，并分别检查返回值。每个配置绑定对应轮子的测量值、目标值和输出变量。

成功返回 `ERR_OK` 并启用自动模式。使用位置式时把示例的 `.form` 改为 `E_PID_POSITIONAL`。漏填该字段、给出非法模式或传入空指针会返回 `ERR_INVAL`。配置结构体可放在初始化函数内，控制器和三个绑定变量须在运行期间持续有效。

也可以用 `pid_create()` 创建单个控制器，并通过最后一个参数选择模式。它成功时返回控制器指针，初始为手动模式，周期为 100 ms，输出范围为 0～255。可依次调用 `pid_limits()`、`pid_sample()` 和 `pid_auto()` 设置范围、周期并启动。

## 周期调用

初始化成功后，在每个采样时刻更新测量值，再调用一次 `pid_compute(&wheel_pid)`。两次调用之间可更新 `target_rpm`。计算结束后直接使用 `pwm_command`，增量式所需的累加已在控制器内部完成。

如果任务以更高频率轮询，可用 `pid_need_compute(&wheel_pid)` 判断是否到期。若任务本身按 10 ms 固定周期执行，每周期直接调用一次即可。`pid_compute()` 每调用一次就按配置的周期计算一次。

切换到手动控制时调用 `pid_manual()`，随后可直接设置输出变量。恢复自动控制前，将测量值和输出变量更新为当前值，再调用 `pid_auto()`。
