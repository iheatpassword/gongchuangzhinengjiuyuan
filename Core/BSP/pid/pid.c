#include "pid.h"

static uint32_t tick_get()
{
	return HAL_GetTick();
}

static bool valid_form(enum pid_form form)
{
	return form == E_PID_POSITIONAL || form == E_PID_INCREMENTAL;
}

pid_t pid_create(pid_t pid, float* in, float* out, float* set, float kp, float ki, float kd,
                 enum pid_form form)
{
	if (!pid || !in || !out || !set || !valid_form(form))
		return NULL;

	pid->input = in;
	pid->output = out;
	pid->setpoint = set;
	pid->automode = false;
	pid->form = form;

	pid_limits(pid, 0, 255);

	// 单独创建时采用 100 ms 采样周期。
	pid->sampletime = 100;

	pid->direction = E_PID_DIRECT;
	pid_tune(pid, kp, ki, kd);

	pid->lasttime = tick_get() - pid->sampletime;

	return pid;
}

int pid_init(pid_t pid, const pid_init_config_t *config)
{
	if (!config || !pid_create(pid, config->input, config->output, config->setpoint,
	                           config->kp, config->ki, config->kd, config->form))
		return ERR_INVAL;

	pid_limits(pid, config->min_output, config->max_output);
	pid_sample(pid, config->sample_time);
	pid_direction(pid, config->direction);
	pid_auto(pid);
	return ERR_OK;
}

bool pid_need_compute(pid_t pid)
{
	// 用毫秒计数的无符号差值判断是否到达下一个采样时刻。
	return(tick_get() - pid->lasttime >= pid->sampletime) ? true : false;
}

void pid_compute(pid_t pid)
{
	// 手动模式保留调用方设置的输出。
	if (!pid->automode)
		return;
	
	float in = *(pid->input);
	// 误差取目标值减测量值，微分项使用测量值的变化。
	float error = (*(pid->setpoint)) - in;
	float dinput = in - pid->lastin;
	float out;
	if (pid->form == E_PID_INCREMENTAL) {
		/* P、D 两项取相邻周期之差；积分增量直接加到上次限幅后的输出上。 */
		float pd = pid->Kp * error - pid->Kd * dinput;
		float delta = (pd - pid->last_pd) + pid->Ki * error;
		out = *pid->output + delta;
		pid->last_pd = pd;
	} else if (pid->form == E_PID_POSITIONAL) {
		pid->iterm += pid->Ki * error;
		if (pid->iterm > pid->omax)
			pid->iterm = pid->omax;
		else if (pid->iterm < pid->omin)
			pid->iterm = pid->omin;
		out = pid->Kp * error + pid->iterm - pid->Kd * dinput;
	} else {
		return;
	}
	// 两种算法共用输出限幅。
	if (out > pid->omax)
		out = pid->omax;
	else if (out < pid->omin)
		out = pid->omin;
	// 写回本周期的完整控制量。
	(*pid->output) = out;
	// 保存测量值和时间，供下一次计算使用。
	pid->lastin = in;
	pid->lasttime = tick_get();
}

void pid_tune(pid_t pid, float kp, float ki, float kd)
{
	// 增益使用非负值，控制作用的正反由方向参数决定。
	if (kp < 0 || ki < 0 || kd < 0)
		return;
	
	// 将毫秒换算为秒，再按采样周期折算积分与微分系数。
	float ssec = ((float) pid->sampletime) / 1000.0f;

	pid->Kp = kp;
	pid->Ki = ki * ssec;
	pid->Kd = kd / ssec;

	if (pid->direction == E_PID_REVERSE) {
		pid->Kp = 0 - pid->Kp;
		pid->Ki = 0 - pid->Ki;
		pid->Kd = 0 - pid->Kd;
	}
}

void pid_sample(pid_t pid, uint32_t time)
{
	if (time > 0) {
		float ratio = (float) time / (float) pid->sampletime;
		pid->Ki *= ratio;
		pid->Kd /= ratio;
		pid->sampletime = time;
	}
}

void pid_limits(pid_t pid, float min, float max)
{
	if (min >= max) return;
	pid->omin = min;
	pid->omax = max;
	// 自动模式下，立即将输出与积分状态限制在新范围内。
	if (pid->automode) {
		if (*(pid->output) > pid->omax)
			*(pid->output) = pid->omax;
		else if (*(pid->output) < pid->omin)
			*(pid->output) = pid->omin;

		if (pid->iterm > pid->omax)
			pid->iterm = pid->omax;
		else if (pid->iterm < pid->omin)
			pid->iterm = pid->omin;
	}
}

void pid_auto(pid_t pid)
{
	// 从手动切换到自动时，用当前输出和测量值初始化历史状态。
	if (!pid->automode) {
		pid->iterm = *(pid->output);
		pid->lastin = *(pid->input);
		if (pid->iterm > pid->omax)
			pid->iterm = pid->omax;
		else if (pid->iterm < pid->omin)
			pid->iterm = pid->omin;
		if (pid->form == E_PID_INCREMENTAL) {
			/* 从限幅后的手动输出起算。首拍施加当前 P 项，D 项从当前测量值起算。 */
			*pid->output = pid->iterm;
			pid->last_pd = 0.0f;
		}
		pid->automode = true;
	}
}

void pid_manual(pid_t pid)
{
	pid->automode = false;
}

void pid_direction(pid_t pid, enum pid_control_directions dir)
{
	if (pid->direction != dir) {
		pid->Kp = (0 - pid->Kp);
		pid->Ki = (0 - pid->Ki);
		pid->Kd = (0 - pid->Kd);
	}
	pid->direction = dir;
}
