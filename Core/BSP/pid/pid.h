#ifndef PID_H
#define PID_H
/*-------------------------------------------------------------*/
/*		依赖头文件			*/
/*-------------------------------------------------------------*/
#include "main.h"
#include "err_codes.h"
#include <stdbool.h>
#include <stdint.h>

/*-------------------------------------------------------------*/
/*		宏定义				*/
/*-------------------------------------------------------------*/

/*-------------------------------------------------------------*/
/*		类型定义			*/
/*-------------------------------------------------------------*/

/**
 * 控制作用方向。正作用表示输出增大时测量值随之增大，反作用表示测量值随之减小。
 */
enum pid_control_directions {
	E_PID_DIRECT,
	E_PID_REVERSE,
};

enum pid_form {
	E_PID_FORM_UNSET = 0, //!< 配置漏填时的无效值
	E_PID_POSITIONAL,
	E_PID_INCREMENTAL,
};

/**
 * 每个独立控制回路使用一个实例，分别保存参数、绑定的变量和历史状态。
 */
struct pid_controller {
	// 绑定的输入、输出和目标值
	float * input; //!< 当前测量值
	float * output; //!< 限幅后的完整控制量
	float * setpoint; //!< 控制目标值
	// 按方向和采样周期换算后的内部增益
	float Kp; //!< 比例系数
	float Ki; //!< 每个采样周期的积分系数
	float Kd; //!< 按采样周期折算的微分系数
	// 输出限幅
	float omin; //!< 输出下限
	float omax; //!< 输出上限
	// 控制器历史状态
	float iterm; //!< 位置式的积分累加值
	float lastin; //!< 上次测量值，用于计算微分项
	// 采样定时
	uint32_t lasttime; //!< 上次计算时的毫秒计数
	uint32_t sampletime; //!< 采样周期，单位为毫秒
	// 运行模式
	uint8_t automode; //!< 非零表示自动控制，零表示手动控制
	enum pid_control_directions direction;
	enum pid_form form;
	float last_pd; //!< 增量式上次计算的比例项与微分项之和
};

typedef struct pid_controller * pid_t;

typedef struct {
	float *input;
	float *output;
	float *setpoint;
	float kp;
	float ki;
	float kd;
	float min_output;
	float max_output;
	uint32_t sample_time;
	enum pid_control_directions direction;
	enum pid_form form; //!< 必填：E_PID_POSITIONAL 或 E_PID_INCREMENTAL
} pid_init_config_t;

/*-------------------------------------------------------------*/
/*		函数声明				*/
/*-------------------------------------------------------------*/
#ifdef	__cplusplus
extern "C" {
#endif
	/**
	 * @brief 初始化单个控制器，进入手动模式。
	 * @param pid 调用方提供的控制器存储空间。
	 * @param in 测量值地址。
	 * @param out 控制量地址，启用自动模式前应设为当前输出。
	 * @param set 目标值地址。三个绑定变量在控制期间均须有效。
	 * @param kp 非负比例增益。
	 * @param ki 非负积分增益，使用秒作为时间单位。
	 * @param kd 非负微分增益，使用秒作为时间单位。
	 * @param form 必选的计算形式，取 E_PID_POSITIONAL 或 E_PID_INCREMENTAL。
	 * @return 成功返回 pid，指针为空或模式无效时返回 NULL。
	 */
	pid_t pid_create(pid_t pid, float* in, float* out, float* set, float kp, float ki, float kd,
	                 enum pid_form form);

	/**
	 * @brief 配置一个 PID 控制器并启用自动模式。
	 * @param pid 调用方提供的控制器实例地址。
	 * @param config 此实例的配置，须显式选择位置式或增量式。
	 * @return 成功返回 ERR_OK。指针为空或模式无效时返回 ERR_INVAL。
	 */
	int pid_init(pid_t pid, const pid_init_config_t *config);

	/**
	 * @brief 判断距上次计算是否已达到设定的采样周期。
	 * @return 到期返回 true。此函数仅检查时间，调用方可据此更新测量值并调用 pid_compute()。
	 */
	bool pid_need_compute(pid_t pid);

	/**
	 * @brief 在自动模式下计算一次，并将完整控制量写回绑定的输出变量。
	 * 调用方负责按设定周期调用。手动模式下保持当前输出。
	 */
	void pid_compute(pid_t pid);

	/**
	 * @brief 更新比例、积分和微分增益。
	 * 三个增益均须为非负值。函数根据采样周期换算积分与微分系数，并应用控制方向。
	 */
	void pid_tune(pid_t pid, float kp, float ki, float kd);

	/**
	 * @brief 修改采样周期，并按新周期重新缩放积分和微分系数。
	 * @param time 新采样周期，单位为毫秒，传入 0 时忽略本次设置。
	 */
	void pid_sample(pid_t pid, uint32_t time);

	/**
	 * @brief 设置输出下限和上限。仅当 min 小于 max 时生效。
	 * 自动模式下同时对当前输出和积分状态限幅。
	 */
	void pid_limits(pid_t pid, float min, float max);

	/**
	 * @brief 启用自动控制。切换时读取当前测量值和输出，作为后续计算的起点。
	 */
	void pid_auto(pid_t pid);

	/**
	 * @brief 切换到手动模式。调用方可直接设置输出，当前输出值会保留。
	 */
	void pid_manual(pid_t pid);

	/**
	 * @brief 设置控制作用方向。
	 * @param dir 正作用取 E_PID_DIRECT，反作用取 E_PID_REVERSE。
	 */
	void pid_direction(pid_t pid, enum pid_control_directions dir);

#ifdef	__cplusplus
}
#endif

#endif
// 头文件结束
