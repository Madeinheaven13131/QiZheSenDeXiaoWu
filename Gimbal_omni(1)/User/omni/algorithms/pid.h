#ifndef OMNI_ALGORITHMS_PID_H
#define OMNI_ALGORITHMS_PID_H

#include <stdint.h>

/* 普通PID：微分作用于误差。 */
#define PID_MODE_NORMAL        (0U)

/* 微分先行：微分作用于反馈量，避免目标突变造成微分冲击。 */
#define PID_MODE_DIFFERENTIAL  (1U)

/**
 * @brief 离散PID参数
 *
 * 积分状态保存的是误差对时间的积分，因此积分项为ki乘integral。alpha用于
 * 一阶低通微分量，1.0表示采用本拍原始微分，数值越小滤波越强。
 */
typedef struct
{
    uint8_t mode;         /**< PID_MODE_NORMAL或DIFFERENTIAL。 */
    float kp;             /**< 比例系数。 */
    float ki;             /**< 积分系数。 */
    float kd;             /**< 微分系数。 */
    float alpha;          /**< 微分低通中新数据权重，范围0～1。 */
    float integral_limit; /**< 积分状态绝对值上限；小于等于0表示不限制。 */
    float output_min;     /**< 控制输出下限。 */
    float output_max;     /**< 控制输出上限。 */
} PidParam_t;

/** @brief PID运行状态，可直接在Keil Debug中观察各项计算结果。 */
typedef struct
{
    PidParam_t param; /**< 当前参数副本。 */

    float feedforward; /**< 前馈输出。 */
    float sp;          /**< 本拍目标值set point。 */
    float pv;          /**< 本拍反馈值process value。 */
    float co;          /**< 限幅后的控制输出controller output。 */

    float integral;   /**< 误差对时间的累计积分。 */
    float last_error; /**< 普通PID上一拍误差。 */
    float last_pv;    /**< 微分先行模式上一拍反馈。 */
    float last_diff;  /**< 上一拍滤波后微分量。 */
    float diff;       /**< 本拍滤波后微分量。 */
    float error;      /**< 本拍误差sp-pv。 */
} Pid_t;

/** 使用调用者提供的静态对象初始化PID，不申请动态内存。 */
void Pid_Init(Pid_t *pid,
              const PidParam_t *param);

/** 更新PID参数，保留当前运行状态。 */
void Pid_SetParam(Pid_t *pid,
                  const PidParam_t *param);

/** 清除积分、微分、误差和输出，保留PID参数。 */
void Pid_Reset(Pid_t *pid);

/** 清除积分状态，保留比例、微分、目标、反馈和当前输出。 */
void Pid_ClearIntegral(Pid_t *pid);

/** 设置前馈输出。 */
void Pid_SetFeedforward(Pid_t *pid,
                        float feedforward);

/**
 * @brief 按显式周期计算一次PID
 * @param sp 目标值
 * @param pv 反馈值
 * @param dt_s 本次计算周期，单位s
 * @return 叠加前馈并经过输出限幅的控制量
 *
 * 输出已经沿误差方向饱和时暂停同方向积分，减轻积分饱和。
 */
float Pid_Calculate(Pid_t *pid,
                    float sp,
                    float pv,
                    float dt_s);

#endif
