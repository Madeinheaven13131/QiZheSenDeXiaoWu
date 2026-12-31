#ifndef OMNI_ALGORITHMS_RAMP_H
#define OMNI_ALGORITHMS_RAMP_H

/**
 * @brief 单轴速度斜坡
 * @param target 目标值
 * @param current 当前斜坡输出
 * @param accel 速度幅值增大时允许的最大变化率，单位/秒
 * @param decel 速度幅值减小时允许的最大变化率，单位/秒
 * @param dt_s 本次计算间隔，单位秒
 * @return 本周期更新后的斜坡输出
 *
 * target与current反向时先按decel回到零，下一周期再向目标方向加速。
 */
float Ramp_Calc(float target,
                float current,
                float accel,
                float decel,
                float dt_s);

/**
 * @brief 二维平移速度斜坡
 * @param target_x x方向目标值
 * @param target_y y方向目标值
 * @param current_x x方向当前斜坡输出，函数执行后写入新值
 * @param current_y y方向当前斜坡输出，函数执行后写入新值
 * @param accel 合速度增大时允许的最大变化率，单位/秒
 * @param decel 合速度减小时允许的最大变化率，单位/秒
 * @param dt_s 本次计算间隔，单位秒
 *
 * x和y共用同一个变化比例，使斜向目标从零开始时保持目标方向。
 * 当前速度与目标速度反向时，先按decel将二维速度退回原点。
 */
void Ramp_CalcXY(float target_x,
                 float target_y,
                 float *current_x,
                 float *current_y,
                 float accel,
                 float decel,
                 float dt_s);

#endif
