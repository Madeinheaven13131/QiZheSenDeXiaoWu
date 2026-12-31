#include "omni/algorithms/ramp.h"

#include <math.h>

static float Abs(float value)
{
    return (value >= 0.0f) ? value : -value;
}

float Ramp_Calc(float target,
                float current,
                float accel,
                float decel,
                float dt_s)
{
    float step;
    float delta;
    float rate;

    if (dt_s <= 0.0f)
    {
        return current;
    }

    /*
     * 目标与当前值异号表示正在换向。换向阶段先把临时目标设为零，
     * 这样速度会按减速度回到零，再从下一周期按加速度反向建立。
     */
    if ((target * current) < 0.0f)
    {
        target = 0.0f;
        rate = decel;
    }
    else if (Abs(target) > Abs(current))
    {
        rate = accel;
    }
    else
    {
        rate = decel;
    }

    step = rate * dt_s;
    delta = target - current;

    if (delta > step)
    {
        return current + step;
    }
    if (delta < -step)
    {
        return current - step;
    }
    return target;
}

void Ramp_CalcXY(float target_x,
                 float target_y,
                 float *current_x,
                 float *current_y,
                 float accel,
                 float decel,
                 float dt_s)
{
    float current_mag2;
    float target_mag2;
    float delta_mag2;
    float delta_x;
    float delta_y;
    float dot;
    float step;
    float scale;
    float rate;

    if (dt_s <= 0.0f)
    {
        return;
    }

    current_mag2 = (*current_x * *current_x)
                   + (*current_y * *current_y);
    target_mag2 = (target_x * target_x) + (target_y * target_y);
    dot = (*current_x * target_x) + (*current_y * target_y);

    /*
     * 点积小于零表示目标位于当前速度的反方向半平面。
     * 此时先把二维临时目标设为原点，使换向过程经过零速。
     */
    if (dot < 0.0f)
    {
        target_x = 0.0f;
        target_y = 0.0f;
        rate = decel;
    }
    else if (target_mag2 > current_mag2)
    {
        rate = accel;
    }
    else
    {
        rate = decel;
    }

    delta_x = target_x - *current_x;
    delta_y = target_y - *current_y;
    delta_mag2 = (delta_x * delta_x) + (delta_y * delta_y);
    step = rate * dt_s;

    /*
     * 本周期能够到达目标时直接取目标值。其余情况将二维差值按同一
     * 比例缩小到step长度，因此x和y不会被分别截断。
     */
    if (delta_mag2 <= (step * step))
    {
        *current_x = target_x;
        *current_y = target_y;
        return;
    }

    scale = step / sqrtf(delta_mag2);
    *current_x += delta_x * scale;
    *current_y += delta_y * scale;
}
