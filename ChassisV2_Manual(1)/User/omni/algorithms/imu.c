#include "omni/algorithms/imu.h"

#include <stddef.h>
#include <string.h>

#define PI       (3.1415926f)
#define TWO_PI   (6.2831853f)

/* 输入为单拍积分后的相邻角度，正常情况下最多跨越一次正负pi边界。 */
static float WrapPi(float angle)
{
    if (angle > PI)
    {
        angle -= TWO_PI;
    }
    else if (angle < -PI)
    {
        angle += TWO_PI;
    }
    return angle;
}

void Imu_Init(Imu_t *imu,
              const ImuParam_t *param)
{
    if ((imu == NULL) || (param == NULL))
    {
        return;
    }

    memset(imu, 0, sizeof(*imu));
    imu->param = *param;
}

void Imu_Update(Imu_t *imu,
                const float sensor_gyro[IMU_AXIS_NUM],
                const float sensor_accel[IMU_AXIS_NUM],
                float dt_s)
{
    float alpha;
    uint8_t i;

    if ((imu == NULL)
        || (sensor_gyro == NULL)
        || (sensor_accel == NULL)
        || (dt_s <= 0.0f))
    {
        return;
    }

    /*
     * 输出数组固定采用目标X、Y、Z顺序。axis[]负责选择传感器轴，dir[]
     * 负责正负方向，因此应用层和后续控制器始终使用统一的坐标定义。
     */
    for (i = 0U; i < IMU_AXIS_NUM; i++)
    {
        imu->gyro[i] =
            sensor_gyro[imu->param.axis[i]] * imu->param.dir[i];
        imu->accel[i] =
            sensor_accel[imu->param.axis[i]] * imu->param.dir[i];
    }

    imu->dt = dt_s;
    imu->wz_raw = imu->gyro[2];

    /*
     * 一阶低通形式为：新输出=alpha×新数据+(1-alpha)×旧输出。
     * 第一次更新直接采用当前数据，避免滤波器从零缓慢爬升。
     */
    alpha = imu->param.wz_alpha;
    if ((alpha <= 0.0f) || (alpha > 1.0f))
    {
        alpha = 1.0f;
    }

    if (imu->ready == 0U)
    {
        imu->wz = imu->wz_raw;
        imu->ready = 1U;
    }
    else
    {
        imu->wz = alpha * imu->wz_raw
                  + (1.0f - alpha) * imu->wz;
    }

    /*
     * 当前Yaw以完成零偏修正后的角速度积分得到，上电后的初始方向定义为零。
     * yaw用于短路径角度控制；yaw_total保留完整累计量，不丢失旋转圈数。
     */
    imu->yaw_total += imu->wz * dt_s;
    imu->yaw = WrapPi(imu->yaw + imu->wz * dt_s);
    imu->update_count++;
}

void Imu_ResetYaw(Imu_t *imu)
{
    if (imu == NULL)
    {
        return;
    }

    imu->yaw = 0.0f;
    imu->yaw_total = 0.0f;
}

