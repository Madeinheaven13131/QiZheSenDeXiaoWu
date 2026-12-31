#include "omni/algorithms/imu.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define PI       (3.1415926f)
#define TWO_PI   (6.2831853f)
#define NORM_MIN (0.000001f)
#define COS_MIN  (0.100000f)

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

static float Clamp(float value,
                   float min_value,
                   float max_value)
{
    if (value < min_value)
    {
        return min_value;
    }
    if (value > max_value)
    {
        return max_value;
    }
    return value;
}

static uint8_t AccelMagnitudeValid(const Imu_t *imu)
{
    return (uint8_t)((imu->accel_norm >= imu->param.accel_min)
                     && (imu->accel_norm <= imu->param.accel_max));
}

/**
 * @brief 由欧拉角生成机体到世界坐标系的四元数
 *
 * 内部使用标准Z-Y-X旋转。pitch_standard沿+Y轴右手方向为正，
 * 因此与应用层“抬头为正”的Pitch符号相反。
 */
static void QuaternionFromEuler(float roll,
                                float pitch_standard,
                                float yaw,
                                float quaternion[4])
{
    float half_roll = 0.5f * roll;
    float half_pitch = 0.5f * pitch_standard;
    float half_yaw = 0.5f * yaw;
    float cr = cosf(half_roll);
    float sr = sinf(half_roll);
    float cp = cosf(half_pitch);
    float sp = sinf(half_pitch);
    float cy = cosf(half_yaw);
    float sy = sinf(half_yaw);

    quaternion[0] = cr * cp * cy + sr * sp * sy;
    quaternion[1] = sr * cp * cy - cr * sp * sy;
    quaternion[2] = cr * sp * cy + sr * cp * sy;
    quaternion[3] = cr * cp * sy - sr * sp * cy;
}

static uint8_t NormalizeQuaternion(float quaternion[4])
{
    float norm_squared;
    float inverse_norm;
    uint8_t i;

    norm_squared = quaternion[0] * quaternion[0]
                   + quaternion[1] * quaternion[1]
                   + quaternion[2] * quaternion[2]
                   + quaternion[3] * quaternion[3];
    if (!(norm_squared > NORM_MIN) || (norm_squared > 100.0f))
    {
        return 0U;
    }

    inverse_norm = 1.0f / sqrtf(norm_squared);
    for (i = 0U; i < 4U; i++)
    {
        quaternion[i] *= inverse_norm;
    }
    return 1U;
}

/**
 * @brief 用当前重力方向建立Roll/Pitch，并保留给定Yaw
 */
static uint8_t InitializeQuaternion(Imu_t *imu,
                                    float yaw_raw)
{
    float horizontal;
    float roll;
    float pitch_standard;

    if (AccelMagnitudeValid(imu) == 0U)
    {
        return 0U;
    }

    horizontal = sqrtf(imu->accel[1] * imu->accel[1]
                       + imu->accel[2] * imu->accel[2]);
    roll = atan2f(imu->accel[1], imu->accel[2]);
    pitch_standard = -atan2f(imu->accel[0], horizontal);
    QuaternionFromEuler(roll,
                        pitch_standard,
                        yaw_raw,
                        imu->quaternion);
    if (NormalizeQuaternion(imu->quaternion) == 0U)
    {
        return 0U;
    }

    imu->last_yaw_raw = yaw_raw;
    return 1U;
}

/**
 * @brief 根据陀螺仪传播四元数
 *
 * gyro_x/y/z是机体坐标系中的右手角速度。重力修正只改变本拍用于
 * 姿态传播的角速度，不改变对外提供的实测角速度。
 */
static uint8_t UpdateQuaternion(Imu_t *imu,
                                float gyro_x,
                                float gyro_y,
                                float gyro_z,
                                float dt_s)
{
    float q0 = imu->quaternion[0];
    float q1 = imu->quaternion[1];
    float q2 = imu->quaternion[2];
    float q3 = imu->quaternion[3];
    float half_dt = 0.5f * dt_s;

    imu->quaternion[0] =
        q0 + (-q1 * gyro_x - q2 * gyro_y - q3 * gyro_z) * half_dt;
    imu->quaternion[1] =
        q1 + ( q0 * gyro_x + q2 * gyro_z - q3 * gyro_y) * half_dt;
    imu->quaternion[2] =
        q2 + ( q0 * gyro_y - q1 * gyro_z + q3 * gyro_x) * half_dt;
    imu->quaternion[3] =
        q3 + ( q0 * gyro_z + q1 * gyro_y - q2 * gyro_x) * half_dt;

    return NormalizeQuaternion(imu->quaternion);
}

static void UpdateEulerAndRates(Imu_t *imu)
{
    float q0 = imu->quaternion[0];
    float q1 = imu->quaternion[1];
    float q2 = imu->quaternion[2];
    float q3 = imu->quaternion[3];
    float sin_pitch;
    float pitch_standard;
    float yaw_raw;
    float yaw_delta;
    float sin_roll;
    float cos_roll;
    float sin_pitch_standard;
    float cos_pitch_standard;
    float shared_rate;
    float yaw_rate_raw;
    float alpha;

    imu->roll =
        atan2f(2.0f * (q0 * q1 + q2 * q3),
               1.0f - 2.0f * (q1 * q1 + q2 * q2));
    sin_pitch = Clamp(2.0f * (q0 * q2 - q3 * q1), -1.0f, 1.0f);
    pitch_standard = asinf(sin_pitch);
    imu->pitch = -pitch_standard;
    yaw_raw =
        atan2f(2.0f * (q0 * q3 + q1 * q2),
               1.0f - 2.0f * (q2 * q2 + q3 * q3));

    yaw_delta = WrapPi(yaw_raw - imu->last_yaw_raw);
    imu->last_yaw_raw = yaw_raw;
    imu->yaw = WrapPi(imu->yaw + yaw_delta);
    imu->yaw_total += yaw_delta;

    /*
     * 陀螺仪输出的p/q/r是机体角速度，不能在复合转动中直接当作
     * Roll/Pitch/Yaw欧拉角速度。下式完成Z-Y-X欧拉角速度变换。
     */
    sin_roll = sinf(imu->roll);
    cos_roll = cosf(imu->roll);
    sin_pitch_standard = sinf(pitch_standard);
    cos_pitch_standard = cosf(pitch_standard);
    if (cos_pitch_standard < COS_MIN)
    {
        cos_pitch_standard = COS_MIN;
    }

    shared_rate = imu->gyro[1] * sin_roll
                  + imu->gyro[2] * cos_roll;
    imu->roll_rate =
        imu->gyro[0]
        + (sin_pitch_standard / cos_pitch_standard) * shared_rate;
    imu->pitch_rate =
        -(imu->gyro[1] * cos_roll - imu->gyro[2] * sin_roll);
    yaw_rate_raw = shared_rate / cos_pitch_standard;

    imu->wz_raw = yaw_rate_raw;
    alpha = imu->param.wz_alpha;
    if ((alpha <= 0.0f) || (alpha > 1.0f))
    {
        alpha = 1.0f;
    }
    if (imu->update_count == 0U)
    {
        imu->wz = yaw_rate_raw;
    }
    else
    {
        imu->wz = alpha * yaw_rate_raw
                  + (1.0f - alpha) * imu->wz;
    }
    imu->yaw_rate = imu->wz;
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
    float inverse_accel_norm;
    float accel_x;
    float accel_y;
    float accel_z;
    float gravity_x;
    float gravity_y;
    float gravity_z;
    float gyro_x;
    float gyro_y;
    float gyro_z;
    float horizontal;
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
    imu->accel_norm =
        sqrtf(imu->accel[0] * imu->accel[0]
              + imu->accel[1] * imu->accel[1]
              + imu->accel[2] * imu->accel[2]);
    imu->gyro_norm =
        sqrtf(imu->gyro[0] * imu->gyro[0]
              + imu->gyro[1] * imu->gyro[1]
              + imu->gyro[2] * imu->gyro[2]);
    horizontal = sqrtf(imu->accel[1] * imu->accel[1]
                       + imu->accel[2] * imu->accel[2]);
    imu->pitch_accel = atan2f(imu->accel[0], horizontal);
    imu->roll_accel = atan2f(imu->accel[1], imu->accel[2]);

    if (imu->ready == 0U)
    {
        if (InitializeQuaternion(imu, 0.0f) == 0U)
        {
            imu->accel_correction_active = 0U;
            imu->accel_reject_count++;
            return;
        }
        imu->ready = 1U;
        UpdateEulerAndRates(imu);
        imu->update_count++;
        return;
    }

    gyro_x = imu->gyro[0];
    gyro_y = imu->gyro[1];
    gyro_z = imu->gyro[2];
    imu->accel_correction_active = 0U;
    imu->correction_error[0] = 0.0f;
    imu->correction_error[1] = 0.0f;
    imu->correction_error[2] = 0.0f;

    if ((AccelMagnitudeValid(imu) != 0U)
        && (imu->gyro_norm <= imu->param.correction_gyro_max)
        && (imu->param.correction_kp > 0.0f))
    {
        inverse_accel_norm = 1.0f / imu->accel_norm;
        accel_x = imu->accel[0] * inverse_accel_norm;
        accel_y = imu->accel[1] * inverse_accel_norm;
        accel_z = imu->accel[2] * inverse_accel_norm;

        /* 预测的世界+Z重力方向用机体坐标表示。 */
        gravity_x =
            2.0f * (imu->quaternion[1] * imu->quaternion[3]
                    - imu->quaternion[0] * imu->quaternion[2]);
        gravity_y =
            2.0f * (imu->quaternion[2] * imu->quaternion[3]
                    + imu->quaternion[0] * imu->quaternion[1]);
        gravity_z =
            imu->quaternion[0] * imu->quaternion[0]
            - imu->quaternion[1] * imu->quaternion[1]
            - imu->quaternion[2] * imu->quaternion[2]
            + imu->quaternion[3] * imu->quaternion[3];

        /* 实测重力方向与预测方向的叉积给出小角度修正轴。 */
        imu->correction_error[0] =
            accel_y * gravity_z - accel_z * gravity_y;
        imu->correction_error[1] =
            accel_z * gravity_x - accel_x * gravity_z;
        imu->correction_error[2] =
            accel_x * gravity_y - accel_y * gravity_x;

        gyro_x += imu->param.correction_kp * imu->correction_error[0];
        gyro_y += imu->param.correction_kp * imu->correction_error[1];
        gyro_z += imu->param.correction_kp * imu->correction_error[2];
        imu->accel_correction_active = 1U;
    }
    else
    {
        imu->accel_reject_count++;
    }

    if (UpdateQuaternion(imu, gyro_x, gyro_y, gyro_z, dt_s) == 0U)
    {
        imu->attitude_reset_count++;
        if (InitializeQuaternion(imu, imu->last_yaw_raw) == 0U)
        {
            imu->ready = 0U;
            return;
        }
    }

    UpdateEulerAndRates(imu);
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

