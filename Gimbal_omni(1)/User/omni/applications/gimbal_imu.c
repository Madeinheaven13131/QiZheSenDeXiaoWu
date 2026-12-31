#include "omni/applications/gimbal_imu.h"

#include "omni/config.h"
#include "omni/drivers/bmi088.h"

#include <math.h>
#include <string.h>

/*
 * 本模块把BMI088物理量整理为云台控制可直接使用的反馈。处理顺序固定为：
 * 驱动读取 -> 静止判断与零偏管理 -> 坐标映射 -> 姿态更新。全部状态由
 * 500 Hz控制任务单线程更新，CAN中断和其他模块只通过只读指针观察结果。
 */
static GimbalImuState_t imu_state;
static GimbalAttitude_t attitude;
static Imu_t base_imu;

static float Abs(float value)
{
    return (value >= 0.0f) ? value : -value;
}

static void SetError(GimbalImuError_t error)
{
    /* 故障后冻结姿态更新，并撤销ready，防止控制层继续使用旧姿态。 */
    attitude.ready = 0U;
    imu_state.mode = GIMBAL_IMU_ERROR;
    imu_state.error = error;
    imu_state.stationary = 0U;
}

static GimbalImuError_t DriverError(BMI088_Error_t error)
{
    /* 应用层保留影响安全处理的故障类别，其余驱动错误统一归为传感器故障。 */
    if (error == BMI088_ERROR_PWM)
    {
        return GIMBAL_IMU_ERROR_PWM;
    }
    if (error == BMI088_ERROR_OVERTEMP)
    {
        return GIMBAL_IMU_ERROR_OVERTEMP;
    }
    return GIMBAL_IMU_ERROR_SENSOR;
}

static void ClearBiasSum(void)
{
    imu_state.bias_sum[0] = 0.0f;
    imu_state.bias_sum[1] = 0.0f;
    imu_state.bias_sum[2] = 0.0f;
}

static uint8_t IsStationary(const BMI088_Data_t *imu)
{
    float ax = imu->accel[0];
    float ay = imu->accel[1];
    float az = imu->accel[2];

    /* 静止时加速度模长应接近重力加速度。该条件可排除平移冲击。 */
    imu_state.accel_norm = sqrtf(ax * ax + ay * ay + az * az);
    if ((imu_state.accel_norm < IMU_STILL_ACC_MIN)
        || (imu_state.accel_norm > IMU_STILL_ACC_MAX))
    {
        return 0U;
    }

    /* 三个陀螺仪轴都低于阈值，才接受本拍作为零偏样本。 */
    if ((Abs(imu->gyro[0]) > IMU_STILL_GYRO)
        || (Abs(imu->gyro[1]) > IMU_STILL_GYRO)
        || (Abs(imu->gyro[2]) > IMU_STILL_GYRO))
    {
        return 0U;
    }
    return 1U;
}

static void AddBiasSample(const BMI088_Data_t *imu)
{
    imu_state.bias_sum[0] += imu->gyro[0];
    imu_state.bias_sum[1] += imu->gyro[1];
    imu_state.bias_sum[2] += imu->gyro[2];
}

static void ResetQuickCali(void)
{
    /* 连续静止条件被打断后，从新的完整采样窗口重新开始。 */
    if (imu_state.quick_count > 0U)
    {
        imu_state.cali_reset_count++;
    }
    imu_state.quick_count = 0U;
    ClearBiasSum();
}

static void ResetVerify(void)
{
    if (imu_state.verify_count > 0U)
    {
        imu_state.cali_reset_count++;
    }
    imu_state.verify_count = 0U;
    ClearBiasSum();
}

static void LoadSavedBias(void)
{
    /* 保存值有效时可立即进入姿态更新，热机后仍会执行二次校验。 */
    if (IMU_BIAS_VALID != 0U)
    {
        imu_state.gyro_bias[0] = IMU_BIAS_X;
        imu_state.gyro_bias[1] = IMU_BIAS_Y;
        imu_state.gyro_bias[2] = IMU_BIAS_Z;
        imu_state.bias_temp = IMU_BIAS_TEMP;
        imu_state.bias_valid = 1U;
        imu_state.bias_source = GIMBAL_IMU_BIAS_SAVED;
        imu_state.mode = GIMBAL_IMU_FAST_READY;
    }
    else
    {
        imu_state.bias_valid = 0U;
        imu_state.bias_source = GIMBAL_IMU_BIAS_NONE;
        imu_state.mode = GIMBAL_IMU_CALIBRATING;
    }
}

static void UpdateBias(const BMI088_Data_t *imu)
{
    float sample_count;

    imu_state.stationary = IsStationary(imu);

    /* 阶段一：上电连续静止采样，尽快建立可用的初始零偏。 */
    if (imu_state.mode == GIMBAL_IMU_CALIBRATING)
    {
        if (imu_state.stationary == 0U)
        {
            ResetQuickCali();
            return;
        }

        AddBiasSample(imu);
        imu_state.quick_count++;
        if (imu_state.quick_count >= IMU_QUICK_SAMPLES)
        {
            sample_count = (float)imu_state.quick_count;
            imu_state.gyro_bias[0] = imu_state.bias_sum[0] / sample_count;
            imu_state.gyro_bias[1] = imu_state.bias_sum[1] / sample_count;
            imu_state.gyro_bias[2] = imu_state.bias_sum[2] / sample_count;
            imu_state.bias_temp = imu->temperature;
            imu_state.bias_valid = 1U;
            imu_state.bias_source = GIMBAL_IMU_BIAS_QUICK;
            imu_state.mode = GIMBAL_IMU_FAST_READY;
            ClearBiasSum();
        }
        return;
    }

    /* 阶段二只在温度连续稳定后进行，温度离开稳定带则放弃当前窗口。 */
    if (imu->temp_ready == 0U)
    {
        if (imu_state.mode == GIMBAL_IMU_VERIFIED)
        {
            imu_state.mode = GIMBAL_IMU_FAST_READY;
        }
        if (imu_state.verify_count > 0U)
        {
            imu_state.verify_count = 0U;
            ClearBiasSum();
        }
        return;
    }

    if (imu_state.mode != GIMBAL_IMU_FAST_READY)
    {
        return;
    }
    if (imu_state.stationary == 0U)
    {
        ResetVerify();
        return;
    }

    /* 阶段二：热机且连续静止，使用更长窗口更新最终零偏。 */
    AddBiasSample(imu);
    imu_state.verify_count++;
    if (imu_state.verify_count >= IMU_VERIFY_SAMPLES)
    {
        sample_count = (float)imu_state.verify_count;
        imu_state.gyro_bias[0] = imu_state.bias_sum[0] / sample_count;
        imu_state.gyro_bias[1] = imu_state.bias_sum[1] / sample_count;
        imu_state.gyro_bias[2] = imu_state.bias_sum[2] / sample_count;
        imu_state.bias_temp = imu->temperature;
        imu_state.bias_valid = 1U;
        imu_state.bias_source = GIMBAL_IMU_BIAS_VERIFIED;
        imu_state.mode = GIMBAL_IMU_VERIFIED;
        ClearBiasSum();
    }
}

static void UpdateCorrectedGyro(const BMI088_Data_t *imu)
{
    uint8_t i;

    /* 零偏尚未建立时保留原始值，但调用方不会据此更新姿态。 */
    for (i = 0U; i < 3U; i++)
    {
        if (imu_state.bias_valid != 0U)
        {
            imu_state.gyro_corrected[i] =
                imu->gyro[i] - imu_state.gyro_bias[i];
        }
        else
        {
            imu_state.gyro_corrected[i] = imu->gyro[i];
        }
    }
}

static void UpdateAttitude(const BMI088_Data_t *imu)
{
    uint8_t i;

    /* 公共IMU层完成轴映射、四元数传播、重力修正和欧拉角解算。 */
    Imu_Update(&base_imu,
               imu_state.gyro_corrected,
               imu->accel,
               GIMBAL_CONTROL_DT);

    for (i = 0U; i < IMU_AXIS_NUM; i++)
    {
        attitude.gyro[i] = base_imu.gyro[i];
        attitude.accel[i] = base_imu.accel[i];
    }
    for (i = 0U; i < 4U; i++)
    {
        attitude.quaternion[i] = base_imu.quaternion[i];
    }

    attitude.dt = GIMBAL_CONTROL_DT;
    attitude.yaw = base_imu.yaw;
    attitude.yaw_total = base_imu.yaw_total;
    attitude.yaw_rate = base_imu.yaw_rate;
    attitude.pitch = base_imu.pitch;
    attitude.pitch_rate = base_imu.pitch_rate;
    attitude.pitch_accel = base_imu.pitch_accel;
    attitude.roll = base_imu.roll;
    attitude.roll_rate = base_imu.roll_rate;
    attitude.roll_accel = base_imu.roll_accel;
    attitude.accel_norm = base_imu.accel_norm;
    attitude.gyro_norm = base_imu.gyro_norm;
    attitude.ready = base_imu.ready;
    attitude.accel_correction_active =
        base_imu.accel_correction_active;
    attitude.update_count = base_imu.update_count;
    attitude.accel_reject_count = base_imu.accel_reject_count;
    attitude.attitude_reset_count = base_imu.attitude_reset_count;
}

HAL_StatusTypeDef GimbalImu_Init(SPI_HandleTypeDef *hspi,
                                 TIM_HandleTypeDef *htim,
                                 uint32_t now_ms)
{
    BMI088_Error_t driver_error;
    ImuParam_t param;

    memset(&imu_state, 0, sizeof(imu_state));
    memset(&attitude, 0, sizeof(attitude));
    imu_state.mode = GIMBAL_IMU_CALIBRATING;

    /* 轴序和方向全部取自config.h，机械安装确认后只需修改集中参数。 */
    param.axis[0] = IMU_AXIS_X;
    param.axis[1] = IMU_AXIS_Y;
    param.axis[2] = IMU_AXIS_Z;
    param.dir[0] = IMU_DIR_X;
    param.dir[1] = IMU_DIR_Y;
    param.dir[2] = IMU_DIR_Z;
    param.wz_alpha = IMU_WZ_ALPHA;
    param.correction_kp = IMU_AHRS_CORRECTION_KP;
    param.accel_min = IMU_AHRS_ACCEL_MIN;
    param.accel_max = IMU_AHRS_ACCEL_MAX;
    param.correction_gyro_max = IMU_AHRS_GYRO_MAX;
    Imu_Init(&base_imu, &param);

    driver_error = BMI088_Init(hspi, htim, now_ms);
    if (driver_error != BMI088_ERROR_NONE)
    {
        SetError(DriverError(driver_error));
        return HAL_ERROR;
    }

    LoadSavedBias();
    UpdateCorrectedGyro(BMI088_GetData());
    return HAL_OK;
}

void GimbalImu_Update(uint32_t now_ms)
{
    BMI088_Error_t driver_error;
    const BMI088_Data_t *imu;

    /* ERROR为锁存状态。本阶段通过重新上电或重新初始化恢复。 */
    if (imu_state.mode == GIMBAL_IMU_ERROR)
    {
        return;
    }

    driver_error = BMI088_Update(now_ms);
    if (driver_error != BMI088_ERROR_NONE)
    {
        SetError(DriverError(driver_error));
        return;
    }

    imu = BMI088_GetData();
    UpdateBias(imu);
    UpdateCorrectedGyro(imu);
    if (imu_state.bias_valid != 0U)
    {
        UpdateAttitude(imu);
    }
}

const GimbalImuState_t *GimbalImu_GetState(void)
{
    return &imu_state;
}

const GimbalAttitude_t *GimbalImu_GetAttitude(void)
{
    return &attitude;
}
