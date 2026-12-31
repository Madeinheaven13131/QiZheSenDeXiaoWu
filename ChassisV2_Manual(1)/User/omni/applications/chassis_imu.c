#include "omni/applications/chassis_imu.h"

#include "omni/config.h"
#include "omni/drivers/bmi088.h"

#include <math.h>
#include <string.h>

static ChassisImuState_t imu_state;
static Imu_t imu_att;

static float Abs(float value)
{
    return (value >= 0.0f) ? value : -value;
}

static void SetError(ChassisImuError_t error)
{
    imu_att.ready = 0U;
    imu_state.mode = CHASSIS_IMU_ERROR;
    imu_state.error = error;
    imu_state.stationary = 0U;
}

/** 将BMI088驱动错误归类为应用层状态。详细原因仍可通过debug.imu查看。 */
static ChassisImuError_t DriverError(BMI088_Error_t error)
{
    if (error == BMI088_ERROR_PWM)
    {
        return CHASSIS_IMU_ERROR_PWM;
    }
    if (error == BMI088_ERROR_OVERTEMP)
    {
        return CHASSIS_IMU_ERROR_OVERTEMP;
    }
    return CHASSIS_IMU_ERROR_SENSOR;
}

static void ClearBiasSum(void)
{
    imu_state.bias_sum[0] = 0.0f;
    imu_state.bias_sum[1] = 0.0f;
    imu_state.bias_sum[2] = 0.0f;
}

/**
 * 加速度模长接近重力加速度，并且三轴角速度都很小时，当前样本视为静止。
 * 加速度条件可以排除明显的直线加减速，角速度条件可以排除车体转动。
 * 判定结果同时保存在状态对象中，便于在Watch里结合原始六轴数据调阈值。
 */
static uint8_t IsStationary(const BMI088_Data_t *imu)
{
    float ax = imu->accel[0];
    float ay = imu->accel[1];
    float az = imu->accel[2];

    imu_state.accel_norm = sqrtf(ax * ax + ay * ay + az * az);

    if ((imu_state.accel_norm < IMU_STILL_ACC_MIN)
        || (imu_state.accel_norm > IMU_STILL_ACC_MAX))
    {
        return 0U;
    }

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

/**
 * config.h中的值来自赛前可靠标定。有效标志为1时，上电后直接使用这组零偏，
 * mode立即进入FAST_READY。温控仍在后台工作，热机稳定后会再次静止采样校验。
 * 有效标志为0时，先保持CALIBRATING，等待0.5秒左右的连续静止数据。
 */
static void LoadSavedBias(void)
{
    if (IMU_BIAS_VALID != 0U)
    {
        imu_state.gyro_bias[0] = IMU_BIAS_X;
        imu_state.gyro_bias[1] = IMU_BIAS_Y;
        imu_state.gyro_bias[2] = IMU_BIAS_Z;
        imu_state.bias_temp = IMU_BIAS_TEMP;
        imu_state.bias_valid = 1U;
        imu_state.bias_source = CHASSIS_IMU_BIAS_SAVED;
        imu_state.mode = CHASSIS_IMU_FAST_READY;
    }
    else
    {
        imu_state.bias_valid = 0U;
        imu_state.bias_source = CHASSIS_IMU_BIAS_NONE;
        imu_state.mode = CHASSIS_IMU_CALIBRATING;
    }
}

/**
 * 没有保存值时先做快速校准。该零偏可以尽快提供基础角速度；温度稳定后，
 * 再用更长的连续静止数据直接替换运行零偏。替换发生在车体静止期间，因此
 * 不会在运动控制过程中产生突然的角速度修正跳变。
 */
static void UpdateBias(const BMI088_Data_t *imu)
{
    float sample_count;

    imu_state.stationary = IsStationary(imu);

    if (imu_state.mode == CHASSIS_IMU_CALIBRATING)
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
            imu_state.bias_source = CHASSIS_IMU_BIAS_QUICK;
            imu_state.mode = CHASSIS_IMU_FAST_READY;
            ClearBiasSum();
        }
        return;
    }

    if (imu->temp_ready == 0U)
    {
        if (imu_state.mode == CHASSIS_IMU_VERIFIED)
        {
            imu_state.mode = CHASSIS_IMU_FAST_READY;
        }

        /* 温度条件中断后，下一次热机校验从一组完整的新样本开始。 */
        if (imu_state.verify_count > 0U)
        {
            imu_state.verify_count = 0U;
            ClearBiasSum();
        }
        return;
    }

    if (imu_state.mode != CHASSIS_IMU_FAST_READY)
    {
        return;
    }

    if (imu_state.stationary == 0U)
    {
        ResetVerify();
        return;
    }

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
        imu_state.bias_source = CHASSIS_IMU_BIAS_VERIFIED;
        imu_state.mode = CHASSIS_IMU_VERIFIED;
        ClearBiasSum();
    }
}

static void UpdateCorrectedGyro(const BMI088_Data_t *imu)
{
    uint8_t i;

    for (i = 0U; i < 3U; i++)
    {
        if (imu_state.bias_valid != 0U)
        {
            imu_state.gyro_corrected[i] =
                imu->gyro[i] - imu_state.gyro_bias[i];
        }
        else
        {
            /* 校准完成前保留原始角速度，便于观察数据且不伪装成已校准结果。 */
            imu_state.gyro_corrected[i] = imu->gyro[i];
        }
    }
}

HAL_StatusTypeDef ChassisImu_Init(SPI_HandleTypeDef *hspi,
                                  TIM_HandleTypeDef *htim,
                                  uint32_t now_ms)
{
    BMI088_Error_t driver_error;
    ImuParam_t imu_param;

    memset(&imu_state, 0, sizeof(imu_state));
    imu_state.mode = CHASSIS_IMU_CALIBRATING;

    imu_param.axis[0] = IMU_AXIS_X;
    imu_param.axis[1] = IMU_AXIS_Y;
    imu_param.axis[2] = IMU_AXIS_Z;
    imu_param.dir[0] = IMU_DIR_X;
    imu_param.dir[1] = IMU_DIR_Y;
    imu_param.dir[2] = IMU_DIR_Z;
    imu_param.wz_alpha = IMU_WZ_ALPHA;
    Imu_Init(&imu_att, &imu_param);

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

void ChassisImu_Update(uint32_t now_ms)
{
    BMI088_Error_t driver_error;
    const BMI088_Data_t *imu;

    if (imu_state.mode == CHASSIS_IMU_ERROR)
    {
        return;
    }

    /* 驱动在读取六轴与温度后自行更新加热PWM，并在异常时关闭加热。 */
    driver_error = BMI088_Update(now_ms);
    if (driver_error != BMI088_ERROR_NONE)
    {
        SetError(DriverError(driver_error));
        return;
    }

    imu = BMI088_GetData();
    UpdateBias(imu);
    UpdateCorrectedGyro(imu);

    /* 零偏可用后才开始积分，使Yaw零点建立在有效角速度数据上。 */
    if (imu_state.bias_valid != 0U)
    {
        Imu_Update(&imu_att,
                   imu_state.gyro_corrected,
                   imu->accel,
                   CTRL_DT);
    }
}

const ChassisImuState_t *ChassisImu_GetState(void)
{
    return &imu_state;
}

const Imu_t *ChassisImu_GetAttitude(void)
{
    return &imu_att;
}
