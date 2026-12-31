#ifndef OMNI_APPLICATIONS_CHASSIS_IMU_H
#define OMNI_APPLICATIONS_CHASSIS_IMU_H

#include "omni/algorithms/imu.h"
#include "stm32f4xx_hal.h"

#include <stdint.h>

/**
 * @brief IMU零偏所处阶段
 *
 * 温控在所有正常阶段持续运行。该状态只描述当前零偏的可用程度，方便应用层
 * 判断能否使用角速度，以及当前数据是否已经经过热机静止校验。
 */

/*
没有可用零偏
CALIBRATING                          
    ↓ 快速静止校准完成
FAST_READY
    ↓ 温度稳定且再次静止校验完成
VERIFIED
*/
/*
有可用已保存零偏
读取保存零偏
    ↓
直接进入 FAST_READY
    ↓
后台继续加热
    ↓
温度稳定后重新校验
    ↓
进入 VERIFIED*/
typedef enum
{
    CHASSIS_IMU_CALIBRATING = 0, /* 没有保存零偏，正在进行快速静止校准 */
    CHASSIS_IMU_FAST_READY,      /* 已有可用零偏，热机静止校验尚未完成 */
    CHASSIS_IMU_VERIFIED,        /* 已在稳定温度下完成静止校验 */
    CHASSIS_IMU_ERROR            /* IMU、PWM或温度异常，加热已经关闭 */
} ChassisImuMode_t;

/** 当前运行零偏的来源。 */
typedef enum
{
    CHASSIS_IMU_BIAS_NONE = 0, /* 尚无可用零偏 */
    CHASSIS_IMU_BIAS_SAVED,    /* 来自config.h中的赛前保存值 */
    CHASSIS_IMU_BIAS_QUICK,    /* 来自本次上电后的快速静止校准 */
    CHASSIS_IMU_BIAS_VERIFIED  /* 来自稳定温度下的静止校验 */ //零偏替换发生在车体连续静止约2秒之后，因此切换时原始角速度接近零，通常不会造成明显控制冲击
} ChassisImuBiasSource_t;

/** IMU管理错误类型，便于在Watch中直接定位失败来源。 */
typedef enum
{
    CHASSIS_IMU_ERROR_NONE = 0,
    CHASSIS_IMU_ERROR_SENSOR,
    CHASSIS_IMU_ERROR_PWM,
    CHASSIS_IMU_ERROR_OVERTEMP
} ChassisImuError_t;

/**
 * @brief 底盘IMU零偏状态
 *
 * 温度与加热状态由BMI088_Data_t统一保存。这里保留零偏校准过程以及提供给
 * 姿态算法的修正角速度。gyro_bias和gyro_corrected采用BMI088自身的
 * X、Y、Z轴顺序，单位均为rad/s。
 */
typedef struct
{
    ChassisImuMode_t mode;
    ChassisImuError_t error;
    ChassisImuBiasSource_t bias_source;

    float gyro_bias[3];           /* 当前实际使用的三轴陀螺仪零偏 */
    float gyro_corrected[3];      /* 原始角速度减去gyro_bias后的结果 */
    float bias_sum[3];            /* 当前一轮静止采样的三轴累加和 */
    float bias_temp;              /* 当前零偏对应的芯片温度，单位℃ */
    float accel_norm;             /* 三轴加速度模长，用于观察静止判定 */

    uint16_t quick_count;          /* 快速校准已经连续采集的样本数 */
    uint16_t verify_count;         /* 热机校验已经连续采集的样本数 */
    uint16_t cali_reset_count;     /* 运动导致本轮静止采样清零的次数 */
    uint8_t bias_valid;            /* 当前gyro_bias可用时为1 */
    uint8_t stationary;            /* 当前六轴数据满足静止条件时为1 */
} ChassisImuState_t;

/**
 * @brief 初始化加热PWM、BMI088、温控PI和陀螺仪零偏
 * @return HAL_OK表示IMU链初始化完成；失败原因保存在状态对象中
 */
HAL_StatusTypeDef ChassisImu_Init(SPI_HandleTypeDef *hspi,
                                  TIM_HandleTypeDef *htim,
                                  uint32_t now_ms);

/** 500 Hz读取与校准BMI088，并按100 Hz更新温控。 */
void ChassisImu_Update(uint32_t now_ms);

/** 获取静止判断与零偏校准状态的只读指针。 */
const ChassisImuState_t *ChassisImu_GetState(void);

/** 获取车体坐标角速度与相对Yaw的只读指针。 */
const Imu_t *ChassisImu_GetAttitude(void);

#endif
