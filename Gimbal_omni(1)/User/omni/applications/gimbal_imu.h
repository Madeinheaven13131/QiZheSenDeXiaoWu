#ifndef OMNI_APPLICATIONS_GIMBAL_IMU_H
#define OMNI_APPLICATIONS_GIMBAL_IMU_H

#include "omni/algorithms/imu.h"
#include "stm32f4xx_hal.h"

#include <stdint.h>

/**
 * @brief 云台IMU零偏校准状态
 *
 * 上电先完成快速零偏并进入FAST_READY。温控稳定后再次连续采样，校验完成
 * 进入VERIFIED。任一驱动故障进入ERROR，姿态ready同步清零。
 */
typedef enum
{
    GIMBAL_IMU_CALIBRATING = 0, /**< 正在采集上电快速零偏。 */
    GIMBAL_IMU_FAST_READY,      /**< 快速零偏有效，姿态可以更新。 */
    GIMBAL_IMU_VERIFIED,        /**< 热机后的连续静止校验已经完成。 */
    GIMBAL_IMU_ERROR            /**< 传感器、PWM或温度故障。 */
} GimbalImuMode_t;

/** @brief 当前使用的陀螺仪零偏来源。 */
typedef enum
{
    GIMBAL_IMU_BIAS_NONE = 0, /**< 尚未取得有效零偏。 */
    GIMBAL_IMU_BIAS_SAVED,    /**< 使用config.h中的已保存零偏。 */
    GIMBAL_IMU_BIAS_QUICK,    /**< 使用本次上电快速采样零偏。 */
    GIMBAL_IMU_BIAS_VERIFIED  /**< 使用温控稳定后的校验零偏。 */
} GimbalImuBiasSource_t;

/** @brief 应用层归一化后的IMU故障类型。 */
typedef enum
{
    GIMBAL_IMU_ERROR_NONE = 0, /**< 当前无故障。 */
    GIMBAL_IMU_ERROR_SENSOR,   /**< SPI、芯片ID或寄存器配置故障。 */
    GIMBAL_IMU_ERROR_PWM,      /**< 加热PWM启动失败。 */
    GIMBAL_IMU_ERROR_OVERTEMP  /**< 芯片温度达到保护阈值。 */
} GimbalImuError_t;

/**
 * @brief BMI088温控之外的零偏管理状态
 *
 * gyro_bias、gyro_corrected和bias_sum均保持传感器原始X/Y/Z轴顺序，单位
 * 为rad/s。坐标映射在Imu_Update中统一完成。
 */
typedef struct
{
    GimbalImuMode_t mode;              /**< 当前校准状态。 */
    GimbalImuError_t error;            /**< 最近一次应用层故障。 */
    GimbalImuBiasSource_t bias_source; /**< 当前零偏来源。 */

    float gyro_bias[3];        /**< 三轴陀螺仪零偏，单位rad/s。 */
    float gyro_corrected[3];   /**< 原始角速度减去零偏，单位rad/s。 */
    float bias_sum[3];         /**< 当前连续校准窗口的三轴累加值。 */
    float bias_temp;           /**< 取得当前零偏时的温度，单位摄氏度。 */
    float accel_norm;          /**< 当前加速度模长，单位m/s^2。 */

    uint16_t quick_count;      /**< 快速零偏连续有效样本数。 */
    uint16_t verify_count;     /**< 热机校验连续有效样本数。 */
    uint16_t cali_reset_count; /**< 运动造成校准窗口重置的累计次数。 */
    uint8_t bias_valid;        /**< gyro_bias可用于姿态更新时为1。 */
    uint8_t stationary;        /**< 当前样本满足静止判据时为1。 */
} GimbalImuState_t;

/**
 * @brief 云台坐标下的姿态与角速度
 *
 * Yaw以上电快速零偏完成时的方向为零点。三轴陀螺仪共同传播四元数，
 * 加速度计在低动态时提供重力方向修正。当前没有磁力计，因此Yaw长期
 * 漂移由现有热机零偏控制，并留待实机评估。
 */
typedef struct
{
    float gyro[IMU_AXIS_NUM];  /**< 云台X/Y/Z角速度，单位rad/s。 */
    float accel[IMU_AXIS_NUM]; /**< 云台X/Y/Z加速度，单位m/s^2。 */
    float quaternion[4];       /**< 机体到世界的四元数，w/x/y/z顺序。 */

    float yaw;          /**< 回绕至[-pi, pi]的相对Yaw，单位rad。 */
    float yaw_total;    /**< 不回绕的累计Yaw，单位rad。 */
    float yaw_rate;     /**< 滤波后的Yaw角速度，单位rad/s。 */
    float pitch;        /**< 四元数解算的Pitch，抬头为正，单位rad。 */
    float pitch_rate;   /**< Pitch角速度，抬头为正，单位rad/s。 */
    float pitch_accel;  /**< 由重力方向计算的Pitch，单位rad。 */
    float roll;         /**< 四元数解算的Roll，单位rad。 */
    float roll_rate;    /**< Roll角速度，单位rad/s。 */
    float roll_accel;   /**< 由重力方向计算的Roll，单位rad。 */
    float accel_norm;   /**< 加速度模长，单位m/s^2。 */
    float gyro_norm;    /**< 角速度模长，单位rad/s。 */
    float dt;           /**< 最近一次姿态更新使用的周期，单位s。 */

    uint8_t ready;                   /**< 有效零偏建立且姿态已初始化时为1。 */
    uint8_t accel_correction_active; /**< 本拍正在使用重力方向修正时为1。 */
    uint32_t update_count;           /**< 姿态累计更新次数。 */
    uint32_t accel_reject_count;     /**< 高动态或模长异常时跳过重力修正次数。 */
    uint32_t attitude_reset_count;   /**< 四元数异常后重建姿态次数。 */
} GimbalAttitude_t;

/**
 * @brief 初始化坐标映射、BMI088和零偏状态机
 * @param hspi SPI1句柄
 * @param htim TIM10加热PWM句柄
 * @param now_ms 当前系统时间，单位ms
 */
HAL_StatusTypeDef GimbalImu_Init(SPI_HandleTypeDef *hspi,
                                 TIM_HandleTypeDef *htim,
                                 uint32_t now_ms);

/** @brief 读取BMI088并依次更新零偏、坐标映射和云台姿态。 */
void GimbalImu_Update(uint32_t now_ms);

/** @brief 获取只读的零偏管理状态。 */
const GimbalImuState_t *GimbalImu_GetState(void);

/** @brief 获取只读的云台姿态结果。 */
const GimbalAttitude_t *GimbalImu_GetAttitude(void);

#endif
