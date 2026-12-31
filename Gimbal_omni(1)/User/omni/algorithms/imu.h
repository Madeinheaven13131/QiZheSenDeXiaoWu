#ifndef OMNI_ALGORITHMS_IMU_H
#define OMNI_ALGORITHMS_IMU_H

#include <stdint.h>

#define IMU_AXIS_NUM  (3U)

/**
 * @brief IMU坐标映射和四元数姿态修正参数
 *
 * axis[]依次指定目标X、Y、Z轴对应的传感器轴号，0、1、2分别表示
 * BMI088的X、Y、Z轴。dir[]用于修正各轴正方向，通常填写1.0f或-1.0f。
 * correction_kp决定低动态时重力方向修正的收敛速度。加速度模长或
 * 角速度超出设定范围时，本拍只使用陀螺仪传播姿态。
 */
typedef struct
{
    uint8_t axis[IMU_AXIS_NUM]; /**< 目标三轴分别使用的传感器轴号。 */
    float dir[IMU_AXIS_NUM];    /**< 目标三轴方向系数，通常为正负1。 */
    float wz_alpha;             /**< Z轴低通中新数据权重，1.0表示不滤波。 */
    float correction_kp;        /**< 重力方向比例修正系数，单位1/s。 */
    float accel_min;            /**< 允许使用重力修正的最小加速度模长。 */
    float accel_max;            /**< 允许使用重力修正的最大加速度模长。 */
    float correction_gyro_max;  /**< 允许使用重力修正的最大角速度模长。 */
} ImuParam_t;

/**
 * @brief 完成目标坐标映射后的三维姿态结果
 *
 * quaternion表示机体坐标系到世界坐标系的旋转。Pitch统一为抬头正，
 * Yaw统一为从上向下看逆时针正。yaw限制在-π～π，yaw_total保留连续圈数。
 */
typedef struct
{
    ImuParam_t param;

    float gyro[IMU_AXIS_NUM]; /**< 目标坐标三轴角速度，单位rad/s。 */
    float accel[IMU_AXIS_NUM];/**< 目标坐标三轴加速度，单位m/s^2。 */
    float quaternion[4];      /**< 机体到世界的四元数，顺序为w、x、y、z。 */

    float roll;               /**< Roll角，单位rad。 */
    float pitch;              /**< Pitch角，抬头为正，单位rad。 */
    float yaw;                /**< [-pi, pi]范围内的相对Yaw，单位rad。 */
    float yaw_total;          /**< 不回绕的累计Yaw，单位rad。 */
    float roll_rate;          /**< Roll欧拉角速度，单位rad/s。 */
    float pitch_rate;         /**< Pitch欧拉角速度，抬头为正。 */
    float yaw_rate;           /**< 滤波后的Yaw欧拉角速度。 */
    float pitch_accel;        /**< 当前加速度重力角，抬头为正。 */
    float roll_accel;         /**< 当前加速度重力Roll角。 */

    float wz_raw;             /**< 滤波前的Yaw欧拉角速度。 */
    float wz;                 /**< 一阶低通后的Yaw欧拉角速度。 */
    float accel_norm;         /**< 映射后的加速度模长，单位m/s^2。 */
    float gyro_norm;          /**< 映射后的角速度模长，单位rad/s。 */
    float correction_error[IMU_AXIS_NUM]; /**< 重力观测的三轴方向误差。 */
    float last_yaw_raw;       /**< 上一拍四元数解算Yaw，用于跨边界计圈。 */
    float dt;                 /**< 最近一次计算使用的周期，单位s。 */

    uint8_t ready;                    /**< 四元数已由重力方向建立时为1。 */
    uint8_t accel_correction_active;  /**< 本拍使用了加速度重力修正时为1。 */
    uint32_t update_count;            /**< 姿态数据累计更新次数。 */
    uint32_t accel_reject_count;      /**< 动态条件不满足而跳过重力修正的次数。 */
    uint32_t attitude_reset_count;    /**< 四元数异常后重建姿态的次数。 */
} Imu_t;

/** 使用调用者提供的静态对象初始化IMU计算，不申请动态内存。 */
void Imu_Init(Imu_t *imu,
              const ImuParam_t *param);

/**
 * @brief 更新坐标映射、四元数姿态、欧拉角和角速度
 * @param sensor_gyro BMI088自身坐标系角速度，单位rad/s
 * @param sensor_accel BMI088自身坐标系加速度，单位m/s^2
 * @param dt_s 本次计算周期，单位s
 */
void Imu_Update(Imu_t *imu,
                const float sensor_gyro[IMU_AXIS_NUM],
                const float sensor_accel[IMU_AXIS_NUM],
                float dt_s);

/** 将当前方向重新定义为零度，同时清零累计Yaw。 */
void Imu_ResetYaw(Imu_t *imu);

#endif

