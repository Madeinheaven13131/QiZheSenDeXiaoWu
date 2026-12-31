#ifndef OMNI_ALGORITHMS_IMU_H
#define OMNI_ALGORITHMS_IMU_H

#include <stdint.h>

#define IMU_AXIS_NUM  (3U)

/**
 * @brief IMU坐标映射和角速度滤波参数
 *
 * axis[]依次指定目标X、Y、Z轴对应的传感器轴号，0、1、2分别表示
 * BMI088的X、Y、Z轴。dir[]用于修正各轴正方向，通常填写1.0f或-1.0f。
 */
typedef struct
{
    uint8_t axis[IMU_AXIS_NUM]; /**< 目标三轴分别使用的传感器轴号。 */
    float dir[IMU_AXIS_NUM];    /**< 目标三轴方向系数，通常为正负1。 */
    float wz_alpha;             /**< Z轴低通中新数据权重，1.0表示不滤波。 */
} ImuParam_t;

/**
 * @brief 完成目标坐标映射后的IMU计算结果
 *
 * gyro和accel已经完成轴交换与方向修正。yaw是限制在-π～π范围内的相对
 * 航向角，适合角度误差计算；yaw_total连续累加，适合观察总共旋转的圈数。
 */
typedef struct
{
    ImuParam_t param;

    float gyro[IMU_AXIS_NUM]; /**< 目标坐标三轴角速度，单位rad/s。 */
    float accel[IMU_AXIS_NUM];/**< 目标坐标三轴加速度，单位m/s^2。 */
    float wz_raw;             /**< 映射后、滤波前的Z轴角速度。 */
    float wz;                 /**< 一阶低通后的Z轴角速度。 */
    float yaw;                /**< [-pi, pi]范围内的相对Yaw，单位rad。 */
    float yaw_total;          /**< 不回绕的累计Yaw，单位rad。 */
    float dt;                 /**< 最近一次计算使用的周期，单位s。 */

    uint8_t ready;         /**< 至少取得过一组有效数据后为1。 */
    uint32_t update_count; /**< 姿态数据累计更新次数。 */
} Imu_t;

/** 使用调用者提供的静态对象初始化IMU计算，不申请动态内存。 */
void Imu_Init(Imu_t *imu,
              const ImuParam_t *param);

/**
 * @brief 更新坐标映射、Z轴角速度滤波和Yaw积分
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

