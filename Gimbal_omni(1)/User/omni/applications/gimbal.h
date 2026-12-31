#ifndef OMNI_APPLICATIONS_GIMBAL_H
#define OMNI_APPLICATIONS_GIMBAL_H

#include "omni/algorithms/pid.h"
#include "omni/drivers/motor_dji6020.h"

#include <stdint.h>

/** @brief 云台应用初始化结果。 */
typedef enum
{
    GIMBAL_INIT_NOT_STARTED = 0,
    GIMBAL_INIT_BUS_FAILED,
    GIMBAL_INIT_YAW_FAILED,
    GIMBAL_INIT_PITCH_FAILED,
    GIMBAL_INIT_CONNECT_FAILED,
    GIMBAL_INIT_SHOOTER_FAILED,
    GIMBAL_INIT_CAN_FAILED,
    GIMBAL_INIT_CAN2_FAILED,
    GIMBAL_INIT_READY,
    GIMBAL_INIT_IMU_FAILED,
    GIMBAL_INIT_REMOTE_FAILED,
    GIMBAL_INIT_VIDEO_REMOTE_FAILED
} GimbalInitState_t;

/**
 * @brief 单个云台轴的电机与IMU反馈。
 *
 * 电机角以config.h中的中心编码为零点。IMU角和角速度均遵循云台统一正方向，
 * 角度单位为rad，角速度单位为rad/s。
 */
typedef struct
{
    uint16_t center_ecd;
    int16_t ecd_delta;
    float direction;
    float motor_angle_rad;
    float motor_rate_rad_s;
    float imu_angle_rad;
    float imu_rate_rad_s;
    uint8_t motor_valid;
    uint8_t imu_valid;
    uint32_t update_count;
} GimbalAxisFeedback_t;

/** @brief 双轴统一反馈以及Pitch机械边界。 */
typedef struct
{
    GimbalAxisFeedback_t yaw;
    GimbalAxisFeedback_t pitch;
    float pitch_mechanical_min_rad;
    float pitch_mechanical_max_rad;
    float pitch_soft_min_rad;
    float pitch_soft_max_rad;
    float pitch_protect_min_rad;
    float pitch_protect_max_rad;
    uint8_t pitch_within_soft_limit;
    uint8_t mechanical_calibrated;
    uint8_t ready;
    uint32_t update_count;
} GimbalFeedback_t;

/** @brief 遥控闭环当前的停止原因。 */
typedef enum
{
    GIMBAL_STOP_REMOTE_DISABLED = 0,
    GIMBAL_STOP_NONE,
    GIMBAL_STOP_REMOTE_LOST,
    GIMBAL_STOP_FEEDBACK,
    GIMBAL_STOP_CAN
} GimbalStopReason_t;

/** @brief 单轴串级PID的目标、输出和可观察状态。 */
typedef struct
{
    Pid_t angle_pid;
    Pid_t rate_pid;
    float angle_target_rad;
    float mechanical_target_rad;
    float rate_feedforward_rad_s;
    float rate_target_rad_s;
    float current_pid_a;
    float feedforward_a;
    float current_command_a;
} GimbalAxisControl_t;

/**
 * @brief M11遥控串级闭环状态。
 *
 * 正式模式在使能沿将目标对齐当前反馈，再按CH1和CH2给出的目标变化速度
 * 积分。速度环调参模式下，对应遥控通道直接生成目标角速度并暂停该轴
 * 角度环；Pitch仍保留已标定的软件边界。
 */
typedef struct
{
    GimbalAxisControl_t yaw;
    GimbalAxisControl_t pitch;
    float yaw_imu_offset_rad;
    float pitch_imu_offset_rad;
    GimbalStopReason_t stop_reason;
    uint8_t active;
    uint8_t yaw_rate_tune_active;
    uint8_t pitch_rate_tune_active;
    uint8_t pitch_limit_active;
    int8_t pitch_limit_direction;
    uint32_t enable_count;
    uint32_t stop_count;
} GimbalControlState_t;

/** @brief 云台应用、调度和输出状态。 */
typedef struct
{
    GimbalInitState_t init_state;
    HAL_StatusTypeDef last_send_status;
    HAL_StatusTypeDef command_send_status;
    HAL_StatusTypeDef pose_send_status;
    uint8_t initialized;
    uint8_t can1_started;
    uint8_t can2_started;
    uint8_t mcu_connect_initialized;
    uint8_t vt03_initialized;
    uint8_t vision_initialized;
    uint8_t imu_initialized;
    uint8_t imu_ready;
    uint8_t mechanical_calibrated;
    uint8_t feedback_ready;
    uint8_t enabled;
    uint8_t output_active;
    uint8_t yaw_online;
    uint8_t pitch_online;
    uint32_t loop_count;
    uint32_t control_count;
    uint32_t missed_control_count;
    uint32_t last_control_ms;
    uint32_t control_time_us;
    uint32_t control_time_max_us;
} GimbalState_t;

HAL_StatusTypeDef Gimbal_Init(CAN_HandleTypeDef *motor_hcan,
                              CAN_HandleTypeDef *shooter_hcan,
                              SPI_HandleTypeDef *imu_hspi,
                              TIM_HandleTypeDef *heater_htim,
                              UART_HandleTypeDef *vofa_huart,
                              UART_HandleTypeDef *remote_huart,
                              UART_HandleTypeDef *vt03_huart);
void Gimbal_Task(void);
void Gimbal_RxEvent(UART_HandleTypeDef *huart, uint16_t size);
void Gimbal_UARTError(UART_HandleTypeDef *huart);

const GimbalState_t *Gimbal_GetState(void);
const DJI6020_Bus_t *Gimbal_GetMotorBus(void);
const DJI6020_t *Gimbal_GetYawMotor(void);
const DJI6020_t *Gimbal_GetPitchMotor(void);
const GimbalFeedback_t *Gimbal_GetFeedback(void);
const GimbalControlState_t *Gimbal_GetControlState(void);

#endif
