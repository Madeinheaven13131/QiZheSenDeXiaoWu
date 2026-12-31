#ifndef OMNI_DEBUG_H
#define OMNI_DEBUG_H

#include "omni/applications/gimbal.h"
#include "omni/applications/gimbal_cmd.h"
#include "omni/applications/gimbal_imu.h"
#include "omni/applications/gimbal_mode.h"
#include "omni/applications/shooter.h"
#include "omni/drivers/bmi088.h"
#include "omni/drivers/et07.h"
#include "omni/drivers/mcu_connect.h"
#include "omni/drivers/vt03.h"
#include "omni/drivers/vofa.h"
#include "omni/drivers/vision.h"
#include "omni/utils/bsp_can_tx_queue.h"

#include <stdint.h>

typedef struct
{
    uint8_t id;                    /**< 电机拨码ID。 */
    uint8_t online;                /**< 反馈未超过50 ms时为1。 */
    uint16_t ecd;                  /**< 单圈编码器值，范围0～8191。 */
    int16_t speed_raw;             /**< 反馈转速原始值，单位rpm。 */
    int16_t current_raw;           /**< 反馈电流原始值。 */
    uint8_t temperature_c;         /**< 电机温度，单位摄氏度。 */
    float angle_rad;               /**< 单圈角度，范围[0, 2pi)，单位rad。 */
    float total_angle_rad;         /**< 跨圈累计机械角，单位rad。 */
    float speed_rpm;               /**< 反馈转速，单位rpm。 */
    float current_a;               /**< 换算后的反馈电流，单位A。 */
    float current_command_a;       /**< 当前命令电流，M10.2应为0 A。 */
    uint32_t can_id;               /**< 反馈标准帧ID。 */
    uint32_t rx_count;             /**< 反馈累计接收帧数。 */
    uint32_t rx_interval_ms;       /**< 最近两帧反馈间隔，单位ms。 */
    uint32_t last_update_ms;       /**< 最近一次反馈时间，单位ms。 */
} DebugGimbalMotor_t;

/** 编译进当前云台固件的常用配置快照，仅供Watch核对。 */
typedef struct
{
    uint8_t referee_mode;                  /**< 0=TEST，1=MATCH。 */
    uint8_t referee_enforcement_enabled;   /**< 裁判数据是否参与实际控制。 */
    uint8_t shooter_referee_guard_enabled; /**< 发射裁判门控子开关。 */
    uint8_t mechanical_calibrated;         /**< Pitch机械标定是否启用。 */
    uint8_t input_source;                  /**< 0=ET07，1=图传键鼠。 */
    float remote_yaw_rate_rad_s;           /**< CH1满行程目标速度，rad/s。 */
    float remote_pitch_rate_rad_s;         /**< CH2满行程目标速度，rad/s。 */
    float video_mouse_yaw_scale;           /**< 鼠标X到Yaw角速度的比例。 */
    float video_mouse_pitch_scale;         /**< 鼠标Y到Pitch角速度的比例。 */
    float yaw_rate_max_rad_s;              /**< Yaw控制限速，rad/s。 */
    float pitch_rate_max_rad_s;            /**< Pitch控制限速，rad/s。 */
    float gimbal_current_max_a;            /**< 单轴命令电流上限，A。 */
    float pitch_limit_margin_rad;          /**< 目标软限位余量，rad。 */
    float pitch_protect_margin_rad;        /**< 输出保护余量，rad。 */
    float pitch_protect_hyst_rad;          /**< 输出保护回差，rad。 */
    float pitch_gravity_a;                 /**< Pitch重力补偿幅值，A。 */
    float friction_speed_rpm;              /**< 摩擦轮比赛目标转速，rpm。 */
    uint16_t continuous_rate_hz;           /**< 用户设置的连发频率，发/s。 */
    uint16_t continuous_interval_ms;       /**< 派生的连发间隔，ms。 */
    uint16_t reverse_rate_hz;              /**< 连续反拨频率，格/s。 */
    uint16_t reverse_interval_ms;          /**< 派生的连续反拨间隔，ms。 */
    float reverse_speed_max_rpm;           /**< 人工反拨目标转速上限，rpm。 */
    float reverse_current_max_a;           /**< 人工反拨命令电流上限，A。 */
    float feeder_ecd_per_shot;             /**< 单发转子编码器计数。 */
    uint8_t yaw_motor_id;                  /**< Yaw拨码ID。 */
    uint8_t pitch_motor_id;                /**< Pitch拨码ID。 */
    uint16_t pitch_center_ecd;              /**< Pitch水平编码器值。 */
} DebugConfig_t;

/**
 * @brief GimbalV2 Watch总览
 *
 * 在Watch中添加全局变量debug即可。state、motor和bus指向模块真实状态，
 * yaw与pitch提供首次反馈核对常用字段的平铺快照。
 */
typedef struct
{
    const GimbalState_t *state;          /**< 云台调度和安全状态。 */
    const DJI6020_Bus_t *bus;            /**< 6020发送帧与统计。 */
    const DJI6020_t *yaw_motor;          /**< Yaw驱动原始对象。 */
    const DJI6020_t *pitch_motor;        /**< Pitch驱动原始对象。 */
    const GimbalFeedback_t *feedback;    /**< M10.3双轴统一反馈。 */
    const GimbalControlState_t *control; /**< M10.4串级PID与安全门状态。 */
    const ET07_Data_t *rc;               /**< ET07原始通道和链路状态。 */
    const VT03_Data_t *vt03;             /**< USART6图传遥控数据和链路诊断。 */
    const GimbalCommand_t *command;      /**< 遥控器生成的云台、底盘和发射请求。 */
    const GimbalModeState_t *mode;       /**< 遥控、视觉与安全条件合成后的最终模式。 */
    const MCUConnectState_t *connect;    /**< 运动、裁判、键鼠和底盘状态板间通信。 */
    const VisionState_t *vision;         /**< USB CDC视觉协议、在线状态与收发统计。 */
    const VofaState_t *vofa;             /**< USART1 JustFloat发送状态与统计。 */
    const ShooterState_t *shooter;       /**< 摩擦轮状态机、PID与在线汇总。 */
    const M3508_Bus_t *friction_bus;     /**< CAN2摩擦轮0x200发送组。 */
    const M3508_t *friction_left;        /**< 左摩擦轮，反馈0x201。 */
    const M3508_t *friction_right;       /**< 右摩擦轮，反馈0x202。 */
    const M2006_Bus_t *feeder_bus;       /**< CAN1拨弹轮0x200发送组。 */
    const M2006_t *feeder;               /**< 拨弹M2006，反馈0x203。 */
    const BSP_CAN_TxQueueState_t *can1_tx_queue; /**< CAN1待发队列与排空计数。 */
    const BSP_CAN_TxQueueState_t *can2_tx_queue; /**< CAN2待发队列与排空计数。 */
    const BMI088_Data_t *imu;            /**< BMI088原始物理量与温控。 */
    const GimbalImuState_t *imu_ctrl;    /**< 零偏状态机。 */
    const GimbalAttitude_t *attitude;    /**< 云台姿态结果。 */
    const DebugConfig_t *config;         /**< 当前固件的常用配置快照。 */

    DebugGimbalMotor_t yaw;
    DebugGimbalMotor_t pitch;

    uint8_t safety_locked; /**< 未同时满足使能与输出许可时为1。 */
    uint8_t all_online;    /**< Yaw和Pitch反馈均在线时为1。 */
    uint32_t now_ms;       /**< 最近一次快照更新时间，单位ms。 */
} Debug_t;

extern Debug_t debug;

void Debug_Init(const DJI6020_Bus_t *bus,
                const DJI6020_t *yaw_motor,
                const DJI6020_t *pitch_motor);

/** @brief 刷新电机平铺快照和安全汇总；由500 Hz任务调用。 */
void Debug_Update(uint32_t now_ms);

/** @brief 从本周期Debug对象提取发射机构数据，并按VOFA配置周期发送。 */
void Debug_VofaUpdate(uint32_t now_ms);

#endif
