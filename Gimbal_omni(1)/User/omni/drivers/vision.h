#ifndef OMNI_DRIVERS_VISION_H
#define OMNI_DRIVERS_VISION_H

#include "stm32f4xx_hal.h"

#include <stdint.h>

/*
 * Reality视觉协议：AA 55帧头、1字节CMD、固定长度Payload和小端CRC16。
 * float均为IEEE-754小端格式，接收时按固定偏移memcpy，避免未对齐访问。
 */
#define VISION_FRAME_HEADER_0         (0xAAU)
#define VISION_FRAME_HEADER_1         (0x55U)
#define VISION_CMD_GIMBAL_INPUT       (0x01U)
#define VISION_CMD_GIMBAL_CONTROL     (0x02U)
#define VISION_RX_PAYLOAD_LENGTH      (33U)
#define VISION_TX_PAYLOAD_LENGTH      (45U)
#define VISION_RX_FRAME_LENGTH        (38U)
#define VISION_TX_FRAME_LENGTH        (50U)

#define VISION_STATE_WORKING          (0x01U)
#define VISION_STATE_TRAJECTORY_VALID (0x02U)

typedef enum
{
    VISION_COLOR_BLUE = 'B',
    VISION_COLOR_RED = 'R'
} VisionColor_t;

/** @brief 最近一帧通过CRC与数值检查的视觉控制参考。 */
typedef struct
{
    uint8_t state_raw;              /**< 协议原始状态字节。 */
    uint8_t auto_aim_enabled;       /**< bit0：视觉自瞄工作正常。 */
    uint8_t trajectory_valid;       /**< bit1：角度和角速度轨迹有效。 */
    uint8_t hit_valid;              /**< 当前误差进入视觉给出的命中矩形。 */
    uint8_t fire_requested;         /**< hit_valid用于现有发射门控的兼容结果。 */

    float yaw_target_rad;           /**< 视觉Yaw参考，单位rad。 */
    float pitch_target_rad;         /**< 视觉Pitch参考，单位rad。 */
    float yaw_rate_target_rad_s;    /**< 视觉Yaw角速度前馈，单位rad/s。 */
    float pitch_rate_target_rad_s;  /**< 视觉Pitch角速度前馈，单位rad/s。 */

    float yaw_left_offset_rad;      /**< 目标左侧允许Yaw误差，单位rad。 */
    float yaw_right_offset_rad;     /**< 目标右侧允许Yaw误差，单位rad。 */
    float pitch_up_offset_rad;      /**< 目标上侧允许Pitch误差，单位rad。 */
    float pitch_down_offset_rad;    /**< 目标下侧允许Pitch误差，单位rad。 */
    float yaw_error_rad;            /**< 目标减当前姿态并回绕后的Yaw误差。 */
    float pitch_error_rad;          /**< 目标减当前姿态的Pitch误差。 */
} VisionRxData_t;

/** @brief MCU发送给视觉的IMU与机器人信息快照。 */
typedef struct
{
    float quaternion[4]; /**< 机体到世界四元数，w/x/y/z顺序。 */
    float gyro[3];       /**< 云台X/Y/Z角速度，单位rad/s。 */
    float accel[3];      /**< 云台X/Y/Z加速度，单位m/s^2。 */
    uint8_t color;       /**< 我方颜色，ASCII 'R'或'B'。 */
    float bullet_speed_mps; /**< 最近有效弹速，单位m/s。 */
} VisionTxData_t;

/** @brief USB CDC视觉协议的收发、校验和在线诊断状态。 */
typedef struct
{
    VisionRxData_t rx;
    VisionTxData_t tx;
    HAL_StatusTypeDef last_tx_status;
    uint8_t initialized;
    uint8_t online;
    uint32_t last_rx_ms;
    uint32_t last_tx_ms;
    uint32_t valid_frame_count;
    uint32_t invalid_frame_count;
    uint32_t crc_error_count;
    uint32_t command_error_count;
    uint32_t value_error_count;
    uint32_t resync_count;
    uint32_t tx_count;
    uint32_t tx_busy_count;
    uint32_t tx_error_count;
    uint32_t usb_rx_packet_count;
    uint32_t usb_rx_byte_count;
    uint32_t rx_overflow_count;
} VisionState_t;

HAL_StatusTypeDef Vision_Init(void);

/** @brief USB CDC接收回调入口；只复制原始字节，协议解码留在控制周期。 */
void Vision_UsbRxEventHandler(const uint8_t *data, uint16_t size);

/**
 * @brief 处理视觉下行，并按周期发送当前IMU和机器人信息。
 *
 * yaw_rad使用[-pi, pi]姿态角判断命中范围；四元数、角速度和加速度直接
 * 按云台统一X前、Y左、Z上的坐标定义发送。
 */
void Vision_Update(uint32_t now_ms,
                   uint8_t imu_ready,
                   const float quaternion[4],
                   const float gyro[3],
                   const float accel[3],
                   float yaw_rad,
                   float pitch_rad);

/** 更新视觉上行帧中的我方颜色和最近有效弹速。 */
void Vision_SetRobotState(VisionColor_t color,
                          float bullet_speed_mps);

const VisionState_t *Vision_GetState(void);

#endif
