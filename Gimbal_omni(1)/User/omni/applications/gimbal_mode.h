#ifndef OMNI_APPLICATIONS_GIMBAL_MODE_H
#define OMNI_APPLICATIONS_GIMBAL_MODE_H

#include "omni/applications/gimbal_cmd.h"
#include "omni/applications/shooter.h"
#include "omni/drivers/vision.h"

#include <stdint.h>

/** @brief 当前真正交给云台闭环的目标来源。 */
typedef enum
{
    GIMBAL_AIM_DISABLED = 0,
    GIMBAL_AIM_MANUAL,
    GIMBAL_AIM_VISION
} GimbalAimMode_t;

/** @brief 视觉已被操作手请求，但尚未接管云台时的首要原因。 */
typedef enum
{
    GIMBAL_VISION_BLOCK_NONE = 0,
    GIMBAL_VISION_BLOCK_NOT_REQUESTED,
    GIMBAL_VISION_BLOCK_MOTION_DISABLED,
    GIMBAL_VISION_BLOCK_NOT_INITIALIZED,
    GIMBAL_VISION_BLOCK_OFFLINE,
    GIMBAL_VISION_BLOCK_FUNCTION_DISABLED,
    GIMBAL_VISION_BLOCK_NO_TARGET
} GimbalVisionBlock_t;

/**
 * @brief 遥控、视觉和安全条件合成后的整车唯一模式输出。
 *
 * gimbal_cmd只描述操作手输入。本结构体进一步完成组合判断，云台闭环、底盘
 * 报文和发射状态机都只读取这里的最终结果，避免各模块分别解释同一组开关。
 */
typedef struct
{
    GimbalAimMode_t aim_mode;
    GimbalAimMode_t previous_aim_mode;
    GimbalVehicleMode_t vehicle_mode;
    ShooterRequest_t shooter_request;
    GimbalVisionBlock_t vision_block;

    float manual_yaw_input;
    float manual_pitch_input;
    float manual_yaw_rate_rad_s;
    float manual_pitch_rate_rad_s;
    float vision_yaw_target_rad;
    float vision_pitch_target_rad;
    float vision_yaw_rate_target_rad_s;
    float vision_pitch_rate_target_rad_s;
    float vehicle_vx_mps;
    float vehicle_vy_mps;
    float vehicle_wz_rad_s;

    uint8_t remote_ok;
    uint8_t motion_enabled;
    uint8_t vehicle_enabled;
    uint8_t vehicle_sticks_centered;
    uint8_t friction_requested;
    uint8_t fire_triggered;
    uint8_t continuous_fire;
    uint8_t fire_permitted;
    uint8_t reverse_requested;       /**< CH5关闭且CH6扣下，申请人工反拨。 */
    uint8_t reverse_permitted;       /**< 反拨安全条件满足，可下发反拨请求。 */
    uint8_t feeder_rearm_required;   /**< 需松开CH6后才能再次正拨或反拨。 */
    uint8_t vision_requested;
    uint8_t supercap_requested;
    uint8_t vision_available;
    uint8_t vision_active;
    uint8_t vision_hit_valid;
    uint8_t vision_fire_rejected;
    uint8_t single_armed;
    uint8_t aim_mode_changed;
    uint8_t previous_friction_requested;
    uint8_t previous_continuous_fire;

    uint32_t aim_transition_count;
    uint32_t shooter_transition_count;
    uint32_t single_request_count;
    uint32_t reverse_single_request_count;
    uint32_t vision_reject_count;
    uint32_t last_transition_ms;
    uint32_t update_count;
} GimbalModeState_t;

void GimbalMode_Init(uint32_t now_ms);
void GimbalMode_Update(uint32_t now_ms,
                       const GimbalCommand_t *command,
                       const VisionState_t *vision);
const GimbalModeState_t *GimbalMode_GetState(void);

#endif
