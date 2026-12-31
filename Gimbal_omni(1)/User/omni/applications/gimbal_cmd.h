#ifndef OMNI_APPLICATIONS_GIMBAL_CMD_H
#define OMNI_APPLICATIONS_GIMBAL_CMD_H

#include <stdint.h>

typedef enum
{
    GIMBAL_REMOTE_SWITCH_UP = 0,
    GIMBAL_REMOTE_SWITCH_MIDDLE,
    GIMBAL_REMOTE_SWITCH_DOWN
} GimbalRemoteSwitch_t;//这个枚举类型定义了云台遥控器开关的三个位置：上、中、下。

/** @brief 0x400中的底盘模式编号，与ChassisV2的ChassisMode保持一致。 */
typedef enum
{
    GIMBAL_VEHICLE_DISABLED = 0,
    GIMBAL_VEHICLE_MANUAL,
    GIMBAL_VEHICLE_SPIN,
    GIMBAL_VEHICLE_FOLLOW_GIMBAL,
    GIMBAL_VEHICLE_HEADING_HOLD,
    GIMBAL_VEHICLE_FIELD_ORIENTED
} GimbalVehicleMode_t;

/** 当前实际生成整车命令的操作入口。 */
typedef enum
{
    GIMBAL_COMMAND_INPUT_ET07 = 0,
    GIMBAL_COMMAND_INPUT_VIDEO
} GimbalCommandInput_t;

typedef enum
{
    GIMBAL_REARM_NONE = 0,

    GIMBAL_REARM_REMOTE_TIMEOUT,
    GIMBAL_REARM_REMOTE_FRAME_LOST,
    GIMBAL_REARM_REMOTE_FAILSAFE,
    GIMBAL_REARM_REMOTE_RECEIVE_ERROR,

    GIMBAL_REARM_VIDEO_TIMEOUT,
    GIMBAL_REARM_VIDEO_INVALID,
    GIMBAL_REARM_VIDEO_PAUSE,

    GIMBAL_REARM_YAW_OFFLINE,
    GIMBAL_REARM_PITCH_OFFLINE,
    GIMBAL_REARM_IMU_INVALID,
    GIMBAL_REARM_FEEDBACK_INVALID,
    GIMBAL_REARM_CAN_TX_ERROR,

    GIMBAL_REARM_REASON_COUNT
} GimbalRearmReason_t;

/**
 * @brief ET07生成的云台手动命令。
 *
 * CH1控制Yaw，CH2控制Pitch，CH3/CH4控制底盘平移。其余通道只解码为
 * 操作手意图，最终组合关系由gimbal_mode统一决定。
 */
typedef struct
{
    GimbalCommandInput_t input_source;
    float yaw_input;
    float pitch_input;
    float yaw_rate_rad_s;
    float pitch_rate_rad_s;
    float vehicle_vx_input;
    float vehicle_vy_input;
    float vehicle_vx_mps;
    float vehicle_vy_mps;
    float vehicle_wz_rad_s;
    uint16_t switch_raw;
    GimbalRemoteSwitch_t switch_position;
    uint16_t friction_switch_raw;
    uint16_t fire_switch_raw;
    uint16_t fire_mode_raw;
    uint16_t vision_switch_raw;
    uint16_t supercap_switch_raw;
    GimbalRemoteSwitch_t friction_switch_position;
    GimbalRemoteSwitch_t fire_switch_position;
    GimbalRemoteSwitch_t fire_mode_position;
    GimbalRemoteSwitch_t vision_switch_position;
    GimbalRemoteSwitch_t supercap_switch_position;
    GimbalVehicleMode_t vehicle_mode_request;
    uint8_t remote_ok;
    uint8_t enable;
    uint8_t vehicle_sticks_centered;
    uint8_t friction_requested; /**< CH5开启：正常发射；关闭：反拨退弹。 */
    uint8_t fire_triggered;     /**< CH6动作开关被扣下。 */
    uint8_t continuous_fire;    /**< CH8选择连续动作，否则为单次动作。 */
    uint8_t vision_requested;
    uint8_t supercap_requested;
    uint8_t rearm_required; /**< 需要先经过SC上档才能再次使能时为1。 */
    uint8_t frame_lost_streak; /**< 当前连续报告frame_lost的有效帧数。 */
    uint32_t timestamp_ms;
    uint32_t sequence;
    uint32_t frame_lost_hold_count; /**< 未达到确认阈值而临时停机的累计次数。 */
    GimbalRearmReason_t last_rearm_reason; /**< 最近一次触发重新上档的锁存原因。 */
    uint32_t last_rearm_ms;                /**< 最近一次触发重新上档的时刻，ms。 */
    uint32_t rearm_count;                  /**< 运行期间重新上档的累计触发次数。 */
    uint32_t rearm_reason_count[GIMBAL_REARM_REASON_COUNT];
} GimbalCommand_t;

void GimbalCmd_Init(uint32_t now_ms);
void GimbalCmd_Update(uint32_t now_ms);
void GimbalCmd_RequireRearm(uint32_t now_ms,
                            GimbalRearmReason_t reason);
const GimbalCommand_t *GimbalCmd_Get(void);

#endif
