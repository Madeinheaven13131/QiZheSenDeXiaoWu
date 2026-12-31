#include "omni/applications/gimbal_cmd.h"

#include "omni/config.h"
#include "omni/drivers/et07.h"
#include "omni/drivers/vt03.h"

#include <math.h>

#define SWITCH_UP_MIDDLE  ((RC_MIN + RC_CENTER) / 2U)
#define SWITCH_MIDDLE_DOWN ((RC_CENTER + RC_MAX) / 2U)

/* VT03键盘位图，与官方21字节遥控帧中的bit顺序一致。 */
#define VIDEO_KEY_W       ((uint16_t)1U << 0U)
#define VIDEO_KEY_S       ((uint16_t)1U << 1U)
#define VIDEO_KEY_A       ((uint16_t)1U << 2U)
#define VIDEO_KEY_D       ((uint16_t)1U << 3U)
#define VIDEO_KEY_SHIFT   ((uint16_t)1U << 4U)
#define VIDEO_KEY_R       ((uint16_t)1U << 8U)
#define VIDEO_KEY_F       ((uint16_t)1U << 9U)
#define VIDEO_KEY_Z       ((uint16_t)1U << 11U)
#define VIDEO_KEY_X       ((uint16_t)1U << 12U)
#define VIDEO_KEY_C       ((uint16_t)1U << 13U)

static GimbalCommand_t command;
static uint32_t last_frame_count;
static uint16_t video_last_keys;
static uint8_t video_edge_ready;
static uint8_t video_enabled;
static uint8_t video_enable_armed;
static uint8_t video_spin;
static uint8_t video_continuous;
static uint8_t video_friction;

static float Clamp(float value,
                   float limit)
{
    if (value > limit)
    {
        return limit;
    }
    if (value < -limit)
    {
        return -limit;
    }
    return value;
}

static GimbalRearmReason_t GetRemoteRearmReason(const ET07_Data_t *remote)
{
    if (remote->failsafe != 0U)
    {
        return GIMBAL_REARM_REMOTE_FAILSAFE;
    }
    if (remote->active_error == ET07_ERROR_TIMEOUT)
    {
        return GIMBAL_REARM_REMOTE_TIMEOUT;
    }
    if (remote->online == 0U)
    {
        return GIMBAL_REARM_REMOTE_RECEIVE_ERROR;
    }
    if (remote->frame_lost != 0U)
    {
        return GIMBAL_REARM_REMOTE_FRAME_LOST;
    }
    return GIMBAL_REARM_REMOTE_RECEIVE_ERROR;
}

static float Normalize(uint16_t raw)
{
    int32_t offset;
    int32_t range;

    offset = (int32_t)raw - (int32_t)RC_CENTER;
    if ((offset >= -(int32_t)RC_DEADBAND)
        && (offset <= (int32_t)RC_DEADBAND))
    {
        return 0.0f;
    }
    if (offset > 0)
    {
        offset -= (int32_t)RC_DEADBAND;
        range = (int32_t)RC_MAX - (int32_t)RC_CENTER
                - (int32_t)RC_DEADBAND;
    }
    else
    {
        offset += (int32_t)RC_DEADBAND;
        range = (int32_t)RC_CENTER - (int32_t)RC_MIN
                - (int32_t)RC_DEADBAND;
    }

    if (offset > range)
    {
        offset = range;
    }
    else if (offset < -range)
    {
        offset = -range;
    }
    return (float)offset / (float)range;
}

static float ApplyVehicleCurve(float input)
{
    return ((1.0f - GIMBAL_VEHICLE_STICK_EXPO) * input)
           + (GIMBAL_VEHICLE_STICK_EXPO * input * input * input);
}

static void LimitVehicleVector(float *x,
                               float *y)
{
    float magnitude_squared;
    float scale;

    magnitude_squared = (*x * *x) + (*y * *y);
    if (magnitude_squared > 1.0f)
    {
        scale = 1.0f / sqrtf(magnitude_squared);
        *x *= scale;
        *y *= scale;
    }
}

static GimbalRemoteSwitch_t DecodeSwitch(uint16_t raw)
{
    if (raw < SWITCH_UP_MIDDLE)
    {
        return GIMBAL_REMOTE_SWITCH_UP;
    }
    if (raw < SWITCH_MIDDLE_DOWN)
    {
        return GIMBAL_REMOTE_SWITCH_MIDDLE;
    }
    return GIMBAL_REMOTE_SWITCH_DOWN;
}

static void DisableMotion(uint32_t now_ms)
{
    command.enable = 0U;
    command.vehicle_mode_request = GIMBAL_VEHICLE_DISABLED;
    command.yaw_input = 0.0f;
    command.pitch_input = 0.0f;
    command.yaw_rate_rad_s = 0.0f;
    command.pitch_rate_rad_s = 0.0f;
    command.vehicle_vx_input = 0.0f;
    command.vehicle_vy_input = 0.0f;
    command.vehicle_vx_mps = 0.0f;
    command.vehicle_vy_mps = 0.0f;
    command.vehicle_wz_rad_s = 0.0f;
    command.vehicle_sticks_centered = 0U;
    command.friction_requested = 0U;
    command.fire_triggered = 0U;
    command.continuous_fire = 0U;
    command.vision_requested = 0U;
    command.supercap_requested = 0U;
    command.timestamp_ms = now_ms;
}

void GimbalCmd_Init(uint32_t now_ms)
{
#if GIMBAL_INPUT_SOURCE == GIMBAL_INPUT_SOURCE_VIDEO
    command.input_source = GIMBAL_COMMAND_INPUT_VIDEO;
#else
    command.input_source = GIMBAL_COMMAND_INPUT_ET07;
#endif
    command.switch_position = GIMBAL_REMOTE_SWITCH_UP;
    command.switch_raw = RC_MIN;
    command.friction_switch_position = GIMBAL_REMOTE_SWITCH_UP;
    command.fire_switch_position = GIMBAL_REMOTE_SWITCH_UP;
    command.fire_mode_position = GIMBAL_REMOTE_SWITCH_UP;
    command.vision_switch_position = GIMBAL_REMOTE_SWITCH_UP;
    command.supercap_switch_position = GIMBAL_REMOTE_SWITCH_UP;
    command.friction_switch_raw = RC_MIN;
    command.fire_switch_raw = RC_MIN;
    command.fire_mode_raw = RC_MIN;
    command.vision_switch_raw = RC_MIN;
    command.supercap_switch_raw = RC_MIN;
    command.remote_ok = 0U;
    command.rearm_required = 1U;
    command.frame_lost_streak = 0U;
    command.sequence = 0U;
    command.frame_lost_hold_count = 0U;
    command.last_rearm_reason = GIMBAL_REARM_NONE;
    command.last_rearm_ms = 0U;
    command.rearm_count = 0U;
    for (uint32_t i = 0U; i < GIMBAL_REARM_REASON_COUNT; i++)
    {
        command.rearm_reason_count[i] = 0U;
    }
    last_frame_count = 0U;
    video_last_keys = 0U;
    video_edge_ready = 0U;
    video_enabled = 0U;
    video_enable_armed = 0U;
    video_spin = 0U;
    video_continuous = 0U;
    video_friction = 0U;
    DisableMotion(now_ms);
}

static void UpdateEt07(uint32_t now_ms)
{
    const ET07_Data_t *remote;
    float vehicle_vx;
    float vehicle_vy;

    remote = ET07_GetData();

    /* failsafe和接收失联属于确定故障，立即锁存并要求重新上档。 */
    if ((remote->online == 0U) || (remote->failsafe != 0U))
    {
        command.remote_ok = 0U;
        command.frame_lost_streak = 0U;
        if (command.enable != 0U)
        {
            command.sequence++;
        }
        GimbalCmd_RequireRearm(now_ms,
                              GetRemoteRearmReason(remote));
        last_frame_count = remote->valid_frame_count;
        return;
    }
    if (remote->valid_frame_count == last_frame_count)
    {
        return;
    }
    last_frame_count = remote->valid_frame_count;

    /*
     * frame_lost按新收到的有效格式帧计数。同一帧即使被500 Hz主循环读取多次，
     * 也只计一次。确认前临时停止输出，下一帧恢复正常后可直接继续工作。
     */
    if (remote->frame_lost != 0U)
    {
        command.remote_ok = 0U;
        if (command.frame_lost_streak < 0xFFU)
        {
            command.frame_lost_streak++;
        }
        if (command.enable != 0U)
        {
            command.sequence++;
        }
        if (command.frame_lost_streak
            >= GIMBAL_REMOTE_FRAME_LOST_CONFIRM_FRAMES)
        {
            GimbalCmd_RequireRearm(
                now_ms,
                GIMBAL_REARM_REMOTE_FRAME_LOST);
        }
        else
        {
            command.frame_lost_hold_count++;
            DisableMotion(now_ms);
        }
        return;
    }

    command.frame_lost_streak = 0U;
    command.remote_ok = 1U;

    command.yaw_input = Normalize(remote->channel[ET07_CHANNEL_1]);
    command.pitch_input = Normalize(remote->channel[ET07_CHANNEL_2]);
    vehicle_vx = Normalize(remote->channel[ET07_CHANNEL_3]);
    vehicle_vy = -Normalize(remote->channel[ET07_CHANNEL_4]);
    command.vehicle_sticks_centered =
        (uint8_t)((vehicle_vx >= -GIMBAL_VEHICLE_ARM_NEUTRAL)
                  && (vehicle_vx <= GIMBAL_VEHICLE_ARM_NEUTRAL)
                  && (vehicle_vy >= -GIMBAL_VEHICLE_ARM_NEUTRAL)
                  && (vehicle_vy <= GIMBAL_VEHICLE_ARM_NEUTRAL));
    vehicle_vx = ApplyVehicleCurve(vehicle_vx);
    vehicle_vy = ApplyVehicleCurve(vehicle_vy);
    LimitVehicleVector(&vehicle_vx, &vehicle_vy);
    command.vehicle_vx_input = vehicle_vx;
    command.vehicle_vy_input = vehicle_vy;
    command.switch_raw = remote->channel[ET07_CHANNEL_7];
    command.switch_position = DecodeSwitch(command.switch_raw);
    command.friction_switch_raw = remote->channel[ET07_CHANNEL_5];
    command.fire_switch_raw = remote->channel[ET07_CHANNEL_6];
    command.fire_mode_raw = remote->channel[ET07_CHANNEL_8];
    command.vision_switch_raw = remote->channel[ET07_CHANNEL_9];
    command.supercap_switch_raw = remote->channel[ET07_CHANNEL_10];
    command.friction_switch_position =
        DecodeSwitch(command.friction_switch_raw);
    command.fire_switch_position = DecodeSwitch(command.fire_switch_raw);
    command.fire_mode_position = DecodeSwitch(command.fire_mode_raw);
    command.vision_switch_position =
        DecodeSwitch(command.vision_switch_raw);
    command.supercap_switch_position =
        DecodeSwitch(command.supercap_switch_raw);
    if (command.switch_position == GIMBAL_REMOTE_SWITCH_UP)
    {
        command.rearm_required = 0U;
        command.enable = 0U;
    }
    else
    {
        command.enable =
            (uint8_t)(command.rearm_required == 0U);
    }

    if (command.switch_position == GIMBAL_REMOTE_SWITCH_MIDDLE)
    {
        command.vehicle_mode_request = GIMBAL_VEHICLE_FOLLOW_GIMBAL;
    }
    else if (command.switch_position == GIMBAL_REMOTE_SWITCH_DOWN)
    {
        command.vehicle_mode_request = GIMBAL_VEHICLE_SPIN;
    }
    else
    {
        command.vehicle_mode_request = GIMBAL_VEHICLE_DISABLED;
    }
    command.friction_requested =
        (uint8_t)(command.friction_switch_position
                  != GIMBAL_REMOTE_SWITCH_UP);
    command.fire_triggered =
        (uint8_t)(command.fire_switch_position
                  == GIMBAL_REMOTE_SWITCH_DOWN);
    command.continuous_fire =
        (uint8_t)(command.fire_mode_position
                  == GIMBAL_REMOTE_SWITCH_UP);
    command.vision_requested =
        (uint8_t)(command.vision_switch_position
                  == GIMBAL_REMOTE_SWITCH_DOWN);
    /* 沿用旧逻辑：开关上档关闭超电，中档或下档请求超电放电。 */
    command.supercap_requested =
        (uint8_t)(command.supercap_switch_position
                  != GIMBAL_REMOTE_SWITCH_UP);
    command.yaw_rate_rad_s =
        -command.yaw_input * GIMBAL_REMOTE_YAW_RATE_RAD_S;
    command.pitch_rate_rad_s =
        command.pitch_input * GIMBAL_REMOTE_PITCH_RATE_RAD_S;
    command.vehicle_vx_mps =
        vehicle_vx * GIMBAL_VEHICLE_MAX_VX_MPS;
    command.vehicle_vy_mps =
        vehicle_vy * GIMBAL_VEHICLE_MAX_VY_MPS;
    command.vehicle_wz_rad_s =
        (command.vehicle_mode_request == GIMBAL_VEHICLE_SPIN)
        ? GIMBAL_VEHICLE_SPIN_WZ_RAD_S
        : 0.0f;
    command.timestamp_ms = remote->last_update_ms;
    command.sequence++;

    if (command.enable == 0U)
    {
        command.yaw_rate_rad_s = 0.0f;
        command.pitch_rate_rad_s = 0.0f;
        command.vehicle_mode_request = GIMBAL_VEHICLE_DISABLED;
        command.vehicle_vx_mps = 0.0f;
        command.vehicle_vy_mps = 0.0f;
        command.vehicle_wz_rad_s = 0.0f;
    }
}

/** 将云台板USART6直收的VT03键鼠快照转换为整车命令。 */
static void UpdateVideo(uint32_t now_ms)
{
    const VT03_Data_t *remote;
    GimbalRearmReason_t reason;
    uint16_t keys;
    uint16_t pressed;
    float vehicle_vx;
    float vehicle_vy;

    remote = VT03_GetData();
    command.input_source = GIMBAL_COMMAND_INPUT_VIDEO;

    if ((remote->online == 0U)
        || (remote->valid == 0U)
        || (remote->pause != 0U))
    {
        if (remote->pause != 0U)
        {
            reason = GIMBAL_REARM_VIDEO_PAUSE;
        }
        else if (remote->online == 0U)
        {
            reason = GIMBAL_REARM_VIDEO_TIMEOUT;
        }
        else
        {
            reason = GIMBAL_REARM_VIDEO_INVALID;
        }
        command.remote_ok = 0U;
        video_last_keys = 0U;
        video_edge_ready = 0U;
        video_enabled = 0U;
        video_enable_armed = 0U;
        video_spin = 0U;
        video_continuous = 0U;
        video_friction = 0U;
        GimbalCmd_RequireRearm(now_ms, reason);
        return;
    }

    command.remote_ok = 1U;
    command.frame_lost_streak = 0U;
    keys = remote->key_code;
    if (video_edge_ready == 0U)
    {
        /* 恢复后的第一帧只建立边沿基准，避免仍按住的按键自动触发。 */
        video_last_keys = keys;
        video_edge_ready = 1U;
        pressed = 0U;
    }
    else
    {
        pressed = keys & (uint16_t)(~video_last_keys);
    }

    /* C先释放再按下可切换使能，失联后不会因按键一直按住而自动恢复。 */
    if ((keys & VIDEO_KEY_C) == 0U)
    {
        video_enable_armed = 1U;
    }
    if (((pressed & VIDEO_KEY_C) != 0U)
        && (video_enable_armed != 0U))
    {
        video_enabled = (uint8_t)(video_enabled == 0U);
        video_enable_armed = 0U;
        if (video_enabled != 0U)
        {
            command.rearm_required = 0U;
        }
    }

    if ((pressed & VIDEO_KEY_Z) != 0U)
    {
        video_spin = 1U;
    }
    if ((pressed & VIDEO_KEY_X) != 0U)
    {
        video_spin = 0U;
    }
    if ((pressed & VIDEO_KEY_R) != 0U)
    {
        video_continuous = (uint8_t)(video_continuous == 0U);
    }
    if ((pressed & VIDEO_KEY_F) != 0U)
    {
        video_friction = (uint8_t)(video_friction == 0U);
    }
    video_last_keys = keys;

    vehicle_vx = ((keys & VIDEO_KEY_W) != 0U ? 1.0f : 0.0f)
                 - ((keys & VIDEO_KEY_S) != 0U ? 1.0f : 0.0f);
    vehicle_vy = ((keys & VIDEO_KEY_A) != 0U ? 1.0f : 0.0f)
                 - ((keys & VIDEO_KEY_D) != 0U ? 1.0f : 0.0f);
    command.vehicle_sticks_centered =
        (uint8_t)((vehicle_vx == 0.0f) && (vehicle_vy == 0.0f));
    LimitVehicleVector(&vehicle_vx, &vehicle_vy);

    command.enable =
        (uint8_t)((video_enabled != 0U)
                  && (command.rearm_required == 0U));
    command.vehicle_mode_request =
        (video_spin != 0U)
        ? GIMBAL_VEHICLE_SPIN
        : GIMBAL_VEHICLE_FOLLOW_GIMBAL;
    command.yaw_rate_rad_s =
        Clamp(-(float)remote->mouse_x * GIMBAL_VIDEO_MOUSE_YAW_SCALE,
              GIMBAL_REMOTE_YAW_RATE_RAD_S);
    command.pitch_rate_rad_s =
        Clamp((float)remote->mouse_y * GIMBAL_VIDEO_MOUSE_PITCH_SCALE,
              GIMBAL_REMOTE_PITCH_RATE_RAD_S);
    command.yaw_input =
        command.yaw_rate_rad_s / GIMBAL_REMOTE_YAW_RATE_RAD_S;
    command.pitch_input =
        command.pitch_rate_rad_s / GIMBAL_REMOTE_PITCH_RATE_RAD_S;
    command.vehicle_vx_input = vehicle_vx;
    command.vehicle_vy_input = vehicle_vy;
    command.vehicle_vx_mps = vehicle_vx * GIMBAL_VEHICLE_MAX_VX_MPS;
    command.vehicle_vy_mps = vehicle_vy * GIMBAL_VEHICLE_MAX_VY_MPS;
    command.vehicle_wz_rad_s =
        (video_spin != 0U) ? GIMBAL_VEHICLE_SPIN_WZ_RAD_S : 0.0f;
    command.friction_requested = video_friction;
    command.fire_triggered = (uint8_t)(remote->mouse_left != 0U);
    command.continuous_fire = video_continuous;
    command.vision_requested =
        (uint8_t)(remote->mouse_right != 0U);
    command.supercap_requested =
        ((keys & VIDEO_KEY_SHIFT) != 0U) ? 1U : 0U;

    /* 同步生成等价开关状态，使原有Debug仍能直观看懂当前操作意图。 */
    command.switch_position =
        (command.enable == 0U) ? GIMBAL_REMOTE_SWITCH_UP
        : ((video_spin != 0U) ? GIMBAL_REMOTE_SWITCH_DOWN
                              : GIMBAL_REMOTE_SWITCH_MIDDLE);
    command.friction_switch_position =
        (video_friction != 0U) ? GIMBAL_REMOTE_SWITCH_MIDDLE
                               : GIMBAL_REMOTE_SWITCH_UP;
    command.fire_switch_position =
        (remote->mouse_left != 0U) ? GIMBAL_REMOTE_SWITCH_DOWN
                                   : GIMBAL_REMOTE_SWITCH_UP;
    command.fire_mode_position =
        (video_continuous != 0U) ? GIMBAL_REMOTE_SWITCH_UP
                                 : GIMBAL_REMOTE_SWITCH_MIDDLE;
    command.vision_switch_position =
        (remote->mouse_right != 0U) ? GIMBAL_REMOTE_SWITCH_DOWN
                                    : GIMBAL_REMOTE_SWITCH_UP;
    command.supercap_switch_position =
        (command.supercap_requested != 0U) ? GIMBAL_REMOTE_SWITCH_MIDDLE
                                           : GIMBAL_REMOTE_SWITCH_UP;
    command.switch_raw =
        (command.switch_position == GIMBAL_REMOTE_SWITCH_UP) ? RC_MIN
        : ((command.switch_position == GIMBAL_REMOTE_SWITCH_MIDDLE)
           ? RC_CENTER : RC_MAX);
    command.friction_switch_raw =
        (video_friction != 0U) ? RC_CENTER : RC_MIN;
    command.fire_switch_raw =
        (remote->mouse_left != 0U) ? RC_MAX : RC_MIN;
    command.fire_mode_raw =
        (video_continuous != 0U) ? RC_MIN : RC_CENTER;
    command.vision_switch_raw =
        (remote->mouse_right != 0U) ? RC_MAX : RC_MIN;
    command.supercap_switch_raw =
        (command.supercap_requested != 0U) ? RC_CENTER : RC_MIN;
    command.timestamp_ms = remote->last_update_ms;
    command.sequence++;

    if (command.enable == 0U)
    {
        command.yaw_rate_rad_s = 0.0f;
        command.pitch_rate_rad_s = 0.0f;
        command.vehicle_mode_request = GIMBAL_VEHICLE_DISABLED;
        command.vehicle_vx_mps = 0.0f;
        command.vehicle_vy_mps = 0.0f;
        command.vehicle_wz_rad_s = 0.0f;
    }
}

void GimbalCmd_Update(uint32_t now_ms)
{
#if (GIMBAL_INPUT_SOURCE != GIMBAL_INPUT_SOURCE_ET07) \
    && (GIMBAL_INPUT_SOURCE != GIMBAL_INPUT_SOURCE_VIDEO)
#error "GIMBAL_INPUT_SOURCE is invalid"
#endif
    if (GIMBAL_INPUT_SOURCE == GIMBAL_INPUT_SOURCE_ET07)
    {
        command.input_source = GIMBAL_COMMAND_INPUT_ET07;
        UpdateEt07(now_ms);
    }
    else
    {
        UpdateVideo(now_ms);
    }
}

void GimbalCmd_RequireRearm(uint32_t now_ms,
                            GimbalRearmReason_t reason)
{
    /*
     * rearm_required从0变为1的瞬间代表一次新的失能事件。只在该瞬间锁存，
     * 可防止控制循环持续失效时重复累计同一故障。
     */
    if (command.rearm_required == 0U)
    {
        if ((reason <= GIMBAL_REARM_NONE)
            || (reason >= GIMBAL_REARM_REASON_COUNT))
        {
            reason = GIMBAL_REARM_FEEDBACK_INVALID;
        }
        command.last_rearm_reason = reason;
        command.last_rearm_ms = now_ms;
        command.rearm_count++;
        command.rearm_reason_count[reason]++;
    }
    command.rearm_required = 1U;
    if (command.input_source == GIMBAL_COMMAND_INPUT_VIDEO)
    {
        video_edge_ready = 0U;
        video_enabled = 0U;
        video_enable_armed = 0U;
        video_spin = 0U;
        video_continuous = 0U;
        video_friction = 0U;
    }
    DisableMotion(now_ms);
}

const GimbalCommand_t *GimbalCmd_Get(void)
{
    return &command;
}
