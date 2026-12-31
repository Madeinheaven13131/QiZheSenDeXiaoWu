#include "omni/applications/gimbal_mode.h"

#include <string.h>

static GimbalModeState_t state;

static GimbalVisionBlock_t GetVisionBlock(
    const GimbalCommand_t *command,
    const VisionState_t *vision)
{
    if (command->vision_requested == 0U)
    {
        return GIMBAL_VISION_BLOCK_NOT_REQUESTED;
    }
    if (command->enable == 0U)
    {
        return GIMBAL_VISION_BLOCK_MOTION_DISABLED;
    }
    if (vision->initialized == 0U)
    {
        return GIMBAL_VISION_BLOCK_NOT_INITIALIZED;
    }
    if (vision->online == 0U)
    {
        return GIMBAL_VISION_BLOCK_OFFLINE;
    }
    if (vision->rx.auto_aim_enabled == 0U)
    {
        return GIMBAL_VISION_BLOCK_FUNCTION_DISABLED;
    }
    if (vision->rx.trajectory_valid == 0U)
    {
        return GIMBAL_VISION_BLOCK_NO_TARGET;
    }
    return GIMBAL_VISION_BLOCK_NONE;
}

/*
 * CH5改变正反方向或CH8改变单次/连续选择后，CH6必须先松开一次。
 * 该布防条件也覆盖遥控失联和整车失能期间一直扣住CH6的情况。
 */
static void UpdateFeederRearm(const GimbalCommand_t *command)
{
    uint8_t selection_changed;

    selection_changed =
        (uint8_t)((state.update_count != 0U)
                  && ((command->friction_requested
                       != state.previous_friction_requested)
                      || (command->continuous_fire
                          != state.previous_continuous_fire)));

    if ((command->remote_ok == 0U)
        || (selection_changed != 0U)
        || ((command->enable == 0U)
            && (command->fire_triggered != 0U)))
    {
        state.feeder_rearm_required = 1U;
    }
    if ((command->remote_ok != 0U)
        && (command->fire_triggered == 0U))
    {
        state.feeder_rearm_required = 0U;
    }

    state.previous_friction_requested = command->friction_requested;
    state.previous_continuous_fire = command->continuous_fire;
}

static ShooterRequest_t ResolveShooterRequest(
    const GimbalCommand_t *command,
    const VisionState_t *vision)
{
    state.fire_permitted = 0U;
    state.reverse_permitted = 0U;

    /* 遥控失联或发射操作尚未重新布防时，三台发射电机全部停机。 */
    if ((command->remote_ok == 0U)
        || (state.feeder_rearm_required != 0U))
    {
        return SHOOTER_REQUEST_STOP;
    }

    /*
     * CH5关闭后进入人工反拨模式。反拨只要求整车使能和拨弹触发，后续
     * Shooter状态机将摩擦轮清零，并绕过视觉与裁判发射门控。
     */
    if (command->friction_requested == 0U)
    {
        if (command->enable == 0U)
        {
            return SHOOTER_REQUEST_STOP;
        }
        if (command->fire_triggered == 0U)
        {
            return SHOOTER_REQUEST_REVERSE_IDLE;
        }

        state.reverse_permitted = 1U;
        if (command->continuous_fire != 0U)
        {
            return SHOOTER_REQUEST_REVERSE_CONTINUOUS;
        }
        if (state.single_armed != 0U)
        {
            state.single_armed = 0U;
            state.reverse_single_request_count++;
            return SHOOTER_REQUEST_REVERSE_SINGLE;
        }
        return SHOOTER_REQUEST_REVERSE_IDLE;
    }

    /*
     * 摩擦轮可以在整车失能时预转。拨弹还需要CH7已使能且CH6被扣下，
     * 从而让“准备发射”和“真正发射”保持两个独立动作。
     */
    if ((command->enable == 0U) || (command->fire_triggered == 0U))
    {
        return SHOOTER_REQUEST_SPIN;
    }

    if (command->vision_requested != 0U)
    {
        state.fire_permitted =
            (uint8_t)((state.vision_active != 0U)
                      && (vision->rx.fire_requested != 0U));
    }
    else
    {
        state.fire_permitted = 1U;
    }

    if (state.fire_permitted == 0U)
    {
        return SHOOTER_REQUEST_SPIN;
    }
    if (command->continuous_fire != 0U)
    {
        return SHOOTER_REQUEST_CONTINUOUS;
    }
    if (state.single_armed != 0U)
    {
        state.single_armed = 0U;
        state.single_request_count++;
        return SHOOTER_REQUEST_SINGLE;
    }
    return SHOOTER_REQUEST_SPIN;
}

void GimbalMode_Init(uint32_t now_ms)
{
    memset(&state, 0, sizeof(state));
    state.aim_mode = GIMBAL_AIM_DISABLED;
    state.previous_aim_mode = GIMBAL_AIM_DISABLED;
    state.vehicle_mode = GIMBAL_VEHICLE_DISABLED;
    state.shooter_request = SHOOTER_REQUEST_STOP;
    state.vision_block = GIMBAL_VISION_BLOCK_NOT_REQUESTED;
    state.single_armed = 1U;
    state.feeder_rearm_required = 1U;
    state.last_transition_ms = now_ms;
}

void GimbalMode_Update(uint32_t now_ms,
                       const GimbalCommand_t *command,
                       const VisionState_t *vision)
{
    GimbalAimMode_t next_aim_mode;
    ShooterRequest_t next_shooter_request;

    if ((command == NULL) || (vision == NULL))
    {
        return;
    }

    state.remote_ok = command->remote_ok;
    state.motion_enabled =
        (uint8_t)((command->remote_ok != 0U)
                  && (command->enable != 0U));
    state.friction_requested = command->friction_requested;
    state.fire_triggered = command->fire_triggered;
    state.continuous_fire = command->continuous_fire;
    state.reverse_requested =
        (uint8_t)((command->friction_requested == 0U)
                  && (command->fire_triggered != 0U));
    UpdateFeederRearm(command);
    if (command->fire_triggered == 0U)
    {
        /* 单发必须先松开CH6再重新扣下，视觉许可抖动不会重复产生单发沿。 */
        state.single_armed = 1U;
    }
    state.vision_requested = command->vision_requested;
    state.supercap_requested = command->supercap_requested;
    state.vision_block = GetVisionBlock(command, vision);
    state.vision_available =
        (uint8_t)(state.vision_block == GIMBAL_VISION_BLOCK_NONE);
    state.vision_active =
        (uint8_t)((state.motion_enabled != 0U)
                  && (state.vision_available != 0U));
    state.vision_hit_valid = vision->rx.hit_valid;

    if (state.motion_enabled == 0U)
    {
        next_aim_mode = GIMBAL_AIM_DISABLED;
    }
    else if (state.vision_active != 0U)
    {
        next_aim_mode = GIMBAL_AIM_VISION;
    }
    else
    {
        /* 视觉暂时不可用时保留操作手控制，重新锁定后再自动接回视觉。 */
        next_aim_mode = GIMBAL_AIM_MANUAL;
    }

    state.previous_aim_mode = state.aim_mode;
    state.aim_mode_changed =
        (uint8_t)(next_aim_mode != state.aim_mode);
    if (state.aim_mode_changed != 0U)
    {
        state.aim_transition_count++;
        state.last_transition_ms = now_ms;
    }
    state.aim_mode = next_aim_mode;

    state.manual_yaw_input = command->yaw_input;
    state.manual_pitch_input = command->pitch_input;
    state.manual_yaw_rate_rad_s = command->yaw_rate_rad_s;
    state.manual_pitch_rate_rad_s = command->pitch_rate_rad_s;
    state.vision_yaw_target_rad = vision->rx.yaw_target_rad;
    state.vision_pitch_target_rad = vision->rx.pitch_target_rad;
    state.vision_yaw_rate_target_rad_s =
        vision->rx.yaw_rate_target_rad_s;
    state.vision_pitch_rate_target_rad_s =
        vision->rx.pitch_rate_target_rad_s;

    state.vehicle_enabled = state.motion_enabled;
    if (state.vehicle_enabled != 0U)
    {
        state.vehicle_mode = command->vehicle_mode_request;
        state.vehicle_sticks_centered = command->vehicle_sticks_centered;
        state.vehicle_vx_mps = command->vehicle_vx_mps;
        state.vehicle_vy_mps = command->vehicle_vy_mps;
        state.vehicle_wz_rad_s = command->vehicle_wz_rad_s;
    }
    else
    {
        state.vehicle_mode = GIMBAL_VEHICLE_DISABLED;
        state.vehicle_sticks_centered = command->vehicle_sticks_centered;
        state.vehicle_vx_mps = 0.0f;
        state.vehicle_vy_mps = 0.0f;
        state.vehicle_wz_rad_s = 0.0f;
    }

    next_shooter_request = ResolveShooterRequest(command, vision);
    if (next_shooter_request != state.shooter_request)
    {
        state.shooter_transition_count++;
    }
    if ((command->vision_requested != 0U)
        && (command->friction_requested != 0U)
        && (command->fire_triggered != 0U)
        && (state.fire_permitted == 0U))
    {
        if (state.vision_fire_rejected == 0U)
        {
            state.vision_reject_count++;
        }
        state.vision_fire_rejected = 1U;
    }
    else
    {
        state.vision_fire_rejected = 0U;
    }
    state.shooter_request = next_shooter_request;
    state.update_count++;
}

const GimbalModeState_t *GimbalMode_GetState(void)
{
    return &state;
}
