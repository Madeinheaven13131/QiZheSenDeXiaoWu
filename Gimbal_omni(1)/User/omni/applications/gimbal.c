#include "omni/applications/gimbal.h"

#include "omni/applications/gimbal_cmd.h"
#include "omni/applications/gimbal_imu.h"
#include "omni/applications/gimbal_mode.h"
#include "omni/applications/shooter.h"
#include "omni/config.h"
#include "omni/debug.h"
#include "omni/drivers/et07.h"
#include "omni/drivers/mcu_connect.h"
#include "omni/drivers/vt03.h"
#include "omni/drivers/vofa.h"
#include "omni/drivers/vision.h"
#include "omni/utils/dwt.h"

#include <math.h>
#include <string.h>

static DJI6020_Bus_t motor_bus;
static DJI6020_t yaw_motor;
static DJI6020_t pitch_motor;
static GimbalState_t state;
static GimbalFeedback_t feedback;
static GimbalControlState_t control;
static UART_HandleTypeDef *et07_huart;
static UART_HandleTypeDef *vt03_huart;
static uint32_t next_control_ms;

#define GIMBAL_TWO_PI       (6.28318530718f)
#define GIMBAL_RPM_TO_RAD_S (GIMBAL_TWO_PI / 60.0f)

static float Clamp(float value, float min_value, float max_value)
{
    if (value > max_value)
    {
        return max_value;
    }
    if (value < min_value)
    {
        return min_value;
    }
    return value;
}

static float WrapRad(float angle_rad)
{
    while (angle_rad >= 0.5f * GIMBAL_TWO_PI)
    {
        angle_rad -= GIMBAL_TWO_PI;
    }
    while (angle_rad < -0.5f * GIMBAL_TWO_PI)
    {
        angle_rad += GIMBAL_TWO_PI;
    }
    return angle_rad;
}

static void InitPid(Pid_t *pid,
                    float kp,
                    float ki,
                    float kd,
                    float output_limit,
                    float integral_output_limit)
{
    PidParam_t param;

    param.mode = PID_MODE_NORMAL;
    param.kp = kp;
    param.ki = ki;
    param.kd = kd;
    param.alpha = GIMBAL_PID_D_ALPHA;
    if ((fabsf(ki) > 0.000001f) && (integral_output_limit > 0.0f))
    {
        /* PID内部保存误差积分，乘以Ki后才是实际积分输出。 */
        param.integral_limit = integral_output_limit / fabsf(ki);
    }
    else
    {
        param.integral_limit = 0.0f;
    }
    param.output_min = -output_limit;
    param.output_max = output_limit;
    Pid_Init(pid, &param);
}

static void InitControl(void)
{
    memset(&control, 0, sizeof(control));
    InitPid(&control.yaw.angle_pid,
            GIMBAL_YAW_ANGLE_KP,
            GIMBAL_YAW_ANGLE_KI,
            GIMBAL_YAW_ANGLE_KD,
            GIMBAL_YAW_RATE_MAX_RAD_S,
            GIMBAL_YAW_ANGLE_I_MAX_RAD_S);
    InitPid(&control.yaw.rate_pid,
            GIMBAL_YAW_RATE_KP,
            GIMBAL_YAW_RATE_KI,
            GIMBAL_YAW_RATE_KD,
            GIMBAL_CURRENT_MAX_A,
            GIMBAL_YAW_RATE_I_MAX_A);
    InitPid(&control.pitch.angle_pid,
            GIMBAL_PITCH_ANGLE_KP,
            GIMBAL_PITCH_ANGLE_KI,
            GIMBAL_PITCH_ANGLE_KD,
            GIMBAL_PITCH_RATE_MAX_RAD_S,
            GIMBAL_PITCH_ANGLE_I_MAX_RAD_S);
    InitPid(&control.pitch.rate_pid,
            GIMBAL_PITCH_RATE_KP,
            GIMBAL_PITCH_RATE_KI,
            GIMBAL_PITCH_RATE_KD,
            GIMBAL_CURRENT_MAX_A,
            GIMBAL_PITCH_RATE_I_MAX_A);
    control.stop_reason = GIMBAL_STOP_REMOTE_DISABLED;
    control.yaw_rate_tune_active = GIMBAL_YAW_RATE_TUNE_ENABLE;
    control.pitch_rate_tune_active = GIMBAL_PITCH_RATE_TUNE_ENABLE;
}

static int16_t GetEcdDelta(uint16_t ecd, uint16_t center_ecd)
{
    int32_t delta;

    delta = (int32_t)ecd - (int32_t)center_ecd;
    if (delta >= GIMBAL_ECD_HALF_RANGE)
    {
        delta -= GIMBAL_ECD_RANGE;
    }
    else if (delta < -GIMBAL_ECD_HALF_RANGE)
    {
        delta += GIMBAL_ECD_RANGE;
    }
    return (int16_t)delta;
}

static float GetEcdAngleRad(uint16_t ecd,
                            uint16_t center_ecd,
                            float direction)
{
    return (float)GetEcdDelta(ecd, center_ecd)
           * GIMBAL_TWO_PI / (float)GIMBAL_ECD_RANGE
           * direction;
}

static void UpdateAxisFeedback(GimbalAxisFeedback_t *axis,
                               const DJI6020_t *motor,
                               uint16_t center_ecd,
                               float direction,
                               float imu_angle_rad,
                               float imu_rate_rad_s,
                               uint8_t imu_valid)
{
    axis->center_ecd = center_ecd;
    axis->direction = direction;
    axis->imu_angle_rad = imu_angle_rad;
    axis->imu_rate_rad_s = imu_rate_rad_s;
    axis->imu_valid = imu_valid;
    axis->motor_valid =
        (uint8_t)((motor->online != 0U)
                  && (motor->angle_initialized != 0U));

    if (motor->angle_initialized != 0U)
    {
        axis->ecd_delta = GetEcdDelta(motor->ecd, center_ecd);
        axis->motor_angle_rad =
            GetEcdAngleRad(motor->ecd, center_ecd, direction);
        axis->motor_rate_rad_s =
            motor->speed_rpm * GIMBAL_RPM_TO_RAD_S * direction;
    }
    axis->update_count++;
}

static void UpdateFeedback(void)
{
    const GimbalAttitude_t *attitude;
    float endpoint_a_rad;
    float endpoint_b_rad;

    attitude = GimbalImu_GetAttitude();
    UpdateAxisFeedback(&feedback.yaw,
                       &yaw_motor,
                       GIMBAL_YAW_CENTER_ECD,
                       GIMBAL_YAW_ECD_DIR,
                       attitude->yaw,
                       attitude->yaw_rate,
                       attitude->ready);
    UpdateAxisFeedback(&feedback.pitch,
                       &pitch_motor,
                       GIMBAL_PITCH_CENTER_ECD,
                       GIMBAL_PITCH_ECD_DIR,
                       attitude->pitch,
                       attitude->pitch_rate,
                       attitude->ready);

    /*
     * 编码器端点是Pitch机械范围的唯一来源。中心值或方向变化后，Debug、
     * 目标软限位和输出保护会同时得到一致的机械角度。
     */
    endpoint_a_rad =
        GetEcdAngleRad(GIMBAL_PITCH_MECH_MIN_ECD,
                       GIMBAL_PITCH_CENTER_ECD,
                       GIMBAL_PITCH_ECD_DIR);
    endpoint_b_rad =
        GetEcdAngleRad(GIMBAL_PITCH_MECH_MAX_ECD,
                       GIMBAL_PITCH_CENTER_ECD,
                       GIMBAL_PITCH_ECD_DIR);
    feedback.pitch_mechanical_min_rad = fminf(endpoint_a_rad,
                                              endpoint_b_rad);
    feedback.pitch_mechanical_max_rad = fmaxf(endpoint_a_rad,
                                              endpoint_b_rad);
    feedback.pitch_soft_min_rad =
        feedback.pitch_mechanical_min_rad
        + GIMBAL_PITCH_LIMIT_MARGIN_RAD;
    feedback.pitch_soft_max_rad =
        feedback.pitch_mechanical_max_rad
        - GIMBAL_PITCH_LIMIT_MARGIN_RAD;
    feedback.pitch_protect_min_rad =
        feedback.pitch_mechanical_min_rad
        + GIMBAL_PITCH_PROTECT_MARGIN_RAD;
    feedback.pitch_protect_max_rad =
        feedback.pitch_mechanical_max_rad
        - GIMBAL_PITCH_PROTECT_MARGIN_RAD;
    feedback.pitch_within_soft_limit =
        (uint8_t)((feedback.pitch.motor_valid != 0U)
                  && (feedback.pitch.motor_angle_rad
                      >= feedback.pitch_soft_min_rad)
                  && (feedback.pitch.motor_angle_rad
                      <= feedback.pitch_soft_max_rad));
    feedback.mechanical_calibrated = GIMBAL_MECHANICAL_CALIBRATED;
    feedback.ready =
        (uint8_t)((feedback.mechanical_calibrated != 0U)
                  && (feedback.yaw.motor_valid != 0U)
                  && (feedback.pitch.motor_valid != 0U)
                  && (feedback.yaw.imu_valid != 0U)
                  && (feedback.pitch.imu_valid != 0U));
    feedback.update_count++;
}

static void ResetAxisControl(GimbalAxisControl_t *axis)
{
    Pid_Reset(&axis->angle_pid);
    Pid_Reset(&axis->rate_pid);
    axis->angle_target_rad = 0.0f;
    axis->mechanical_target_rad = 0.0f;
    axis->rate_feedforward_rad_s = 0.0f;
    axis->rate_target_rad_s = 0.0f;
    axis->current_pid_a = 0.0f;
    axis->feedforward_a = 0.0f;
    axis->current_command_a = 0.0f;
}

static HAL_StatusTypeDef SendZeroCurrent(void)
{
    DJI6020_SetCurrentA(&yaw_motor, 0.0f);
    DJI6020_SetCurrentA(&pitch_motor, 0.0f);
    state.enabled = 0U;
    state.output_active = 0U;
    state.last_send_status = DJI6020_SendCurrent(&motor_bus);
    return state.last_send_status;
}

static void StopControl(GimbalStopReason_t reason)
{
    if ((control.active != 0U) || (control.stop_reason != reason))
    {
        control.stop_count++;
    }
    control.active = 0U;
    control.stop_reason = reason;
    control.pitch_limit_active = 0U;
    control.pitch_limit_direction = 0;
    ResetAxisControl(&control.yaw);
    ResetAxisControl(&control.pitch);
    state.enabled = 0U;
    state.output_active = 0U;
}

/**
 * @brief 将两个姿态目标对齐到使能瞬间的实际反馈。
 *
 * IMU角负责闭环，机械角负责Pitch限位。记录两者偏置后，后续机械目标可以
 * 直接换算为IMU姿态目标，模式切换不会产生回零阶跃。
 */
static void EnableControl(void)
{
    const GimbalAttitude_t *attitude;

    attitude = GimbalImu_GetAttitude();
    ResetAxisControl(&control.yaw);
    ResetAxisControl(&control.pitch);
    control.yaw_imu_offset_rad =
        attitude->yaw_total - feedback.yaw.motor_angle_rad;
    control.pitch_imu_offset_rad =
        attitude->pitch - feedback.pitch.motor_angle_rad;
    control.yaw.mechanical_target_rad = feedback.yaw.motor_angle_rad;
    control.yaw.angle_target_rad = attitude->yaw_total;
    control.pitch.mechanical_target_rad =
        Clamp(feedback.pitch.motor_angle_rad,
              feedback.pitch_soft_min_rad,
              feedback.pitch_soft_max_rad);
    control.pitch.angle_target_rad =
        control.pitch.mechanical_target_rad
        + control.pitch_imu_offset_rad;
    control.active = 1U;
    control.stop_reason = GIMBAL_STOP_NONE;
    control.pitch_limit_active = 0U;
    control.pitch_limit_direction = 0;
    control.enable_count++;
    state.enabled = 1U;
    state.output_active = 1U;
}

/**
 * @brief 退出视觉控制时，把手动目标重新贴合当前姿态。
 *
 * 视觉目标可能仍在远处。重新进入手动模式时从实时反馈继续积分，可避免云台
 * 继续追赶上一帧视觉目标；同时复位串级PID状态，消除模式切换前的积分残留。
 */
static void AlignManualTargets(const GimbalAttitude_t *attitude)
{
    Pid_Reset(&control.yaw.angle_pid);
    Pid_Reset(&control.yaw.rate_pid);
    Pid_Reset(&control.pitch.angle_pid);
    Pid_Reset(&control.pitch.rate_pid);
    control.yaw.mechanical_target_rad = feedback.yaw.motor_angle_rad;
    control.yaw.angle_target_rad = attitude->yaw_total;
    control.pitch.mechanical_target_rad =
        Clamp(feedback.pitch.motor_angle_rad,
              feedback.pitch_soft_min_rad,
              feedback.pitch_soft_max_rad);
    control.pitch.angle_target_rad =
        control.pitch.mechanical_target_rad
        + control.pitch_imu_offset_rad;
}

/** @brief 把视觉世界角转换为当前连续Yaw和受机械限位约束的Pitch目标。 */
static void ApplyVisionTargets(const GimbalModeState_t *mode,
                               const GimbalAttitude_t *attitude)
{
    float yaw_delta_rad;

    /* 选择离当前姿态最近的等价Yaw角，避免跨越-PI/PI时整圈回转。 */
    yaw_delta_rad =
        WrapRad(mode->vision_yaw_target_rad - attitude->yaw);
    control.yaw.angle_target_rad = attitude->yaw_total + yaw_delta_rad;
    control.yaw.mechanical_target_rad =
        feedback.yaw.motor_angle_rad + yaw_delta_rad;

    /* 视觉给出世界Pitch；减去IMU/机械偏置后再施加Pitch软限位。 */
    control.pitch.mechanical_target_rad =
        Clamp(mode->vision_pitch_target_rad
              - control.pitch_imu_offset_rad,
              feedback.pitch_soft_min_rad,
              feedback.pitch_soft_max_rad);
    control.pitch.angle_target_rad =
        control.pitch.mechanical_target_rad
        + control.pitch_imu_offset_rad;
}

static float CalculateYawRateCurrent(const GimbalAttitude_t *attitude,
                                     float rate_target_rad_s)
{
    float current_a;

    control.yaw.rate_target_rad_s = rate_target_rad_s;
    control.yaw.current_pid_a =
        Pid_Calculate(&control.yaw.rate_pid,
                      control.yaw.rate_target_rad_s,
                      attitude->yaw_rate,
                      GIMBAL_CONTROL_DT);
    control.yaw.feedforward_a = 0.0f;
    current_a = Clamp(control.yaw.current_pid_a,
                      -GIMBAL_CURRENT_MAX_A,
                      GIMBAL_CURRENT_MAX_A);
    control.yaw.current_command_a =
        current_a * GIMBAL_YAW_CURRENT_DIR;
    return control.yaw.current_command_a;
}

#if !GIMBAL_YAW_RATE_TUNE_ENABLE
static float CalculateYawCascadeCurrent(const GimbalAttitude_t *attitude,
                                        float rate_feedforward_rad_s)
{
    float rate_target_rad_s;

    rate_target_rad_s =
        Pid_Calculate(&control.yaw.angle_pid,
                      control.yaw.angle_target_rad,
                      attitude->yaw_total,
                      GIMBAL_CONTROL_DT)
        + rate_feedforward_rad_s;
    control.yaw.rate_feedforward_rad_s = rate_feedforward_rad_s;
    rate_target_rad_s =
        Clamp(rate_target_rad_s,
              -GIMBAL_YAW_RATE_MAX_RAD_S,
              GIMBAL_YAW_RATE_MAX_RAD_S);
    return CalculateYawRateCurrent(attitude, rate_target_rad_s);
}
#endif

static float CalculatePitchRateCurrent(const GimbalAttitude_t *attitude,
                                       float rate_target_rad_s)
{
    float current_a;

    control.pitch.rate_target_rad_s = rate_target_rad_s;
    control.pitch.current_pid_a =
        Pid_Calculate(&control.pitch.rate_pid,
                      control.pitch.rate_target_rad_s,
                      attitude->pitch_rate,
                      GIMBAL_CONTROL_DT);
    control.pitch.feedforward_a =
        GIMBAL_PITCH_GRAVITY_A
        * cosf(feedback.pitch.motor_angle_rad);
    current_a =
        Clamp(control.pitch.current_pid_a
              + control.pitch.feedforward_a,
              -GIMBAL_CURRENT_MAX_A,
              GIMBAL_CURRENT_MAX_A);

    /*
     * 软限位约束目标，输出保护则靠近机械端点。由此，云台在软限位处仍可
     * 保留重力平衡电流；保护状态使用回差退出，避免电流在边界高速通断。
     */
    if ((control.pitch_limit_direction > 0)
        && (feedback.pitch.motor_angle_rad
            <= feedback.pitch_protect_max_rad
               - GIMBAL_PITCH_PROTECT_HYST_RAD))
    {
        control.pitch_limit_direction = 0;
    }
    else if ((control.pitch_limit_direction < 0)
             && (feedback.pitch.motor_angle_rad
                 >= feedback.pitch_protect_min_rad
                    + GIMBAL_PITCH_PROTECT_HYST_RAD))
    {
        control.pitch_limit_direction = 0;
    }

    if ((control.pitch_limit_direction == 0)
        && (feedback.pitch.motor_angle_rad
            >= feedback.pitch_protect_max_rad))
    {
        control.pitch_limit_direction = 1;
    }
    else if ((control.pitch_limit_direction == 0)
             && (feedback.pitch.motor_angle_rad
                 <= feedback.pitch_protect_min_rad))
    {
        control.pitch_limit_direction = -1;
    }

    control.pitch_limit_active =
        (uint8_t)(control.pitch_limit_direction != 0);
    if ((control.pitch_limit_direction > 0) && (current_a > 0.0f))
    {
				// 上限保护：保留重力补偿电流
				current_a = control.pitch.feedforward_a;
        Pid_ClearIntegral(&control.pitch.angle_pid);
        Pid_ClearIntegral(&control.pitch.rate_pid);
    }
    else if ((control.pitch_limit_direction < 0) && (current_a < 0.0f))
    {
        current_a = 0.0f;
        Pid_ClearIntegral(&control.pitch.angle_pid);
        Pid_ClearIntegral(&control.pitch.rate_pid);
    }

    control.pitch.current_command_a =
        current_a * GIMBAL_PITCH_CURRENT_DIR;
    return control.pitch.current_command_a;
}

#if !GIMBAL_PITCH_RATE_TUNE_ENABLE
static float CalculatePitchCascadeCurrent(const GimbalAttitude_t *attitude,
                                          float rate_feedforward_rad_s)
{
    float rate_target_rad_s;

    rate_target_rad_s =
        Pid_Calculate(&control.pitch.angle_pid,
                      control.pitch.angle_target_rad,
                      attitude->pitch,
                      GIMBAL_CONTROL_DT)
        + rate_feedforward_rad_s;
    control.pitch.rate_feedforward_rad_s = rate_feedforward_rad_s;
    rate_target_rad_s =
        Clamp(rate_target_rad_s,
              -GIMBAL_PITCH_RATE_MAX_RAD_S,
              GIMBAL_PITCH_RATE_MAX_RAD_S);
    return CalculatePitchRateCurrent(attitude, rate_target_rad_s);
}
#endif

static void RunGimbalControl(uint32_t now_ms)
{
    const GimbalModeState_t *mode;
    const GimbalAttitude_t *attitude;
    HAL_StatusTypeDef send_status;
    float yaw_current_a;
    float pitch_current_a;
#if GIMBAL_YAW_RATE_TUNE_ENABLE
    float yaw_rate_target_rad_s;
#endif
#if GIMBAL_PITCH_RATE_TUNE_ENABLE
    float pitch_rate_target_rad_s;
#endif

    mode = GimbalMode_GetState();
    if (mode->remote_ok == 0U)
    {
        StopControl(GIMBAL_STOP_REMOTE_LOST);
        (void)SendZeroCurrent();
        return;
    }
    if (mode->motion_enabled == 0U)
    {
        StopControl(GIMBAL_STOP_REMOTE_DISABLED);
        (void)SendZeroCurrent();
        return;
    }
    if (feedback.ready == 0U)
    {
        GimbalRearmReason_t reason;

        if (state.yaw_online == 0U)
        {
            reason = GIMBAL_REARM_YAW_OFFLINE;
        }
        else if (state.pitch_online == 0U)
        {
            reason = GIMBAL_REARM_PITCH_OFFLINE;
        }
        else if (state.imu_ready == 0U)
        {
            reason = GIMBAL_REARM_IMU_INVALID;
        }
        else
        {
            reason = GIMBAL_REARM_FEEDBACK_INVALID;
        }
        GimbalCmd_RequireRearm(now_ms, reason);
        StopControl(GIMBAL_STOP_FEEDBACK);
        (void)SendZeroCurrent();
        return;
    }
    if (control.active == 0U)
    {
        EnableControl();
    }

    attitude = GimbalImu_GetAttitude();
		// 实时计算 IMU 世界角度与编码器机械角度的偏置
		control.pitch_imu_offset_rad =
				attitude->pitch - feedback.pitch.motor_angle_rad;
#if GIMBAL_YAW_RATE_TUNE_ENABLE
    /*
     * 调参模式只绕过Yaw角度外环。CH1直接给速度目标，松杆即回到0 rad/s；
     * 角度目标持续跟随反馈，恢复正式串级闭环时不会遗留旧目标。
     */
    control.yaw.mechanical_target_rad = feedback.yaw.motor_angle_rad;
    control.yaw.angle_target_rad = attitude->yaw_total;
    control.yaw.rate_feedforward_rad_s = 0.0f;
    Pid_ClearIntegral(&control.yaw.angle_pid);
    yaw_rate_target_rad_s =
        -mode->manual_yaw_input * GIMBAL_YAW_RATE_TUNE_MAX_RAD_S;
#else
    if (mode->aim_mode == GIMBAL_AIM_VISION)
    {
        if (mode->aim_mode_changed != 0U)
        {
            Pid_Reset(&control.yaw.angle_pid);
            Pid_Reset(&control.yaw.rate_pid);
            Pid_Reset(&control.pitch.angle_pid);
            Pid_Reset(&control.pitch.rate_pid);
        }
        ApplyVisionTargets(mode, attitude);
    }
    else
    {
        if (mode->aim_mode_changed != 0U)
        {
            AlignManualTargets(attitude);
        }
        control.yaw.mechanical_target_rad +=
            mode->manual_yaw_rate_rad_s * GIMBAL_CONTROL_DT;
        control.yaw.angle_target_rad +=
            mode->manual_yaw_rate_rad_s * GIMBAL_CONTROL_DT;
    }
#endif

#if GIMBAL_PITCH_RATE_TUNE_ENABLE
    /*
     * 调参模式只绕过Pitch角度外环。CH2直接给速度目标，松杆即回到0 rad/s；
     * 机械目标持续跟随当前位置，退出调参模式后不会遗留偏离实际的角度目标。
     */
    control.pitch.mechanical_target_rad = feedback.pitch.motor_angle_rad;
    control.pitch.angle_target_rad = attitude->pitch;
    control.pitch.rate_feedforward_rad_s = 0.0f;
    Pid_ClearIntegral(&control.pitch.angle_pid);
    pitch_rate_target_rad_s =
        mode->manual_pitch_input * GIMBAL_PITCH_RATE_TUNE_MAX_RAD_S;
    if (((feedback.pitch.motor_angle_rad >= feedback.pitch_soft_max_rad)
         && (pitch_rate_target_rad_s > 0.0f))
        || ((feedback.pitch.motor_angle_rad <= feedback.pitch_soft_min_rad)
            && (pitch_rate_target_rad_s < 0.0f)))
    {
        pitch_rate_target_rad_s = 0.0f;
    }
#else
if (mode->aim_mode != GIMBAL_AIM_VISION)
{
    // 世界角度目标独立积分
    control.pitch.angle_target_rad =
        Clamp(control.pitch.angle_target_rad
              + mode->manual_pitch_rate_rad_s
                * GIMBAL_CONTROL_DT,
              feedback.pitch_soft_min_rad
                + control.pitch_imu_offset_rad,
              feedback.pitch_soft_max_rad
                + control.pitch_imu_offset_rad);

    // 仅用于记录对应的机械目标角度
    control.pitch.mechanical_target_rad =
        control.pitch.angle_target_rad
        - control.pitch_imu_offset_rad;
}
#endif

#if GIMBAL_YAW_RATE_TUNE_ENABLE
    yaw_current_a =
        CalculateYawRateCurrent(attitude, yaw_rate_target_rad_s);
#else
    yaw_current_a =
        CalculateYawCascadeCurrent(
            attitude,
            (mode->aim_mode == GIMBAL_AIM_VISION)
            ? mode->vision_yaw_rate_target_rad_s
            : 0.0f);
#endif
#if GIMBAL_PITCH_RATE_TUNE_ENABLE
    pitch_current_a =
        CalculatePitchRateCurrent(attitude, pitch_rate_target_rad_s);
#else
    pitch_current_a =
        CalculatePitchCascadeCurrent(
            attitude,
            (mode->aim_mode == GIMBAL_AIM_VISION)
            ? mode->vision_pitch_rate_target_rad_s
            : 0.0f);
#endif
    DJI6020_SetCurrentA(&yaw_motor, yaw_current_a);
    DJI6020_SetCurrentA(&pitch_motor, pitch_current_a);
    state.enabled = 1U;
    state.output_active = 1U;
    send_status = DJI6020_SendCurrent(&motor_bus);
    state.last_send_status = send_status;
    if (send_status != HAL_OK)
    {
        GimbalCmd_RequireRearm(now_ms,
                              GIMBAL_REARM_CAN_TX_ERROR);
        StopControl(GIMBAL_STOP_CAN);
        DJI6020_SetCurrentA(&yaw_motor, 0.0f);
        DJI6020_SetCurrentA(&pitch_motor, 0.0f);
        (void)DJI6020_SendCurrent(&motor_bus);
        state.last_send_status = send_status;
    }
}

/**
 * @brief 发送整车运动命令与云台世界姿态。
 *
 * 0x400和0x401均跟随500 Hz控制周期发送。通信邮箱忙只记录在发送对象中，
 * 不阻塞云台闭环；底盘依靠序号和50 ms超时识别丢帧与链路中断。
 */
static void SendVehicleData(void)
{
    const GimbalModeState_t *mode;
    const GimbalAttitude_t *attitude;
    MCUConnectCommand_t command;
    MCUConnectPose_t pose;

    mode = GimbalMode_GetState();
    attitude = GimbalImu_GetAttitude();

    /*
     * 0x400和0x401均以2 ms周期提交。CAN1三个硬件邮箱已满时，
     * BSP复制第四帧到待发队列，并在邮箱释放中断中立即补发。
     */
    memset(&command, 0, sizeof(command));
    command.mode = (uint8_t)mode->vehicle_mode;
    command.enable = mode->vehicle_enabled;
    command.sticks_centered = mode->vehicle_sticks_centered;
    command.supercap = mode->supercap_requested;
    command.vision = mode->vision_active;
    command.vx_mps = mode->vehicle_vx_mps;
    command.vy_mps = mode->vehicle_vy_mps;
    command.wz_radps = mode->vehicle_wz_rad_s;
    state.command_send_status = MCUConnect_SendCommand(&command);

    memset(&pose, 0, sizeof(pose));
    pose.imu_ready = attitude->ready;
    pose.gimbal_yaw = attitude->yaw;
    pose.gimbal_wz = attitude->yaw_rate;
    state.pose_send_status = MCUConnect_SendPose(&pose);
}

/**
 * 将底盘下发的机器人ID和最近实测弹速交给视觉上行帧。
 * 红方ID位于1..99，蓝方ID从100开始；链路或字段尚未有效时使用config.h
 * 中的默认值，不会影响视觉下行的接收和手动控制。
 */
static void UpdateRefereeConsumers(void)
{
    const MCUConnectState_t *connect;
    const MCUConnectRefereeProjectile_t *projectile;
    VisionColor_t color;
    float shoot_speed_mps;

    connect = MCUConnect_GetState();
    projectile = MCUConnect_GetRefereeProjectile();
    color = (VisionColor_t)VISION_DEFAULT_COLOR;
    shoot_speed_mps = VISION_DEFAULT_SHOOT_SPEED_MPS;

    if (connect->referee_projectile_rx_state.online != 0U)
    {
        if (projectile->robot_id != 0U)
        {
            color = (projectile->robot_id >= 100U)
                    ? VISION_COLOR_BLUE
                    : VISION_COLOR_RED;
        }
        if (projectile->shot_valid != 0U)
        {
            shoot_speed_mps = projectile->shot_speed_mps;
        }
    }

    Vision_SetRobotState(color, shoot_speed_mps);
}

HAL_StatusTypeDef Gimbal_Init(CAN_HandleTypeDef *motor_hcan,
                              CAN_HandleTypeDef *shooter_hcan,
                              SPI_HandleTypeDef *imu_hspi,
                              TIM_HandleTypeDef *heater_htim,
                              UART_HandleTypeDef *vofa_huart,
                              UART_HandleTypeDef *remote_huart,
                              UART_HandleTypeDef *vt03_huart_handle)
{
    uint32_t now_ms;

    memset(&motor_bus, 0, sizeof(motor_bus));
    memset(&yaw_motor, 0, sizeof(yaw_motor));
    memset(&pitch_motor, 0, sizeof(pitch_motor));
    memset(&state, 0, sizeof(state));
    memset(&feedback, 0, sizeof(feedback));
    InitControl();
    state.init_state = GIMBAL_INIT_NOT_STARTED;
    state.last_send_status = HAL_OK;
    state.command_send_status = HAL_OK;
    state.pose_send_status = HAL_OK;
    et07_huart = remote_huart;
    vt03_huart = vt03_huart_handle;

    if (DJI6020_BusInit(&motor_bus, motor_hcan) != HAL_OK)
    {
        state.init_state = GIMBAL_INIT_BUS_FAILED;
        return HAL_ERROR;
    }
    if (DJI6020_Init(&yaw_motor,
                     &motor_bus,
                     GIMBAL_YAW_MOTOR_ID,
                     CAN_RX_FIFO0) != HAL_OK)
    {
        state.init_state = GIMBAL_INIT_YAW_FAILED;
        return HAL_ERROR;
    }
    if (DJI6020_Init(&pitch_motor,
                     &motor_bus,
                     GIMBAL_PITCH_MOTOR_ID,
                     CAN_RX_FIFO0) != HAL_OK)
    {
        state.init_state = GIMBAL_INIT_PITCH_FAILED;
        return HAL_ERROR;
    }
    if (MCUConnect_Init(motor_hcan, MCU_CONNECT_ROLE_GIMBAL) != HAL_OK)
    {
        state.init_state = GIMBAL_INIT_CONNECT_FAILED;
        return HAL_ERROR;
    }
    state.mcu_connect_initialized = 1U;
    if (Shooter_Init(motor_hcan, shooter_hcan) != HAL_OK)
    {
        state.init_state = GIMBAL_INIT_SHOOTER_FAILED;
        return HAL_ERROR;
    }
    if (BSP_CAN_Start(motor_hcan) != HAL_OK)
    {
        state.init_state = GIMBAL_INIT_CAN_FAILED;
        return HAL_ERROR;
    }
    state.can1_started = 1U;
    if (BSP_CAN_Start(shooter_hcan) != HAL_OK)
    {
        state.init_state = GIMBAL_INIT_CAN2_FAILED;
        return HAL_ERROR;
    }
    state.can2_started = 1U;
    state.initialized = 1U;
    now_ms = HAL_GetTick();
    (void)SendZeroCurrent();
    (void)Shooter_SendZero();
    GimbalCmd_Init(now_ms);
    GimbalMode_Init(now_ms);
    (void)Vofa_Init(vofa_huart);
    Debug_Init(&motor_bus, &yaw_motor, &pitch_motor);

    if (ET07_Init(remote_huart) != HAL_OK)
    {
        state.init_state = GIMBAL_INIT_REMOTE_FAILED;
        return HAL_ERROR;
    }

    if (VT03_Init(vt03_huart_handle) != HAL_OK)
    {
        state.init_state = GIMBAL_INIT_VIDEO_REMOTE_FAILED;
        return HAL_ERROR;
    }
    state.vt03_initialized = 1U;

    /*
     * 视觉是当前阶段的可选输入。串口初始化状态写入Debug，但视觉未连接或初始化
     * 失败都不会阻止手动云台和发射机构工作，也不会产生自动瞄准或开火动作。
     */
    if (Vision_Init() == HAL_OK)
    {
        state.vision_initialized = 1U;
    }

    if (GimbalImu_Init(imu_hspi, heater_htim, now_ms) == HAL_OK)
    {
        state.imu_initialized = 1U;
        state.init_state = GIMBAL_INIT_READY;
    }
    else
    {
        state.imu_initialized = 0U;
        state.init_state = GIMBAL_INIT_IMU_FAILED;
    }

    now_ms = HAL_GetTick();
    state.last_control_ms = now_ms;
    next_control_ms = now_ms;
    (void)SendZeroCurrent();
    (void)Shooter_SendZero();
    Debug_Update(now_ms);
    return HAL_OK;
}

static void ControlTask(uint32_t now_ms)
{
    const GimbalAttitude_t *attitude;
    uint32_t start_cycles;

    start_cycles = Dwt_GetCycles();
    state.control_count++;
    state.last_control_ms = now_ms;
    GimbalImu_Update(now_ms);
    attitude = GimbalImu_GetAttitude();
    state.imu_ready = attitude->ready;
    state.yaw_online =
        DJI6020_CheckOnline(&yaw_motor, GIMBAL_MOTOR_TIMEOUT_MS);
    state.pitch_online =
        DJI6020_CheckOnline(&pitch_motor, GIMBAL_MOTOR_TIMEOUT_MS);
    UpdateFeedback();
    ET07_RunOnce(now_ms);
    VT03_RunOnce(now_ms);
    MCUConnect_Update(now_ms, MCU_CONNECT_TIMEOUT_MS);
    UpdateRefereeConsumers();
    Vision_Update(now_ms,
                  attitude->ready,
                  attitude->quaternion,
                  attitude->gyro,
                  attitude->accel,
                  attitude->yaw,
                  attitude->pitch);
    GimbalCmd_Update(now_ms);
    GimbalMode_Update(now_ms,
                      GimbalCmd_Get(),
                      Vision_GetState());
    state.mechanical_calibrated = feedback.mechanical_calibrated;
    state.feedback_ready = feedback.ready;

    RunGimbalControl(now_ms);

    /*
     * 反馈或CAN故障会在云台控制中触发RequireRearm。重新裁决一次可让底盘和
     * 发射机构在同一控制周期看到失能结果，不会多保留一周期旧输出。
     */
    if ((GimbalMode_GetState()->motion_enabled != 0U)
        && (GimbalCmd_Get()->enable == 0U))
    {
        GimbalMode_Update(now_ms,
                          GimbalCmd_Get(),
                          Vision_GetState());
    }
    Shooter_Update(now_ms,
                   GimbalMode_GetState()->shooter_request,
                   MCUConnect_GetState());
    SendVehicleData();
    state.control_time_us = Dwt_GetElapsedUs(start_cycles);
    if (state.control_time_us > state.control_time_max_us)
    {
        state.control_time_max_us = state.control_time_us;
    }
    Debug_Update(now_ms);
    Debug_VofaUpdate(now_ms);
}

void Gimbal_Task(void)
{
    uint32_t now_ms;
    uint32_t late_ms;
    uint32_t missed;

    state.loop_count++;
    if (state.initialized == 0U)
    {
        return;
    }
    now_ms = HAL_GetTick();
    if ((int32_t)(now_ms - next_control_ms) < 0)
    {
        return;
    }

    next_control_ms += GIMBAL_CONTROL_MS;
    if ((int32_t)(now_ms - next_control_ms) >= 0)
    {
        late_ms = now_ms - next_control_ms;
        missed = late_ms / GIMBAL_CONTROL_MS + 1U;
        next_control_ms += missed * GIMBAL_CONTROL_MS;
        state.missed_control_count += missed;
    }
    ControlTask(now_ms);
}

void Gimbal_RxEvent(UART_HandleTypeDef *huart, uint16_t size)
{
    if ((huart != NULL) && (huart == et07_huart))
    {
        ET07_RxEventHandler(size);
    }
    else if ((huart != NULL) && (huart == vt03_huart))
    {
        VT03_RxEventHandler(size);
    }
}

void Gimbal_UARTError(UART_HandleTypeDef *huart)
{
    if ((huart != NULL) && (huart == et07_huart))
    {
        /* 仅记录ISR现场；ET07在下一次控制周期执行DMA恢复。 */
        ET07_UARTErrorHandler(HAL_GetTick(), huart->ErrorCode);
    }
    else if ((huart != NULL) && (huart == vt03_huart))
    {
        VT03_UARTErrorHandler(HAL_GetTick(), huart->ErrorCode);
    }
}

const GimbalState_t *Gimbal_GetState(void)
{
    return &state;
}

const DJI6020_Bus_t *Gimbal_GetMotorBus(void)
{
    return &motor_bus;
}

const DJI6020_t *Gimbal_GetYawMotor(void)
{
    return &yaw_motor;
}

const DJI6020_t *Gimbal_GetPitchMotor(void)
{
    return &pitch_motor;
}

const GimbalFeedback_t *Gimbal_GetFeedback(void)
{
    return &feedback;
}

const GimbalControlState_t *Gimbal_GetControlState(void)
{
    return &control;
}
