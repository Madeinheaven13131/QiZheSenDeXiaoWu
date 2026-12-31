#include "omni/applications/shooter.h"
#include "omni/config.h"
#include <math.h>
#include <string.h>

/*
 * Ported from NEXT-E-infantry_omni(2)/example/Gimbal/Components/shooter/shooter.c.
 * Core old behaviors: fixed-angle indexing, timed target additions, reduction
 * of queued targets on release, feedback-current jam detection, fixed-time
 * one-slot reverse. Only new MCU/CAN, 2 ms tick, manual reverse, and necessary
 * safety/competition integrations are adapted. No V4 speed-mode continuous feed.
 */
static M3508_Bus_t friction_bus;
static M3508_t left_motor;
static M3508_t right_motor;
static M2006_Bus_t feeder_bus;
static M2006_t feeder_motor;
static ShooterState_t state;

static float Clamp(float value, float min_value, float max_value)
{
    if (value < min_value) return min_value;
    if (value > max_value) return max_value;
    return value;
}

static uint8_t TimeReached(uint32_t now_ms, uint32_t deadline_ms)
{
    return (uint8_t)((int32_t)(now_ms - deadline_ms) >= 0);
}

static void InitPid(Pid_t *pid, float kp, float ki, float kd,
                    float out_limit, float i_out_limit, float alpha)
{
    PidParam_t p;
    p.mode = PID_MODE_NORMAL;
    p.kp = kp;
    p.ki = ki;
    p.kd = kd;
    p.alpha = alpha;
    p.integral_limit = ((fabsf(ki) > 0.000001f) && (i_out_limit > 0.0f))
        ? i_out_limit / fabsf(ki) : 0.0f;
    p.output_min = -out_limit;
    p.output_max = out_limit;
    Pid_Init(pid, &p);
}

static void SetMode(ShooterMode_t mode)
{
    state.mode = mode;
}

static void ResetFeederPid(void)
{
    Pid_Reset(&state.feeder.position_pid);
    Pid_Reset(&state.feeder.speed_pid);
    state.feeder.speed_target_rpm = 0.0f;
    state.feeder.current_a = 0.0f;
}

static void TargetAtFeedback(void)
{
    if (feeder_motor.angle_initialized != 0U)
    {
        state.feeder.target_rad = feeder_motor.total_angle_rad;
        state.feeder.target_initialized = 1U;
    }
    ResetFeederPid();
}

/*
 * Old SHOOTER_HOLD / STOP: remove complete pending shot targets, then keep
 * the remaining fraction if less than 3/4 of a step, otherwise back up one
 * step. This is the original index-settling convention, not V4 stop-at-angle.
 */
static void SettleLegacyTarget(float direction)
{
    float lead;
    float whole;
    float remaining;
    if (feeder_motor.angle_initialized == 0U) return;
    lead = direction * (state.feeder.target_rad - feeder_motor.total_angle_rad);
    whole = truncf(lead / SHOOTER_FEEDER_STEP_RAD);
    state.feeder.target_rad -= direction * whole * SHOOTER_FEEDER_STEP_RAD;
    remaining = direction * (state.feeder.target_rad - feeder_motor.total_angle_rad);
    if (remaining >= 0.75f * SHOOTER_FEEDER_STEP_RAD)
        state.feeder.target_rad -= direction * SHOOTER_FEEDER_STEP_RAD;
    ResetFeederPid();
}

static void StopAll(void)
{
    /* Original STOP keeps a nearby indexing target for the next HOLD entry. */
    if ((state.mode != SHOOTER_MODE_DISABLED)
        && (state.mode != SHOOTER_MODE_FAULT))
        SettleLegacyTarget(state.feeder.direction);
    state.fault = SHOOTER_FAULT_NONE;
    SetMode(SHOOTER_MODE_DISABLED);
    state.friction.left_target_rpm = 0.0f;
    state.friction.right_target_rpm = 0.0f;
    state.friction.left_final_rpm = 0.0f;
    state.friction.right_final_rpm = 0.0f;
    state.friction.left_current_a = 0.0f;
    state.friction.right_current_a = 0.0f;
    state.friction.ready = 0U;
    Pid_Reset(&state.friction.left_pid);
    Pid_Reset(&state.friction.right_pid);
    state.feeder.continuous = 0U;
    state.feeder.step_pending = 0U;
    state.feeder.high_current_active = 0U;
    state.feeder.retry_count = 0U;
    state.feeder.lead_limited = 0U;
    state.feeder.progress_rad = 0.0f;
    ResetFeederPid();
    M3508_SetCurrentA(&left_motor, 0.0f);
    M3508_SetCurrentA(&right_motor, 0.0f);
    M2006_SetCurrentA(&feeder_motor, 0.0f);
    state.feeder.active = 0U;
    state.output_active = 0U;
}

static void EnterFault(ShooterFault_t fault)
{
    if ((state.mode != SHOOTER_MODE_FAULT) || (state.fault != fault))
        state.stats.fault_count++;
    state.fault = fault;
    SetMode(SHOOTER_MODE_FAULT);
    state.feeder.continuous = 0U;
    state.feeder.step_pending = 0U;
    state.feeder.high_current_active = 0U;
    state.feeder.lead_limited = 0U;
    TargetAtFeedback();
    M2006_SetCurrentA(&feeder_motor, 0.0f);
    state.feeder.active = 0U;
}

static void UpdateOnline(void)
{
    state.friction.left_online = M3508_CheckOnline(&left_motor, SHOOTER_MOTOR_TIMEOUT_MS);
    state.friction.right_online = M3508_CheckOnline(&right_motor, SHOOTER_MOTOR_TIMEOUT_MS);
    state.friction.online = (uint8_t)((state.friction.left_online != 0U)
                            && (state.friction.right_online != 0U));
    state.feeder.online = M2006_CheckOnline(&feeder_motor, SHOOTER_MOTOR_TIMEOUT_MS);
    state.all_online = (uint8_t)((state.friction.online != 0U)
                      && (state.feeder.online != 0U));
}

/* Retain competition interlocks from the current CAN protocol; old test mode
 * uses the fixed 27 Hz rate. In match mode the old heat-tier schedule applies
 * with real heat limit/cooling, never the old hard-coded maxHeat=500. */
static void UpdateReferee(const MCUConnectState_t *connect)
{
    ShooterReferee_t *r = &state.referee;
    uint32_t reserve;
    memset(&r->heat, 0, sizeof(r->heat));
    memset(&r->projectile, 0, sizeof(r->projectile));
    r->heat_link_online = 0U;
    r->projectile_link_online = 0U;
    r->shoot_freq_hz = (float)SHOOTER_CONTINUOUS_RATE_HZ;
    r->guard_enabled = (uint8_t)((REFEREE_ENFORCEMENT_ENABLE != 0U)
                       && (SHOOTER_REFEREE_GUARD_ENABLE != 0U));
    r->block = SHOOTER_REFEREE_BLOCK_GUARD_DISABLED;
    r->fire_permitted = 1U;
    if (connect != NULL)
    {
        r->heat = connect->referee_heat;
        r->projectile = connect->referee_projectile;
        r->heat_link_online = connect->referee_heat_rx_state.online;
        r->projectile_link_online = connect->referee_projectile_rx_state.online;
    }
    if (r->guard_enabled == 0U) return;

    r->fire_permitted = 0U;
    if (r->heat_link_online == 0U)
        r->block = SHOOTER_REFEREE_BLOCK_HEAT_LINK_OFFLINE;
    else if (r->heat.online == 0U)
        r->block = SHOOTER_REFEREE_BLOCK_REFEREE_OFFLINE;
    else if (r->heat.performance_valid == 0U)
        r->block = SHOOTER_REFEREE_BLOCK_PERFORMANCE_INVALID;
    else if (r->heat.heat_valid == 0U)
        r->block = SHOOTER_REFEREE_BLOCK_HEAT_INVALID;
    else if (r->heat.shooter_output == 0U)
        r->block = SHOOTER_REFEREE_BLOCK_OUTPUT_DISABLED;
    else if (r->projectile_link_online == 0U)
        r->block = SHOOTER_REFEREE_BLOCK_PROJECTILE_LINK_OFFLINE;
    else if (r->projectile.allowance_valid == 0U)
        r->block = SHOOTER_REFEREE_BLOCK_ALLOWANCE_INVALID;
    else if (r->projectile.projectile_allowance_17mm == 0U)
        r->block = SHOOTER_REFEREE_BLOCK_NO_PROJECTILE;
    else
    {
        reserve = (uint32_t)SHOOTER_REFEREE_HEAT_RESERVE
                + (uint32_t)SHOOTER_REFEREE_HEAT_PER_SHOT;
        if ((uint32_t)r->heat.heat + reserve > (uint32_t)r->heat.heat_limit)
            r->block = SHOOTER_REFEREE_BLOCK_HEAT_LIMIT;
        else
            r->block = SHOOTER_REFEREE_BLOCK_NONE;
    }
    if (r->block != SHOOTER_REFEREE_BLOCK_NONE) return;

    /* Original shooterFreqControl's heat tiers. */
    if (r->heat.heat_limit >= 400U)
    {
        if (r->heat.heat <= (float)r->heat.heat_limit * 0.85f
                           - 5.0f * SHOOTER_REFEREE_HEAT_PER_SHOT)
            r->shoot_freq_hz = (float)SHOOTER_CONTINUOUS_RATE_HZ;
        else
            r->shoot_freq_hz = (float)r->heat.cooling / 10.0f;
    }
    else if (r->heat.heat_limit >= 150U)
    {
        if (r->heat.heat <= (float)r->heat.heat_limit * 0.70f
                           - 5.0f * SHOOTER_REFEREE_HEAT_PER_SHOT)
            r->shoot_freq_hz = (float)SHOOTER_CONTINUOUS_RATE_HZ;
        else
            r->shoot_freq_hz = (float)r->heat.cooling / 10.0f;
    }
    else if (r->heat.heat_limit >= 60U)
    {
        r->shoot_freq_hz = (r->heat.heat <= (float)r->heat.heat_limit * 0.70f
                              - 4.0f * SHOOTER_REFEREE_HEAT_PER_SHOT)
                           ? (float)r->heat.cooling / 5.0f
                           : (float)r->heat.cooling / 10.0f;
    }
    else
    {
        r->shoot_freq_hz = (float)r->heat.cooling / 10.0f;
    }
    if (r->shoot_freq_hz <= 0.0f)
    {
        r->block = SHOOTER_REFEREE_BLOCK_HEAT_LIMIT;
        return;
    }
    r->shoot_freq_hz = Clamp(r->shoot_freq_hz, 0.1f,
                             (float)SHOOTER_CONTINUOUS_RATE_HZ);
    r->fire_permitted = 1U;
}

static void RunFriction(uint8_t active)
{
    float delta = SHOOTER_FRICTION_RAMP_RPM_S * GIMBAL_CONTROL_DT;
    float target_left = active ? SHOOTER_FRICTION_SPEED_RPM * SHOOTER_FRICTION_LEFT_DIR : 0.0f;
    float target_right = active ? SHOOTER_FRICTION_SPEED_RPM * SHOOTER_FRICTION_RIGHT_DIR : 0.0f;
    state.friction.left_final_rpm = target_left;
    state.friction.right_final_rpm = target_right;
    state.friction.left_target_rpm += Clamp(target_left - state.friction.left_target_rpm, -delta, delta);
    state.friction.right_target_rpm += Clamp(target_right - state.friction.right_target_rpm, -delta, delta);
    if ((active == 0U) || (state.friction.online == 0U))
    {
        if (active == 0U)
        {
            state.friction.left_target_rpm = 0.0f;
            state.friction.right_target_rpm = 0.0f;
        }
        state.friction.left_current_a = 0.0f;
        state.friction.right_current_a = 0.0f;
        state.friction.ready = 0U;
        Pid_Reset(&state.friction.left_pid);
        Pid_Reset(&state.friction.right_pid);
    }
    else
    {
        state.friction.left_current_a = Pid_Calculate(&state.friction.left_pid,
            state.friction.left_target_rpm, left_motor.speed_rpm, GIMBAL_CONTROL_DT);
        state.friction.right_current_a = Pid_Calculate(&state.friction.right_pid,
            state.friction.right_target_rpm, right_motor.speed_rpm, GIMBAL_CONTROL_DT);
        state.friction.ready = (uint8_t)((fabsf(left_motor.speed_rpm - target_left) < SHOOTER_FRICTION_READY_ERROR_RPM)
                                && (fabsf(right_motor.speed_rpm - target_right) < SHOOTER_FRICTION_READY_ERROR_RPM));
        state.output_active = 1U;
    }
    M3508_SetCurrentA(&left_motor, state.friction.left_current_a);
    M3508_SetCurrentA(&right_motor, state.friction.right_current_a);
}

static void ResetJamTimer(uint32_t now_ms)
{
    state.feeder.motion_started_ms = now_ms;
    state.feeder.high_current_since_ms = 0U;
    state.feeder.high_current_peak_a = 0.0f;
    state.feeder.high_current_active = 0U;
}

static void StartMove(uint32_t now_ms, uint8_t reverse)
{
    state.feeder.reverse = reverse;
    state.feeder.direction = reverse ? -SHOOTER_FEEDER_DIRECTION : SHOOTER_FEEDER_DIRECTION;
    state.feeder.step_pending = 1U;
    state.feeder.retry_reference_rad = feeder_motor.total_angle_rad;
    state.feeder.progress_rad = 0.0f;
    state.feeder.lead_limited = 0U;
    ResetJamTimer(now_ms);
    SetMode(SHOOTER_MODE_MOVING);
}

/*
 * Append one legacy indexing step only while the queued target remains within
 * the configured lead. When the limit is reached, next_shot_ms stays due, so
 * the same step is appended as soon as the motor catches up.
 */
static uint8_t AddStep(uint32_t now_ms, uint8_t reverse)
{
    float direction = reverse ? -SHOOTER_FEEDER_DIRECTION : SHOOTER_FEEDER_DIRECTION;
    float next_lead_rad;

    state.feeder.lead_rad = direction
        * (state.feeder.target_rad - feeder_motor.total_angle_rad);
    next_lead_rad = state.feeder.lead_rad + SHOOTER_FEEDER_STEP_RAD;
    /* A single edge always owns exactly one step; only repeated additions can
     * build an unbounded backlog and therefore pass through the lead limiter. */
    if ((state.feeder.continuous != 0U)
        && (next_lead_rad > state.feeder.lead_limit_rad))
    {
        if (state.feeder.lead_limited == 0U)
            state.stats.lead_limit_count++;
        state.feeder.lead_limited = 1U;
        return 0U;
    }

    state.feeder.lead_limited = 0U;
    if (state.feeder.step_pending == 0U) StartMove(now_ms, reverse);
    state.feeder.target_rad += state.feeder.direction * SHOOTER_FEEDER_STEP_RAD;
    state.feeder.lead_rad = next_lead_rad;
    state.feeder.next_shot_ms = now_ms + (uint32_t)(1000.0f
        / (reverse ? (float)SHOOTER_REVERSE_RATE_HZ : state.referee.shoot_freq_hz)
        + 0.5f);
    if (reverse != 0U)
    {
        state.feeder.last_reverse_cause = (state.feeder.continuous != 0U)
            ? SHOOTER_REVERSE_CAUSE_MANUAL_CONTINUOUS
            : SHOOTER_REVERSE_CAUSE_MANUAL_SINGLE;
        state.stats.reverse_step_count++;
    }
    else state.stats.shot_command_count++;
    return 1U;
}

static void ReleaseFeed(uint32_t now_ms)
{
    uint8_t was_reverse = state.feeder.reverse;
    state.feeder.continuous = 0U;
    /* Keep single-shot command alive after the upstream edge becomes SPIN. */
    if (state.feeder.step_pending != 0U && state.feeder.next_shot_ms == 0U)
        return;
    SettleLegacyTarget(was_reverse ? -SHOOTER_FEEDER_DIRECTION : SHOOTER_FEEDER_DIRECTION);
    state.feeder.step_pending = 0U;
    state.feeder.lead_limited = 0U;
    ResetJamTimer(now_ms);
    SetMode(SHOOTER_MODE_IDLE);
}

static void StartUnjam(uint32_t now_ms, ShooterReverseCause_t cause)
{
    if (state.feeder.retry_count >= SHOOTER_LEGACY_JAM_MAX_RETRIES)
    {
        EnterFault(SHOOTER_FAULT_FEEDER_JAM);
        return;
    }
    state.stats.jam_detect_count++;
    state.stats.unjam_start_count++;
    if (cause == SHOOTER_REVERSE_CAUSE_JAM_LOW_SPEED)
        state.stats.unjam_low_speed_count++;
    else
        state.stats.unjam_while_moving_count++;
    state.feeder.retry_count++;
    state.feeder.last_reverse_cause = cause;
    state.feeder.continuous = 0U;
    /* Drop all queued targets before the fixed one-step reverse, as old code did. */
    SettleLegacyTarget(state.feeder.direction);
    state.feeder.reverse_target_rad = state.feeder.target_rad
        - state.feeder.direction * SHOOTER_FEEDER_STEP_RAD;
    state.feeder.target_rad = state.feeder.reverse_target_rad;
    state.feeder.reverse_started_ms = now_ms;
    state.feeder.high_current_active = 0U;
    state.feeder.high_current_since_ms = 0U;
    state.feeder.lead_limited = 0U;
    ResetFeederPid();
    SetMode(SHOOTER_MODE_UNJAM);
}

static void FinishUnjam(uint32_t now_ms)
{
    /* Clear the old reverse target backlog and retain one nearby slot target. */
    SettleLegacyTarget(-state.feeder.direction);
    ResetJamTimer(now_ms);
    state.feeder.step_pending = 0U;
    state.feeder.next_shot_ms = 0U;
    state.feeder.lead_limited = 0U;
    state.feeder.progress_rad = 0.0f;
    SetMode(SHOOTER_MODE_IDLE);
}

/*
 * A successful unjam is confirmed by both elapsed time and real movement in
 * the commanded direction. This allows continuous fire to recover its retry
 * budget without waiting for a moving position target to be fully caught.
 */
static void UpdateRetryRecovery(uint32_t now_ms)
{
    state.feeder.progress_rad = state.feeder.direction
        * (feeder_motor.total_angle_rad - state.feeder.retry_reference_rad);
    if ((state.feeder.retry_count == 0U)
        || (state.mode != SHOOTER_MODE_MOVING)
        || (state.feeder.step_pending == 0U))
        return;
    if ((uint32_t)(now_ms - state.feeder.motion_started_ms)
        < SHOOTER_LEGACY_RECOVERY_CONFIRM_MS)
        return;
    if (state.feeder.progress_rad
        < SHOOTER_LEGACY_RECOVERY_PROGRESS_SHOTS * SHOOTER_FEEDER_STEP_RAD)
        return;

    state.feeder.retry_count = 0U;
    state.feeder.retry_reference_rad = feeder_motor.total_angle_rad;
    state.feeder.progress_rad = 0.0f;
    state.stats.retry_recovered_count++;
    ResetJamTimer(now_ms);
}

/*
 * Retain the legacy current-only trigger while recording enough context to
 * tell a real low-speed jam from a high-current event during valid motion.
 */
static void CheckLegacyJam(uint32_t now_ms)
{
    float current_abs;
    float directed_speed_rpm;
    ShooterReverseCause_t cause;

    if ((state.mode != SHOOTER_MODE_MOVING)
        || (state.feeder.step_pending == 0U))
        return;
    if ((uint32_t)(now_ms - state.feeder.motion_started_ms) < SHOOTER_LEGACY_JAM_GRACE_MS)
        return;
    current_abs = fabsf(feeder_motor.current_a);
    if (current_abs > SHOOTER_LEGACY_JAM_CURRENT_A)
    {
        if (state.feeder.high_current_active == 0U)
        {
            state.feeder.high_current_active = 1U;
            state.feeder.high_current_since_ms = now_ms;
            state.feeder.high_current_peak_a = current_abs;
            state.stats.high_current_event_count++;
        }
        else
        {
            if (current_abs > state.feeder.high_current_peak_a)
                state.feeder.high_current_peak_a = current_abs;
            if ((uint32_t)(now_ms - state.feeder.high_current_since_ms)
                >= SHOOTER_LEGACY_JAM_CONFIRM_MS)
            {
                directed_speed_rpm = state.feeder.direction * feeder_motor.speed_rpm;
                cause = (directed_speed_rpm <= SHOOTER_LEGACY_JAM_CLASSIFY_SPEED_RPM)
                    ? SHOOTER_REVERSE_CAUSE_JAM_LOW_SPEED
                    : SHOOTER_REVERSE_CAUSE_JAM_WHILE_MOVING;

                state.feeder.jam_trigger_current_a = feeder_motor.current_a;
                state.feeder.jam_trigger_peak_current_a = state.feeder.high_current_peak_a;
                state.feeder.jam_trigger_speed_rpm = feeder_motor.speed_rpm;
                state.feeder.jam_trigger_directed_rpm = directed_speed_rpm;
                state.feeder.jam_trigger_position_error_rad = state.feeder.position_error_rad;
                state.feeder.jam_trigger_lead_rad = state.feeder.lead_rad;
                state.feeder.jam_trigger_progress_rad = state.feeder.progress_rad;
                state.feeder.jam_trigger_ms = now_ms;
                state.feeder.jam_trigger_motion_ms = now_ms - state.feeder.motion_started_ms;
                state.feeder.jam_trigger_high_current_ms =
                    now_ms - state.feeder.high_current_since_ms;
                state.feeder.jam_trigger_retry_count = state.feeder.retry_count;
                StartUnjam(now_ms, cause);
            }
        }
    }
    else
    {
        if (state.feeder.high_current_active != 0U)
            state.stats.high_current_cancel_count++;
        state.feeder.high_current_active = 0U;
        state.feeder.high_current_peak_a = 0.0f;
    }
}

static void RunFeederPid(float speed_limit, float current_limit)
{
    state.feeder.position_error_rad = state.feeder.target_rad - feeder_motor.total_angle_rad;
    state.feeder.lead_rad = state.feeder.direction * state.feeder.position_error_rad;
    state.feeder.speed_target_rpm = Clamp(
        Pid_Calculate(&state.feeder.position_pid,
                      state.feeder.target_rad, feeder_motor.total_angle_rad, GIMBAL_CONTROL_DT),
        -speed_limit, speed_limit);
    state.feeder.current_a = Clamp(Pid_Calculate(&state.feeder.speed_pid,
           state.feeder.speed_target_rpm, feeder_motor.speed_rpm, GIMBAL_CONTROL_DT),
           -current_limit, current_limit);
    M2006_SetCurrentA(&feeder_motor, state.feeder.current_a);
    state.feeder.active = 1U;
    state.output_active = 1U;
}

static uint8_t AtTarget(void)
{
    return (uint8_t)(fabsf(state.feeder.target_rad - feeder_motor.total_angle_rad)
                     < SHOOTER_LEGACY_DONE_RAD);
}

static void RunFeeder(uint32_t now_ms)
{
    uint8_t pending = state.feeder.step_pending;
    if (state.feeder.online == 0U || feeder_motor.angle_initialized == 0U)
    {
        state.feeder.active = 0U;
        state.feeder.current_a = 0.0f;
        M2006_SetCurrentA(&feeder_motor, 0.0f);
        return;
    }
    if (state.mode == SHOOTER_MODE_UNJAM)
    {
        RunFeederPid(SHOOTER_FEEDER_SPEED_MAX_RPM, SHOOTER_FEEDER_CURRENT_MAX_A);
        if ((uint32_t)(now_ms - state.feeder.reverse_started_ms)
            >= SHOOTER_LEGACY_UNJAM_MS)
            FinishUnjam(now_ms);
        return;
    }
    if ((state.mode == SHOOTER_MODE_FAULT)
        || (state.mode == SHOOTER_MODE_DISABLED))
    {
        state.feeder.active = 0U;
        M2006_SetCurrentA(&feeder_motor, 0.0f);
        return;
    }

    /* Preserve old cascade in both HOLD and FIRE. Manual reverse uses the same PID. */
    RunFeederPid(SHOOTER_FEEDER_SPEED_MAX_RPM, SHOOTER_FEEDER_CURRENT_MAX_A);
    UpdateRetryRecovery(now_ms);
    if ((pending != 0U) && (AtTarget() != 0U))
    {
        state.feeder.step_pending = 0U;
        if (state.feeder.retry_count != 0U)
            state.stats.retry_recovered_count++;
        state.feeder.retry_count = 0U;
        state.feeder.lead_limited = 0U;
        ResetJamTimer(now_ms);
        if (state.feeder.continuous == 0U)
            SetMode(SHOOTER_MODE_IDLE);
    }
    if ((pending != 0U) && (state.feeder.step_pending != 0U))
        CheckLegacyJam(now_ms);
}

static void SendOutputs(void)
{
    state.friction_send_status = M3508_SendCurrent(&friction_bus);
    state.feeder_send_status = M2006_SendCurrent(&feeder_bus);
}

HAL_StatusTypeDef Shooter_Init(CAN_HandleTypeDef *feeder_hcan,
                               CAN_HandleTypeDef *friction_hcan)
{
    memset(&friction_bus, 0, sizeof(friction_bus));
    memset(&left_motor, 0, sizeof(left_motor));
    memset(&right_motor, 0, sizeof(right_motor));
    memset(&feeder_bus, 0, sizeof(feeder_bus));
    memset(&feeder_motor, 0, sizeof(feeder_motor));
    memset(&state, 0, sizeof(state));
    state.init_state = SHOOTER_INIT_NOT_STARTED;
    if (M3508_BusInit(&friction_bus, friction_hcan) != HAL_OK)
    { state.init_state = SHOOTER_INIT_FRICTION_BUS_FAILED; return HAL_ERROR; }
    if (M3508_Init(&left_motor, &friction_bus, SHOOTER_FRICTION_LEFT_ID, CAN_RX_FIFO0) != HAL_OK)
    { state.init_state = SHOOTER_INIT_LEFT_FAILED; return HAL_ERROR; }
    if (M3508_Init(&right_motor, &friction_bus, SHOOTER_FRICTION_RIGHT_ID, CAN_RX_FIFO0) != HAL_OK)
    { state.init_state = SHOOTER_INIT_RIGHT_FAILED; return HAL_ERROR; }
    if (M2006_BusInit(&feeder_bus, feeder_hcan) != HAL_OK)
    { state.init_state = SHOOTER_INIT_FEEDER_BUS_FAILED; return HAL_ERROR; }
    if (M2006_Init(&feeder_motor, &feeder_bus, SHOOTER_FEEDER_ID, CAN_RX_FIFO0) != HAL_OK)
    { state.init_state = SHOOTER_INIT_FEEDER_FAILED; return HAL_ERROR; }

    InitPid(&state.friction.left_pid, SHOOTER_FRICTION_SPEED_KP,
            SHOOTER_FRICTION_SPEED_KI, SHOOTER_FRICTION_SPEED_KD,
            SHOOTER_FRICTION_CURRENT_MAX_A, SHOOTER_FRICTION_SPEED_I_MAX_A,
            SHOOTER_FRICTION_PID_D_ALPHA);
    InitPid(&state.friction.right_pid, SHOOTER_FRICTION_SPEED_KP,
            SHOOTER_FRICTION_SPEED_KI, SHOOTER_FRICTION_SPEED_KD,
            SHOOTER_FRICTION_CURRENT_MAX_A, SHOOTER_FRICTION_SPEED_I_MAX_A,
            SHOOTER_FRICTION_PID_D_ALPHA);
    InitPid(&state.feeder.position_pid, SHOOTER_FEEDER_POSITION_KP,
            SHOOTER_FEEDER_POSITION_KI, SHOOTER_FEEDER_POSITION_KD,
            SHOOTER_FEEDER_SPEED_MAX_RPM, 0.0f, SHOOTER_FEEDER_PID_D_ALPHA);
    InitPid(&state.feeder.speed_pid, SHOOTER_FEEDER_SPEED_KP,
            SHOOTER_FEEDER_SPEED_KI, SHOOTER_FEEDER_SPEED_KD,
            SHOOTER_FEEDER_CURRENT_MAX_A, SHOOTER_FEEDER_SPEED_I_MAX_A,
            SHOOTER_FEEDER_PID_D_ALPHA);
    state.request = SHOOTER_REQUEST_STOP;
    state.previous_request = SHOOTER_REQUEST_STOP;
    state.mode = SHOOTER_MODE_DISABLED;
    state.fault = SHOOTER_FAULT_NONE;
    state.feeder.direction = SHOOTER_FEEDER_DIRECTION;
    state.feeder.lead_limit_rad = SHOOTER_LEGACY_MAX_LEAD_SHOTS
        * SHOOTER_FEEDER_STEP_RAD;
    state.referee.shoot_freq_hz = (float)SHOOTER_CONTINUOUS_RATE_HZ;
    state.initialized = 1U;
    state.init_state = SHOOTER_INIT_READY;
    return HAL_OK;
}

static uint8_t RequestReverse(ShooterRequest_t request)
{
    return (uint8_t)((request == SHOOTER_REQUEST_REVERSE_IDLE)
                  || (request == SHOOTER_REQUEST_REVERSE_SINGLE)
                  || (request == SHOOTER_REQUEST_REVERSE_CONTINUOUS));
}

void Shooter_Update(uint32_t now_ms, ShooterRequest_t request,
                    const MCUConnectState_t *connect)
{
    uint8_t reverse;
    uint8_t single_edge;
    uint8_t continuous;
    uint8_t spin;
    if (state.initialized == 0U) return;
    state.request = request;
    state.output_active = 0U;
    UpdateOnline();
    /* The old code used a zero-based delta encoder. The new driver stores
     * an absolute multi-turn angle from its first CAN feedback frame. */
    if ((state.feeder.target_initialized == 0U)
        && (feeder_motor.angle_initialized != 0U))
        TargetAtFeedback();
    UpdateReferee(connect);
    reverse = RequestReverse(request);
    single_edge = (uint8_t)(((request == SHOOTER_REQUEST_SINGLE)
                       || (request == SHOOTER_REQUEST_REVERSE_SINGLE))
                       && (request != state.previous_request));
    continuous = (uint8_t)((request == SHOOTER_REQUEST_CONTINUOUS)
                         || (request == SHOOTER_REQUEST_REVERSE_CONTINUOUS));
    spin = (uint8_t)((reverse == 0U) && (request != SHOOTER_REQUEST_STOP));

    if (request == SHOOTER_REQUEST_STOP)
    {
        StopAll();
        SendOutputs();
        state.previous_request = request;
        state.stats.update_count++;
        return;
    }
    if (state.mode == SHOOTER_MODE_FAULT)
    {
        uint8_t keep_friction = (uint8_t)((state.fault == SHOOTER_FAULT_FEEDER_JAM)
                                 || (state.fault == SHOOTER_FAULT_FEEDER_OFFLINE));
        RunFriction((uint8_t)((spin != 0U) && (state.friction.online != 0U)
                                  && (keep_friction != 0U)));
        M2006_SetCurrentA(&feeder_motor, 0.0f);
        SendOutputs();
        state.previous_request = request;
        state.stats.update_count++;
        return;
    }
    if ((state.friction.online == 0U) && (spin != 0U))
        EnterFault(SHOOTER_FAULT_FRICTION_OFFLINE);
    if ((state.feeder.online == 0U) && ((single_edge != 0U)
       || (continuous != 0U) || (state.feeder.step_pending != 0U)))
        EnterFault(SHOOTER_FAULT_FEEDER_OFFLINE);

    if (state.mode != SHOOTER_MODE_FAULT)
    {
        RunFriction(spin);
        /* Old HOLD and FIRE did not require friction.ready for every step. */
        if ((request == SHOOTER_REQUEST_REVERSE_IDLE)
            || (request == SHOOTER_REQUEST_SPIN))
        {
            if (state.feeder.continuous != 0U)
                ReleaseFeed(now_ms);
        }
        if ((state.mode != SHOOTER_MODE_UNJAM) && (single_edge != 0U))
        {
            if ((reverse != 0U) || (state.referee.fire_permitted != 0U))
            {
                if (state.feeder.step_pending == 0U)
                {
                    StartMove(now_ms, reverse);
                    state.feeder.continuous = 0U;
                    /* Special marker: do not immediately truncate an edge-triggered shot. */
                    state.feeder.next_shot_ms = 0U;
                    AddStep(now_ms, reverse);
                    state.feeder.next_shot_ms = 0U;
                    state.stats.single_edge_count++;
                }
                else state.stats.reject_count++;
            }
            else state.stats.reject_count++;
        }
        if ((state.mode != SHOOTER_MODE_UNJAM) && (continuous != 0U))
        {
            if ((reverse != 0U) || (state.referee.fire_permitted != 0U))
            {
                if (state.feeder.continuous == 0U && state.feeder.step_pending == 0U)
                {
                    state.feeder.continuous = 1U;
                    state.feeder.reverse = reverse;
                    state.feeder.next_shot_ms = now_ms;
                }
                if ((state.feeder.continuous != 0U)
                    && (state.feeder.reverse == reverse)
                    && TimeReached(now_ms, state.feeder.next_shot_ms))
                    AddStep(now_ms, reverse);
            }
            else if (state.feeder.continuous != 0U)
                ReleaseFeed(now_ms);
        }
        /* Single remains active until the old position setpoint is reached. */
        RunFeeder(now_ms);
    }
    else
    {
        RunFriction((uint8_t)(spin && state.friction.online));
        M2006_SetCurrentA(&feeder_motor, 0.0f);
    }
    SendOutputs();
    if ((state.friction_send_status != HAL_OK)
        || (state.feeder_send_status != HAL_OK))
    {
        EnterFault(SHOOTER_FAULT_CAN);
        RunFriction(0U);
        M2006_SetCurrentA(&feeder_motor, 0.0f);
        SendOutputs();
    }
    state.previous_request = request;
    state.stats.update_count++;
}

HAL_StatusTypeDef Shooter_SendZero(void)
{
    if (state.initialized == 0U) return HAL_ERROR;
    state.request = SHOOTER_REQUEST_STOP;
    state.previous_request = SHOOTER_REQUEST_STOP;
    StopAll();
    /* Emergency zero must never leave a stored shot target to be executed. */
    TargetAtFeedback();
    SendOutputs();
    state.stats.zero_send_count++;
    return ((state.friction_send_status == HAL_OK)
        && (state.feeder_send_status == HAL_OK)) ? HAL_OK : HAL_ERROR;
}

const ShooterState_t *Shooter_GetState(void) { return &state; }
const M3508_Bus_t *Shooter_GetFrictionBus(void) { return &friction_bus; }
const M3508_t *Shooter_GetLeftMotor(void) { return &left_motor; }
const M3508_t *Shooter_GetRightMotor(void) { return &right_motor; }
const M2006_Bus_t *Shooter_GetFeederBus(void) { return &feeder_bus; }
const M2006_t *Shooter_GetFeederMotor(void) { return &feeder_motor; }
