#ifndef OMNI_APPLICATIONS_SHOOTER_H
#define OMNI_APPLICATIONS_SHOOTER_H

#include "omni/algorithms/pid.h"
#include "omni/drivers/mcu_connect.h"
#include "omni/drivers/motor_m2006.h"
#include "omni/drivers/motor_m3508.h"
#include <stdint.h>

/* The upstream gimbal_mode.c request ABI is unchanged. */
typedef enum {
    SHOOTER_REQUEST_STOP = 0,
    SHOOTER_REQUEST_SPIN,
    SHOOTER_REQUEST_SINGLE,
    SHOOTER_REQUEST_CONTINUOUS,
    SHOOTER_REQUEST_REVERSE_IDLE,
    SHOOTER_REQUEST_REVERSE_SINGLE,
    SHOOTER_REQUEST_REVERSE_CONTINUOUS
} ShooterRequest_t;

typedef enum {
    SHOOTER_INIT_NOT_STARTED = 0,
    SHOOTER_INIT_FRICTION_BUS_FAILED,
    SHOOTER_INIT_LEFT_FAILED,
    SHOOTER_INIT_RIGHT_FAILED,
    SHOOTER_INIT_FEEDER_BUS_FAILED,
    SHOOTER_INIT_FEEDER_FAILED,
    SHOOTER_INIT_READY
} ShooterInitState_t;

/* Old shooter STOP / HOLD / FIRE semantics; UNJAM only for old reverse maneuver. */
typedef enum {
    SHOOTER_MODE_DISABLED = 0,
    SHOOTER_MODE_IDLE,
    SHOOTER_MODE_MOVING,
    SHOOTER_MODE_UNJAM,
    SHOOTER_MODE_FAULT
} ShooterMode_t;

typedef enum {
    SHOOTER_FAULT_NONE = 0,
    SHOOTER_FAULT_FRICTION_OFFLINE,
    SHOOTER_FAULT_FEEDER_OFFLINE,
    SHOOTER_FAULT_FEEDER_JAM,
    SHOOTER_FAULT_CAN
} ShooterFault_t;

/* Last physical reverse-motion source, retained in Watch after the event. */
typedef enum {
    SHOOTER_REVERSE_CAUSE_NONE = 0,
    SHOOTER_REVERSE_CAUSE_MANUAL_SINGLE,
    SHOOTER_REVERSE_CAUSE_MANUAL_CONTINUOUS,
    SHOOTER_REVERSE_CAUSE_JAM_LOW_SPEED,
    SHOOTER_REVERSE_CAUSE_JAM_WHILE_MOVING
} ShooterReverseCause_t;

typedef enum {
    SHOOTER_REFEREE_BLOCK_NONE = 0,
    SHOOTER_REFEREE_BLOCK_GUARD_DISABLED,
    SHOOTER_REFEREE_BLOCK_HEAT_LINK_OFFLINE,
    SHOOTER_REFEREE_BLOCK_REFEREE_OFFLINE,
    SHOOTER_REFEREE_BLOCK_PERFORMANCE_INVALID,
    SHOOTER_REFEREE_BLOCK_HEAT_INVALID,
    SHOOTER_REFEREE_BLOCK_OUTPUT_DISABLED,
    SHOOTER_REFEREE_BLOCK_PROJECTILE_LINK_OFFLINE,
    SHOOTER_REFEREE_BLOCK_ALLOWANCE_INVALID,
    SHOOTER_REFEREE_BLOCK_NO_PROJECTILE,
    SHOOTER_REFEREE_BLOCK_HEAT_LIMIT
} ShooterRefereeBlock_t;

typedef struct {
    Pid_t left_pid;
    Pid_t right_pid;
    float left_target_rpm;
    float right_target_rpm;
    float left_final_rpm;
    float right_final_rpm;
    float left_current_a;
    float right_current_a;
    uint8_t left_online;
    uint8_t right_online;
    uint8_t online;
    uint8_t ready;             /* Watch only: no new READY shooting gate */
} ShooterFriction_t;

typedef struct {
    Pid_t position_pid;
    Pid_t speed_pid;
    float target_rad;          /* Rotor-side continuous angle setpoint */
    float position_error_rad;  /* target_rad - motor feedback, rad */
    float lead_rad;            /* Target lead along commanded direction, rad */
    float lead_limit_rad;      /* Configured maximum target lead, rad */
    float speed_target_rpm;
    float current_a;
    float progress_rad;        /* Forward progress since this move started, rad */
    float direction;           /* Current commanded direction: +1 or -1 */
    float high_current_peak_a; /* Peak absolute current in current threshold event */
    float jam_trigger_current_a;       /* Signed feedback current at last trigger */
    float jam_trigger_peak_current_a;  /* Absolute peak current before trigger */
    float jam_trigger_speed_rpm;       /* Signed rotor speed at last trigger */
    float jam_trigger_directed_rpm;    /* Speed projected onto commanded direction */
    float jam_trigger_position_error_rad;
    float jam_trigger_lead_rad;
    float jam_trigger_progress_rad;
    float reverse_target_rad;
    float retry_reference_rad; /* Feedback reference used by retry recovery */
    uint32_t next_shot_ms;
    uint32_t motion_started_ms;
    uint32_t high_current_since_ms;
    uint32_t reverse_started_ms;
    uint32_t jam_trigger_ms;
    uint32_t jam_trigger_motion_ms;
    uint32_t jam_trigger_high_current_ms;
    ShooterReverseCause_t last_reverse_cause;
    uint8_t online;
    uint8_t active;
    uint8_t target_initialized;  /* New driver absolute encoder first-frame alignment */
    uint8_t reverse;
    uint8_t continuous;
    uint8_t step_pending;
    uint8_t retry_count;
    uint8_t jam_trigger_retry_count;
    uint8_t high_current_active;
    uint8_t lead_limited;      /* A due step is waiting for the motor to catch up */
} ShooterFeeder_t;

typedef struct {
    MCUConnectRefereeHeat_t heat;
    MCUConnectRefereeProjectile_t projectile;
    ShooterRefereeBlock_t block;
    float shoot_freq_hz;
    uint8_t guard_enabled;
    uint8_t fire_permitted;
    uint8_t heat_link_online;
    uint8_t projectile_link_online;
} ShooterReferee_t;

typedef struct {
    uint32_t update_count;
    uint32_t shot_command_count;  /* Count of targets issued, NOT confirmed shots */
    uint32_t single_edge_count;
    uint32_t reverse_step_count;
    uint32_t lead_limit_count;      /* Lead limiter entry count, not loop count */
    uint32_t high_current_event_count;
    uint32_t high_current_cancel_count;
    uint32_t jam_detect_count;
    uint32_t unjam_start_count;
    uint32_t unjam_low_speed_count;
    uint32_t unjam_while_moving_count;
    uint32_t retry_recovered_count; /* Retry counter cleared by valid movement */
    uint32_t reject_count;
    uint32_t fault_count;
    uint32_t zero_send_count;
} ShooterStats_t;

typedef struct {
    ShooterInitState_t init_state;
    ShooterRequest_t request;
    ShooterRequest_t previous_request;
    ShooterMode_t mode;
    ShooterFault_t fault;
    ShooterFriction_t friction;
    ShooterFeeder_t feeder;
    ShooterReferee_t referee;
    ShooterStats_t stats;
    HAL_StatusTypeDef friction_send_status;
    HAL_StatusTypeDef feeder_send_status;
    uint8_t initialized;
    uint8_t all_online;
    uint8_t output_active;
} ShooterState_t;

HAL_StatusTypeDef Shooter_Init(CAN_HandleTypeDef *feeder_hcan, CAN_HandleTypeDef *friction_hcan);
void Shooter_Update(uint32_t now_ms, ShooterRequest_t request, const MCUConnectState_t *connect);
HAL_StatusTypeDef Shooter_SendZero(void);
const ShooterState_t *Shooter_GetState(void);
const M3508_Bus_t *Shooter_GetFrictionBus(void);
const M3508_t *Shooter_GetLeftMotor(void);
const M3508_t *Shooter_GetRightMotor(void);
const M2006_Bus_t *Shooter_GetFeederBus(void);
const M2006_t *Shooter_GetFeederMotor(void);

#endif
