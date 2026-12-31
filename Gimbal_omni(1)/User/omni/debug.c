#include "omni/debug.h"
#include "omni/config.h"

#include <math.h>
#include <string.h>

#define VOFA_SHOOTER_CHANNEL_CAPACITY  (8U)
#define VOFA_TEST_CHANNEL_COUNT         (2U)
#define VOFA_TEST_WAVE_PERIOD_MS        (1000U)
#define VOFA_TWO_PI                     (6.28318530718f)

#if (VOFA_TEST_MODE != CONFIG_DISABLED) \
    && (VOFA_TEST_MODE != CONFIG_ENABLED)
#error "VOFA_TEST_MODE must be CONFIG_DISABLED or CONFIG_ENABLED"
#endif

#if (VOFA_CHANNEL_COUNT == 0U) \
    || (VOFA_CHANNEL_COUNT > VOFA_SHOOTER_CHANNEL_CAPACITY)
#error "VOFA_CHANNEL_COUNT must be in the range 1..8 for this channel map"
#endif

Debug_t debug;
static DebugConfig_t config_snapshot;

/** 将编译期菜单参数集中到Watch只读快照；初始化后不再改写。 */
static void InitConfigSnapshot(void)
{
    config_snapshot.referee_mode = REFEREE_MODE;
    config_snapshot.referee_enforcement_enabled =
        REFEREE_ENFORCEMENT_ENABLE;
    config_snapshot.shooter_referee_guard_enabled =
        SHOOTER_REFEREE_GUARD_ENABLE;
    config_snapshot.mechanical_calibrated =
        GIMBAL_MECHANICAL_CALIBRATED;
    config_snapshot.input_source = GIMBAL_INPUT_SOURCE;
    config_snapshot.remote_yaw_rate_rad_s =
        GIMBAL_REMOTE_YAW_RATE_RAD_S;
    config_snapshot.remote_pitch_rate_rad_s =
        GIMBAL_REMOTE_PITCH_RATE_RAD_S;
    config_snapshot.video_mouse_yaw_scale =
        GIMBAL_VIDEO_MOUSE_YAW_SCALE;
    config_snapshot.video_mouse_pitch_scale =
        GIMBAL_VIDEO_MOUSE_PITCH_SCALE;
    config_snapshot.yaw_rate_max_rad_s = GIMBAL_YAW_RATE_MAX_RAD_S;
    config_snapshot.pitch_rate_max_rad_s =
        GIMBAL_PITCH_RATE_MAX_RAD_S;
    config_snapshot.gimbal_current_max_a = GIMBAL_CURRENT_MAX_A;
    config_snapshot.pitch_limit_margin_rad =
        GIMBAL_PITCH_LIMIT_MARGIN_RAD;
    config_snapshot.pitch_protect_margin_rad =
        GIMBAL_PITCH_PROTECT_MARGIN_RAD;
    config_snapshot.pitch_protect_hyst_rad =
        GIMBAL_PITCH_PROTECT_HYST_RAD;
    config_snapshot.pitch_gravity_a = GIMBAL_PITCH_GRAVITY_A;
    config_snapshot.friction_speed_rpm = SHOOTER_FRICTION_SPEED_RPM;
    config_snapshot.continuous_rate_hz = SHOOTER_CONTINUOUS_RATE_HZ;
    config_snapshot.continuous_interval_ms =
        SHOOTER_CONTINUOUS_INTERVAL_MS;
    config_snapshot.reverse_rate_hz = SHOOTER_REVERSE_RATE_HZ;
    config_snapshot.reverse_interval_ms = SHOOTER_REVERSE_INTERVAL_MS;
    config_snapshot.reverse_speed_max_rpm =
        SHOOTER_REVERSE_SPEED_MAX_RPM;
    config_snapshot.reverse_current_max_a =
        SHOOTER_REVERSE_CURRENT_MAX_A;
    config_snapshot.feeder_ecd_per_shot = SHOOTER_FEEDER_ECD_PER_SHOT;
    config_snapshot.yaw_motor_id = GIMBAL_YAW_MOTOR_ID;
    config_snapshot.pitch_motor_id = GIMBAL_PITCH_MOTOR_ID;
    config_snapshot.pitch_center_ecd = GIMBAL_PITCH_CENTER_ECD;
}

/* 把中断更新的电机对象整理成Watch中便于连续观察的平铺快照。 */
static void CopyMotor(DebugGimbalMotor_t *dst,
                      const DJI6020_t *src)
{
    dst->id = src->id;
    dst->online = src->online;
    dst->ecd = src->ecd;
    dst->speed_raw = src->speed_raw;
    dst->current_raw = src->current_raw;
    dst->temperature_c = src->temperature_c;
    dst->angle_rad = src->angle_rad;
    dst->total_angle_rad = src->total_angle_rad;
    dst->speed_rpm = src->speed_rpm;
    dst->current_a = src->current_a;
    dst->current_command_a = src->current_command_a;
    dst->can_id = src->rx.id;
    dst->rx_count = src->rx.receive_count;
    dst->rx_interval_ms = src->rx.receive_interval_ms;
    dst->last_update_ms = src->last_update_ms;
}

void Debug_Init(const DJI6020_Bus_t *bus,
                const DJI6020_t *yaw_motor,
                const DJI6020_t *pitch_motor)
{
    /* 指针在初始化后保持稳定，避免500 Hz任务反复绑定模块对象。 */
    memset(&debug, 0, sizeof(debug));
    InitConfigSnapshot();
    debug.config = &config_snapshot;
    debug.state = Gimbal_GetState();
    debug.bus = bus;
    debug.yaw_motor = yaw_motor;
    debug.pitch_motor = pitch_motor;
    debug.feedback = Gimbal_GetFeedback();
    debug.control = Gimbal_GetControlState();
    debug.rc = ET07_GetData();
    debug.vt03 = VT03_GetData();
    debug.command = GimbalCmd_Get();
    debug.mode = GimbalMode_GetState();
    debug.connect = MCUConnect_GetState();
    debug.vision = Vision_GetState();
    debug.vofa = Vofa_GetState();
    debug.shooter = Shooter_GetState();
    debug.friction_bus = Shooter_GetFrictionBus();
    debug.friction_left = Shooter_GetLeftMotor();
    debug.friction_right = Shooter_GetRightMotor();
    debug.feeder_bus = Shooter_GetFeederBus();
    debug.feeder = Shooter_GetFeederMotor();
    debug.can1_tx_queue = BSP_CAN_TxQueue_GetState(bus->hcan);
    debug.can2_tx_queue = BSP_CAN_TxQueue_GetState(
        debug.friction_bus->hcan);
    debug.imu = BMI088_GetData();
    debug.imu_ctrl = GimbalImu_GetState();
    debug.attitude = GimbalImu_GetAttitude();
    debug.safety_locked = 1U;
}

void Debug_Update(uint32_t now_ms)
{
    if ((debug.yaw_motor == NULL) || (debug.pitch_motor == NULL))
    {
        return;
    }

    CopyMotor(&debug.yaw, debug.yaw_motor);
    CopyMotor(&debug.pitch, debug.pitch_motor);
    debug.all_online =
        (uint8_t)((debug.yaw.online != 0U)
                  && (debug.pitch.online != 0U));
    /* enabled和output_active任一为0，都表示非零输出通道仍被锁定。 */
    debug.safety_locked =
        (uint8_t)((debug.state == NULL)
                  || (debug.state->enabled == 0U)
                  || (debug.state->output_active == 0U));
    debug.now_ms = now_ms;
}

void Debug_VofaUpdate(uint32_t now_ms)
{
#if VOFA_ENABLE == CONFIG_ENABLED
#if VOFA_TEST_MODE == CONFIG_ENABLED
    float channels[VOFA_TEST_CHANNEL_COUNT];
    float phase_rad;

    if (Vofa_IsDue(now_ms) == 0U)
    {
        return;
    }

    /* 1 Hz、单位幅值、相差90度，便于首次连接时直接核对波形和通道顺序。 */
    phase_rad = (float)(now_ms % VOFA_TEST_WAVE_PERIOD_MS)
                * VOFA_TWO_PI / (float)VOFA_TEST_WAVE_PERIOD_MS;
    channels[0] = sinf(phase_rad);
    channels[1] = cosf(phase_rad);
    Vofa_Update(now_ms, channels, VOFA_TEST_CHANNEL_COUNT);
#else
    float channels[VOFA_SHOOTER_CHANNEL_CAPACITY];

    if (Vofa_IsDue(now_ms) == 0U)
    {
        return;
    }
    if ((debug.shooter == NULL) || (debug.feeder == NULL))
    {
        return;
    }

    /* 本数组只决定监测对象和通道顺序；JustFloat封装由VOFA驱动完成。 */
    channels[0] = debug.shooter->feeder.target_rad;
    channels[1] = debug.feeder->total_angle_rad;
    channels[2] = debug.shooter->feeder.speed_target_rpm;
    channels[3] = debug.feeder->speed_rpm;
    channels[4] = debug.shooter->feeder.current_a;
    channels[5] = debug.feeder->current_a;
    channels[6] = (float)debug.shooter->mode;
    channels[7] =
        (float)debug.shooter->feeder.high_current_active;

    Vofa_Update(now_ms, channels, VOFA_CHANNEL_COUNT);
#endif
#else
    (void)now_ms;
#endif
}
