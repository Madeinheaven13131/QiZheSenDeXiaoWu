#include "omni/debug.h"

#include "omni/applications/chassis_cmd.h"
#include "omni/config.h"

Debug_t debug;
static DebugConfig_t config_snapshot;

/** 将编译期菜单参数集中到Watch只读快照；初始化后不再改写。 */
static void InitConfigSnapshot(void)
{
    config_snapshot.referee_mode = REFEREE_MODE;
    config_snapshot.referee_enforcement_enabled =
        REFEREE_ENFORCEMENT_ENABLE;
    config_snapshot.power_limit_enabled = CHASSIS_POWER_LIMIT_ENABLE;
    config_snapshot.supercap_enabled = SUPERCAP_ENABLE;
    config_snapshot.spin_field_control_enabled =
        VEHICLE_SPIN_FIELD_CONTROL_ENABLE;
    config_snapshot.ramp_enabled = CHASSIS_RAMP_ENABLE;
    config_snapshot.translation_priority_enabled =
        CHASSIS_TRANSLATION_PRIORITY_ENABLE;
    config_snapshot.vehicle_max_vx_mps = VEHICLE_MAX_VX_MPS;
    config_snapshot.vehicle_max_vy_mps = VEHICLE_MAX_VY_MPS;
    config_snapshot.vehicle_spin_wz_rad_s = VEHICLE_SPIN_WZ_RAD_S;
    config_snapshot.vehicle_stick_expo = VEHICLE_STICK_EXPO;
    config_snapshot.xy_accel_mps2 = VEHICLE_XY_ACCEL_MPS2;
    config_snapshot.xy_decel_mps2 = VEHICLE_XY_DECEL_MPS2;
    config_snapshot.wz_accel_rad_s2 = VEHICLE_WZ_ACCEL_RAD_S2;
    config_snapshot.wz_decel_rad_s2 = VEHICLE_WZ_DECEL_RAD_S2;
    config_snapshot.follow_wz_max_rad_s =
        CHASSIS_FOLLOW_WZ_MAX_RAD_S;
    config_snapshot.fallback_power_w = CHASSIS_POWER_FALLBACK_W;
    config_snapshot.supercap_max_extra_power_w =
        SUPERCAP_MAX_EXTRA_POWER_W;
    config_snapshot.supercap_timeout_ms = SUPERCAP_TIMEOUT_MS;
    config_snapshot.supercap_tx_period_ms = SUPERCAP_TX_PERIOD_MS;
    config_snapshot.wheel_radius_m = CHASSIS_WHEEL_RADIUS_M;
    config_snapshot.rotation_radius_m = CHASSIS_ROTATION_RADIUS_M;
    config_snapshot.yaw_motor_id = GIMBAL_YAW_MOTOR_ID;
    config_snapshot.yaw_center_ecd = GIMBAL_YAW_CENTER_ECD;
    config_snapshot.yaw_ecd_dir = GIMBAL_YAW_ECD_DIR;
}

/** 从真实电机对象提取本次轮序检查需要的少量数据。 */
static void CopyMotor(DebugMotor_t *dst,
                      const M3508_t *src)
{
    dst->id = src->id;
    dst->online = src->online;
    dst->ecd = src->ecd;
    dst->speed_rpm = src->speed_rpm;
    dst->can_id = src->rx.id;
    dst->rx_count = src->rx.receive_count;
}

static void UpdateWheels(void)
{
    if (debug.motor == NULL)
    {
        return;
    }

    CopyMotor(&debug.wheel.fl, &debug.motor[CHASSIS_WHEEL_FL]);
    CopyMotor(&debug.wheel.fr, &debug.motor[CHASSIS_WHEEL_FR]);
    CopyMotor(&debug.wheel.rl, &debug.motor[CHASSIS_WHEEL_RL]);
    CopyMotor(&debug.wheel.rr, &debug.motor[CHASSIS_WHEEL_RR]);
}

static void UpdateYaw(void)
{
    const ChassisCtrlState_t *ctrl = Chassis_GetState();

    debug.yaw.relative_yaw = ctrl->relative_yaw;
    debug.yaw.relative_wz = ctrl->relative_wz;
    debug.yaw.gimbal_yaw = ctrl->gimbal_yaw;
    debug.yaw.gimbal_wz = ctrl->gimbal_wz;
    debug.yaw.chassis_yaw = ctrl->chassis_yaw;
    debug.yaw.chassis_wz = ctrl->chassis_wz;
    debug.yaw.ecd_delta = ctrl->yaw_ecd_delta;

    if (debug.yaw_motor == NULL)
    {
        debug.yaw.id = 0U;
        debug.yaw.online = 0U;
        debug.yaw.ecd = 0U;
        debug.yaw.speed_rpm = 0.0f;
        debug.yaw.can_id = 0U;
        debug.yaw.rx_count = 0U;
        return;
    }

    debug.yaw.id = debug.yaw_motor->id;
    debug.yaw.online = debug.yaw_motor->online;
    debug.yaw.ecd = debug.yaw_motor->ecd;
    debug.yaw.speed_rpm = debug.yaw_motor->speed_rpm;
    debug.yaw.can_id = debug.yaw_motor->rx.id;
    debug.yaw.rx_count = debug.yaw_motor->rx.receive_count;
}

/** 复制一份裁判系统快照，使Watch中可以直接展开debug.ref。 */
static void UpdateReferee(void)
{
    debug.ref = *Referee_GetData();
}

void Debug_Init(const M3508_Bus_t *bus,
                const M3508_t motor[CHASSIS_WHEEL_NUM])
{
    InitConfigSnapshot();
    debug.config = &config_snapshot;
#ifdef CHASSIS_VEHICLE
    debug.rc = NULL;
    debug.imu = NULL;
    debug.imu_ctrl = NULL;
    debug.att = NULL;
    debug.vehicle_build = 1U;
#else
    debug.rc = ET07_GetData();
    debug.imu = BMI088_GetData();
    debug.imu_ctrl = ChassisImu_GetState();
    debug.att = ChassisImu_GetAttitude();
    debug.vehicle_build = 0U;
#endif
    debug.input = Chassis_GetInputCommand();
    debug.cmd = Chassis_GetCommand();
    debug.ctrl = Chassis_GetState();
    debug.power = ChassisPower_GetState();
    debug.supercap = Supercap_GetState();
    debug.pid = Chassis_GetSpeedPid();
    debug.wz_pid = Chassis_GetWzPid();
    debug.yaw_pid = Chassis_GetYawPid();
    debug.motor = motor;
    debug.bus = bus;
    debug.yaw_motor = Chassis_GetYawMotor();
    debug.connect = MCUConnect_GetState();
    UpdateWheels();
    UpdateYaw();
    UpdateReferee();
}

void Debug_Update(uint32_t now_ms,
                  uint32_t loop_count,
                  uint32_t control_count)
{
    const ChassisCtrlState_t *ctrl = Chassis_GetState();

    debug.safety = Chassis_GetSafetyState();
    debug.source_ok = Chassis_SourceOk() ? 1U : 0U;
    debug.remote_ok = debug.source_ok;
    debug.sticks_center = Chassis_SticksCentered() ? 1U : 0U;
    debug.pose_loop_active =
        ((ctrl->wz_loop_active != 0U)
         || (ctrl->yaw_hold_active != 0U)) ? 1U : 0U;
    debug.control_frame = ctrl->command_frame;
    debug.degrade_reason = ctrl->degrade_reason;
    UpdateWheels();
    UpdateYaw();
    UpdateReferee();
    debug.now_ms = now_ms;
    debug.loop_count = loop_count;
    debug.control_count = control_count;
}
