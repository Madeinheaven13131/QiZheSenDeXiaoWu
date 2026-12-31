#include "omni/applications/chassis.h"

#include "omni/config.h"
#include "omni/debug.h"
#include "omni/algorithms/imu.h"
#include "omni/algorithms/omni.h"
#include "omni/algorithms/ramp.h"
#include "omni/applications/chassis_cmd.h"
#include "omni/applications/chassis_imu.h"
#include "omni/applications/chassis_power.h"
#include "omni/drivers/et07.h"
#include "omni/drivers/motor_dji6020.h"
#include "omni/drivers/motor_m3508.h"
#include "omni/drivers/referee.h"
#include "omni/drivers/mcu_connect.h"
#include "omni/drivers/supercap.h"
#include "omni/utils/bsp_can.h"

#include <stddef.h>
#include <string.h>

#define PI       (3.1415926f)
#define TWO_PI   (6.2831853f)

static const uint8_t motor_id[CHASSIS_WHEEL_NUM] =
{
    MOTOR_ID_FL,
    MOTOR_ID_FR,
    MOTOR_ID_RL,
    MOTOR_ID_RR
};

static const float motor_dir[CHASSIS_WHEEL_NUM] =
{
    MOTOR_DIR_FL,
    MOTOR_DIR_FR,
    MOTOR_DIR_RL,
    MOTOR_DIR_RR
};

static M3508_Bus_t motor_bus;
static M3508_t motor[CHASSIS_WHEEL_NUM];
static Pid_t speed_pid[CHASSIS_WHEEL_NUM];
static Pid_t wz_pid;
static Pid_t yaw_pid;
static ChassisCtrlState_t ctrl;
static ChassisMode yaw_pid_mode;

static ChassisSafetyState safety_state;
static ChassisCommand safe_cmd;
static uint32_t arming_start_ms;
static bool input_source_ok;
static bool input_sticks_centered;

static UART_HandleTypeDef *remote_uart;
static UART_HandleTypeDef *referee_uart;
static UART_HandleTypeDef *supercap_uart;
static uint32_t control_last_ms;
static uint32_t supercap_tx_last_ms;
static uint32_t loop_count;
static uint32_t control_count;

#ifdef CHASSIS_VEHICLE
static DJI6020_Bus_t yaw_bus;
static DJI6020_t yaw_motor;
static Imu_t vehicle_att;
static ChassisCommand vehicle_cmd;
static uint32_t status_last_ms;
static uint8_t referee_tx_slot;
static uint8_t video_tx_slot;
#endif

static HAL_StatusTypeDef Motor_Init(CAN_HandleTypeDef *hcan);
static void Motor_UpdateOnline(void);
static void Ctrl_Init(void);
static void Ctrl_Update(const ChassisCommand *cmd,
                        const Imu_t *imu,
                        float relative_yaw,
                        uint8_t relative_ready);
static void Safety_Init(uint32_t now_ms);
static void Safety_Update(uint32_t now_ms,
                          const ChassisCommand *request,
                          bool source_ok,
                          bool sticks_centered);
static ChassisTripReason GetTripReason(void);
static void RecordSafetyTrip(uint32_t now_ms);
static float WrapAngle(float angle);
static void Supercap_UpdateTx(uint32_t now_ms);
static float ClampValue(float value,
                        float limit);
static float ApplyExternalPidLimit(Pid_t *pid,
                                   float value,
                                   float limit);

#ifdef CHASSIS_VEHICLE
static HAL_StatusTypeDef Vehicle_Init(CAN_HandleTypeDef *hcan,
                                      uint32_t now_ms);
static void Vehicle_Update(uint32_t now_ms);
static void Vehicle_SendStatus(uint32_t now_ms);
#endif

/* ==================== 对外入口 ==================== */

HAL_StatusTypeDef Chassis_Init(CAN_HandleTypeDef *motor_hcan,
                               CAN_HandleTypeDef *vehicle_hcan,
                               UART_HandleTypeDef *remote_huart,
                               UART_HandleTypeDef *ref_huart,
                               UART_HandleTypeDef *cap_huart,
                               SPI_HandleTypeDef *hspi,
                               TIM_HandleTypeDef *htim,
                               uint32_t now_ms)
{
    referee_uart = ref_huart;
    supercap_uart =
        (SUPERCAP_ENABLE != 0U) ? cap_huart : NULL;
    if ((Motor_Init(motor_hcan) != HAL_OK)
        || (Referee_Init(ref_huart) != HAL_OK)
        || ((SUPERCAP_ENABLE != 0U)
            && (Supercap_Init(cap_huart) != HAL_OK)))
    {
        return HAL_ERROR;
    }

#ifdef CHASSIS_VEHICLE
    remote_uart = NULL;
    (void)remote_huart;
    (void)hspi;
    (void)htim;
    if (Vehicle_Init(vehicle_hcan, now_ms) != HAL_OK)
    {
        return HAL_ERROR;
    }
#else
    remote_uart = remote_huart;
    (void)vehicle_hcan;
    if (ET07_Init(remote_huart) != HAL_OK)
    {
        return HAL_ERROR;
    }

    /* IMU或温控失败时保留底盘基础功能，具体原因可通过debug观察。 */
    (void)ChassisImu_Init(hspi, htim, now_ms);
    ChassisCmd_Init(now_ms);
#endif

    loop_count = 0U;
    control_count = 0U;
    control_last_ms = now_ms;
    supercap_tx_last_ms = now_ms;
    input_source_ok = false;
    input_sticks_centered = false;
    Safety_Init(now_ms);
    ChassisPower_Init();
    Debug_Init(&motor_bus, motor);
    Debug_Update(now_ms, 0U, 0U);
    return HAL_OK;
}

void Chassis_RunOnce(uint32_t now_ms)
{
#ifndef CHASSIS_VEHICLE
    ET07_RunOnce(now_ms);
#endif
    Referee_RunOnce(now_ms);
    if (SUPERCAP_ENABLE != 0U)
    {
        Supercap_RunOnce(now_ms);
        Supercap_UpdateTx(now_ms);
    }
    loop_count++;

    if (now_ms - control_last_ms < CTRL_MS)
    {
        return;
    }

    control_count++;
    control_last_ms = now_ms;

    /* 每个控制周期依次完成反馈、输入、安全、执行和调试状态更新。 */
    Motor_UpdateOnline();

#ifdef CHASSIS_VEHICLE
    Vehicle_Update(now_ms);
    Safety_Update(now_ms,
                  &vehicle_cmd,
                  input_source_ok,
                  input_sticks_centered);
    Ctrl_Update(&safe_cmd,
                &vehicle_att,
                ctrl.relative_yaw,
                ctrl.yaw_online);
    Vehicle_SendStatus(now_ms);
#else
    ChassisImu_Update(now_ms);
    ChassisCmd_Update(now_ms);
    input_source_ok = ChassisCmd_RemoteOk() && (ctrl.all_online != 0U);
    input_sticks_centered = ChassisCmd_SticksCentered();
    Safety_Update(now_ms,
                  ChassisCmd_Get(),
                  input_source_ok,
                  input_sticks_centered);
    Ctrl_Update(&safe_cmd,
                ChassisImu_GetAttitude(),
                0.0f,
                0U);
#endif
    Debug_Update(now_ms, loop_count, control_count);
}

void Chassis_RxEvent(UART_HandleTypeDef *huart,
                     uint16_t size)
{
    if (huart == remote_uart)
    {
        ET07_RxEventHandler(size);
    }
    else if (huart == referee_uart)
    {
        Referee_RxEventHandler(size);
    }
    else if (huart == supercap_uart)
    {
        Supercap_RxEventHandler(size);
    }
}

/**
 * 旧控制器每10 ms接收一次裁判底盘供电状态和功率上限。
 * 裁判0x0201暂不可用时发送明确的备用值，使超电自身仍能稳定工作和恢复通信。
 */
static void Supercap_UpdateTx(uint32_t now_ms)
{
    const RefereeData_t *referee;
    uint8_t chassis_output;
    uint16_t power_limit_w;

    if ((SUPERCAP_ENABLE == 0U)
        || ((uint32_t)(now_ms - supercap_tx_last_ms)
            < SUPERCAP_TX_PERIOD_MS))
    {
        return;
    }
    supercap_tx_last_ms = now_ms;

    referee = Referee_GetData();
    if ((referee != NULL)
        && (referee->online != 0U)
        && (referee->status_valid != 0U)
        && (referee->power_limit_w > 0U))
    {
        chassis_output = referee->chassis_output;
        power_limit_w = referee->power_limit_w;
    }
    else
    {
        chassis_output = SUPERCAP_FALLBACK_CHASSIS_OUTPUT;
        power_limit_w = SUPERCAP_FALLBACK_POWER_LIMIT_W;
    }

    (void)Supercap_SendStatus(chassis_output,
                              power_limit_w,
                              now_ms);
}

/* ==================== 电机初始化 ==================== */

static HAL_StatusTypeDef Motor_Init(CAN_HandleTypeDef *hcan)
{
    uint8_t i;

    if (M3508_BusInit(&motor_bus, hcan) != HAL_OK)
    {
        return HAL_ERROR;
    }

    for (i = 0U; i < CHASSIS_WHEEL_NUM; i++)
    {
        if (M3508_Init(&motor[i],
                       &motor_bus,
                       motor_id[i],
                       CAN_RX_FIFO0) != HAL_OK)
        {
            return HAL_ERROR;
        }
    }

    if (BSP_CAN_Start(hcan) != HAL_OK)
    {
        return HAL_ERROR;
    }

    Ctrl_Init();
    return HAL_OK;
}

/** 每个控制周期统一刷新四轮反馈和在线状态，安全门与控制器共用该结果。 */
static void Motor_UpdateOnline(void)
{
    uint8_t i;

    ctrl.all_online = 1U;
    for (i = 0U; i < CHASSIS_WHEEL_NUM; i++)
    {
        ctrl.motor_online[i] =
            M3508_CheckOnline(&motor[i], MOTOR_TIMEOUT_MS);
        ctrl.feedback_rpm[i] = motor[i].speed_rpm;
        if (ctrl.motor_online[i] == 0U)
        {
            ctrl.all_online = 0U;
        }
    }
}

#ifdef CHASSIS_VEHICLE

/** 注册大Yaw和两条云台下行报文后，再统一启动CAN1。 */
static HAL_StatusTypeDef Vehicle_Init(CAN_HandleTypeDef *hcan,
                                      uint32_t now_ms)
{
    memset(&vehicle_att, 0, sizeof(vehicle_att));
    memset(&vehicle_cmd, 0, sizeof(vehicle_cmd));
    vehicle_cmd.mode = CHASSIS_DISABLED;
    vehicle_cmd.frame = CHASSIS_FRAME_GIMBAL;
    vehicle_cmd.timestamp_ms = now_ms;
    status_last_ms = now_ms;
    referee_tx_slot = 0U;
    video_tx_slot = 0U;

    if ((DJI6020_BusInit(&yaw_bus, hcan) != HAL_OK)
        || (DJI6020_Init(&yaw_motor,
                         &yaw_bus,
                         YAW_MOTOR_ID,
                         CAN_RX_FIFO0) != HAL_OK)
        || (MCUConnect_Init(hcan, MCU_CONNECT_ROLE_CHASSIS) != HAL_OK)
        || (BSP_CAN_Start(hcan) != HAL_OK))
    {
        return HAL_ERROR;
    }

    return HAL_OK;
}

/**
 * 云台发送的是自身世界Yaw和角速度，大Yaw编码器给出云台相对底盘的角度。
 * 两组量相减后得到底盘世界Yaw和底盘实际角速度。
 */
static void Vehicle_Update(uint32_t now_ms)
{
    const MCUConnectState_t *link;
    const MCUConnectCommand_t *command;
    const MCUConnectPose_t *pose;
    int32_t ecd_delta;

    MCUConnect_Update(now_ms, MCU_CONNECT_TIMEOUT_MS);
    link = MCUConnect_GetState();
    command = MCUConnect_GetCommand();
    pose = MCUConnect_GetPose();

    ctrl.yaw_online =
        DJI6020_CheckOnline(&yaw_motor, YAW_TIMEOUT_MS);

    if (ctrl.yaw_online != 0U)
    {
        ecd_delta = (int32_t)yaw_motor.ecd - (int32_t)YAW_CENTER_ECD;
        if (ecd_delta > 4096)
        {
            ecd_delta -= 8192;
        }
        else if (ecd_delta < -4096)
        {
            ecd_delta += 8192;
        }

        ctrl.yaw_ecd_delta = (int16_t)ecd_delta;
        ctrl.relative_yaw =
            WrapAngle((float)ecd_delta * TWO_PI / 8192.0f * YAW_DIR);
        ctrl.relative_wz =
            yaw_motor.speed_rpm * TWO_PI / 60.0f * YAW_DIR;
    }

    ctrl.gimbal_yaw = WrapAngle(pose->gimbal_yaw);
    ctrl.gimbal_wz = pose->gimbal_wz;
    ctrl.pose_ready =
        ((link->pose_rx_state.online != 0U)
         && (pose->imu_ready != 0U)
         && (ctrl.yaw_online != 0U)) ? 1U : 0U;

    if (ctrl.pose_ready != 0U)
    {
        ctrl.chassis_yaw =
            WrapAngle(ctrl.gimbal_yaw - ctrl.relative_yaw);
        ctrl.chassis_wz = ctrl.gimbal_wz - ctrl.relative_wz;
        vehicle_att.yaw = ctrl.chassis_yaw;
        vehicle_att.yaw_total = ctrl.chassis_yaw;
        vehicle_att.wz = ctrl.chassis_wz;
        vehicle_att.wz_raw = ctrl.chassis_wz;
        vehicle_att.dt = CTRL_DT;
        vehicle_att.ready = 1U;
        vehicle_att.update_count++;
    }
    else
    {
        vehicle_att.ready = 0U;
    }

    vehicle_cmd.mode = (ChassisMode)command->mode;
    vehicle_cmd.frame =
        (vehicle_cmd.mode == CHASSIS_FIELD_ORIENTED)
        ? CHASSIS_FRAME_FIELD
        : CHASSIS_FRAME_GIMBAL;
    vehicle_cmd.enable = (command->enable != 0U);
    vehicle_cmd.vx_mps = ClampValue(command->vx_mps, MAX_VX);
    vehicle_cmd.vy_mps = ClampValue(command->vy_mps, MAX_VY);
    vehicle_cmd.wz_radps = ClampValue(command->wz_radps, WZ_OUT_MAX);
    vehicle_cmd.timestamp_ms = link->command_rx_state.last_update_ms;
    vehicle_cmd.sequence = command->sequence;

    if ((!vehicle_cmd.enable)
        || (vehicle_cmd.mode == CHASSIS_DISABLED))
    {
        vehicle_cmd.enable = false;
        vehicle_cmd.vx_mps = 0.0f;
        vehicle_cmd.vy_mps = 0.0f;
        vehicle_cmd.wz_radps = 0.0f;
    }

    input_sticks_centered = (command->sticks_centered != 0U);
    input_source_ok =
        (link->command_rx_state.online != 0U)
        && (ctrl.yaw_online != 0U)
        && (ctrl.all_online != 0U);

    /* 地面坐标和指定航向依赖完整姿态，姿态失联后必须重新解锁。 */
    if (((vehicle_cmd.mode == CHASSIS_FIELD_ORIENTED)
         || (vehicle_cmd.mode == CHASSIS_HEADING_HOLD))
        && (ctrl.pose_ready == 0U))
    {
        input_source_ok = false;
    }

    ctrl.degraded =
        ((link->command_rx_state.online != 0U)
         && (ctrl.yaw_online != 0U)
         && (ctrl.pose_ready == 0U)) ? 1U : 0U;

    ctrl.degrade_reason = CHASSIS_DEGRADE_NONE;
    if (ctrl.degraded != 0U)
    {
        ctrl.degrade_reason =
            (link->pose_rx_state.online == 0U)
            ? CHASSIS_DEGRADE_POSE_TIMEOUT
            : CHASSIS_DEGRADE_IMU_INVALID;
    }
}

/**
 * 每10 ms发送底盘状态、一个裁判快照和一帧图传输入。0x410/0x411以及
 * 0x412/0x413分别交替，因此每类数据周期均为20 ms。
 */
static void Vehicle_SendStatus(uint32_t now_ms)
{
    MCUConnectStatus_t status;
    MCUConnectRefereeHeat_t referee_heat;
    MCUConnectRefereeProjectile_t referee_projectile;
    MCUConnectMouse_t mouse;
    MCUConnectKeyboard_t keyboard;
    const MCUConnectState_t *link;
    const RefereeData_t *referee;
    uint8_t i;

    if ((uint32_t)(now_ms - status_last_ms) < MCU_CONNECT_STATUS_MS)
    {
        return;
    }
    status_last_ms = now_ms;

    memset(&status, 0, sizeof(status));
    link = MCUConnect_GetState();
    referee = Referee_GetData();
    status.mode = (uint8_t)safe_cmd.mode;
    status.safety = (uint8_t)safety_state;
    status.output_active = ctrl.output_active;
    status.command_online = link->command_rx_state.online;
    status.pose_online = ctrl.pose_ready;
    status.yaw_online = ctrl.yaw_online;
    status.all_motor_online = ctrl.all_online;
    status.referee_online = referee->online;
    status.degraded = ctrl.degraded;

    for (i = 0U; i < CHASSIS_WHEEL_NUM; i++)
    {
        if (ctrl.motor_online[i] != 0U)
        {
            status.motor_online_mask |= (uint8_t)(1U << i);
        }
    }

    status.wheel_scale_permille =
        (uint16_t)(ClampValue(ctrl.wheel_scale, 1.0f) * 1000.0f);
    (void)MCUConnect_SendStatus(&status);

    if (referee_tx_slot == 0U)
    {
        memset(&referee_heat, 0, sizeof(referee_heat));
        referee_heat.online = referee->online;
        referee_heat.performance_valid =
            (uint8_t)((referee->online != 0U)
                      && (referee->status_valid != 0U));
        referee_heat.heat_valid =
            (uint8_t)((referee->online != 0U)
                      && (referee->heat_valid != 0U));
        referee_heat.shooter_output =
            (uint8_t)((referee->online != 0U)
                      && (referee->shooter_output != 0U));
        referee_heat.heat = referee->shooter_heat;
        referee_heat.heat_limit = referee->heat_limit;
        referee_heat.cooling = referee->cooling;
        (void)MCUConnect_SendRefereeHeat(&referee_heat);
        referee_tx_slot = 1U;
    }
    else
    {
        memset(&referee_projectile, 0, sizeof(referee_projectile));
        referee_projectile.allowance_valid =
            (uint8_t)((referee->online != 0U)
                      && (referee->allowance_valid != 0U));
        referee_projectile.shot_valid =
            (uint8_t)((referee->online != 0U)
                      && (referee->shot_valid != 0U));
        referee_projectile.projectile_allowance_17mm =
            referee->projectile_allowance_17mm;
        referee_projectile.shot_speed_mps = referee->shot_speed_mps;
        referee_projectile.shot_frequency_hz = referee->shot_frequency_hz;
        referee_projectile.robot_id = referee->robot_id;
        (void)MCUConnect_SendRefereeProjectile(&referee_projectile);
        referee_tx_slot = 0U;
    }

    if (video_tx_slot == 0U)
    {
        memset(&mouse, 0, sizeof(mouse));
        mouse.valid = referee->video_online;
        if (mouse.valid != 0U)
        {
            mouse.left_button = referee->mouse_left;
            mouse.right_button = referee->mouse_right;
            mouse.x = referee->mouse_x;
            mouse.y = referee->mouse_y;
            mouse.z = referee->mouse_z;
        }
        (void)MCUConnect_SendMouse(&mouse);
        video_tx_slot = 1U;
    }
    else
    {
        memset(&keyboard, 0, sizeof(keyboard));
        keyboard.valid = referee->video_online;
        if (keyboard.valid != 0U)
        {
            keyboard.key_code = referee->keyboard;
        }
        (void)MCUConnect_SendKeyboard(&keyboard);
        video_tx_slot = 0U;
    }
}

#endif

/* ==================== 安全状态机 ==================== */

/** SC上档、遥控健康且平移摇杆回中时，可以开始解锁确认。 */
static bool CanArm(const ChassisCommand *request,
                   bool source_ok,
                   bool sticks_centered)
{
    return (request != NULL)
           && source_ok
           && sticks_centered
           && (request->mode == CHASSIS_DISABLED)
           && (!request->enable);
}

/** 保留请求命令的时间戳和序号，同时强制所有运动量归零。 */
static void ForceDisable(const ChassisCommand *request,
                         uint32_t now_ms)
{
    if (request != NULL)
    {
        safe_cmd = *request;
    }
    else
    {
        safe_cmd.timestamp_ms = now_ms;
        safe_cmd.sequence = 0U;
    }

    safe_cmd.mode = CHASSIS_DISABLED;
    safe_cmd.enable = false;
    safe_cmd.vx_mps = 0.0f;
    safe_cmd.vy_mps = 0.0f;
    safe_cmd.wz_radps = 0.0f;
}

static void Safety_Init(uint32_t now_ms)
{
    safety_state = CHASSIS_SAFETY_LOCKED;
    arming_start_ms = now_ms;
    ForceDisable(NULL, now_ms);
}

static uint8_t GetMotorOfflineMask(void)
{
    uint8_t i;
    uint8_t mask;

    mask = 0U;
    for (i = 0U; i < CHASSIS_WHEEL_NUM; i++)
    {
        if (ctrl.motor_online[i] == 0U)
        {
            mask |= (uint8_t)(1U << i);
        }
    }
    return mask;
}

static ChassisTripReason GetTripReason(void)
{
#ifdef CHASSIS_VEHICLE
    const MCUConnectState_t *link;

    link = MCUConnect_GetState();
    if (link->command_rx_state.online == 0U)
    {
        return CHASSIS_TRIP_COMMAND_TIMEOUT;
    }
    if (ctrl.yaw_online == 0U)
    {
        return CHASSIS_TRIP_YAW_OFFLINE;
    }
    if (ctrl.all_online == 0U)
    {
        return CHASSIS_TRIP_MOTOR_OFFLINE;
    }
    if (ctrl.pose_ready == 0U)
    {
        return (ctrl.degrade_reason == CHASSIS_DEGRADE_POSE_TIMEOUT)
               ? CHASSIS_TRIP_POSE_TIMEOUT
               : CHASSIS_TRIP_POSE_IMU_INVALID;
    }
#else
    const ET07_Data_t *remote;

    if (ctrl.all_online == 0U)
    {
        return CHASSIS_TRIP_MOTOR_OFFLINE;
    }
    remote = ET07_GetData();
    if (remote->failsafe != 0U)
    {
        return CHASSIS_TRIP_REMOTE_FAILSAFE;
    }
    if (remote->frame_lost != 0U)
    {
        return CHASSIS_TRIP_REMOTE_FRAME_LOST;
    }
    if (remote->online == 0U)
    {
        return CHASSIS_TRIP_REMOTE_TIMEOUT;
    }
#endif
    return CHASSIS_TRIP_SOURCE_INVALID;
}

static void RecordSafetyTrip(uint32_t now_ms)
{
    ChassisTripReason reason;

    reason = GetTripReason();
    ctrl.last_trip_reason = reason;
    ctrl.last_trip_motor_mask = GetMotorOfflineMask();
    ctrl.last_trip_ms = now_ms;
    ctrl.trip_count++;
    if ((reason > CHASSIS_TRIP_NONE)
        && (reason < CHASSIS_TRIP_REASON_COUNT))
    {
        ctrl.trip_reason_count[reason]++;
    }
}

static void Safety_Update(uint32_t now_ms,
                          const ChassisCommand *request,
                          bool source_ok,
                          bool sticks_centered)
{
    bool can_arm;

    can_arm = CanArm(request, source_ok, sticks_centered);

    switch (safety_state)
    {
        case CHASSIS_SAFETY_LOCKED:
            ForceDisable(request, now_ms);
            if (can_arm)
            {
                arming_start_ms = now_ms;
                safety_state = CHASSIS_SAFETY_ARMING;
            }
            break;

        case CHASSIS_SAFETY_ARMING:
            ForceDisable(request, now_ms);
            if (!can_arm)
            {
                safety_state = CHASSIS_SAFETY_LOCKED;
            }
            else if ((uint32_t)(now_ms - arming_start_ms) >= ARM_TIME_MS)
            {
                safety_state = CHASSIS_SAFETY_READY;
            }
            break;

        case CHASSIS_SAFETY_READY:
            if ((!source_ok) || (request == NULL))
            {
                RecordSafetyTrip(now_ms);
                ForceDisable(request, now_ms);
                safety_state = CHASSIS_SAFETY_LOCKED;
            }
            else
            {
                /* READY只表示安全门已解锁，命令自身的enable仍决定最终输出。 */
                safe_cmd = *request;
            }
            break;

        default:
            ForceDisable(request, now_ms);
            safety_state = CHASSIS_SAFETY_LOCKED;
            break;
    }
}

/* ==================== 底盘控制 ==================== */

static int16_t ClampCurrent(float current)
{
    if (current > (float)CURRENT_MAX)
    {
        return CURRENT_MAX;
    }
    if (current < -(float)CURRENT_MAX)
    {
        return -CURRENT_MAX;
    }
    return (int16_t)current;
}

static float ClampValue(float value,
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

/**
 * 对PID输出施加控制器外部限幅。仅当已有积分正在把输出继续推向饱和
 * 方向时清除积分；反向积分仍可保留并帮助控制量退出饱和。
 */
static float ApplyExternalPidLimit(Pid_t *pid,
                                   float value,
                                   float limit)
{
    float limited;
    float integral_output;

    if (limit < 0.0f)
    {
        limit = 0.0f;
    }
    limited = ClampValue(value, limit);
    if ((pid == NULL) || (limited == value))
    {
        return limited;
    }

    integral_output = pid->param.ki * pid->integral;
    if (((value > limited) && (integral_output > 0.0f))
        || ((value < limited) && (integral_output < 0.0f)))
    {
        Pid_ClearIntegral(pid);
    }
    return limited;
}

static float WrapAngle(float angle)
{
    while (angle > PI)
    {
        angle -= TWO_PI;
    }
    while (angle < -PI)
    {
        angle += TWO_PI;
    }
    return angle;
}

/** 返回target到feedback之间位于-π～π范围内的最短角度误差。 */
static float YawError(float target,
                      float feedback)
{
    return WrapAngle(target - feedback);
}

static void RecordSend(HAL_StatusTypeDef status)
{
    ctrl.last_send_status = status;
    if (status == HAL_OK)
    {
        ctrl.send_ok_count++;
    }
    else if (status == HAL_BUSY)
    {
        ctrl.send_busy_count++;
    }
    else
    {
        ctrl.send_error_count++;
    }
}

static void ResetPid(void)
{
    uint8_t i;

    for (i = 0U; i < CHASSIS_WHEEL_NUM; i++)
    {
        Pid_Reset(&speed_pid[i]);
    }
    Pid_Reset(&wz_pid);
    Pid_Reset(&yaw_pid);
    yaw_pid_mode = CHASSIS_DISABLED;
}

static void StopOutput(void)
{
    HAL_StatusTypeDef status;
    uint8_t i;

    ctrl.enabled = 0U;
    ctrl.wheel_scale = 1.0f;
    ctrl.ramp_vx = 0.0f;
    ctrl.ramp_vy = 0.0f;
    ctrl.ramp_wz = 0.0f;
    ctrl.body_vx = 0.0f;
    ctrl.body_vy = 0.0f;
    ctrl.target_yaw = 0.0f;
    ctrl.feedback_yaw = 0.0f;
    ctrl.yaw_error = 0.0f;
    ctrl.wz_limit = 0.0f;
    ctrl.target_wz_raw = 0.0f;
    ctrl.target_wz = 0.0f;
    ctrl.feedback_wz = 0.0f;
    ctrl.ctrl_wz_raw = 0.0f;
    ctrl.ctrl_wz = 0.0f;
    ctrl.ramp_active = 0U;
    ctrl.wz_loop_active = 0U;
    ctrl.yaw_hold_active = 0U;
    ctrl.field_active = 0U;
    ctrl.gimbal_active = 0U;
    ChassisPower_Stop();
    ResetPid();

    for (i = 0U; i < CHASSIS_WHEEL_NUM; i++)
    {
        ctrl.target_rpm[i] = 0.0f;
        ctrl.current_raw[i] = 0;
    }

    /* 启动后尚未进入过输出状态时不主动发送控制帧。 */
    if (ctrl.output_active == 0U)
    {
        return;
    }

    for (i = 0U; i < CHASSIS_WHEEL_NUM; i++)
    {
        M3508_SetCurrent(&motor[i], 0);
    }

    status = M3508_SendCurrent(&motor_bus);
    RecordSend(status);
    if (status == HAL_OK)
    {
        ctrl.output_active = 0U;
    }
}

static void Ctrl_Init(void)
{
    PidParam_t param;
    PidParam_t wz_param;
    PidParam_t yaw_param;
    uint8_t i;

    memset(&ctrl, 0, sizeof(ctrl));

    param.mode = PID_MODE_NORMAL;
    param.kp = PID_KP;
    param.ki = PID_KI;
    param.kd = PID_KD;
    param.alpha = PID_D_ALPHA;
    param.integral_limit = PID_I_MAX;
    param.output_min = -(float)CURRENT_MAX;
    param.output_max = (float)CURRENT_MAX;

    for (i = 0U; i < CHASSIS_WHEEL_NUM; i++)
    {
        Pid_Init(&speed_pid[i], &param);
    }

    /* 角速度PID使用目标wz作为前馈，PID项补偿目标与实测值的误差。 */
    wz_param.mode = PID_MODE_NORMAL;
    wz_param.kp = WZ_KP;
    wz_param.ki = WZ_KI;
    wz_param.kd = WZ_KD;
    wz_param.alpha = WZ_D_ALPHA;
    wz_param.integral_limit = WZ_I_MAX;
    wz_param.output_min = -WZ_OUT_MAX;
    wz_param.output_max = WZ_OUT_MAX;
    Pid_Init(&wz_pid, &wz_param);

    /* Yaw角度环输出角速度内环目标，单位为rad/s。 */
    yaw_param.mode = PID_MODE_NORMAL;
    yaw_param.kp = YAW_KP;
    yaw_param.ki = YAW_KI;
    yaw_param.kd = YAW_KD;
    yaw_param.alpha = YAW_D_ALPHA;
    yaw_param.integral_limit = YAW_I_MAX;
    yaw_param.output_min = -YAW_OUT_MAX;
    yaw_param.output_max = YAW_OUT_MAX;
    Pid_Init(&yaw_pid, &yaw_param);

    ctrl.wheel_scale = 1.0f;
    ctrl.last_send_status = HAL_OK;
    ctrl.initialized = 1U;
    yaw_pid_mode = CHASSIS_DISABLED;
}

/** 普通模式保持世界航向，FOLLOW_GIMBAL把相对Yaw收敛到零。 */
static void UpdateYaw(const ChassisCommand *cmd,
                      const Imu_t *imu,
                      float relative_yaw,
                      uint8_t relative_ready)
{
    uint8_t hold_mode;

    ctrl.target_wz = ctrl.ramp_wz;

    if (yaw_pid_mode != cmd->mode)
    {
        Pid_Reset(&yaw_pid);
        ctrl.yaw_hold_active = 0U;
        yaw_pid_mode = cmd->mode;
    }

    if (cmd->mode == CHASSIS_FOLLOW_GIMBAL)
    {
        if (relative_ready == 0U)
        {
            ctrl.yaw_hold_active = 0U;
            ctrl.yaw_error = 0.0f;
            return;
        }

        ctrl.target_yaw = 0.0f;
        ctrl.feedback_yaw = relative_yaw;

        /*
         * relative_yaw定义为云台Yaw减底盘Yaw。相对角为正时，底盘应沿
         * 正方向旋转去追上云台，因此这里直接把相对角作为控制误差。
         */
        ctrl.yaw_error = WrapAngle(relative_yaw);
        ctrl.target_wz = Pid_Calculate(&yaw_pid,
                                       ctrl.yaw_error,
                                       0.0f,
                                       CTRL_DT);
        ctrl.yaw_hold_active = 1U;
        return;
    }

    hold_mode = ((cmd->mode == CHASSIS_MANUAL)
                 || (cmd->mode == CHASSIS_HEADING_HOLD)
                 || (cmd->mode == CHASSIS_FIELD_ORIENTED)) ? 1U : 0U;

    if ((imu != NULL) && (imu->ready != 0U))
    {
        ctrl.feedback_yaw = imu->yaw;
    }
    else
    {
        ctrl.feedback_yaw = 0.0f;
    }

    if ((hold_mode == 0U)
        || (imu == NULL)
        || (imu->ready == 0U)
        || (ctrl.ramp_wz != 0.0f))
    {
        if (ctrl.yaw_hold_active != 0U)
        {
            Pid_Reset(&yaw_pid);
        }
        ctrl.yaw_hold_active = 0U;
        ctrl.yaw_error = 0.0f;
        return;
    }

    if (ctrl.yaw_hold_active == 0U)
    {
        ctrl.target_yaw = imu->yaw;
        Pid_Reset(&yaw_pid);
        ctrl.yaw_hold_active = 1U;
    }

    ctrl.yaw_error = YawError(ctrl.target_yaw, ctrl.feedback_yaw);
    ctrl.target_wz = Pid_Calculate(&yaw_pid,
                                   ctrl.yaw_error,
                                   0.0f,
                                   CTRL_DT);
}

/** 使用当前有效姿态的底盘角速度执行小陀螺或Yaw角度环目标。 */
static void UpdateWz(const ChassisCommand *cmd,
                     const Imu_t *imu)
{
    uint8_t control_mode;

    control_mode = ((cmd->mode == CHASSIS_MANUAL)
                    || (cmd->mode == CHASSIS_SPIN)
                    || (cmd->mode == CHASSIS_FOLLOW_GIMBAL)
                    || (cmd->mode == CHASSIS_HEADING_HOLD)
                    || (cmd->mode == CHASSIS_FIELD_ORIENTED)) ? 1U : 0U;

    if ((control_mode != 0U)
        && (imu != NULL)
        && (imu->ready != 0U))
    {
        if (ctrl.wz_loop_active == 0U)
        {
            Pid_Reset(&wz_pid);
        }

        ctrl.wz_loop_active = 1U;
        ctrl.feedback_wz = imu->wz;
        Pid_SetFeedforward(&wz_pid, ctrl.target_wz);
        ctrl.ctrl_wz = Pid_Calculate(&wz_pid,
                                     ctrl.target_wz,
                                     ctrl.feedback_wz,
                                     CTRL_DT);
    }
    else
    {
        if (ctrl.wz_loop_active != 0U)
        {
            Pid_Reset(&wz_pid);
        }
        ctrl.wz_loop_active = 0U;
        ctrl.feedback_wz =
            ((imu != NULL) && (imu->ready != 0U)) ? imu->wz : 0.0f;
        ctrl.ctrl_wz = ctrl.target_wz;
    }
}

/** 按命令声明的参考系，把平移速度统一转换到车体坐标。 */
static void UpdateMove(const ChassisCommand *cmd,
                       const Imu_t *imu,
                       float relative_yaw,
                       uint8_t relative_ready)
{
    ctrl.body_vx = ctrl.ramp_vx;
    ctrl.body_vy = ctrl.ramp_vy;
    ctrl.field_active = 0U;
    ctrl.gimbal_active = 0U;
    ctrl.command_frame = cmd->frame;

    if ((cmd->frame == CHASSIS_FRAME_GIMBAL)
        && (relative_ready != 0U))
    {
        /*
         * relative_yaw是云台相对底盘的正角。云台坐标转换到底盘坐标
         * 等价于把底盘相对云台的角度-relative_yaw交给通用旋转公式。
         */
        Omni_FieldToBody(ctrl.ramp_vx,
                         ctrl.ramp_vy,
                         -relative_yaw,
                         &ctrl.body_vx,
                         &ctrl.body_vy);
        ctrl.gimbal_active = 1U;
    }
    else if ((cmd->frame == CHASSIS_FRAME_FIELD)
             && (imu != NULL)
             && (imu->ready != 0U))
    {
        Omni_FieldToBody(ctrl.ramp_vx,
                         ctrl.ramp_vy,
                         imu->yaw,
                         &ctrl.body_vx,
                         &ctrl.body_vy);
        ctrl.field_active = 1U;
    }
}

static void Ctrl_Update(const ChassisCommand *cmd,
                        const Imu_t *imu,
                        float relative_yaw,
                        uint8_t relative_ready)
{
    HAL_StatusTypeDef status;
    float current;
    uint8_t translation_priority_active;
    uint8_t supercap_requested = 0U;
    uint8_t i;

#ifdef CHASSIS_VEHICLE
    if (MCUConnect_GetState()->command_rx_state.online != 0U)
    {
        supercap_requested = MCUConnect_GetCommand()->supercap;
    }
#endif

    ctrl.update_count++;
    ctrl.command_frame = cmd->frame;
    ctrl.ramp_enabled = (CHASSIS_RAMP_ENABLE != 0U) ? 1U : 0U;
    ChassisPower_UpdateBudget(Referee_GetData(),
                              Supercap_GetState(),
                              supercap_requested);
    if ((!cmd->enable) || (ctrl.all_online == 0U))
    {
        StopOutput();
        return;
    }

    ctrl.enabled = 1U;

    if (ctrl.ramp_enabled != 0U)
    {
        Ramp_CalcXY(cmd->vx_mps,
                    cmd->vy_mps,
                    &ctrl.ramp_vx,
                    &ctrl.ramp_vy,
                    XY_ACCEL,
                    XY_DECEL,
                    CTRL_DT);
        ctrl.ramp_wz = Ramp_Calc(cmd->wz_radps,
                                ctrl.ramp_wz,
                                WZ_ACCEL,
                                WZ_DECEL,
                                CTRL_DT);

        ctrl.ramp_active =
            ((ctrl.ramp_vx != cmd->vx_mps)
             || (ctrl.ramp_vy != cmd->vy_mps)
             || (ctrl.ramp_wz != cmd->wz_radps)) ? 1U : 0U;
    }
    else
    {
        /* 直通仍写入统一的ramp_*状态，后续控制链无需增加分支。 */
        ctrl.ramp_vx = cmd->vx_mps;
        ctrl.ramp_vy = cmd->vy_mps;
        ctrl.ramp_wz = cmd->wz_radps;
        ctrl.ramp_active = 0U;
    }

    UpdateMove(cmd, imu, relative_yaw, relative_ready);

    UpdateYaw(cmd, imu, relative_yaw, relative_ready);
    ctrl.target_wz_raw = ctrl.target_wz;
    ctrl.wz_limit = WZ_OUT_MAX;
    translation_priority_active =
        ((TRANSLATION_PRIORITY_ENABLE != 0U)
         && (cmd->mode == CHASSIS_FOLLOW_GIMBAL)) ? 1U : 0U;

    if (translation_priority_active != 0U)
    {
        ctrl.wz_limit = Omni_GetWzLimit(ctrl.body_vx,
                                        ctrl.body_vy);
        if (ctrl.wz_limit > FOLLOW_WZ_MAX)
        {
            ctrl.wz_limit = FOLLOW_WZ_MAX;
        }
        if (ctrl.wz_limit > WZ_OUT_MAX)
        {
            ctrl.wz_limit = WZ_OUT_MAX;
        }
        if (ctrl.wz_limit < 0.0f)
        {
            ctrl.wz_limit = 0.0f;
        }

        ctrl.target_wz = ApplyExternalPidLimit(&yaw_pid,
                                                ctrl.target_wz_raw,
                                                ctrl.wz_limit);
    }

    UpdateWz(cmd, imu);
    ctrl.ctrl_wz_raw = ctrl.ctrl_wz;
    if (translation_priority_active != 0U)
    {
        ctrl.ctrl_wz = ApplyExternalPidLimit(&wz_pid,
                                              ctrl.ctrl_wz_raw,
                                              ctrl.wz_limit);
    }
		
//		ctrl.ctrl_wz = 0.0f;//临时取消底盘主动旋转跟随命令

    ctrl.wheel_scale = Omni_Calc(ctrl.body_vx,
                                 ctrl.body_vy,
                                 ctrl.ctrl_wz,
                                 ctrl.target_rpm);

    for (i = 0U; i < CHASSIS_WHEEL_NUM; i++)
    {
        ctrl.target_rpm[i] *= motor_dir[i];
    }

    for (i = 0U; i < CHASSIS_WHEEL_NUM; i++)
    {
        current = Pid_Calculate(&speed_pid[i],
                                ctrl.target_rpm[i],
                                ctrl.feedback_rpm[i],
                                CTRL_DT);
        ctrl.current_raw[i] = ClampCurrent(current);
    }

    ChassisPower_Apply(ctrl.target_rpm,
                       ctrl.feedback_rpm,
                       ctrl.current_raw);

    for (i = 0U; i < CHASSIS_WHEEL_NUM; i++)
    {
        M3508_SetCurrent(&motor[i], ctrl.current_raw[i]);
    }

    ctrl.output_active = 1U;
    status = M3508_SendCurrent(&motor_bus);
    RecordSend(status);
}

/* ==================== 只读状态接口 ==================== */

const ChassisCommand *Chassis_GetCommand(void)
{
    return &safe_cmd;
}

const ChassisCommand *Chassis_GetInputCommand(void)
{
#ifdef CHASSIS_VEHICLE
    return &vehicle_cmd;
#else
    return ChassisCmd_Get();
#endif
}

ChassisSafetyState Chassis_GetSafetyState(void)
{
    return safety_state;
}

const ChassisCtrlState_t *Chassis_GetState(void)
{
    return &ctrl;
}

const Pid_t *Chassis_GetSpeedPid(void)
{
    return speed_pid;
}

const Pid_t *Chassis_GetWzPid(void)
{
    return &wz_pid;
}

const Pid_t *Chassis_GetYawPid(void)
{
    return &yaw_pid;
}

const DJI6020_t *Chassis_GetYawMotor(void)
{
#ifdef CHASSIS_VEHICLE
    return &yaw_motor;
#else
    return NULL;
#endif
}

bool Chassis_SourceOk(void)
{
    return input_source_ok;
}

bool Chassis_SticksCentered(void)
{
    return input_sticks_centered;
}
