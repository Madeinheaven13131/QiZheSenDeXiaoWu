#include "omni/drivers/mcu_connect.h"

#include <stddef.h>
#include <string.h>

/* 0x400 byte1：底盘模式与整车控制请求。 */
#define CMD_MODE_MASK          (0x07U)
#define CMD_ENABLE_BIT         (0x08U)
#define CMD_CENTER_BIT         (0x10U)
#define CMD_SUPERCAP_BIT       (0x20U)
#define CMD_VISION_BIT         (0x40U)

/* 0x401 byte1：当前只有bit0表示云台BMI088姿态是否可用。 */
#define POSE_IMU_READY_BIT     (0x01U)
#define POSE_ALLOWED_BITS      (MCU_CONNECT_VERSION_BIT | POSE_IMU_READY_BIT)

/* 0x410 byte1：裁判源在线、字段有效性和发射口输出状态。 */
#define REF_ONLINE_BIT         (0x01U)
#define REF_PERFORMANCE_BIT    (0x02U)
#define REF_HEAT_VALID_BIT     (0x04U)
#define REF_SHOOTER_OUTPUT_BIT (0x08U)
#define REF_ALLOWED_BITS       (MCU_CONNECT_VERSION_BIT | REF_ONLINE_BIT \
                                | REF_PERFORMANCE_BIT | REF_HEAT_VALID_BIT \
                                | REF_SHOOTER_OUTPUT_BIT)

/* 0x411 byte1：允许发弹量与最近一次实测射击数据的有效性。 */
#define REF_ALLOWANCE_BIT      (0x01U)
#define REF_SHOT_VALID_BIT     (0x02U)
#define REF_PROJECTILE_ALLOWED_BITS \
    (MCU_CONNECT_VERSION_BIT | REF_ALLOWANCE_BIT | REF_SHOT_VALID_BIT)

/* 0x412/0x413 byte1：图传键鼠有效性和鼠标按键。 */
#define VIDEO_VALID_BIT        (0x01U)
#define MOUSE_LEFT_BIT         (0x02U)
#define MOUSE_RIGHT_BIT        (0x04U)
#define MOUSE_ALLOWED_BITS     (MCU_CONNECT_VERSION_BIT | VIDEO_VALID_BIT \
                                | MOUSE_LEFT_BIT | MOUSE_RIGHT_BIT)
#define KEYBOARD_ALLOWED_BITS  (MCU_CONNECT_VERSION_BIT | VIDEO_VALID_BIT)

/* 0x420 byte1：底盘当前模式、安全门状态和实际输出状态。 */
#define STATUS_MODE_MASK       (0x07U)
#define STATUS_SAFETY_MASK     (0x18U)
#define STATUS_SAFETY_SHIFT    (3U)
#define STATUS_OUTPUT_BIT      (0x20U)

/* 0x420 byte2：底盘各数据源和执行器的在线状态。 */
#define STATUS_CMD_ONLINE_BIT  (0x01U)
#define STATUS_POSE_ONLINE_BIT (0x02U)
#define STATUS_YAW_ONLINE_BIT  (0x04U)
#define STATUS_MOTOR_ONLINE_BIT (0x08U)
#define STATUS_REF_ONLINE_BIT  (0x10U)
#define STATUS_DEGRADED_BIT    (0x20U)
#define STATUS_FLAGS_ALLOWED   (MCU_CONNECT_VERSION_BIT | STATUS_OUTPUT_BIT \
                                | STATUS_SAFETY_MASK | STATUS_MODE_MASK)
#define STATUS_ONLINE_ALLOWED  (STATUS_CMD_ONLINE_BIT | STATUS_POSE_ONLINE_BIT \
                                | STATUS_YAW_ONLINE_BIT | STATUS_MOTOR_ONLINE_BIT \
                                | STATUS_REF_ONLINE_BIT | STATUS_DEGRADED_BIT)

#define MILLIMETER_PER_METER   (1000.0f)
#define MILLIRAD_PER_RAD       (1000.0f)
#define CENTI_PER_UNIT         (100.0f)

/*
 * 一块主控只存在一条板间链路，因此模块内部集中保存一个实例。
 * 应用层通过只读Get接口访问，CAN回调和发送函数负责更新其内容。
 */
static MCUConnectState_t mcu_connect;

/** 从两个小端字节恢复有符号16位整数。 */
static int16_t GetI16Le(const uint8_t *data)
{
    return (int16_t)((uint16_t)data[0]
                     | ((uint16_t)data[1] << 8U));
}

/** 从两个小端字节恢复无符号16位整数。 */
static uint16_t GetU16Le(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0]
                      | ((uint16_t)data[1] << 8U));
}

/** 把有符号16位整数按低字节在前写入CAN数据区。 */
static void PutI16Le(uint8_t *data,
                     int16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)((uint16_t)value >> 8U);
}

/** 把无符号16位整数按低字节在前写入CAN数据区。 */
static void PutU16Le(uint8_t *data,
                     uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8U);
}

/**
 * 把SI单位浮点数缩放为总线整数，并在转换前限制到int16范围。
 * 该限幅只保护通信表示范围，运动能力仍由应用层参数和电机控制器限制。
 */
static int16_t FloatToI16(float value,
                          float scale)
{
    float raw = value * scale;

    if (raw > 32767.0f)
    {
        raw = 32767.0f;
    }
    else if (raw < -32768.0f)
    {
        raw = -32768.0f;
    }
    return (int16_t)raw;
}

/** 将非负物理量缩放到uint16范围；NaN和非正数统一编码为0。 */
static uint16_t FloatToU16(float value,
                           float scale)
{
    float raw;

    if (!(value > 0.0f))
    {
        return 0U;
    }
    raw = value * scale;
    if (raw > 65535.0f)
    {
        raw = 65535.0f;
    }
    return (uint16_t)raw;
}

/**
 * 完成各接收报文共用的DLC、版本和序号检查。
 * 只有被接受的新帧才刷新超时时间。CAN保证同一总线内按仲裁顺序传输，
 * 因此相邻有效帧的序号差可以用于估算中间丢失的业务帧数量。
 * uint8_t减法自然包含255到0的回绕，无需单独处理序号跨零。
 */
static uint8_t AcceptFrame(BSP_CAN_RxInstance_t *rx,
                           MCUConnectRxState_t *state)
{
    uint8_t sequence;
    uint8_t delta;
    uint32_t now_ms;

    if (rx->length != MCU_CONNECT_DLC)
    {
        state->dlc_error_count++;
        return 0U;
    }
    if ((rx->data[1] & MCU_CONNECT_VERSION_BIT) == 0U)
    {
        state->version_error_count++;
        return 0U;
    }

    sequence = rx->data[0];
    if ((state->sequence_valid != 0U)
        && (sequence == state->last_sequence))
    {
        state->duplicate_count++;
        return 0U;
    }

    if (state->sequence_valid != 0U)
    {
        delta = (uint8_t)(sequence - state->last_sequence);
        if (delta > 1U)
        {
            state->lost_count += (uint32_t)(delta - 1U);
        }
    }

    now_ms = HAL_GetTick();
    state->receive_interval_ms = now_ms - state->last_update_ms;
    state->last_update_ms = now_ms;
    state->last_sequence = sequence;
    state->sequence_valid = 1U;
    state->online = 1U;
    state->accepted_count++;
    return 1U;
}

/** 解码0x400。该函数在CAN接收回调链中运行，只更新命令快照。 */
static void CommandCallback(BSP_CAN_RxInstance_t *rx)
{
    uint8_t flags;
    uint8_t mode;

    if (rx == NULL)
    {
        return;
    }

    flags = rx->data[1];
    mode = flags & CMD_MODE_MASK;
    if ((rx->length == MCU_CONNECT_DLC)
        && ((flags & MCU_CONNECT_VERSION_BIT) != 0U)
        && (mode > 5U))
    {
        mcu_connect.command_rx_state.data_error_count++;
        return;
    }
    if (AcceptFrame(rx, &mcu_connect.command_rx_state) == 0U)
    {
        return;
    }

    mcu_connect.command.sequence = rx->data[0];
    mcu_connect.command.mode = mode;
    mcu_connect.command.enable =
        ((flags & CMD_ENABLE_BIT) != 0U) ? 1U : 0U;
    mcu_connect.command.sticks_centered =
        ((flags & CMD_CENTER_BIT) != 0U) ? 1U : 0U;
    mcu_connect.command.supercap =
        ((flags & CMD_SUPERCAP_BIT) != 0U) ? 1U : 0U;
    mcu_connect.command.vision =
        ((flags & CMD_VISION_BIT) != 0U) ? 1U : 0U;
    mcu_connect.command.vx_mps =
        (float)GetI16Le(&rx->data[2]) / MILLIMETER_PER_METER;
    mcu_connect.command.vy_mps =
        (float)GetI16Le(&rx->data[4]) / MILLIMETER_PER_METER;
    mcu_connect.command.wz_radps =
        (float)GetI16Le(&rx->data[6]) / MILLIRAD_PER_RAD;
}

/** 解码0x401，并检查未使用标志位和两个保留字节是否保持为0。 */
static void PoseCallback(BSP_CAN_RxInstance_t *rx)
{
    if (rx == NULL)
    {
        return;
    }

    if ((rx->length == MCU_CONNECT_DLC)
        && (((rx->data[1] & (uint8_t)(~POSE_ALLOWED_BITS)) != 0U)
            || (rx->data[6] != 0U)
            || (rx->data[7] != 0U)))
    {
        mcu_connect.pose_rx_state.data_error_count++;
        return;
    }

    if (AcceptFrame(rx, &mcu_connect.pose_rx_state) == 0U)
    {
        return;
    }

    mcu_connect.pose.sequence = rx->data[0];
    mcu_connect.pose.imu_ready =
        ((rx->data[1] & POSE_IMU_READY_BIT) != 0U) ? 1U : 0U;
    mcu_connect.pose.gimbal_yaw =
        (float)GetI16Le(&rx->data[2]) / MILLIRAD_PER_RAD;
    mcu_connect.pose.gimbal_wz =
        (float)GetI16Le(&rx->data[4]) / MILLIRAD_PER_RAD;
}

/** 解码0x410；只保存裁判性能、热量和发射口状态快照。 */
static void RefereeHeatCallback(BSP_CAN_RxInstance_t *rx)
{
    uint8_t flags;

    if (rx == NULL)
    {
        return;
    }

    flags = rx->data[1];
    if ((rx->length == MCU_CONNECT_DLC)
        && ((flags & MCU_CONNECT_VERSION_BIT) != 0U)
        && ((flags & (uint8_t)(~REF_ALLOWED_BITS)) != 0U))
    {
        mcu_connect.referee_heat_rx_state.data_error_count++;
        return;
    }
    if (AcceptFrame(rx, &mcu_connect.referee_heat_rx_state) == 0U)
    {
        return;
    }

    mcu_connect.referee_heat.sequence = rx->data[0];
    mcu_connect.referee_heat.online =
        ((flags & REF_ONLINE_BIT) != 0U) ? 1U : 0U;
    mcu_connect.referee_heat.performance_valid =
        ((flags & REF_PERFORMANCE_BIT) != 0U) ? 1U : 0U;
    mcu_connect.referee_heat.heat_valid =
        ((flags & REF_HEAT_VALID_BIT) != 0U) ? 1U : 0U;
    mcu_connect.referee_heat.shooter_output =
        ((flags & REF_SHOOTER_OUTPUT_BIT) != 0U) ? 1U : 0U;
    mcu_connect.referee_heat.heat = GetU16Le(&rx->data[2]);
    mcu_connect.referee_heat.heat_limit = GetU16Le(&rx->data[4]);
    mcu_connect.referee_heat.cooling = GetU16Le(&rx->data[6]);
}

/** 解码0x411；弹速采用0.01 m/s量化，避免直接传输float内存布局。 */
static void RefereeProjectileCallback(BSP_CAN_RxInstance_t *rx)
{
    uint8_t flags;

    if (rx == NULL)
    {
        return;
    }

    flags = rx->data[1];
    if ((rx->length == MCU_CONNECT_DLC)
        && ((flags & MCU_CONNECT_VERSION_BIT) != 0U)
        && ((flags & (uint8_t)(~REF_PROJECTILE_ALLOWED_BITS)) != 0U))
    {
        mcu_connect.referee_projectile_rx_state.data_error_count++;
        return;
    }
    if (AcceptFrame(rx, &mcu_connect.referee_projectile_rx_state) == 0U)
    {
        return;
    }

    mcu_connect.referee_projectile.sequence = rx->data[0];
    mcu_connect.referee_projectile.allowance_valid =
        ((flags & REF_ALLOWANCE_BIT) != 0U) ? 1U : 0U;
    mcu_connect.referee_projectile.shot_valid =
        ((flags & REF_SHOT_VALID_BIT) != 0U) ? 1U : 0U;
    mcu_connect.referee_projectile.projectile_allowance_17mm =
        GetU16Le(&rx->data[2]);
    mcu_connect.referee_projectile.shot_speed_mps =
        (float)GetU16Le(&rx->data[4]) / CENTI_PER_UNIT;
    mcu_connect.referee_projectile.shot_frequency_hz = rx->data[6];
    mcu_connect.referee_projectile.robot_id = rx->data[7];
}

/** 解码0x412图传鼠标数据。 */
static void MouseCallback(BSP_CAN_RxInstance_t *rx)
{
    uint8_t flags;

    if (rx == NULL)
    {
        return;
    }

    flags = rx->data[1];
    if ((rx->length == MCU_CONNECT_DLC)
        && ((flags & MCU_CONNECT_VERSION_BIT) != 0U)
        && ((flags & (uint8_t)(~MOUSE_ALLOWED_BITS)) != 0U))
    {
        mcu_connect.mouse_rx_state.data_error_count++;
        return;
    }
    if (AcceptFrame(rx, &mcu_connect.mouse_rx_state) == 0U)
    {
        return;
    }

    mcu_connect.mouse.sequence = rx->data[0];
    mcu_connect.mouse.valid =
        ((flags & VIDEO_VALID_BIT) != 0U) ? 1U : 0U;
    mcu_connect.mouse.left_button =
        ((flags & MOUSE_LEFT_BIT) != 0U) ? 1U : 0U;
    mcu_connect.mouse.right_button =
        ((flags & MOUSE_RIGHT_BIT) != 0U) ? 1U : 0U;
    mcu_connect.mouse.x = GetI16Le(&rx->data[2]);
    mcu_connect.mouse.y = GetI16Le(&rx->data[4]);
    mcu_connect.mouse.z = GetI16Le(&rx->data[6]);
}

/** 解码0x413图传键盘位图，并检查保留字节。 */
static void KeyboardCallback(BSP_CAN_RxInstance_t *rx)
{
    uint8_t flags;

    if (rx == NULL)
    {
        return;
    }

    flags = rx->data[1];
    if ((rx->length == MCU_CONNECT_DLC)
        && ((flags & MCU_CONNECT_VERSION_BIT) != 0U)
        && (((flags & (uint8_t)(~KEYBOARD_ALLOWED_BITS)) != 0U)
            || (rx->data[4] != 0U)
            || (rx->data[5] != 0U)
            || (rx->data[6] != 0U)
            || (rx->data[7] != 0U)))
    {
        mcu_connect.keyboard_rx_state.data_error_count++;
        return;
    }
    if (AcceptFrame(rx, &mcu_connect.keyboard_rx_state) == 0U)
    {
        return;
    }

    mcu_connect.keyboard.sequence = rx->data[0];
    mcu_connect.keyboard.valid =
        ((flags & VIDEO_VALID_BIT) != 0U) ? 1U : 0U;
    mcu_connect.keyboard.key_code = GetU16Le(&rx->data[2]);
}

/** 解码0x420，并拒绝超出当前协议定义的模式、状态位和保留位。 */
static void StatusCallback(BSP_CAN_RxInstance_t *rx)
{
    uint8_t flags;
    uint8_t online;

    if (rx == NULL)
    {
        return;
    }

    flags = rx->data[1];
    if ((rx->length == MCU_CONNECT_DLC)
        && ((flags & MCU_CONNECT_VERSION_BIT) != 0U)
        && (((flags & STATUS_MODE_MASK) > 5U)
            || (((flags & STATUS_SAFETY_MASK) >> STATUS_SAFETY_SHIFT) > 2U)
            || ((flags & (uint8_t)(~STATUS_FLAGS_ALLOWED)) != 0U)
            || ((rx->data[2] & (uint8_t)(~STATUS_ONLINE_ALLOWED)) != 0U)
            || ((rx->data[3] & 0xF0U) != 0U)
            || (rx->data[6] != 0U)
            || (rx->data[7] != 0U)))
    {
        mcu_connect.status_rx_state.data_error_count++;
        return;
    }
    if (AcceptFrame(rx, &mcu_connect.status_rx_state) == 0U)
    {
        return;
    }

    online = rx->data[2];
    mcu_connect.status.sequence = rx->data[0];
    mcu_connect.status.mode = flags & STATUS_MODE_MASK;
    mcu_connect.status.safety =
        (flags & STATUS_SAFETY_MASK) >> STATUS_SAFETY_SHIFT;
    mcu_connect.status.output_active =
        ((flags & STATUS_OUTPUT_BIT) != 0U) ? 1U : 0U;
    mcu_connect.status.command_online =
        ((online & STATUS_CMD_ONLINE_BIT) != 0U) ? 1U : 0U;
    mcu_connect.status.pose_online =
        ((online & STATUS_POSE_ONLINE_BIT) != 0U) ? 1U : 0U;
    mcu_connect.status.yaw_online =
        ((online & STATUS_YAW_ONLINE_BIT) != 0U) ? 1U : 0U;
    mcu_connect.status.all_motor_online =
        ((online & STATUS_MOTOR_ONLINE_BIT) != 0U) ? 1U : 0U;
    mcu_connect.status.referee_online =
        ((online & STATUS_REF_ONLINE_BIT) != 0U) ? 1U : 0U;
    mcu_connect.status.degraded =
        ((online & STATUS_DEGRADED_BIT) != 0U) ? 1U : 0U;
    mcu_connect.status.motor_online_mask = rx->data[3] & 0x0FU;
    mcu_connect.status.wheel_scale_permille = GetU16Le(&rx->data[4]);
}

/** 根据主控角色建立对应的接收对象和发送对象。 */
HAL_StatusTypeDef MCUConnect_Init(CAN_HandleTypeDef *hcan,
                                  MCUConnectRole_t role)
{
    if ((hcan == NULL)
        || ((role != MCU_CONNECT_ROLE_CHASSIS)
            && (role != MCU_CONNECT_ROLE_GIMBAL)))
    {
        return HAL_ERROR;
    }

    memset(&mcu_connect, 0, sizeof(mcu_connect));
    mcu_connect.role = role;

    if (role == MCU_CONNECT_ROLE_CHASSIS)
    {
        if ((BSP_CAN_RxRegister(&mcu_connect.command_rx,
                                hcan,
                                MCU_CONNECT_CMD_ID,
                                CAN_RX_FIFO0,
                                NULL,
                                CommandCallback) != HAL_OK)
            || (BSP_CAN_RxRegister(&mcu_connect.pose_rx,
                                   hcan,
                                   MCU_CONNECT_POSE_ID,
                                   CAN_RX_FIFO0,
                                   NULL,
                                   PoseCallback) != HAL_OK)
            || (BSP_CAN_TxInit(&mcu_connect.referee_heat_tx,
                               hcan,
                               MCU_CONNECT_REFEREE1_ID,
                               MCU_CONNECT_DLC) != HAL_OK)
            || (BSP_CAN_TxInit(&mcu_connect.referee_projectile_tx,
                               hcan,
                               MCU_CONNECT_REFEREE2_ID,
                               MCU_CONNECT_DLC) != HAL_OK)
            || (BSP_CAN_TxInit(&mcu_connect.mouse_tx,
                               hcan,
                               MCU_CONNECT_MOUSE_ID,
                               MCU_CONNECT_DLC) != HAL_OK)
            || (BSP_CAN_TxInit(&mcu_connect.keyboard_tx,
                               hcan,
                               MCU_CONNECT_KEYBOARD_ID,
                               MCU_CONNECT_DLC) != HAL_OK)
            || (BSP_CAN_TxInit(&mcu_connect.status_tx,
                               hcan,
                               MCU_CONNECT_STATUS_ID,
                               MCU_CONNECT_DLC) != HAL_OK))
        {
            return HAL_ERROR;
        }
    }
    else
    {
        if ((BSP_CAN_TxInit(&mcu_connect.command_tx,
                            hcan,
                            MCU_CONNECT_CMD_ID,
                            MCU_CONNECT_DLC) != HAL_OK)
            || (BSP_CAN_TxInit(&mcu_connect.pose_tx,
                               hcan,
                               MCU_CONNECT_POSE_ID,
                               MCU_CONNECT_DLC) != HAL_OK)
            || (BSP_CAN_RxRegister(&mcu_connect.referee_heat_rx,
                                   hcan,
                                   MCU_CONNECT_REFEREE1_ID,
                                   CAN_RX_FIFO0,
                                   NULL,
                                   RefereeHeatCallback) != HAL_OK)
            || (BSP_CAN_RxRegister(&mcu_connect.referee_projectile_rx,
                                   hcan,
                                   MCU_CONNECT_REFEREE2_ID,
                                   CAN_RX_FIFO0,
                                   NULL,
                                   RefereeProjectileCallback) != HAL_OK)
            || (BSP_CAN_RxRegister(&mcu_connect.mouse_rx,
                                   hcan,
                                   MCU_CONNECT_MOUSE_ID,
                                   CAN_RX_FIFO0,
                                   NULL,
                                   MouseCallback) != HAL_OK)
            || (BSP_CAN_RxRegister(&mcu_connect.keyboard_rx,
                                   hcan,
                                   MCU_CONNECT_KEYBOARD_ID,
                                   CAN_RX_FIFO0,
                                   NULL,
                                   KeyboardCallback) != HAL_OK)
            || (BSP_CAN_RxRegister(&mcu_connect.status_rx,
                                   hcan,
                                   MCU_CONNECT_STATUS_ID,
                                   CAN_RX_FIFO0,
                                   NULL,
                                   StatusCallback) != HAL_OK))
        {
            return HAL_ERROR;
        }
    }

    mcu_connect.initialized = 1U;
    return HAL_OK;
}

/** 单独更新一种业务报文的在线状态，HAL毫秒计数回绕时差值仍然有效。 */
static void UpdateOnline(MCUConnectRxState_t *state,
                         uint32_t now_ms,
                         uint32_t timeout_ms)
{
    if ((state->accepted_count == 0U)
        || ((uint32_t)(now_ms - state->last_update_ms) > timeout_ms))
    {
        state->online = 0U;
    }
}

/** chassis检查命令和姿态，gimbal检查裁判、键鼠和底盘状态。 */
void MCUConnect_Update(uint32_t now_ms,
                       uint32_t timeout_ms)
{
    if (mcu_connect.initialized == 0U)
    {
        return;
    }

    if (mcu_connect.role == MCU_CONNECT_ROLE_CHASSIS)
    {
        UpdateOnline(&mcu_connect.command_rx_state, now_ms, timeout_ms);
        UpdateOnline(&mcu_connect.pose_rx_state, now_ms, timeout_ms);
    }
    else
    {
        UpdateOnline(&mcu_connect.referee_heat_rx_state,
                     now_ms,
                     timeout_ms);
        UpdateOnline(&mcu_connect.referee_projectile_rx_state,
                     now_ms,
                     timeout_ms);
        UpdateOnline(&mcu_connect.mouse_rx_state, now_ms, timeout_ms);
        UpdateOnline(&mcu_connect.keyboard_rx_state, now_ms, timeout_ms);
        UpdateOnline(&mcu_connect.status_rx_state, now_ms, timeout_ms);
    }
}

/** 将云台产生的整车运动命令编码为0x400。 */
HAL_StatusTypeDef MCUConnect_SendCommand(const MCUConnectCommand_t *command)
{
    uint8_t flags;

    if ((command == NULL)
        || (mcu_connect.initialized == 0U)
        || (mcu_connect.role != MCU_CONNECT_ROLE_GIMBAL)
        || (command->mode > 5U))
    {
        return HAL_ERROR;
    }

    flags = MCU_CONNECT_VERSION_BIT | (command->mode & CMD_MODE_MASK);
    if (command->enable != 0U)
    {
        flags |= CMD_ENABLE_BIT;
    }
    if (command->sticks_centered != 0U)
    {
        flags |= CMD_CENTER_BIT;
    }
    if (command->supercap != 0U)
    {
        flags |= CMD_SUPERCAP_BIT;
    }
    if (command->vision != 0U)
    {
        flags |= CMD_VISION_BIT;
    }

    mcu_connect.command_tx.data[0] = mcu_connect.command_tx_sequence++;
    mcu_connect.command_tx.data[1] = flags;
    PutI16Le(&mcu_connect.command_tx.data[2],
             FloatToI16(command->vx_mps, MILLIMETER_PER_METER));
    PutI16Le(&mcu_connect.command_tx.data[4],
             FloatToI16(command->vy_mps, MILLIMETER_PER_METER));
    PutI16Le(&mcu_connect.command_tx.data[6],
             FloatToI16(command->wz_radps, MILLIRAD_PER_RAD));
    mcu_connect.command = *command;
    mcu_connect.command.sequence = mcu_connect.command_tx.data[0];
    return BSP_CAN_Transmit(&mcu_connect.command_tx);
}

/** 将云台BMI088世界Yaw和角速度编码为0x401。 */
HAL_StatusTypeDef MCUConnect_SendPose(const MCUConnectPose_t *pose)
{
    if ((pose == NULL)
        || (mcu_connect.initialized == 0U)
        || (mcu_connect.role != MCU_CONNECT_ROLE_GIMBAL))
    {
        return HAL_ERROR;
    }

    mcu_connect.pose_tx.data[0] = mcu_connect.pose_tx_sequence++;
    mcu_connect.pose_tx.data[1] = MCU_CONNECT_VERSION_BIT;
    if (pose->imu_ready != 0U)
    {
        mcu_connect.pose_tx.data[1] |= POSE_IMU_READY_BIT;
    }
    PutI16Le(&mcu_connect.pose_tx.data[2],
             FloatToI16(pose->gimbal_yaw, MILLIRAD_PER_RAD));
    PutI16Le(&mcu_connect.pose_tx.data[4],
             FloatToI16(pose->gimbal_wz, MILLIRAD_PER_RAD));
    mcu_connect.pose_tx.data[6] = 0U;
    mcu_connect.pose_tx.data[7] = 0U;
    mcu_connect.pose = *pose;
    mcu_connect.pose.sequence = mcu_connect.pose_tx.data[0];
    return BSP_CAN_Transmit(&mcu_connect.pose_tx);
}

/** 将底盘裁判性能和实时热量编码为0x410。 */
HAL_StatusTypeDef MCUConnect_SendRefereeHeat(
    const MCUConnectRefereeHeat_t *referee)
{
    uint8_t flags;

    if ((referee == NULL)
        || (mcu_connect.initialized == 0U)
        || (mcu_connect.role != MCU_CONNECT_ROLE_CHASSIS))
    {
        return HAL_ERROR;
    }

    flags = MCU_CONNECT_VERSION_BIT;
    if (referee->online != 0U)
    {
        flags |= REF_ONLINE_BIT;
    }
    if (referee->performance_valid != 0U)
    {
        flags |= REF_PERFORMANCE_BIT;
    }
    if (referee->heat_valid != 0U)
    {
        flags |= REF_HEAT_VALID_BIT;
    }
    if (referee->shooter_output != 0U)
    {
        flags |= REF_SHOOTER_OUTPUT_BIT;
    }

    mcu_connect.referee_heat_tx.data[0] =
        mcu_connect.referee_heat_tx_sequence++;
    mcu_connect.referee_heat_tx.data[1] = flags;
    PutU16Le(&mcu_connect.referee_heat_tx.data[2], referee->heat);
    PutU16Le(&mcu_connect.referee_heat_tx.data[4], referee->heat_limit);
    PutU16Le(&mcu_connect.referee_heat_tx.data[6], referee->cooling);
    mcu_connect.referee_heat = *referee;
    mcu_connect.referee_heat.sequence = mcu_connect.referee_heat_tx.data[0];
    return BSP_CAN_Transmit(&mcu_connect.referee_heat_tx);
}

/** 将允许发弹量和最近实测射击数据编码为0x411。 */
HAL_StatusTypeDef MCUConnect_SendRefereeProjectile(
    const MCUConnectRefereeProjectile_t *referee)
{
    uint8_t flags;

    if ((referee == NULL)
        || (mcu_connect.initialized == 0U)
        || (mcu_connect.role != MCU_CONNECT_ROLE_CHASSIS))
    {
        return HAL_ERROR;
    }

    flags = MCU_CONNECT_VERSION_BIT;
    if (referee->allowance_valid != 0U)
    {
        flags |= REF_ALLOWANCE_BIT;
    }
    if (referee->shot_valid != 0U)
    {
        flags |= REF_SHOT_VALID_BIT;
    }

    mcu_connect.referee_projectile_tx.data[0] =
        mcu_connect.referee_projectile_tx_sequence++;
    mcu_connect.referee_projectile_tx.data[1] = flags;
    PutU16Le(&mcu_connect.referee_projectile_tx.data[2],
             referee->projectile_allowance_17mm);
    PutU16Le(&mcu_connect.referee_projectile_tx.data[4],
             FloatToU16(referee->shot_speed_mps, CENTI_PER_UNIT));
    mcu_connect.referee_projectile_tx.data[6] =
        referee->shot_frequency_hz;
    mcu_connect.referee_projectile_tx.data[7] = referee->robot_id;
    mcu_connect.referee_projectile = *referee;
    mcu_connect.referee_projectile.sequence =
        mcu_connect.referee_projectile_tx.data[0];
    return BSP_CAN_Transmit(&mcu_connect.referee_projectile_tx);
}

/** 将图传鼠标数据编码为0x412。 */
HAL_StatusTypeDef MCUConnect_SendMouse(const MCUConnectMouse_t *mouse)
{
    uint8_t flags;

    if ((mouse == NULL)
        || (mcu_connect.initialized == 0U)
        || (mcu_connect.role != MCU_CONNECT_ROLE_CHASSIS))
    {
        return HAL_ERROR;
    }

    flags = MCU_CONNECT_VERSION_BIT;
    if (mouse->valid != 0U)
    {
        flags |= VIDEO_VALID_BIT;
    }
    if (mouse->left_button != 0U)
    {
        flags |= MOUSE_LEFT_BIT;
    }
    if (mouse->right_button != 0U)
    {
        flags |= MOUSE_RIGHT_BIT;
    }

    mcu_connect.mouse_tx.data[0] = mcu_connect.mouse_tx_sequence++;
    mcu_connect.mouse_tx.data[1] = flags;
    PutI16Le(&mcu_connect.mouse_tx.data[2], mouse->x);
    PutI16Le(&mcu_connect.mouse_tx.data[4], mouse->y);
    PutI16Le(&mcu_connect.mouse_tx.data[6], mouse->z);
    mcu_connect.mouse = *mouse;
    mcu_connect.mouse.sequence = mcu_connect.mouse_tx.data[0];
    return BSP_CAN_Transmit(&mcu_connect.mouse_tx);
}

/** 将图传键盘位图编码为0x413。 */
HAL_StatusTypeDef MCUConnect_SendKeyboard(
    const MCUConnectKeyboard_t *keyboard)
{
    if ((keyboard == NULL)
        || (mcu_connect.initialized == 0U)
        || (mcu_connect.role != MCU_CONNECT_ROLE_CHASSIS))
    {
        return HAL_ERROR;
    }

    mcu_connect.keyboard_tx.data[0] =
        mcu_connect.keyboard_tx_sequence++;
    mcu_connect.keyboard_tx.data[1] = MCU_CONNECT_VERSION_BIT;
    if (keyboard->valid != 0U)
    {
        mcu_connect.keyboard_tx.data[1] |= VIDEO_VALID_BIT;
    }
    PutU16Le(&mcu_connect.keyboard_tx.data[2], keyboard->key_code);
    memset(&mcu_connect.keyboard_tx.data[4], 0, 4U);
    mcu_connect.keyboard = *keyboard;
    mcu_connect.keyboard.sequence = mcu_connect.keyboard_tx.data[0];
    return BSP_CAN_Transmit(&mcu_connect.keyboard_tx);
}

/** 将底盘安全、执行器和链路状态编码为0x420。 */
HAL_StatusTypeDef MCUConnect_SendStatus(const MCUConnectStatus_t *status)
{
    uint8_t flags;
    uint8_t online;
    uint16_t scale;

    if ((status == NULL)
        || (mcu_connect.initialized == 0U)
        || (mcu_connect.role != MCU_CONNECT_ROLE_CHASSIS)
        || (status->mode > 5U)
        || (status->safety > 2U))
    {
        return HAL_ERROR;
    }

    flags = MCU_CONNECT_VERSION_BIT | (status->mode & STATUS_MODE_MASK);
    flags |= (uint8_t)((status->safety << STATUS_SAFETY_SHIFT)
                       & STATUS_SAFETY_MASK);
    if (status->output_active != 0U)
    {
        flags |= STATUS_OUTPUT_BIT;
    }

    online = 0U;
    if (status->command_online != 0U)
    {
        online |= STATUS_CMD_ONLINE_BIT;
    }
    if (status->pose_online != 0U)
    {
        online |= STATUS_POSE_ONLINE_BIT;
    }
    if (status->yaw_online != 0U)
    {
        online |= STATUS_YAW_ONLINE_BIT;
    }
    if (status->all_motor_online != 0U)
    {
        online |= STATUS_MOTOR_ONLINE_BIT;
    }
    if (status->referee_online != 0U)
    {
        online |= STATUS_REF_ONLINE_BIT;
    }
    if (status->degraded != 0U)
    {
        online |= STATUS_DEGRADED_BIT;
    }

    scale = status->wheel_scale_permille;
    if (scale > 1000U)
    {
        scale = 1000U;
    }

    mcu_connect.status_tx.data[0] = mcu_connect.status_tx_sequence++;
    mcu_connect.status_tx.data[1] = flags;
    mcu_connect.status_tx.data[2] = online;
    mcu_connect.status_tx.data[3] = status->motor_online_mask & 0x0FU;
    PutU16Le(&mcu_connect.status_tx.data[4], scale);
    mcu_connect.status_tx.data[6] = 0U;
    mcu_connect.status_tx.data[7] = 0U;
    mcu_connect.status = *status;
    mcu_connect.status.sequence = mcu_connect.status_tx.data[0];
    return BSP_CAN_Transmit(&mcu_connect.status_tx);
}

/** 以下接口返回内部只读快照，生命周期与整个程序一致。 */
const MCUConnectState_t *MCUConnect_GetState(void)
{
    return &mcu_connect;
}

const MCUConnectCommand_t *MCUConnect_GetCommand(void)
{
    return &mcu_connect.command;
}

const MCUConnectPose_t *MCUConnect_GetPose(void)
{
    return &mcu_connect.pose;
}

const MCUConnectRefereeHeat_t *MCUConnect_GetRefereeHeat(void)
{
    return &mcu_connect.referee_heat;
}

const MCUConnectRefereeProjectile_t *MCUConnect_GetRefereeProjectile(void)
{
    return &mcu_connect.referee_projectile;
}

const MCUConnectMouse_t *MCUConnect_GetMouse(void)
{
    return &mcu_connect.mouse;
}

const MCUConnectKeyboard_t *MCUConnect_GetKeyboard(void)
{
    return &mcu_connect.keyboard;
}

const MCUConnectStatus_t *MCUConnect_GetStatus(void)
{
    return &mcu_connect.status;
}
