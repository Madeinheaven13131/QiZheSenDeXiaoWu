#ifndef OMNI_DRIVERS_MCU_CONNECT_H
#define OMNI_DRIVERS_MCU_CONNECT_H

#include "omni/utils/bsp_can.h"

#include <stdint.h>

/**
 * @file mcu_connect.h
 * @brief 云台主控与底盘主控之间的CAN通信协议。
 *
 * MCUConnect只负责板间数据的打包、解包和链路诊断。底层CAN过滤、接收中断
 * 和邮箱发送由bsp_can负责；底盘或云台的控制策略仍由各自应用层决定。
 *
 * 当前协议采用标准帧、固定8字节数据区和显式小端编码。这样两块主控只需要
 * 共享本头文件描述的字节含义，不依赖C结构体的内存对齐，也不需要把一个业务
 * 数据包拆成多帧后重新拼接。
 */

/*
 * 板间CAN标准帧ID。
 * 0x400、0x401、0x410～0x413和0x420已经启用。
 */
#define MCU_CONNECT_CMD_ID          (0x400U)
#define MCU_CONNECT_POSE_ID         (0x401U)
#define MCU_CONNECT_REFEREE1_ID     (0x410U)
#define MCU_CONNECT_REFEREE2_ID     (0x411U)
#define MCU_CONNECT_MOUSE_ID        (0x412U)
#define MCU_CONNECT_KEYBOARD_ID     (0x413U)
#define MCU_CONNECT_STATUS_ID       (0x420U)
#define MCU_CONNECT_DLC             (8U)

/*
 * 每种有效报文的byte1最高位均置1，表示当前首版协议。
 * 接收端发现该位为0时拒绝本帧，并累计version_error_count。
 */
#define MCU_CONNECT_VERSION_BIT     (0x80U)

/*
 * 报文中的多字节整数统一采用小端顺序，即低字节在前、高字节在后。
 * 物理量在总线上使用整数，进入应用层后再换算为float形式的SI单位。
 *
 * 0x400 Gimbal -> Chassis，建议周期2 ms
 * byte0：序号
 * byte1：bit7版本，bit6视觉，bit5超电请求，bit4摇杆回中，bit3使能，bit2..0模式
 * byte2..3：vx，int16小端，mm/s
 * byte4..5：vy，int16小端，mm/s
 * byte6..7：wz，int16小端，mrad/s
 *
 * 0x401 Gimbal -> Chassis，建议周期2 ms
 * byte0：序号
 * byte1：bit7版本，bit0 BMI088有效，其余位清零
 * byte2..3：云台世界Yaw，int16小端，mrad
 * byte4..5：云台世界角速度，int16小端，mrad/s
 * byte6..7：保留并清零
 *
 * 0x410 Chassis -> Gimbal，当前每20 ms发送
 * byte0：序号
 * byte1：bit7版本，bit3发射口输出，bit2热量有效，bit1性能有效，bit0裁判在线
 * byte2..3：17 mm当前枪口热量，uint16小端
 * byte4..5：17 mm枪口热量上限，uint16小端
 * byte6..7：17 mm每秒冷却值，uint16小端
 *
 * 0x411 Chassis -> Gimbal，当前每20 ms发送
 * byte0：序号
 * byte1：bit7版本，bit1实测射击数据有效，bit0允许发弹量有效
 * byte2..3：17 mm允许发弹量，uint16小端
 * byte4..5：最近实测弹速，uint16小端，0.01 m/s
 * byte6：最近实测射频，Hz
 * byte7：本机器人裁判系统ID
 *
 * 0x412 Chassis -> Gimbal，当前每20 ms发送
 * byte0：序号
 * byte1：bit7版本，bit2右键，bit1左键，bit0图传键鼠有效
 * byte2..3：鼠标X，int16小端
 * byte4..5：鼠标Y，int16小端
 * byte6..7：鼠标Z，int16小端
 *
 * 0x413 Chassis -> Gimbal，当前每20 ms发送
 * byte0：序号
 * byte1：bit7版本，bit0图传键鼠有效
 * byte2..3：键盘位图，uint16小端，bit0~15依次对应W、S、A、D、Shift...B
 * byte4..7：保留并清零
 *
 * 0x420 Chassis -> Gimbal，当前周期10 ms
 * byte0：序号
 * byte1：bit7版本，bit5输出，bit4..3安全门，bit2..0模式
 * byte2：bit5降级，bit4裁判，bit3四轮，bit2大Yaw，bit1姿态，bit0命令在线
 * byte3：bit3..0依次对应FL、FR、RL、RR在线状态
 * byte4..5：轮速统一缩放比例，uint16小端，0..1000对应0.000..1.000
 * byte6..7：保留并清零
 */

typedef enum
{
    MCU_CONNECT_ROLE_CHASSIS = 0, /* 接收运动/姿态，发送裁判、键鼠和底盘状态 */
    MCU_CONNECT_ROLE_GIMBAL       /* 发送运动/姿态，接收裁判、键鼠和底盘状态 */
} MCUConnectRole_t;

/**
 * 0x400运动命令。
 * 接收后vx/vy单位为m/s，wz单位为rad/s；发送时接口接收相同单位并自动量化。
 */
typedef struct
{
    uint8_t sequence;
    uint8_t mode;
    uint8_t enable;
    uint8_t sticks_centered;
    uint8_t supercap;
    uint8_t vision;
    float vx_mps;
    float vy_mps;
    float wz_radps;
} MCUConnectCommand_t;

/**
 * 0x401云台世界姿态。
 * gimbal_yaw单位为rad，gimbal_wz单位为rad/s，正方向统一为绕Z轴逆时针。
 */
typedef struct
{
    uint8_t sequence;
    uint8_t imu_ready;
    float gimbal_yaw;
    float gimbal_wz;
} MCUConnectPose_t;

/** 0x410裁判系统性能与实时热量，供云台发射机构执行热量门控。 */
typedef struct
{
    uint8_t sequence;
    uint8_t online;
    uint8_t performance_valid;
    uint8_t heat_valid;
    uint8_t shooter_output;
    uint16_t heat;
    uint16_t heat_limit;
    uint16_t cooling;
} MCUConnectRefereeHeat_t;

/** 0x411允许发弹量和最近一次实测射击数据。 */
typedef struct
{
    uint8_t sequence;
    uint8_t allowance_valid;
    uint8_t shot_valid;
    uint8_t shot_frequency_hz;
    uint8_t robot_id;
    uint16_t projectile_allowance_17mm;
    float shot_speed_mps;
} MCUConnectRefereeProjectile_t;

/** 0x412图传鼠标数据。原始量纲由裁判系统定义，上层负责换算为控制速度。 */
typedef struct
{
    uint8_t sequence;
    uint8_t valid;
    uint8_t left_button;
    uint8_t right_button;
    int16_t x;
    int16_t y;
    int16_t z;
} MCUConnectMouse_t;

/** 0x413图传键盘数据；key_code的bit0~15依次对应W、S、A、D、Shift...B。 */
typedef struct
{
    uint8_t sequence;
    uint8_t valid;
    uint16_t key_code;
} MCUConnectKeyboard_t;

/**
 * 0x420底盘运行状态。
 * 云台可据此显示底盘链路和执行器状态；底盘安全门不依赖云台返回确认。
 */
typedef struct
{
    uint8_t sequence;
    uint8_t mode;
    uint8_t safety;
    uint8_t output_active;
    uint8_t command_online;
    uint8_t pose_online;
    uint8_t yaw_online;
    uint8_t all_motor_online;
    uint8_t referee_online;
    uint8_t degraded;
    uint8_t motor_online_mask;
    uint16_t wheel_scale_permille;
} MCUConnectStatus_t;

/**
 * 单种接收报文的协议诊断。
 *
 * accepted_count只统计通过DLC、版本、内容和序号检查的新帧。
 * lost_count根据8位序号的差值累计，序号从255回到0时仍可正常计算。
 * online由MCUConnect_Update按最后一次有效帧的时间更新。
 * 原始CAN接收次数仍可通过对应的BSP_CAN_RxInstance_t观察。
 */
typedef struct
{
    uint32_t accepted_count;
    uint32_t dlc_error_count;
    uint32_t version_error_count;
    uint32_t data_error_count;
    uint32_t duplicate_count;
    uint32_t lost_count;
    uint32_t last_update_ms;
    uint32_t receive_interval_ms;
    uint8_t last_sequence;
    uint8_t sequence_valid;
    uint8_t online;
} MCUConnectRxState_t;

/**
 * 板间通信的完整状态，也是Debug观察板间链路的统一入口。
 *
 * 各业务结构保存最近一次有效数据。rx_state保存协议诊断，
 * rx/tx保存底层CAN对象。接收回调只完成定长检查、字节解码和状态更新，
 * 不执行运动控制，因此不会把应用层计算塞进CAN中断。
 */
typedef struct
{
    MCUConnectRole_t role;
    MCUConnectCommand_t command;
    MCUConnectPose_t pose;
    MCUConnectRefereeHeat_t referee_heat;
    MCUConnectRefereeProjectile_t referee_projectile;
    MCUConnectMouse_t mouse;
    MCUConnectKeyboard_t keyboard;
    MCUConnectStatus_t status;

    MCUConnectRxState_t command_rx_state;
    MCUConnectRxState_t pose_rx_state;
    MCUConnectRxState_t referee_heat_rx_state;
    MCUConnectRxState_t referee_projectile_rx_state;
    MCUConnectRxState_t mouse_rx_state;
    MCUConnectRxState_t keyboard_rx_state;
    MCUConnectRxState_t status_rx_state;

    BSP_CAN_RxInstance_t command_rx;
    BSP_CAN_RxInstance_t pose_rx;
    BSP_CAN_RxInstance_t referee_heat_rx;
    BSP_CAN_RxInstance_t referee_projectile_rx;
    BSP_CAN_RxInstance_t mouse_rx;
    BSP_CAN_RxInstance_t keyboard_rx;
    BSP_CAN_RxInstance_t status_rx;
    BSP_CAN_TxInstance_t command_tx;
    BSP_CAN_TxInstance_t pose_tx;
    BSP_CAN_TxInstance_t referee_heat_tx;
    BSP_CAN_TxInstance_t referee_projectile_tx;
    BSP_CAN_TxInstance_t mouse_tx;
    BSP_CAN_TxInstance_t keyboard_tx;
    BSP_CAN_TxInstance_t status_tx;

    uint8_t command_tx_sequence;
    uint8_t pose_tx_sequence;
    uint8_t referee_heat_tx_sequence;
    uint8_t referee_projectile_tx_sequence;
    uint8_t mouse_tx_sequence;
    uint8_t keyboard_tx_sequence;
    uint8_t status_tx_sequence;
    uint8_t initialized;
} MCUConnectState_t;

/**
 * @brief 初始化板间通信并注册当前主控需要接收的精确CAN ID。
 * @param hcan 板间CAN句柄；当前整车使用CAN1。
 * @param role 当前固件所属主控，决定三种报文的收发方向。
 * @return HAL_OK表示对象建立完成，HAL_ERROR表示参数或CAN对象初始化失败。
 *
 * 本函数不启动CAN。Yaw电机等同总线接收对象注册完成后，由上层统一调用
 * BSP_CAN_Start，保证过滤器和通知一次性准备完整。
 */
HAL_StatusTypeDef MCUConnect_Init(CAN_HandleTypeDef *hcan,
                                  MCUConnectRole_t role);

/**
 * @brief 按最后一帧有效报文的接收时间更新在线状态。
 * @param now_ms 当前HAL毫秒时间。
 * @param timeout_ms 允许的最大断帧时间；底盘当前配置为50 ms。
 * @note 本函数不发送报文，也不会直接改变电机输出。
 */
void MCUConnect_Update(uint32_t now_ms,
                       uint32_t timeout_ms);

/*
 * 发送接口根据字段定义打包固定8字节报文，并自动递增各自的8位序号。
 * 接口只尝试向硬件邮箱提交一次，不等待邮箱释放，适合在周期控制流程中调用。
 */
HAL_StatusTypeDef MCUConnect_SendCommand(const MCUConnectCommand_t *command);
HAL_StatusTypeDef MCUConnect_SendPose(const MCUConnectPose_t *pose);
HAL_StatusTypeDef MCUConnect_SendRefereeHeat(
    const MCUConnectRefereeHeat_t *referee);
HAL_StatusTypeDef MCUConnect_SendRefereeProjectile(
    const MCUConnectRefereeProjectile_t *referee);
HAL_StatusTypeDef MCUConnect_SendMouse(const MCUConnectMouse_t *mouse);
HAL_StatusTypeDef MCUConnect_SendKeyboard(
    const MCUConnectKeyboard_t *keyboard);
HAL_StatusTypeDef MCUConnect_SendStatus(const MCUConnectStatus_t *status);

/* 返回模块内部只读状态，供应用层和Debug读取，不允许调用方修改。 */
const MCUConnectState_t *MCUConnect_GetState(void);
const MCUConnectCommand_t *MCUConnect_GetCommand(void);
const MCUConnectPose_t *MCUConnect_GetPose(void);
const MCUConnectRefereeHeat_t *MCUConnect_GetRefereeHeat(void);
const MCUConnectRefereeProjectile_t *MCUConnect_GetRefereeProjectile(void);
const MCUConnectMouse_t *MCUConnect_GetMouse(void);
const MCUConnectKeyboard_t *MCUConnect_GetKeyboard(void);
const MCUConnectStatus_t *MCUConnect_GetStatus(void);

#endif
