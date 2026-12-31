#ifndef OMNI_DRIVERS_MOTOR_M2006_H
#define OMNI_DRIVERS_MOTOR_M2006_H

#include "omni/utils/bsp_can.h"

#include <stdint.h>

/*
 * DJI M2006 + C610 CAN驱动。
 * ID 1～4共享0x200控制帧，反馈标准帧为0x200 + ID。编码器和转速均位于
 * 电机转子侧；步兵拨弹电机当前使用ID 3，即反馈0x203。
 */
#define M2006_ID_MIN           (1U)
#define M2006_ID_MAX           (4U)
#define M2006_CURRENT_RAW_MAX  (10000)
#define M2006_CURRENT_MAX_A    (10.0f)

/** @brief 同一路CAN上的M2006电流发送组。 */
typedef struct
{
    CAN_HandleTypeDef *hcan;
    BSP_CAN_TxInstance_t current_tx_200;
    int16_t current_command[M2006_ID_MAX];
    uint8_t active_mask;
    uint8_t initialized;
} M2006_Bus_t;

/**
 * @brief 单台M2006反馈与命令状态。
 *
 * total_angle_rad按编码器跨零累计转子机械角。拨弹位置环可在应用层结合减速比
 * 和每发编码器计数解释该角度，驱动层只保存设备原始物理量。
 */
typedef struct
{
    BSP_CAN_RxInstance_t rx;
    M2006_Bus_t *bus;
    uint8_t id;

    uint16_t ecd;
    uint16_t last_ecd;
    int32_t round_count;
    int16_t speed_raw;
    int16_t current_raw;
    uint8_t temperature_c;

    float angle_rad;
    float total_angle_rad;
    float speed_rpm;
    float current_a;
    float current_command_a;

    uint32_t last_update_ms;
    uint8_t angle_initialized;
    uint8_t online;
    uint8_t initialized;
} M2006_t;

HAL_StatusTypeDef M2006_BusInit(M2006_Bus_t *bus,
                                CAN_HandleTypeDef *hcan);

HAL_StatusTypeDef M2006_Init(M2006_t *motor,
                             M2006_Bus_t *bus,
                             uint8_t id,
                             uint32_t rx_fifo);

/** 设置目标电流缓存；实际发送由M2006_SendCurrent统一完成。 */
void M2006_SetCurrent(M2006_t *motor,
                      int16_t current_raw);
void M2006_SetCurrentA(M2006_t *motor,
                       float current_a);

HAL_StatusTypeDef M2006_SendCurrent(M2006_Bus_t *bus);
void M2006_ClearCurrent(M2006_Bus_t *bus);
uint8_t M2006_CheckOnline(M2006_t *motor,
                          uint32_t timeout_ms);

#endif
