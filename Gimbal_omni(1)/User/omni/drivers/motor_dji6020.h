#ifndef OMNI_DRIVERS_MOTOR_DJI6020_H
#define OMNI_DRIVERS_MOTOR_DJI6020_H

#include "omni/utils/bsp_can.h"

#include <stdint.h>

/* GM6020在电流模式下的保护上限。发送前统一换算到协议原始值。 */
#define DJI6020_CURRENT_MAX_A  (3.0f)

/**
 * @brief 同一条CAN总线上的GM6020电流发送组
 *
 * 电流控制协议规定ID 1～4共用0x1FF，ID 5～7共用0x2FF。current_command按
 * 拨码ID减一索引保存，active_mask标记本工程实际注册的电机。
 */
typedef struct
{
    CAN_HandleTypeDef *hcan;              /**< 电机所在CAN句柄。 */
    BSP_CAN_TxInstance_t current_tx_1ff;  /**< ID 1～4的0x1FF发送对象。 */
    BSP_CAN_TxInstance_t current_tx_2ff;  /**< ID 5～7的0x2FF发送对象。 */
    int16_t current_command[7];           /**< 各ID待发送的协议原始电流。 */
    uint8_t active_mask;                  /**< bit0～bit6分别表示ID 1～7。 */
    uint8_t initialized;                  /**< 两组发送对象就绪时为1。 */
} DJI6020_Bus_t;

/**
 * @brief 单台GM6020的反馈、命令和在线状态
 *
 * 反馈字段由CAN接收中断更新。应用层在固定周期读取这些字段，并通过
 * DJI6020_CheckOnline刷新在线标志。
 */
typedef struct
{
    BSP_CAN_RxInstance_t rx; /**< 反馈帧接收对象，标准ID为0x204+id。 */
    DJI6020_Bus_t *bus;      /**< 所属电流发送组。 */
    uint8_t id;              /**< 电机拨码ID，范围1～7。 */

    uint16_t ecd;            /**< 当前单圈编码器值，范围0～8191。 */
    uint16_t last_ecd;       /**< 上一帧单圈编码器值。 */
    int32_t round_count;     /**< 根据跨零点变化累计的机械圈数。 */
    int16_t speed_raw;       /**< 反馈转速，协议单位rpm。 */
    int16_t current_raw;     /**< 反馈转矩电流原始值。 */
    uint8_t temperature_c;   /**< 电机温度，单位摄氏度。 */

    float angle_rad;         /**< 单圈机械角，范围[0, 2pi)，单位rad。 */
    float total_angle_rad;   /**< 跨圈累计机械角，单位rad。 */
    float speed_rpm;         /**< 反馈转速，单位rpm。 */
    float current_a;         /**< 换算后的反馈电流，单位A。 */
    float current_command_a; /**< 当前限幅后的命令电流，单位A。 */

    uint32_t last_update_ms; /**< 最近一次有效反馈时间，单位ms。 */
    uint8_t angle_initialized; /**< 已取得首帧角度时为1。 */
    uint8_t online;            /**< 反馈未超时时为1。 */
    uint8_t initialized;       /**< 接收对象注册完成时为1。 */
} DJI6020_t;

/** @brief 初始化一条CAN总线上的0x1FF和0x2FF电流发送对象。 */
HAL_StatusTypeDef DJI6020_BusInit(DJI6020_Bus_t *bus,
                                  CAN_HandleTypeDef *hcan);

/** @brief 注册一台GM6020及其精确反馈ID。 */
HAL_StatusTypeDef DJI6020_Init(DJI6020_t *motor,
                               DJI6020_Bus_t *bus,
                               uint8_t id,
                               uint32_t rx_fifo);

/** @brief 设置单台电机命令电流，并限制到正负3 A。 */
void DJI6020_SetCurrentA(DJI6020_t *motor,
                         float current_a);

/** @brief 把已注册电机的命令打包到分组帧并立即提交发送。 */
HAL_StatusTypeDef DJI6020_SendCurrent(DJI6020_Bus_t *bus);

/** @brief 把指定电机命令置零，并发送其所在分组帧。 */
HAL_StatusTypeDef DJI6020_Stop(DJI6020_t *motor);

/** @brief 根据反馈时间戳刷新并返回在线状态。 */
uint8_t DJI6020_CheckOnline(DJI6020_t *motor,
                            uint32_t timeout_ms);

#endif
