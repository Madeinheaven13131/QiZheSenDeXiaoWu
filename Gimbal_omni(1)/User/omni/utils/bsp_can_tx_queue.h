#ifndef OMNI_UTILS_BSP_CAN_TX_QUEUE_H
#define OMNI_UTILS_BSP_CAN_TX_QUEUE_H

#include "omni/utils/bsp_can.h"

#include <stdint.h>

#define BSP_CAN_TX_QUEUE_DEPTH  (8U)

/**
 * @brief 单条CAN总线的待发队列运行状态
 *
 * 队列仅在三个硬件发送邮箱都已占用时接收新帧。同一发送对象
 * 已有待发帧时，新数据覆盖旧数据，使电机电流和运动目标始终保留最新值。
 */
typedef struct
{
    volatile uint32_t enqueue_count; /**< 新帧进入软件队列的次数。 */
    volatile uint32_t replace_count; /**< 新数据覆盖同对象待发帧的次数。 */
    volatile uint32_t dequeue_count; /**< 待发帧成功补入硬件邮箱的次数。 */
    volatile uint32_t overflow_count; /**< 队列已满且无法替换时的拒绝次数。 */
    volatile uint32_t drain_error_count; /**< 排空队列时HAL提交失败的次数。 */
    volatile uint8_t pending_count; /**< 当前等待进入硬件邮箱的帧数。 */
    volatile uint8_t high_watermark; /**< 上电后队列的最大占用深度。 */
} BSP_CAN_TxQueueState_t;

/** @brief 开启邮箱释放通知和对应CAN TX中断。 */
HAL_StatusTypeDef BSP_CAN_TxQueue_Start(CAN_HandleTypeDef *hcan);

/**
 * @brief 将一帧直接送入邮箱，或复制到对应CAN待发队列
 * @return 进入硬件邮箱或软件队列均返回HAL_OK；队列满返回HAL_BUSY。
 */
HAL_StatusTypeDef BSP_CAN_TxQueue_Submit(BSP_CAN_TxInstance_t *instance);

/** @brief 返回指定CAN外设的发送队列监视状态。 */
const BSP_CAN_TxQueueState_t *BSP_CAN_TxQueue_GetState(
    CAN_HandleTypeDef *hcan);

#endif
