#ifndef OMNI_DRIVERS_VOFA_H
#define OMNI_DRIVERS_VOFA_H

#include "stm32f4xx_hal.h"

#include <stdint.h>

/**
 * @brief VOFA+ JustFloat发送状态。
 *
 * tx_count统计HAL成功启动DMA发送的次数。它不表示PC已经接收，也不表示
 * DMA发送完成；DMA完成状态由HAL UART句柄维护，下一次发送由BSP_UART检查。
 */
typedef struct
{
    HAL_StatusTypeDef last_tx_status; /**< 最近一次实际发送尝试的HAL状态。 */
    uint8_t initialized;             /**< BSP_UART初始化成功后为1。 */
    uint8_t last_channel_count;      /**< 最近一次组帧的通道数量。 */
    uint16_t last_frame_bytes;       /**< 最近一次JustFloat帧总字节数。 */
    uint32_t tx_count;               /**< 成功启动DMA发送的累计次数。 */
    uint32_t tx_busy_skip_count;     /**< DMA尚忙而安全跳过的累计次数。 */
    uint32_t tx_error_count;         /**< 参数或DMA发送错误累计次数。 */
    uint32_t last_tx_ms;             /**< 最近一次成功启动DMA的时刻。 */
} VofaState_t;

/** @brief 绑定VOFA专用UART；该接口只初始化BSP发送对象，不启动UART接收。 */
HAL_StatusTypeDef Vofa_Init(UART_HandleTypeDef *huart);

/** @brief 当前是否已经到达下一次配置发送时刻。 */
uint8_t Vofa_IsDue(uint32_t now_ms);

/** @brief 按配置周期将一组float封装成JustFloat帧并尝试启动DMA发送。 */
void Vofa_Update(uint32_t now_ms,
                 const float *channels,
                 uint8_t count);

/** @brief 获取VOFA发送统计，供Keil Watch读取。 */
const VofaState_t *Vofa_GetState(void);

#endif
