#ifndef OMNI_DRIVERS_ET07_H
#define OMNI_DRIVERS_ET07_H

#include "stm32f4xx_hal.h"

#define ET07_CHANNEL_COUNT (10U)

typedef enum
{
    ET07_CHANNEL_1 = 0,
    ET07_CHANNEL_2,
    ET07_CHANNEL_3,
    ET07_CHANNEL_4,
    ET07_CHANNEL_5,
    ET07_CHANNEL_6,
    ET07_CHANNEL_7,
    ET07_CHANNEL_8,
    ET07_CHANNEL_9,
    ET07_CHANNEL_10
} ET07_Channel_t;

/**
 * @brief ET07最近一次接收异常的归因。
 *
 * RECEIVER_*来自SBUS状态字；UART_*来自STM32 HAL错误码；TIMEOUT表示
 * 在RC_TIMEOUT_MS内没有形成新的有效帧。last_error保留历史归因，
 * active_error会在收到新的正常帧后恢复为NONE。
 */
typedef enum
{
    ET07_ERROR_NONE = 0,
    ET07_ERROR_TIMEOUT,
    ET07_ERROR_RECEIVER_FRAME_LOST,
    ET07_ERROR_RECEIVER_FAILSAFE,
    ET07_ERROR_INVALID_FRAME,
    ET07_ERROR_RX_RING_OVERFLOW,
    ET07_ERROR_RX_DMA_RESTART,
    ET07_ERROR_UART_PARITY,
    ET07_ERROR_UART_NOISE,
    ET07_ERROR_UART_FRAME,
    ET07_ERROR_UART_OVERRUN,
    ET07_ERROR_UART_DMA,
    ET07_ERROR_UART_UNKNOWN
} ET07_ErrorReason_t;

/** @brief ET07最近有效帧的十个通道与链路诊断。 */
typedef struct
{
    uint16_t channel[ET07_CHANNEL_COUNT];
    ET07_ErrorReason_t active_error; /**< 当前导致链路不可用或降级的原因。 */
    ET07_ErrorReason_t last_error;   /**< 最近一次异常，恢复后仍保留。 */
    HAL_StatusTypeDef last_restart_status;
    uint8_t flags;
    uint8_t frame_lost;
    uint8_t failsafe;
    uint8_t online;
    uint8_t recovery_pending;
    uint32_t last_update_ms;
    uint32_t last_error_ms;
    uint32_t last_restart_ms;
    uint32_t last_hal_error;
    uint32_t valid_frame_count;
    uint32_t invalid_frame_count;
    uint32_t error_count;
    uint32_t frame_lost_count;
    uint32_t failsafe_count;
    uint32_t timeout_count;
    uint32_t uart_error_count;
    uint32_t uart_parity_error_count;
    uint32_t uart_noise_error_count;
    uint32_t uart_frame_error_count;
    uint32_t uart_overrun_error_count;
    uint32_t uart_dma_error_count;
    uint32_t uart_unknown_error_count;
    uint32_t rx_overflow_count;
    uint32_t rx_restart_error_count;
    uint32_t restart_attempt_count;
    uint32_t restart_success_count;
} ET07_Data_t;

HAL_StatusTypeDef ET07_Init(UART_HandleTypeDef *huart);
void ET07_RxEventHandler(uint16_t size);
void ET07_UARTErrorHandler(uint32_t now_ms, uint32_t hal_error_code);
void ET07_RunOnce(uint32_t now_ms);
const ET07_Data_t *ET07_GetData(void);

#endif
