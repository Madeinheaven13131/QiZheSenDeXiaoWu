#ifndef OMNI_DRIVERS_VT03_H
#define OMNI_DRIVERS_VT03_H

#include "stm32f4xx_hal.h"

#include <stdint.h>

#define VT03_CHANNEL_COUNT (4U)

/** @brief VT03串口链路最近一次有效异常的归因。 */
typedef enum
{
    VT03_ERROR_NONE = 0,
    VT03_ERROR_TIMEOUT,
    VT03_ERROR_INVALID_HEADER,
    VT03_ERROR_CRC,
    VT03_ERROR_RX_RING_OVERFLOW,
    VT03_ERROR_RX_DMA_RESTART,
    VT03_ERROR_UART_PARITY,
    VT03_ERROR_UART_NOISE,
    VT03_ERROR_UART_FRAME,
    VT03_ERROR_UART_OVERRUN,
    VT03_ERROR_UART_DMA,
    VT03_ERROR_UART_UNKNOWN
} VT03_ErrorReason_t;

/**
 * @brief VT03最新一帧遥控数据及USART6链路诊断。
 *
 * channel和wheel均为11位原始值。mouse_x/y/z为有符号增量，key_code
 * 使用官方W/S/A/D/Shift等16位键盘位图。pause置位时，上层应立即停止输出。
 */
typedef struct
{
    uint16_t channel[VT03_CHANNEL_COUNT];
    uint16_t wheel;
    int16_t mouse_x;
    int16_t mouse_y;
    int16_t mouse_z;
    uint16_t key_code;

    uint8_t mode_switch;
    uint8_t pause;
    uint8_t function_left;
    uint8_t function_right;
    uint8_t trigger;
    uint8_t mouse_left;
    uint8_t mouse_right;
    uint8_t mouse_middle;

    VT03_ErrorReason_t active_error;
    VT03_ErrorReason_t last_error;
    HAL_StatusTypeDef last_restart_status;
    uint8_t initialized;
    uint8_t valid;
    uint8_t online;
    uint8_t recovery_pending;
    uint32_t last_update_ms;
    uint32_t last_error_ms;
    uint32_t last_restart_ms;
    uint32_t last_hal_error;
    uint32_t frame_interval_ms;
    uint32_t valid_frame_count;
    uint32_t invalid_frame_count;
    uint32_t header_error_count;
    uint32_t crc_error_count;
    uint32_t timeout_count;
    uint32_t uart_error_count;
    uint32_t rx_overflow_count;
    uint32_t rx_restart_error_count;
    uint32_t restart_attempt_count;
    uint32_t restart_success_count;
} VT03_Data_t;

HAL_StatusTypeDef VT03_Init(UART_HandleTypeDef *huart);
void VT03_RxEventHandler(uint16_t size);
void VT03_UARTErrorHandler(uint32_t now_ms, uint32_t hal_error_code);
void VT03_RunOnce(uint32_t now_ms);
const VT03_Data_t *VT03_GetData(void);

#endif
