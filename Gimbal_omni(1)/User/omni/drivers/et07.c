#include "omni/drivers/et07.h"

#include "omni/config.h"
#include "omni/utils/bsp_uart.h"

#include <string.h>

#define ET07_FRAME_LENGTH (25U)
#define ET07_FRAME_HEADER (0x0FU)
#define ET07_FRAME_END    (0x00U)
#define ET07_FLAG_FRAME_LOST_MASK (1U << 2U)
#define ET07_FLAG_FAILSAFE_MASK   (1U << 3U)

static BSP_UART_t et07_uart;
static uint8_t frame_buffer[ET07_FRAME_LENGTH];
static uint8_t frame_index;
static ET07_Data_t data;
static uint32_t next_restart_ms;
static uint32_t online_frame_floor;
static uint8_t timeout_latched;
static uint8_t restart_requested;

/* UART错误回调只写入这组轻量邮箱，实际恢复统一放在500 Hz主循环。 */
static volatile uint8_t uart_error_pending;
static volatile uint32_t pending_hal_error;
static volatile uint32_t pending_error_ms;

static uint8_t TimeReached(uint32_t now_ms, uint32_t deadline_ms)
{
    return (uint8_t)((int32_t)(now_ms - deadline_ms) >= 0);
}

static void RecordError(ET07_ErrorReason_t reason, uint32_t now_ms)
{
    data.active_error = reason;
    data.last_error = reason;
    data.last_error_ms = now_ms;
    data.error_count++;
}

/** 统计HAL错误位，并以影响较大的错误作为本次归因。 */
static ET07_ErrorReason_t ClassifyUartError(uint32_t error_code)
{
    ET07_ErrorReason_t reason = ET07_ERROR_UART_UNKNOWN;

    if ((error_code & HAL_UART_ERROR_PE) != 0U)
    {
        data.uart_parity_error_count++;
        reason = ET07_ERROR_UART_PARITY;
    }
    if ((error_code & HAL_UART_ERROR_NE) != 0U)
    {
        data.uart_noise_error_count++;
        reason = ET07_ERROR_UART_NOISE;
    }
    if ((error_code & HAL_UART_ERROR_FE) != 0U)
    {
        data.uart_frame_error_count++;
        reason = ET07_ERROR_UART_FRAME;
    }
    if ((error_code & HAL_UART_ERROR_ORE) != 0U)
    {
        data.uart_overrun_error_count++;
        reason = ET07_ERROR_UART_OVERRUN;
    }
    if ((error_code & HAL_UART_ERROR_DMA) != 0U)
    {
        data.uart_dma_error_count++;
        reason = ET07_ERROR_UART_DMA;
    }
    if (error_code == HAL_UART_ERROR_NONE)
    {
        data.uart_unknown_error_count++;
    }
    return reason;
}

static void HandlePendingUartError(uint32_t now_ms)
{
    uint32_t primask;
    uint32_t error_code;
    uint32_t error_ms;
    uint8_t pending;

    /* 复制并清空中断邮箱，临界区只覆盖三个标量。 */
    primask = __get_PRIMASK();
    __disable_irq();
    pending = uart_error_pending;
    error_code = pending_hal_error;
    error_ms = pending_error_ms;
    uart_error_pending = 0U;
    pending_hal_error = HAL_UART_ERROR_NONE;
    __set_PRIMASK(primask);

    if (pending == 0U)
    {
        return;
    }

    data.online = 0U;
    data.last_hal_error = error_code;
    data.uart_error_count++;
    RecordError(ClassifyUartError(error_code), error_ms);
    restart_requested = 1U;
    data.recovery_pending = 1U;
    timeout_latched = 1U;
    next_restart_ms = now_ms;
}

static void UpdateBspDiagnostics(uint32_t now_ms)
{
    if (data.rx_overflow_count != et07_uart.rx_overflow_count)
    {
        data.rx_overflow_count = et07_uart.rx_overflow_count;
        RecordError(ET07_ERROR_RX_RING_OVERFLOW, now_ms);
        restart_requested = 1U;
        data.recovery_pending = 1U;
        next_restart_ms = now_ms;
    }

    if (data.rx_restart_error_count
        != et07_uart.rx_restart_error_count)
    {
        data.rx_restart_error_count =
            et07_uart.rx_restart_error_count;
        RecordError(ET07_ERROR_RX_DMA_RESTART, now_ms);
        restart_requested = 1U;
        data.recovery_pending = 1U;
        next_restart_ms = now_ms;
    }
}

static void RecoverReceive(uint32_t now_ms)
{
    HAL_StatusTypeDef status;

    if ((restart_requested == 0U)
        || (TimeReached(now_ms, next_restart_ms) == 0U))
    {
        return;
    }

    restart_requested = 0U;
    data.recovery_pending = 1U;
    data.restart_attempt_count++;
    data.last_restart_ms = now_ms;
    /* 恢复完成后必须等到一帧新数据，不能让错误前的时间戳重新置online。 */
    online_frame_floor = data.valid_frame_count;
    frame_index = 0U;
    status = BSP_UART_RecoverReceiveToIdle_DMA(&et07_uart);
    data.last_restart_status = status;
    data.rx_restart_error_count = et07_uart.rx_restart_error_count;
    next_restart_ms = now_ms + ET07_RX_RESTART_PERIOD_MS;

    if (status == HAL_OK)
    {
        data.restart_success_count++;
        data.recovery_pending = 0U;
        data.online = 0U;
        return;
    }

    RecordError(ET07_ERROR_RX_DMA_RESTART, now_ms);
    restart_requested = 1U;
}

static uint16_t DecodeChannel(const uint8_t *frame,
                              uint8_t channel_index)
{
    uint16_t bit_offset;
    uint8_t byte_index;
    uint8_t bit_shift;
    uint32_t packed;

    bit_offset = (uint16_t)channel_index * 11U;
    byte_index = (uint8_t)(1U + bit_offset / 8U);
    bit_shift = (uint8_t)(bit_offset % 8U);
    packed = (uint32_t)frame[byte_index]
             | ((uint32_t)frame[byte_index + 1U] << 8U)
             | ((uint32_t)frame[byte_index + 2U] << 16U);
    return (uint16_t)((packed >> bit_shift) & 0x07FFU);
}

static void DecodeFrame(const uint8_t *frame, uint32_t now_ms)
{
    uint8_t index;

    for (index = 0U; index < ET07_CHANNEL_COUNT; index++)
    {
        data.channel[index] = DecodeChannel(frame, index);
    }
    data.flags = frame[23];
    data.frame_lost =
        ((data.flags & ET07_FLAG_FRAME_LOST_MASK) != 0U) ? 1U : 0U;
    data.failsafe =
        ((data.flags & ET07_FLAG_FAILSAFE_MASK) != 0U) ? 1U : 0U;
    data.last_update_ms = now_ms;
    data.valid_frame_count++;

    if (data.failsafe != 0U)
    {
        data.failsafe_count++;
        RecordError(ET07_ERROR_RECEIVER_FAILSAFE, now_ms);
    }
    else if (data.frame_lost != 0U)
    {
        data.frame_lost_count++;
        RecordError(ET07_ERROR_RECEIVER_FRAME_LOST, now_ms);
    }
    else
    {
        data.active_error = ET07_ERROR_NONE;
    }
    timeout_latched = 0U;
}

HAL_StatusTypeDef ET07_Init(UART_HandleTypeDef *huart)
{
    HAL_StatusTypeDef status;
    uint32_t now_ms;

    frame_index = 0U;
    memset(&data, 0, sizeof(data));
    online_frame_floor = 0U;
    timeout_latched = 0U;
    restart_requested = 0U;
    uart_error_pending = 0U;
    pending_hal_error = HAL_UART_ERROR_NONE;
    pending_error_ms = 0U;
    data.active_error = ET07_ERROR_NONE;
    data.last_error = ET07_ERROR_NONE;
    data.last_restart_status = HAL_OK;
    status = BSP_UART_Init(&et07_uart, huart);
    if (status != HAL_OK)
    {
        return status;
    }
    status = BSP_UART_StartReceiveToIdle_DMA(&et07_uart);
    data.last_restart_status = status;
    now_ms = HAL_GetTick();
    next_restart_ms = now_ms + ET07_RX_RESTART_PERIOD_MS;
    if (status != HAL_OK)
    {
        RecordError(ET07_ERROR_RX_DMA_RESTART, now_ms);
    }
    return status;
}

void ET07_RxEventHandler(uint16_t size)
{
    BSP_UART_RxEventHandler(&et07_uart, size);
}

void ET07_UARTErrorHandler(uint32_t now_ms, uint32_t hal_error_code)
{
    /* 中断内只合并HAL错误位并请求主循环处理。 */
    pending_hal_error |= hal_error_code;
    pending_error_ms = now_ms;
    uart_error_pending = 1U;
}

void ET07_RunOnce(uint32_t now_ms)
{
    uint8_t byte;
    uint8_t recent_frame;

    HandlePendingUartError(now_ms);
    UpdateBspDiagnostics(now_ms);

    while (BSP_UART_ReadByte(&et07_uart, &byte) != 0U)
    {
        if (frame_index == 0U)
        {
            if (byte == ET07_FRAME_HEADER)
            {
                frame_buffer[0] = byte;
                frame_index = 1U;
            }
            continue;
        }

        frame_buffer[frame_index++] = byte;
        if (frame_index < ET07_FRAME_LENGTH)
        {
            continue;
        }

        if (frame_buffer[ET07_FRAME_LENGTH - 1U] == ET07_FRAME_END)
        {
            DecodeFrame(frame_buffer, now_ms);
        }
        else
        {
            data.invalid_frame_count++;
            RecordError(ET07_ERROR_INVALID_FRAME, now_ms);
        }
        frame_index = (byte == ET07_FRAME_HEADER) ? 1U : 0U;
        if (frame_index != 0U)
        {
            frame_buffer[0] = byte;
        }
    }

    recent_frame =
        (uint8_t)((data.valid_frame_count != online_frame_floor)
                  && ((uint32_t)(now_ms - data.last_update_ms)
                      <= RC_TIMEOUT_MS));
    data.online = recent_frame;

    if (recent_frame != 0U)
    {
        timeout_latched = 0U;
    }
    else if ((uint32_t)(now_ms - data.last_update_ms)
             > RC_TIMEOUT_MS)
    {
        if (timeout_latched == 0U)
        {
            timeout_latched = 1U;
            data.timeout_count++;
            RecordError(ET07_ERROR_TIMEOUT, now_ms);
        }
        if (TimeReached(now_ms, next_restart_ms) != 0U)
        {
            restart_requested = 1U;
            data.recovery_pending = 1U;
        }
    }

    RecoverReceive(now_ms);
}

const ET07_Data_t *ET07_GetData(void)
{
    return &data;
}
