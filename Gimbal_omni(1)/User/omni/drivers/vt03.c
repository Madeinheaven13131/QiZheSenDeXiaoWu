#include "omni/drivers/vt03.h"

#include "omni/algorithms/crc.h"
#include "omni/config.h"
#include "omni/utils/bsp_uart.h"

#include <string.h>

#define VT03_FRAME_LENGTH   (21U)
#define VT03_FRAME_HEADER_0 (0xA9U)
#define VT03_FRAME_HEADER_1 (0x53U)

static BSP_UART_t vt03_uart;
static VT03_Data_t data;
static uint8_t frame[VT03_FRAME_LENGTH];
static uint8_t frame_index;
static uint8_t restart_requested;
static uint8_t timeout_latched;
static uint32_t next_restart_ms;
static uint32_t online_frame_floor;

/* UART错误中断只写轻量邮箱，DMA恢复和状态统计由500 Hz主循环执行。 */
static volatile uint8_t uart_error_pending;
static volatile uint32_t pending_hal_error;
static volatile uint32_t pending_error_ms;

static uint8_t TimeReached(uint32_t now_ms, uint32_t deadline_ms)
{
    return (uint8_t)((int32_t)(now_ms - deadline_ms) >= 0);
}

static void RecordError(VT03_ErrorReason_t reason, uint32_t now_ms)
{
    data.active_error = reason;
    data.last_error = reason;
    data.last_error_ms = now_ms;
}

/** 按协议的低位优先顺序，从任意bit偏移读取不超过16位的无符号字段。 */
static uint16_t ReadBits(const uint8_t *source,
                         uint16_t bit_offset,
                         uint8_t bit_count)
{
    uint8_t byte_index;
    uint8_t bit_shift;
    uint32_t packed;
    uint32_t mask;

    byte_index = (uint8_t)(bit_offset / 8U);
    bit_shift = (uint8_t)(bit_offset % 8U);
    packed = (uint32_t)source[byte_index]
             | ((uint32_t)source[byte_index + 1U] << 8U)
             | ((uint32_t)source[byte_index + 2U] << 16U);
    mask = ((uint32_t)1U << bit_count) - 1U;
    return (uint16_t)((packed >> bit_shift) & mask);
}

static int16_t ReadInt16(const uint8_t *source)
{
    uint16_t raw;

    raw = (uint16_t)source[0]
          | ((uint16_t)source[1] << 8U);
    return (int16_t)raw;
}

static VT03_ErrorReason_t ClassifyUartError(uint32_t error_code)
{
    VT03_ErrorReason_t reason;

    reason = VT03_ERROR_UART_UNKNOWN;
    if ((error_code & HAL_UART_ERROR_PE) != 0U)
    {
        reason = VT03_ERROR_UART_PARITY;
    }
    if ((error_code & HAL_UART_ERROR_NE) != 0U)
    {
        reason = VT03_ERROR_UART_NOISE;
    }
    if ((error_code & HAL_UART_ERROR_FE) != 0U)
    {
        reason = VT03_ERROR_UART_FRAME;
    }
    if ((error_code & HAL_UART_ERROR_ORE) != 0U)
    {
        reason = VT03_ERROR_UART_OVERRUN;
    }
    if ((error_code & HAL_UART_ERROR_DMA) != 0U)
    {
        reason = VT03_ERROR_UART_DMA;
    }
    return reason;
}

static void HandlePendingUartError(uint32_t now_ms)
{
    uint32_t primask;
    uint32_t error_code;
    uint32_t error_ms;
    uint8_t pending;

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
    data.valid = 0U;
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
    if (data.rx_overflow_count != vt03_uart.rx_overflow_count)
    {
        data.rx_overflow_count = vt03_uart.rx_overflow_count;
        RecordError(VT03_ERROR_RX_RING_OVERFLOW, now_ms);
        restart_requested = 1U;
        data.recovery_pending = 1U;
        next_restart_ms = now_ms;
    }

    if (data.rx_restart_error_count
        != vt03_uart.rx_restart_error_count)
    {
        data.rx_restart_error_count = vt03_uart.rx_restart_error_count;
        RecordError(VT03_ERROR_RX_DMA_RESTART, now_ms);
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
    online_frame_floor = data.valid_frame_count;
    frame_index = 0U;
    status = BSP_UART_RecoverReceiveToIdle_DMA(&vt03_uart);
    data.last_restart_status = status;
    data.rx_restart_error_count = vt03_uart.rx_restart_error_count;
    next_restart_ms = now_ms + VT03_RX_RESTART_PERIOD_MS;

    if (status == HAL_OK)
    {
        data.restart_success_count++;
        data.recovery_pending = 0U;
        return;
    }

    RecordError(VT03_ERROR_RX_DMA_RESTART, now_ms);
    restart_requested = 1U;
}

/**
 * 2026 VT03帧的前76 bit连续承载四通道、模式开关和拨轮。
 * 这里显式按bit偏移解码，避免C位域布局随编译器变化。
 */
static void DecodeFrame(uint32_t now_ms)
{
    uint8_t index;
    uint32_t previous_ms;

    previous_ms = data.last_update_ms;
    for (index = 0U; index < VT03_CHANNEL_COUNT; index++)
    {
        data.channel[index] = ReadBits(frame,
                                       (uint16_t)(16U + 11U * index),
                                       11U);
    }
    data.mode_switch = (uint8_t)ReadBits(frame, 60U, 2U);
    data.pause = (uint8_t)ReadBits(frame, 62U, 1U);
    data.function_left = (uint8_t)ReadBits(frame, 63U, 1U);
    data.function_right = (uint8_t)ReadBits(frame, 64U, 1U);
    data.wheel = ReadBits(frame, 65U, 11U);
    data.trigger = (uint8_t)ReadBits(frame, 76U, 1U);
    data.mouse_x = ReadInt16(&frame[10]);
    data.mouse_y = ReadInt16(&frame[12]);
    data.mouse_z = ReadInt16(&frame[14]);
    data.mouse_left = (uint8_t)ReadBits(frame, 128U, 2U);
    data.mouse_right = (uint8_t)ReadBits(frame, 130U, 2U);
    data.mouse_middle = (uint8_t)ReadBits(frame, 132U, 2U);
    data.key_code = ReadBits(frame, 136U, 16U);

    data.last_update_ms = now_ms;
    data.frame_interval_ms = (data.valid_frame_count == 0U)
                             ? 0U : now_ms - previous_ms;
    data.valid_frame_count++;
    data.valid = 1U;
    data.active_error = VT03_ERROR_NONE;
    timeout_latched = 0U;
}

/** CRC失败时保留帧内可能出现的下一组A9 53，缩短重新同步时间。 */
static void ResyncFrame(void)
{
    uint8_t index;
    uint8_t remaining;

    for (index = 1U; (uint8_t)(index + 1U) < frame_index; index++)
    {
        if ((frame[index] == VT03_FRAME_HEADER_0)
            && (frame[index + 1U] == VT03_FRAME_HEADER_1))
        {
            remaining = (uint8_t)(frame_index - index);
            memmove(frame, &frame[index], remaining);
            frame_index = remaining;
            return;
        }
    }

    if ((frame_index != 0U)
        && (frame[frame_index - 1U] == VT03_FRAME_HEADER_0))
    {
        frame[0] = VT03_FRAME_HEADER_0;
        frame_index = 1U;
    }
    else
    {
        frame_index = 0U;
    }
}

static void ProcessRx(uint32_t now_ms)
{
    uint8_t byte;

    while (BSP_UART_ReadByte(&vt03_uart, &byte) != 0U)
    {
        if (frame_index == 0U)
        {
            if (byte == VT03_FRAME_HEADER_0)
            {
                frame[0] = byte;
                frame_index = 1U;
            }
            else
            {
                data.header_error_count++;
            }
            continue;
        }

        if (frame_index == 1U)
        {
            if (byte == VT03_FRAME_HEADER_1)
            {
                frame[1] = byte;
                frame_index = 2U;
            }
            else if (byte != VT03_FRAME_HEADER_0)
            {
                data.header_error_count++;
                RecordError(VT03_ERROR_INVALID_HEADER, now_ms);
                frame_index = 0U;
            }
            continue;
        }

        frame[frame_index++] = byte;
        if (frame_index < VT03_FRAME_LENGTH)
        {
            continue;
        }

        if (Crc16_Verify(frame, VT03_FRAME_LENGTH) != 0U)
        {
            DecodeFrame(now_ms);
            frame_index = 0U;
        }
        else
        {
            data.invalid_frame_count++;
            data.crc_error_count++;
            RecordError(VT03_ERROR_CRC, now_ms);
            ResyncFrame();
        }
    }
}

HAL_StatusTypeDef VT03_Init(UART_HandleTypeDef *huart)
{
    HAL_StatusTypeDef status;
    uint32_t now_ms;

    memset(&data, 0, sizeof(data));
    memset(frame, 0, sizeof(frame));
    frame_index = 0U;
    restart_requested = 0U;
    timeout_latched = 0U;
    online_frame_floor = 0U;
    uart_error_pending = 0U;
    pending_hal_error = HAL_UART_ERROR_NONE;
    pending_error_ms = 0U;
    data.last_restart_status = HAL_OK;

    status = BSP_UART_Init(&vt03_uart, huart);
    if (status != HAL_OK)
    {
        return status;
    }
    status = BSP_UART_StartReceiveToIdle_DMA(&vt03_uart);
    data.last_restart_status = status;
    now_ms = HAL_GetTick();
    data.last_update_ms = now_ms;
    next_restart_ms = now_ms + VT03_RX_RESTART_PERIOD_MS;
    if (status != HAL_OK)
    {
        RecordError(VT03_ERROR_RX_DMA_RESTART, now_ms);
        return status;
    }

    data.initialized = 1U;
    return HAL_OK;
}

void VT03_RxEventHandler(uint16_t size)
{
    if (data.initialized != 0U)
    {
        BSP_UART_RxEventHandler(&vt03_uart, size);
    }
}

void VT03_UARTErrorHandler(uint32_t now_ms, uint32_t hal_error_code)
{
    pending_hal_error |= hal_error_code;
    pending_error_ms = now_ms;
    uart_error_pending = 1U;
}

void VT03_RunOnce(uint32_t now_ms)
{
    uint8_t recent_frame;

    if (data.initialized == 0U)
    {
        return;
    }

    HandlePendingUartError(now_ms);
    UpdateBspDiagnostics(now_ms);
    ProcessRx(now_ms);

    recent_frame =
        (uint8_t)((data.valid_frame_count != online_frame_floor)
                  && ((uint32_t)(now_ms - data.last_update_ms)
                      <= VT03_TIMEOUT_MS));
    data.online = recent_frame;

    if (recent_frame != 0U)
    {
        timeout_latched = 0U;
    }
    else if ((uint32_t)(now_ms - data.last_update_ms)
             > VT03_TIMEOUT_MS)
    {
        data.valid = 0U;
        if (timeout_latched == 0U)
        {
            timeout_latched = 1U;
            data.timeout_count++;
            RecordError(VT03_ERROR_TIMEOUT, now_ms);
        }
        if (TimeReached(now_ms, next_restart_ms) != 0U)
        {
            restart_requested = 1U;
            data.recovery_pending = 1U;
        }
    }

    RecoverReceive(now_ms);
}

const VT03_Data_t *VT03_GetData(void)
{
    return &data;
}
