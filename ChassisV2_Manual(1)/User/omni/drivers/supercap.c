#include "omni/drivers/supercap.h"

#include "omni/config.h"
#include "omni/utils/bsp_uart.h"

#include <stddef.h>
#include <string.h>

#define SUPERCAP_RX_FRAME_SIZE  (10U)
#define SUPERCAP_TX_FRAME_SIZE  (5U)
#define SUPERCAP_RX_HEAD_BYTE   (0xF0U)
#define SUPERCAP_TX_HEAD_LOW    (0xF2U)
#define SUPERCAP_TX_HEAD_HIGH   (0xF1U)
#define CENTIWATT_TO_WATT       (0.01f)

static BSP_UART_t supercap_uart;
static SupercapState_t supercap_state;
static uint8_t rx_frame[SUPERCAP_RX_FRAME_SIZE];
static uint8_t rx_index;

static uint16_t GetU16Le(const uint8_t *data)
{
    return (uint16_t)data[0]
           | ((uint16_t)data[1] << 8U);
}

static float ClampAvailablePower(float power_w)
{
    if (power_w > SUPERCAP_MAX_EXTRA_POWER_W)
    {
        return SUPERCAP_MAX_EXTRA_POWER_W;
    }
    if (power_w < 0.0f)
    {
        return 0.0f;
    }
    return power_w;
}

/** 完整帧到达后按旧协议字段顺序更新状态。 */
static void DecodeFrame(uint32_t now_ms)
{
    uint32_t previous_update_ms = supercap_state.last_update_ms;

    supercap_state.raw_available_power_cw = GetU16Le(&rx_frame[2]);
    supercap_state.available_power_w =
        ClampAvailablePower(
            (float)supercap_state.raw_available_power_cw
            * CENTIWATT_TO_WATT);
    supercap_state.capacity_percent = GetU16Le(&rx_frame[4]);
    supercap_state.raw_input_power_cw = GetU16Le(&rx_frame[6]);
    supercap_state.input_power_w =
        (float)supercap_state.raw_input_power_cw * CENTIWATT_TO_WATT;
    supercap_state.error_code = GetU16Le(&rx_frame[8]);
    supercap_state.rx_interval_ms =
        (supercap_state.valid_frame_count > 0U)
        ? (uint32_t)(now_ms - previous_update_ms)
        : 0U;
    supercap_state.last_update_ms = now_ms;
    supercap_state.valid_frame_count++;
}

/**
 * 固定帧没有长度和CRC字段，因此先锁定连续两个F0，再收齐余下8字节。
 * 失去同步时逐字节重新寻找帧头，通信中断中只负责搬运原始数据。
 */
static void ParseByte(uint8_t byte,
                      uint32_t now_ms)
{
    if (rx_index == 0U)
    {
        if (byte == SUPERCAP_RX_HEAD_BYTE)
        {
            rx_frame[0] = byte;
            rx_index = 1U;
        }
        else
        {
            supercap_state.discarded_byte_count++;
        }
        return;
    }

    if (rx_index == 1U)
    {
        if (byte == SUPERCAP_RX_HEAD_BYTE)
        {
            rx_frame[1] = byte;
            rx_index = 2U;
        }
        else
        {
            rx_index = 0U;
            supercap_state.discarded_byte_count++;
        }
        return;
    }

    rx_frame[rx_index++] = byte;
    if (rx_index >= SUPERCAP_RX_FRAME_SIZE)
    {
        DecodeFrame(now_ms);
        rx_index = 0U;
    }
}

static void UpdateOnline(uint32_t now_ms)
{
    supercap_state.online =
        (uint8_t)((supercap_state.valid_frame_count > 0U)
                  && ((uint32_t)(now_ms - supercap_state.last_update_ms)
                      <= SUPERCAP_TIMEOUT_MS));
    supercap_state.available =
        (uint8_t)((supercap_state.online != 0U)
                  && (supercap_state.error_code == 0U));
}

HAL_StatusTypeDef Supercap_Init(UART_HandleTypeDef *huart)
{
    HAL_StatusTypeDef status;

    if (huart == NULL)
    {
        return HAL_ERROR;
    }

    memset(&supercap_uart, 0, sizeof(supercap_uart));
    memset(&supercap_state, 0, sizeof(supercap_state));
    memset(rx_frame, 0, sizeof(rx_frame));
    rx_index = 0U;
    supercap_state.last_tx_status = HAL_OK;

    status = BSP_UART_Init(&supercap_uart, huart);
    if (status != HAL_OK)
    {
        return status;
    }
    status = BSP_UART_StartReceiveToIdle_DMA(&supercap_uart);
    if (status == HAL_OK)
    {
        supercap_state.initialized = 1U;
    }
    return status;
}

void Supercap_RxEventHandler(uint16_t size)
{
    if ((size > 0U) && (size <= BSP_UART_RX_DMA_BUF_SIZE))
    {
        supercap_state.rx_event_count++;
        supercap_state.rx_byte_count += size;
    }
    BSP_UART_RxEventHandler(&supercap_uart, size);
}

void Supercap_RunOnce(uint32_t now_ms)
{
    uint8_t byte;

    if (supercap_state.initialized == 0U)
    {
        return;
    }

    while (BSP_UART_ReadByte(&supercap_uart, &byte) != 0U)
    {
        ParseByte(byte, now_ms);
    }

    supercap_state.uart_overflow_count =
        supercap_uart.rx_overflow_count;
    supercap_state.uart_restart_error_count =
        supercap_uart.rx_restart_error_count;
    UpdateOnline(now_ms);
}

HAL_StatusTypeDef Supercap_SendStatus(uint8_t chassis_output,
                                      uint16_t power_limit_w,
                                      uint32_t now_ms)
{
    uint8_t frame[SUPERCAP_TX_FRAME_SIZE];
    HAL_StatusTypeDef status;

    if (supercap_state.initialized == 0U)
    {
        return HAL_ERROR;
    }

    frame[0] = SUPERCAP_TX_HEAD_LOW;
    frame[1] = SUPERCAP_TX_HEAD_HIGH;
    frame[2] = (chassis_output != 0U) ? 1U : 0U;
    frame[3] = (uint8_t)(power_limit_w & 0xFFU);
    frame[4] = (uint8_t)(power_limit_w >> 8U);

    status = BSP_UART_Transmit_DMA(&supercap_uart,
                                   frame,
                                   SUPERCAP_TX_FRAME_SIZE);
    supercap_state.last_tx_status = status;
    if (status == HAL_OK)
    {
        supercap_state.tx_chassis_output = frame[2];
        supercap_state.tx_power_limit_w = power_limit_w;
        supercap_state.last_tx_ms = now_ms;
        supercap_state.tx_count++;
    }
    else if (status == HAL_BUSY)
    {
        supercap_state.tx_busy_count++;
    }
    else
    {
        supercap_state.tx_error_count++;
    }
    return status;
}

const SupercapState_t *Supercap_GetState(void)
{
    return &supercap_state;
}
