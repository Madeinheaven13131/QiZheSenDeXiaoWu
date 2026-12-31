#include "omni/drivers/vofa.h"

#include "omni/config.h"
#include "omni/utils/bsp_uart.h"

#include <string.h>

#define VOFA_FLOAT_BYTES        (4U)// JustFloat协议中float的字节数。
#define VOFA_FRAME_TAIL_BYTES   (4U)// JustFloat帧尾部的4字节IEEE-754 NaN标记。
#define VOFA_MAX_CHANNEL_COUNT  \
    ((BSP_UART_TX_BUFFER_SIZE - VOFA_FRAME_TAIL_BYTES) \
     / VOFA_FLOAT_BYTES)

#if (VOFA_TX_RATE_HZ == 0U) || (VOFA_TX_RATE_HZ > 1000U)
#error "VOFA_TX_RATE_HZ must be in the range 1..1000 Hz"
#endif

static BSP_UART_t vofa_uart;
static VofaState_t state;
#if VOFA_ENABLE == CONFIG_ENABLED
static uint32_t last_attempt_ms;// 上次尝试发送的时间戳。无论成功或失败，都会更新该值。
#endif

HAL_StatusTypeDef Vofa_Init(UART_HandleTypeDef *huart)
{
    memset(&vofa_uart, 0, sizeof(vofa_uart));// 初始化BSP_UART_t结构体，确保所有字段为零。
    memset(&state, 0, sizeof(state));
    state.last_tx_status = HAL_OK;

#if VOFA_ENABLE == CONFIG_DISABLED
    (void)huart;// 避免编译器警告未使用的参数
    return HAL_OK;
#else
    HAL_StatusTypeDef status;

    last_attempt_ms = HAL_GetTick();
    if ((huart == NULL)
        || (huart->hdmatx == NULL)
        || (sizeof(float) != VOFA_FLOAT_BYTES))
    {
        state.last_tx_status = HAL_ERROR;
        state.tx_error_count++;
        return HAL_ERROR;
    }

    status = BSP_UART_Init(&vofa_uart, huart);
    state.last_tx_status = status;
    if (status == HAL_OK)
    {
        state.initialized = 1U;
    }
    else
    {
        state.tx_error_count++;
    }
    return status;
#endif
}

uint8_t Vofa_IsDue(uint32_t now_ms)
{
#if VOFA_ENABLE == CONFIG_ENABLED
    return (uint8_t)((state.initialized != 0U)
                     && ((uint32_t)(now_ms - last_attempt_ms)
                         >= VOFA_TX_PERIOD_MS));
#else
    (void)now_ms;
    return 0U;
#endif
}

void Vofa_Update(uint32_t now_ms,
                 const float *channels,
                 uint8_t count)
{
#if VOFA_ENABLE == CONFIG_ENABLED
    uint8_t frame[BSP_UART_TX_BUFFER_SIZE];
    uint16_t payload_bytes;
    uint16_t frame_bytes;
    HAL_StatusTypeDef status;

    if (Vofa_IsDue(now_ms) == 0U)
    {
        return;
    }
    last_attempt_ms = now_ms;

    if ((channels == NULL)
        || (count == 0U)
        || (count > VOFA_MAX_CHANNEL_COUNT))
    {
        state.last_tx_status = HAL_ERROR;
        state.tx_error_count++;
        return;
    }

    payload_bytes = (uint16_t)count * VOFA_FLOAT_BYTES;
    frame_bytes = payload_bytes + VOFA_FRAME_TAIL_BYTES;

    /*
     * STM32F4使用IEEE-754小端float。局部数组只负责协议组帧；
     * BSP_UART会把整帧复制到其内部TX缓冲区，再启动DMA发送。
     */
    memcpy(frame, channels, payload_bytes);
    frame[payload_bytes + 0U] = 0x00U;
    frame[payload_bytes + 1U] = 0x00U;
    frame[payload_bytes + 2U] = 0x80U;
    frame[payload_bytes + 3U] = 0x7FU;//加帧尾

    status = BSP_UART_Transmit_DMA(&vofa_uart, frame, frame_bytes);
    state.last_tx_status = status;
    state.last_channel_count = count;
    state.last_frame_bytes = frame_bytes;
    if (status == HAL_OK)
    {
        state.tx_count++;
        state.last_tx_ms = now_ms;
    }
    else if (status == HAL_BUSY)
    {
        state.tx_busy_skip_count++;
    }
    else
    {
        state.tx_error_count++;
    }
#else
    (void)now_ms;
    (void)channels;
    (void)count;
#endif
}

const VofaState_t *Vofa_GetState(void)
{
    return &state;
}
