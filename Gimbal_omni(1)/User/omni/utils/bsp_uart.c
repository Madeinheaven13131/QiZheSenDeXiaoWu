#include "omni/utils/bsp_uart.h"

#include <string.h>

HAL_StatusTypeDef BSP_UART_Init(BSP_UART_t *uart,
                                UART_HandleTypeDef *huart)
{
    if ((uart == NULL) || (huart == NULL))
    {
        return HAL_ERROR;
    }
    uart->huart = huart;
    uart->rx_dma_index = 0U;
    uart->rx_overflow_count = 0U;
    uart->rx_restart_error_count = 0U;
    RingBuffer_Init(&uart->rx_ring,
                    uart->rx_ring_storage,
                    BSP_UART_RX_RING_BUF_SIZE);
    return HAL_OK;
}

HAL_StatusTypeDef BSP_UART_Transmit_DMA(BSP_UART_t *uart,
                                        const uint8_t *data,
                                        uint16_t len)
{
    if ((uart == NULL)
        || (uart->huart == NULL)
        || (uart->huart->hdmatx == NULL)
        || (data == NULL)
        || (len == 0U)
        || (len > (uint16_t)sizeof(uart->tx_buf)))
    {
        return HAL_ERROR;
    }
    if (uart->huart->gState != HAL_UART_STATE_READY)
    {
        return HAL_BUSY;
    }
    memcpy(uart->tx_buf, data, len);
    return HAL_UART_Transmit_DMA(uart->huart, uart->tx_buf, len);
}

HAL_StatusTypeDef BSP_UART_StartReceiveToIdle_DMA(BSP_UART_t *uart)
{
    HAL_StatusTypeDef status;

    if ((uart == NULL)
        || (uart->huart == NULL)
        || (uart->huart->hdmarx == NULL))
    {
        return HAL_ERROR;
    }
    status = HAL_UARTEx_ReceiveToIdle_DMA(
        uart->huart,
        uart->rx_dma_buf[uart->rx_dma_index],
        BSP_UART_RX_DMA_BUF_SIZE);
    if (status == HAL_OK)
    {
        __HAL_DMA_DISABLE_IT(uart->huart->hdmarx, DMA_IT_HT);
    }
    return status;
}

HAL_StatusTypeDef BSP_UART_RecoverReceiveToIdle_DMA(BSP_UART_t *uart)
{
    HAL_StatusTypeDef status;

    if ((uart == NULL)
        || (uart->huart == NULL)
        || (uart->huart->hdmarx == NULL))
    {
        return HAL_ERROR;
    }

    /*
     * HAL_UART_AbortReceive为阻塞式接收终止，返回时RxState已经恢复READY。
     * 随后清空残帧并切换DMA缓冲区，使恢复后的第一帧从干净边界重新组帧。
     */
    status = HAL_UART_AbortReceive(uart->huart);
    if (status != HAL_OK)
    {
        uart->rx_restart_error_count++;
        return status;
    }

    RingBuffer_Clear(&uart->rx_ring);
    uart->rx_dma_index ^= 1U;
    status = BSP_UART_StartReceiveToIdle_DMA(uart);
    if (status != HAL_OK)
    {
        uart->rx_restart_error_count++;
    }
    return status;
}

void BSP_UART_RxEventHandler(BSP_UART_t *uart, uint16_t size)
{
    uint8_t completed_index;
    uint16_t index;

    if ((uart == NULL)
        || (uart->huart == NULL)
        || (size == 0U)
        || (size > BSP_UART_RX_DMA_BUF_SIZE))
    {
        return;
    }

    completed_index = uart->rx_dma_index;
    uart->rx_dma_index ^= 1U;
    if (BSP_UART_StartReceiveToIdle_DMA(uart) != HAL_OK)
    {
        uart->rx_restart_error_count++;
    }

    /* 中断只转存原始字节，ET07组帧和控制计算均留在500 Hz主循环。 */
    for (index = 0U; index < size; index++)
    {
        if (RingBuffer_Write(
                &uart->rx_ring,
                uart->rx_dma_buf[completed_index][index]) == 0U)
        {
            uart->rx_overflow_count++;
        }
    }
}

uint8_t BSP_UART_ReadByte(BSP_UART_t *uart, uint8_t *data)
{
    if ((uart == NULL) || (data == NULL))
    {
        return 0U;
    }
    return RingBuffer_Read(&uart->rx_ring, data);
}

uint16_t BSP_UART_GetRxDataLength(BSP_UART_t *uart)
{
    if (uart == NULL)
    {
        return 0U;
    }
    return RingBuffer_Available(&uart->rx_ring);
}
