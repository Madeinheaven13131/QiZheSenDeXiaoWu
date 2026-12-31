#ifndef OMNI_UTILS_BSP_UART_H
#define OMNI_UTILS_BSP_UART_H

#include "omni/utils/ring_buffer.h"
#include "stm32f4xx_hal.h"

#include <stdint.h>

#define BSP_UART_TX_BUFFER_SIZE   (128U)
#define BSP_UART_RX_DMA_BUF_SIZE  (64U)
#define BSP_UART_RX_RING_BUF_SIZE (256U)

/** @brief UART ReceiveToIdle DMA与主循环之间的非阻塞字节通道。 */
typedef struct
{
    UART_HandleTypeDef *huart;
    uint8_t tx_buf[BSP_UART_TX_BUFFER_SIZE];
    uint8_t rx_dma_buf[2][BSP_UART_RX_DMA_BUF_SIZE];
    uint8_t rx_dma_index;
    uint8_t rx_ring_storage[BSP_UART_RX_RING_BUF_SIZE];
    RingBuffer_t rx_ring;
    volatile uint32_t rx_overflow_count;
    volatile uint32_t rx_restart_error_count;
} BSP_UART_t;

HAL_StatusTypeDef BSP_UART_Init(BSP_UART_t *uart,
                                UART_HandleTypeDef *huart);
HAL_StatusTypeDef BSP_UART_Transmit_DMA(BSP_UART_t *uart,
                                        const uint8_t *data,
                                        uint16_t len);
HAL_StatusTypeDef BSP_UART_StartReceiveToIdle_DMA(BSP_UART_t *uart);
/**
 * @brief 放弃当前接收、清空未处理字节并重新启动ReceiveToIdle DMA。
 *
 * 该接口由设备驱动在主循环中调用。调用完成后，新数据从另一块DMA缓冲区
 * 开始接收，避免错误发生前的残帧继续参与协议解码。
 */
HAL_StatusTypeDef BSP_UART_RecoverReceiveToIdle_DMA(BSP_UART_t *uart);
void BSP_UART_RxEventHandler(BSP_UART_t *uart, uint16_t size);
uint8_t BSP_UART_ReadByte(BSP_UART_t *uart, uint8_t *data);
uint16_t BSP_UART_GetRxDataLength(BSP_UART_t *uart);

#endif
