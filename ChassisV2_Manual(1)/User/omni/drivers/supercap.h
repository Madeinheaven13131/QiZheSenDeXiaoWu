#ifndef OMNI_DRIVERS_SUPERCAP_H
#define OMNI_DRIVERS_SUPERCAP_H

#include "stm32f4xx_hal.h"

#include <stdint.h>

/**
 * 旧版超电控制器的接收数据与通信诊断。
 *
 * 控制器以10字节固定帧上报状态：F0 F0、可额外提供功率、剩余容量、
 * 输入功率和错误码。两个功率原始值的单位均为0.01 W，所有多字节量
 * 均采用小端顺序。
 */
typedef struct
{
    uint16_t raw_available_power_cw; /* 控制器上报的可用功率原始值，0.01 W */
    float available_power_w;         /* 限幅后的可用额外功率，W */
    uint16_t capacity_percent;       /* 控制器上报的剩余容量原始值 */
    uint16_t raw_input_power_cw;     /* 控制器输入功率原始值，0.01 W */
    float input_power_w;             /* 控制器输入功率，W */
    uint16_t error_code;             /* 0表示控制器未报告故障 */

    uint8_t initialized;             /* UART和DMA接收已经启动 */
    uint8_t online;                  /* 最近SUPERCAP_TIMEOUT_MS内收到完整帧 */
    uint8_t available;               /* 在线且错误码为0，可参与功率预算 */
    uint8_t tx_chassis_output;       /* 最近下发的底盘电源输出状态 */
    uint16_t tx_power_limit_w;       /* 最近下发的裁判底盘功率上限，W */
    HAL_StatusTypeDef last_tx_status;

    uint32_t last_update_ms;
    uint32_t rx_interval_ms;
    uint32_t last_tx_ms;
    volatile uint32_t rx_event_count;
    volatile uint32_t rx_byte_count;
    uint32_t valid_frame_count;
    uint32_t discarded_byte_count;
    uint32_t tx_count;
    uint32_t tx_busy_count;
    uint32_t tx_error_count;
    uint32_t uart_overflow_count;
    uint32_t uart_restart_error_count;
} SupercapState_t;

/** 初始化USART1通信并启动ReceiveToIdle DMA接收。 */
HAL_StatusTypeDef Supercap_Init(UART_HandleTypeDef *huart);

/** 将一次USART1 ReceiveToIdle事件转存到主循环环形缓冲区。 */
void Supercap_RxEventHandler(uint16_t size);

/** 在主循环中完成组帧、解析以及在线状态刷新。 */
void Supercap_RunOnce(uint32_t now_ms);

/**
 * 向超电控制器发送5字节状态帧。
 * 线序固定为F2 F1、底盘输出状态、功率上限低字节、功率上限高字节。
 */
HAL_StatusTypeDef Supercap_SendStatus(uint8_t chassis_output,
                                      uint16_t power_limit_w,
                                      uint32_t now_ms);

/** 获取驱动内部只读状态，供功率模块和Debug读取。 */
const SupercapState_t *Supercap_GetState(void);

#endif
