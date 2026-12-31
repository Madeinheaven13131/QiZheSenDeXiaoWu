#ifndef OMNI_UTILS_BSP_CAN_H
#define OMNI_UTILS_BSP_CAN_H

#include "stm32f4xx_hal.h"

#include <stdint.h>

/* STM32F407的CAN1和CAN2共享28个过滤器组，固定在Bank 14处分区。 */
#define BSP_CAN_MAX_RX_INSTANCES   (28U)
#define BSP_CAN_FILTER_SPLIT_BANK  (14U)
#define BSP_CAN_FILTER_BANK_COUNT  (28U)

typedef struct BSP_CAN_RxInstance BSP_CAN_RxInstance_t;

/** 接收回调运行在CAN中断上下文，只执行定长解码和状态更新时间。 */
typedef void (*BSP_CAN_RxCallback_t)(BSP_CAN_RxInstance_t *instance);

/**
 * @brief 一个固定标准帧的发送对象
 *
 * 调用方直接填写data，再调用BSP_CAN_Transmit。硬件邮箱占满时，
 * 该接口复制帧内容到对应CAN队列，并在邮箱释放中断中继续提交。
 */
typedef struct
{
    CAN_HandleTypeDef *hcan;     /**< 所属CAN外设。 */
    CAN_TxHeaderTypeDef header;  /**< 固定标准帧头。 */
    uint8_t data[8];             /**< 待发送数据区。 */
    uint32_t mailbox;            /**< HAL最近选用的发送邮箱。 */

    uint32_t transmit_count;       /**< 发送调用总数。 */
    uint32_t transmit_ok_count;    /**< 邮箱或队列成功接收的帧数。 */
    uint32_t transmit_direct_count; /**< 由调用处直接进入硬件邮箱的帧数。 */
    uint32_t transmit_queued_count; /**< 因邮箱忙而进入软件队列的帧数。 */
    uint32_t transmit_replace_count; /**< 覆盖本对象已有待发帧的次数。 */
    uint32_t transmit_hardware_count; /**< 实际成功提交到硬件邮箱的帧数。 */
    uint32_t transmit_busy_count;  /**< 队列已满或HAL_BUSY无法接收的次数。 */
    uint32_t transmit_error_count; /**< 其他HAL错误累计次数。 */
    uint32_t last_error_code;      /**< 最近一次HAL CAN错误码。 */
    HAL_StatusTypeDef last_status; /**< 最近一次发送返回值。 */
    uint8_t initialized;           /**< 帧头初始化完成时为1。 */
} BSP_CAN_TxInstance_t;

/**
 * @brief 一个标准帧ID的接收路由对象
 *
 * 注册时为对象分配精确过滤器。收到匹配帧后，中断分发器先更新数据与
 * 时间戳，再调用callback完成设备协议解码。
 */
struct BSP_CAN_RxInstance
{
    CAN_HandleTypeDef *hcan;          /* 所属CAN外设。 */
    CAN_RxHeaderTypeDef header;       /* 最近一帧HAL接收头。 */
    uint32_t id;                      /* 精确匹配的11位标准ID。 */
    uint32_t fifo;                    /* CAN_RX_FIFO0或FIFO1。 */
    uint8_t data[8];                  /* 最近一帧数据副本。 */
    uint8_t length;                   /* 最近一帧DLC。 */
    void *owner;                      /* 由设备驱动绑定的所属对象。 */
    BSP_CAN_RxCallback_t callback;    /* 匹配帧的设备解码函数。 */

    volatile uint32_t receive_count;       /* 匹配帧累计接收数。 */
    volatile uint32_t last_receive_ms;     /* 最近接收时间，单位ms。 */
    volatile uint32_t receive_interval_ms; /* 最近两帧间隔，单位ms。 */
    volatile uint8_t registered;           /* 路由和过滤器就绪时为1。 */
};

/** @brief 初始化一个固定标准ID和DLC的发送对象。 */
HAL_StatusTypeDef BSP_CAN_TxInit(BSP_CAN_TxInstance_t *instance,
                                 CAN_HandleTypeDef *hcan,
                                 uint32_t standard_id,
                                 uint8_t length);

/**
 * @brief 注册一个标准ID接收对象并配置精确硬件过滤器
 * @note 同一CAN外设上的标准ID不能重复注册。
 */
HAL_StatusTypeDef BSP_CAN_RxRegister(BSP_CAN_RxInstance_t *instance,
                                     CAN_HandleTypeDef *hcan,
                                     uint32_t standard_id,
                                     uint32_t fifo,
                                     void *owner,
                                     BSP_CAN_RxCallback_t callback);

/** @brief 启动CAN外设，并按已注册FIFO启用相应接收中断。 */
HAL_StatusTypeDef BSP_CAN_Start(CAN_HandleTypeDef *hcan);

/**
 * @brief 非阻塞提交一帧，并更新发送诊断计数
 * @return 进入硬件邮箱或软件队列均返回HAL_OK；队列满返回HAL_BUSY。
 */
HAL_StatusTypeDef BSP_CAN_Transmit(BSP_CAN_TxInstance_t *instance);

#endif
