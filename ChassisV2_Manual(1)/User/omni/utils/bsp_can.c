#include "omni/utils/bsp_can.h"

#include <stddef.h>
#include <string.h>

#define BSP_CAN_FIFO0_USED  (1U << 0U)
#define BSP_CAN_FIFO1_USED  (1U << 1U)

/*
 * 接收注册表由初始化阶段顺序写入，CAN启动后只在中断中读取。F407的CAN1
 * 与CAN2共享28个过滤器组：CAN1从0递增使用，CAN2从Bank 14递增使用。
 */
static BSP_CAN_RxInstance_t *bsp_can_rx_instances[BSP_CAN_MAX_RX_INSTANCES];
static uint8_t bsp_can_rx_count;
static uint8_t bsp_can1_filter_bank;
static uint8_t bsp_can2_filter_bank = BSP_CAN_FILTER_SPLIT_BANK;//14-27
static uint8_t bsp_can1_fifo_usage;// CAN1使用的FIFO
static uint8_t bsp_can2_fifo_usage;// CAN2使用的FIFO
static uint8_t bsp_can1_started;
static uint8_t bsp_can2_started;//static 静态变量初始化时默认为0

static uint8_t BSP_CAN_IsSupported(const CAN_HandleTypeDef *hcan)
{
    return (uint8_t)((hcan != NULL)
        && ((hcan->Instance == CAN1) || (hcan->Instance == CAN2)));
}

static uint8_t BSP_CAN_IsSameInstance(const CAN_HandleTypeDef *first,
                                      const CAN_HandleTypeDef *second)
{
    return (uint8_t)((first != NULL)
        && (second != NULL)
        && (first->Instance == second->Instance));
}

static HAL_StatusTypeDef BSP_CAN_AddStandardFilter(
    BSP_CAN_RxInstance_t *instance)
{
    CAN_FilterTypeDef filter;
    uint16_t shifted_id;
    uint8_t filter_bank;
    HAL_StatusTypeDef status;

    if ((instance == NULL) || (BSP_CAN_IsSupported(instance->hcan) == 0U))
    {
        return HAL_ERROR;
    }

    /* 在各自分区内顺序分配一个过滤器Bank，分区耗尽时立即报告错误。 */
    if (instance->hcan->Instance == CAN1)
    {
        if (bsp_can1_filter_bank >= BSP_CAN_FILTER_SPLIT_BANK)
        {
            return HAL_ERROR;
        }
        filter_bank = bsp_can1_filter_bank;
    }
    else
    {
        if (bsp_can2_filter_bank >= BSP_CAN_FILTER_BANK_COUNT)
        {
            return HAL_ERROR;
        }
        filter_bank = bsp_can2_filter_bank;
    }

    /*
     * 16位ID列表模式的四个槽位均填写同一标准ID。这样该Bank只接收一个
     * 精确ID，同时避免掩码过滤器把无关电机帧送入中断。
     */
    memset(&filter, 0, sizeof(filter));
    shifted_id = (uint16_t)(instance->id << 5U);
    filter.FilterBank = filter_bank;
    filter.FilterMode = CAN_FILTERMODE_IDLIST;
    filter.FilterScale = CAN_FILTERSCALE_16BIT;
    filter.FilterIdHigh = shifted_id;
    filter.FilterIdLow = shifted_id;
    filter.FilterMaskIdHigh = shifted_id;
    filter.FilterMaskIdLow = shifted_id;
    filter.FilterFIFOAssignment =
        (instance->fifo == CAN_RX_FIFO1)
        ? CAN_FILTER_FIFO1
        : CAN_FILTER_FIFO0;
    filter.FilterActivation = CAN_FILTER_ENABLE;
    filter.SlaveStartFilterBank = BSP_CAN_FILTER_SPLIT_BANK;

    status = HAL_CAN_ConfigFilter(instance->hcan, &filter);
    if (status == HAL_OK)
    {
        if (instance->hcan->Instance == CAN1)
        {
            bsp_can1_filter_bank++;
        }
        else
        {
            bsp_can2_filter_bank++;
        }
    }

    return status;
}

HAL_StatusTypeDef BSP_CAN_TxInit(BSP_CAN_TxInstance_t *instance,
                                 CAN_HandleTypeDef *hcan,
                                 uint32_t standard_id,
                                 uint8_t length)
{
    if ((instance == NULL)
        || (BSP_CAN_IsSupported(hcan) == 0U)
        || (standard_id > 0x07FFU)
        || (length > 8U))
    {
        return HAL_ERROR;
    }

    memset(instance, 0, sizeof(*instance));
    instance->hcan = hcan;
    instance->header.StdId = standard_id;
    instance->header.ExtId = 0U;
    instance->header.IDE = CAN_ID_STD;
    instance->header.RTR = CAN_RTR_DATA;
    instance->header.DLC = length;
    instance->header.TransmitGlobalTime = DISABLE;
    instance->last_status = HAL_OK;
    instance->initialized = 1U;
    return HAL_OK;
}

HAL_StatusTypeDef BSP_CAN_RxRegister(BSP_CAN_RxInstance_t *instance,
                                     CAN_HandleTypeDef *hcan,
                                     uint32_t standard_id,
                                     uint32_t fifo,
                                     void *owner,
                                     BSP_CAN_RxCallback_t callback)
{
    uint8_t index;

    if ((instance == NULL)
        || (BSP_CAN_IsSupported(hcan) == 0U)
        || (standard_id > 0x07FFU)
        || ((fifo != CAN_RX_FIFO0) && (fifo != CAN_RX_FIFO1))
        || (callback == NULL)
        || (bsp_can_rx_count >= BSP_CAN_MAX_RX_INSTANCES))
    {
        return HAL_ERROR;
    }

    /* 一个总线ID只允许一个所有者，使接收路由关系保持确定。 */
    for (index = 0U; index < bsp_can_rx_count; index++)
    {
        if ((BSP_CAN_IsSameInstance(
                bsp_can_rx_instances[index]->hcan,
                hcan) != 0U)
            && (bsp_can_rx_instances[index]->id == standard_id))
        {
            return HAL_ERROR;
        }
    }

    memset(instance, 0, sizeof(*instance));
    instance->hcan = hcan;
    instance->id = standard_id;
    instance->fifo = fifo;
    instance->owner = owner;
    instance->callback = callback;

    if (BSP_CAN_AddStandardFilter(instance) != HAL_OK)
    {
        return HAL_ERROR;
    }

    instance->registered = 1U;
    bsp_can_rx_instances[bsp_can_rx_count] = instance;
    bsp_can_rx_count++;

    /* 记录各总线实际使用的FIFO，启动时只打开必要通知。 */
    if (hcan->Instance == CAN1)
    {
        bsp_can1_fifo_usage |=
            (fifo == CAN_RX_FIFO1) ? BSP_CAN_FIFO1_USED : BSP_CAN_FIFO0_USED;
    }
    else
    {
        bsp_can2_fifo_usage |=
            (fifo == CAN_RX_FIFO1) ? BSP_CAN_FIFO1_USED : BSP_CAN_FIFO0_USED;
    }

    return HAL_OK;
}

HAL_StatusTypeDef BSP_CAN_Start(CAN_HandleTypeDef *hcan)
{
    uint8_t *started;
    uint8_t fifo_usage;
    uint32_t notifications;
    HAL_StatusTypeDef status;

    if (BSP_CAN_IsSupported(hcan) == 0U)
    {
        return HAL_ERROR;
    }

    if (hcan->Instance == CAN1)
    {
        started = &bsp_can1_started;
        fifo_usage = bsp_can1_fifo_usage;
    }
    else
    {
        started = &bsp_can2_started;
        fifo_usage = bsp_can2_fifo_usage;
    }

    /* 重复启动视为成功；尚未注册接收对象时拒绝启动。 */
    if (*started != 0U)
    {
        return HAL_OK;
    }
    if (fifo_usage == 0U)
    {
        return HAL_ERROR;
    }

    status = HAL_CAN_Start(hcan);
    if (status != HAL_OK)
    {
        return status;
    }

    notifications = 0U;
    if ((fifo_usage & BSP_CAN_FIFO0_USED) != 0U)
    {
        notifications |= CAN_IT_RX_FIFO0_MSG_PENDING;
    }
    if ((fifo_usage & BSP_CAN_FIFO1_USED) != 0U)
    {
        notifications |= CAN_IT_RX_FIFO1_MSG_PENDING;
    }

    /* 通知启动失败时同步停止CAN，避免出现总线运行但应用收不到反馈。 */
    status = HAL_CAN_ActivateNotification(hcan, notifications);
    if (status != HAL_OK)
    {
        (void)HAL_CAN_Stop(hcan);
        return status;
    }

    *started = 1U;
    return HAL_OK;
}

HAL_StatusTypeDef BSP_CAN_Transmit(BSP_CAN_TxInstance_t *instance)
{
    HAL_StatusTypeDef status;

    if ((instance == NULL)
        || (instance->initialized == 0U)
        || (BSP_CAN_IsSupported(instance->hcan) == 0U))
    {
        return HAL_ERROR;
    }

    instance->transmit_count++;

    /* 邮箱已满时直接返回HAL_BUSY，不在控制周期内阻塞等待。 */
    if (HAL_CAN_GetTxMailboxesFreeLevel(instance->hcan) == 0U)
    {
        instance->transmit_busy_count++;
        instance->last_status = HAL_BUSY;
        instance->last_error_code = HAL_CAN_GetError(instance->hcan);
        return HAL_BUSY;
    }

    status = HAL_CAN_AddTxMessage(instance->hcan,
                                  &instance->header,
                                  instance->data,
                                  &instance->mailbox);
    instance->last_status = status;
    instance->last_error_code = HAL_CAN_GetError(instance->hcan);

    if (status == HAL_OK)
    {
        instance->transmit_ok_count++;
    }
    else if (status == HAL_BUSY)
    {
        instance->transmit_busy_count++;
    }
    else
    {
        instance->transmit_error_count++;
    }

    return status;
}

static void BSP_CAN_DispatchRx(CAN_HandleTypeDef *hcan,
                               uint32_t fifo)
{
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];
    uint8_t index;
    uint32_t now_ms;

    if ((BSP_CAN_IsSupported(hcan) == 0U)
        || ((fifo != CAN_RX_FIFO0) && (fifo != CAN_RX_FIFO1)))
    {
        return;
    }

    /* 一次中断把当前FIFO内已有帧全部取出，避免残留帧长期占用硬件FIFO。 */
    while (HAL_CAN_GetRxFifoFillLevel(hcan, fifo) > 0U)
    {
        if (HAL_CAN_GetRxMessage(hcan, fifo, &header, data) != HAL_OK)
        {
            return;
        }

        if ((header.IDE != CAN_ID_STD)
            || (header.RTR != CAN_RTR_DATA)
            || (header.DLC > 8U))
        {
            continue;
        }

        /* 硬件已做精确过滤，这里再按CAN实例、FIFO和ID定位所属对象。 */
        for (index = 0U; index < bsp_can_rx_count; index++)
        {
            BSP_CAN_RxInstance_t *instance;

            instance = bsp_can_rx_instances[index];
            if ((instance->registered != 0U)
                && (BSP_CAN_IsSameInstance(instance->hcan, hcan) != 0U)
                && (instance->fifo == fifo)
                && (instance->id == header.StdId))
            {
                now_ms = HAL_GetTick();
                instance->header = header;
                instance->length = (uint8_t)header.DLC;
                memset(instance->data, 0, sizeof(instance->data));
                memcpy(instance->data, data, header.DLC);
                instance->receive_interval_ms =
                    now_ms - instance->last_receive_ms;
                instance->last_receive_ms = now_ms;
                instance->receive_count++;
                /* 回调处于CAN中断上下文，只允许定长解码和状态更新时间。 */
                instance->callback(instance);
                break;
            }
        }
    }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    BSP_CAN_DispatchRx(hcan, CAN_RX_FIFO0);
}

void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    BSP_CAN_DispatchRx(hcan, CAN_RX_FIFO1);
}
