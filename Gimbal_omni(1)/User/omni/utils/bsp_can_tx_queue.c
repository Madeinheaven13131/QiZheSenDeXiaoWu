#include "omni/utils/bsp_can_tx_queue.h"

#include <stddef.h>
#include <string.h>

typedef struct
{
    CAN_TxHeaderTypeDef header;
    uint8_t data[8];
    BSP_CAN_TxInstance_t *owner;
} BSP_CAN_TxQueueItem_t;

typedef struct
{
    CAN_HandleTypeDef *hcan;
    BSP_CAN_TxQueueItem_t item[BSP_CAN_TX_QUEUE_DEPTH];
    uint8_t head;
    uint8_t count;
    BSP_CAN_TxQueueState_t state;
} BSP_CAN_TxQueue_t;

static BSP_CAN_TxQueue_t can1_tx_queue;
static BSP_CAN_TxQueue_t can2_tx_queue;

static uint8_t IsSupported(const CAN_HandleTypeDef *hcan)
{
    return (uint8_t)((hcan != NULL)
        && ((hcan->Instance == CAN1) || (hcan->Instance == CAN2)));
}

static BSP_CAN_TxQueue_t *GetQueue(CAN_HandleTypeDef *hcan)
{
    BSP_CAN_TxQueue_t *queue;

    if (IsSupported(hcan) == 0U)
    {
        return NULL;
    }

    queue = (hcan->Instance == CAN1)
        ? &can1_tx_queue
        : &can2_tx_queue;
    if (queue->hcan == NULL)
    {
        queue->hcan = hcan;
    }
    return queue;
}

static uint32_t EnterCritical(void)
{
    uint32_t primask;

    primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static void ExitCritical(uint32_t primask)
{
    if ((primask & 1U) == 0U)
    {
        __enable_irq();
    }
}

static void CopyItem(BSP_CAN_TxQueueItem_t *item,
                     BSP_CAN_TxInstance_t *instance)
{
    item->header = instance->header;
    memcpy(item->data, instance->data, sizeof(item->data));
    item->owner = instance;
}

/*
 * 同一对象在队列中只保留一帧。该规则使新的零电流或新目标
 * 覆盖尚未发出的旧值，避免总线恢复后补发过时控制帧。
 */
static uint8_t ReplaceQueuedItem(BSP_CAN_TxQueue_t *queue,
                                 BSP_CAN_TxInstance_t *instance)
{
    uint8_t offset;
    uint8_t index;

    for (offset = 0U; offset < queue->count; offset++)
    {
        index = (uint8_t)((queue->head + offset)
                          % BSP_CAN_TX_QUEUE_DEPTH);
        if (queue->item[index].owner == instance)
        {
            CopyItem(&queue->item[index], instance);
            queue->state.replace_count++;
            instance->transmit_replace_count++;
            return 1U;
        }
    }
    return 0U;
}

static uint8_t Enqueue(BSP_CAN_TxQueue_t *queue,
                       BSP_CAN_TxInstance_t *instance)
{
    uint8_t tail;

    if (queue->count >= BSP_CAN_TX_QUEUE_DEPTH)
    {
        queue->state.overflow_count++;
        return 0U;
    }

    tail = (uint8_t)((queue->head + queue->count)
                     % BSP_CAN_TX_QUEUE_DEPTH);
    CopyItem(&queue->item[tail], instance);
    queue->count++;
    queue->state.pending_count = queue->count;
    queue->state.enqueue_count++;
    if (queue->count > queue->state.high_watermark)
    {
        queue->state.high_watermark = queue->count;
    }
    instance->transmit_queued_count++;
    return 1U;
}

/* 调用者已处于CAN中断或短临界区，本函数不再修改中断屏蔽状态。 */
static void DrainQueue(BSP_CAN_TxQueue_t *queue)
{
    BSP_CAN_TxQueueItem_t *item;
    BSP_CAN_TxInstance_t *owner;
    HAL_StatusTypeDef status;
    uint32_t mailbox;

    while ((queue->count > 0U)
           && (HAL_CAN_GetTxMailboxesFreeLevel(queue->hcan) > 0U))
    {
        item = &queue->item[queue->head];
        owner = item->owner;
        status = HAL_CAN_AddTxMessage(queue->hcan,
                                     &item->header,
                                     item->data,
                                     &mailbox);
        if (status == HAL_BUSY)
        {
            break;
        }

        if (status == HAL_OK)
        {
            owner->mailbox = mailbox;
            owner->last_status = HAL_OK;
            owner->last_error_code = HAL_CAN_GetError(queue->hcan);
            owner->transmit_hardware_count++;
            queue->state.dequeue_count++;
        }
        else
        {
            owner->last_status = status;
            owner->last_error_code = HAL_CAN_GetError(queue->hcan);
            owner->transmit_error_count++;
            queue->state.drain_error_count++;
        }

        /* 错误帧也移出队列，避免一帧异常永久堵塞后续最新命令。 */
        queue->head = (uint8_t)((queue->head + 1U)
                                % BSP_CAN_TX_QUEUE_DEPTH);
        queue->count--;
        queue->state.pending_count = queue->count;
    }
}

HAL_StatusTypeDef BSP_CAN_TxQueue_Start(CAN_HandleTypeDef *hcan)
{
    HAL_StatusTypeDef status;

    if (GetQueue(hcan) == NULL)
    {
        return HAL_ERROR;
    }

    status = HAL_CAN_ActivateNotification(hcan,
                                          CAN_IT_TX_MAILBOX_EMPTY);
    if (status != HAL_OK)
    {
        return status;
    }

    /* TX中断优先级与同一CAN的RX0保持一致。 */
    if (hcan->Instance == CAN1)
    {
        HAL_NVIC_SetPriority(CAN1_TX_IRQn, 5U, 0U);
        HAL_NVIC_EnableIRQ(CAN1_TX_IRQn);
    }
    else
    {
        HAL_NVIC_SetPriority(CAN2_TX_IRQn, 6U, 0U);
        HAL_NVIC_EnableIRQ(CAN2_TX_IRQn);
    }
    return HAL_OK;
}

HAL_StatusTypeDef BSP_CAN_TxQueue_Submit(BSP_CAN_TxInstance_t *instance)
{
    BSP_CAN_TxQueue_t *queue;
    HAL_StatusTypeDef status;
    uint32_t primask;

    if ((instance == NULL)
        || (instance->initialized == 0U)
        || (IsSupported(instance->hcan) == 0U))
    {
        return HAL_ERROR;
    }

    instance->transmit_count++;
    queue = GetQueue(instance->hcan);
    if (queue == NULL)
    {
        instance->transmit_error_count++;
        instance->last_status = HAL_ERROR;
        return HAL_ERROR;
    }

    primask = EnterCritical();

    /*
     * 先替换同对象待发帧，再排空队列。由此，STOP刚好遇到邮箱
     * 释放时，进入邮箱的也是新零电流，而不是已排队的旧非零电流。
     */
    if (ReplaceQueuedItem(queue, instance) != 0U)
    {
        instance->transmit_ok_count++;
        instance->last_status = HAL_OK;
        instance->last_error_code = HAL_CAN_GetError(instance->hcan);
        DrainQueue(queue);
        ExitCritical(primask);
        return HAL_OK;
    }

    /* 先利用已空闲的邮箱排空旧帧，保持不同发送对象的提交顺序。 */
    DrainQueue(queue);
    if ((queue->count == 0U)
        && (HAL_CAN_GetTxMailboxesFreeLevel(instance->hcan) > 0U))
    {
        status = HAL_CAN_AddTxMessage(instance->hcan,
                                      &instance->header,
                                      instance->data,
                                      &instance->mailbox);
        if (status == HAL_OK)
        {
            instance->transmit_ok_count++;
            instance->transmit_direct_count++;
            instance->transmit_hardware_count++;
            instance->last_status = HAL_OK;
            instance->last_error_code = HAL_CAN_GetError(instance->hcan);
            ExitCritical(primask);
            return HAL_OK;
        }
        if (status != HAL_BUSY)
        {
            instance->transmit_error_count++;
            instance->last_status = status;
            instance->last_error_code = HAL_CAN_GetError(instance->hcan);
            ExitCritical(primask);
            return status;
        }
    }

    if (Enqueue(queue, instance) != 0U)
    {
        instance->transmit_ok_count++;
        instance->last_status = HAL_OK;
        instance->last_error_code = HAL_CAN_GetError(instance->hcan);
        ExitCritical(primask);
        return HAL_OK;
    }

    instance->transmit_busy_count++;
    instance->last_status = HAL_BUSY;
    instance->last_error_code = HAL_CAN_GetError(instance->hcan);
    ExitCritical(primask);
    return HAL_BUSY;
}

const BSP_CAN_TxQueueState_t *BSP_CAN_TxQueue_GetState(
    CAN_HandleTypeDef *hcan)
{
    BSP_CAN_TxQueue_t *queue;

    queue = GetQueue(hcan);
    return (queue != NULL) ? &queue->state : NULL;
}

static void MailboxReleased(CAN_HandleTypeDef *hcan)
{
    BSP_CAN_TxQueue_t *queue;

    queue = GetQueue(hcan);
    if (queue != NULL)
    {
        DrainQueue(queue);
    }
}

void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *hcan)
{
    MailboxReleased(hcan);
}

void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *hcan)
{
    MailboxReleased(hcan);
}

void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *hcan)
{
    MailboxReleased(hcan);
}

void HAL_CAN_TxMailbox0AbortCallback(CAN_HandleTypeDef *hcan)
{
    MailboxReleased(hcan);
}

void HAL_CAN_TxMailbox1AbortCallback(CAN_HandleTypeDef *hcan)
{
    MailboxReleased(hcan);
}

void HAL_CAN_TxMailbox2AbortCallback(CAN_HandleTypeDef *hcan)
{
    MailboxReleased(hcan);
}
