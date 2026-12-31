#include "omni/utils/ring_buffer.h"

static uint16_t NextIndex(RingBuffer_t *rb, uint16_t index)
{
    index++;
    if (index >= rb->size)
    {
        index = 0U;
    }
    return index;
}

void RingBuffer_Init(RingBuffer_t *rb, uint8_t *buffer, uint16_t size)
{
    rb->buffer = buffer;
    rb->size = size;
    rb->head = 0U;
    rb->tail = 0U;
}

uint8_t RingBuffer_Write(RingBuffer_t *rb, uint8_t data)
{
    uint16_t next;

    next = NextIndex(rb, rb->head);
    if (next == rb->tail)
    {
        return 0U;
    }
    rb->buffer[rb->head] = data;
    rb->head = next;
    return 1U;
}

uint8_t RingBuffer_Read(RingBuffer_t *rb, uint8_t *data)
{
    if (rb->head == rb->tail)
    {
        return 0U;
    }
    *data = rb->buffer[rb->tail];
    rb->tail = NextIndex(rb, rb->tail);
    return 1U;
}

uint16_t RingBuffer_Available(RingBuffer_t *rb)
{
    if (rb->head >= rb->tail)
    {
        return rb->head - rb->tail;
    }
    return rb->size - rb->tail + rb->head;
}

void RingBuffer_Clear(RingBuffer_t *rb)
{
    rb->head = 0U;
    rb->tail = 0U;
}
