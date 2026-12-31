#include "omni/algorithms/crc.h"

#include <stddef.h>

/*
 * CRC8生成多项式为x^8+x^5+x^4+1。
 * 裁判协议按低位优先处理每个字节，因此逐位计算使用反转多项式0x8C。
 */
uint8_t Crc8_Calc(const uint8_t *data,
                  uint32_t len,
                  uint8_t init)
{
    uint8_t crc = init;
    uint8_t bit;

    if (data == NULL)
    {
        return init;
    }

    while (len > 0U)
    {
        crc ^= *data;
        data++;
        len--;

        for (bit = 0U; bit < 8U; bit++)
        {
            if ((crc & 0x01U) != 0U)
            {
                crc = (uint8_t)((crc >> 1U) ^ 0x8CU);
            }
            else
            {
                crc >>= 1U;
            }
        }
    }

    return crc;
}

uint8_t Crc8_Verify(const uint8_t *data,
                    uint32_t len)
{
    if ((data == NULL) || (len < 1U))
    {
        return 0U;
    }

    return (Crc8_Calc(data, len - 1U, CRC8_INIT)
            == data[len - 1U]) ? 1U : 0U;
}

void Crc8_Append(uint8_t *data,
                 uint32_t len)
{
    if ((data == NULL) || (len < 1U))
    {
        return;
    }

    data[len - 1U] = Crc8_Calc(data, len - 1U, CRC8_INIT);
}

/*
 * CRC16生成多项式为0x1021。与视觉协议的低位优先处理方式对应后，
 * 逐位计算使用反转多项式0x8408。
 */
uint16_t Crc16_Calc(const uint8_t *data,
                    uint32_t len,
                    uint16_t init)
{
    uint16_t crc = init;
    uint8_t bit;

    if (data == NULL)
    {
        return init;
    }

    while (len > 0U)
    {
        crc ^= *data;
        data++;
        len--;

        for (bit = 0U; bit < 8U; bit++)
        {
            if ((crc & 0x0001U) != 0U)
            {
                crc = (uint16_t)((crc >> 1U) ^ 0x8408U);
            }
            else
            {
                crc >>= 1U;
            }
        }
    }

    return crc;
}

uint8_t Crc16_Verify(const uint8_t *data,
                     uint32_t len)
{
    uint16_t expected;
    uint16_t received;

    if ((data == NULL) || (len < 2U))
    {
        return 0U;
    }

    expected = Crc16_Calc(data, len - 2U, CRC16_INIT);
    received = (uint16_t)data[len - 2U]
               | ((uint16_t)data[len - 1U] << 8U);

    return (expected == received) ? 1U : 0U;
}

void Crc16_Append(uint8_t *data,
                  uint32_t len)
{
    uint16_t crc;

    if ((data == NULL) || (len < 2U))
    {
        return;
    }

    crc = Crc16_Calc(data, len - 2U, CRC16_INIT);
    data[len - 2U] = (uint8_t)(crc & 0x00FFU);
    data[len - 1U] = (uint8_t)(crc >> 8U);
}
