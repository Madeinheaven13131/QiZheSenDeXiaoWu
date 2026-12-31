#ifndef OMNI_ALGORITHMS_CRC_H
#define OMNI_ALGORITHMS_CRC_H

#include <stdint.h>

/* RoboMaster裁判协议与新视觉协议使用的CRC初值。 */
#define CRC8_INIT   (0xFFU)
#define CRC16_INIT  (0xFFFFU)

/** 使用指定初值计算CRC8。 */
uint8_t Crc8_Calc(const uint8_t *data,
                  uint32_t len,
                  uint8_t init);

/**
 * 校验末尾带1字节CRC8的数据。
 * len包含最后的CRC8字节，返回1表示校验通过。
 */
uint8_t Crc8_Verify(const uint8_t *data,
                    uint32_t len);

/**
 * 计算CRC8并写入最后1字节。
 * len包含预留的CRC8字节。
 */
void Crc8_Append(uint8_t *data,
                 uint32_t len);

/** 使用指定初值计算CRC16。 */
uint16_t Crc16_Calc(const uint8_t *data,
                    uint32_t len,
                    uint16_t init);

/**
 * 校验末尾带2字节CRC16的数据。
 * len包含最后两个CRC16字节，协议按低字节在前保存。
 */
uint8_t Crc16_Verify(const uint8_t *data,
                     uint32_t len);

/**
 * 计算CRC16并写入最后2字节。
 * len包含预留的两个CRC16字节，写入顺序为低字节、高字节。
 */
void Crc16_Append(uint8_t *data,
                  uint32_t len);

#endif
