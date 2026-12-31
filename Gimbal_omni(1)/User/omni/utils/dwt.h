#ifndef DWT_H
#define DWT_H

#include <stdint.h>

/** 初始化DWT循环计数器。 */
void Dwt_Init(uint32_t core_clock_hz);

/** 获取当前循环计数值，单位为CPU cycles。 */
uint32_t Dwt_GetCycles(void);

/** 获取从指定计数值开始经过的cycles，支持自然回绕。 */
uint32_t Dwt_GetElapsedCycles(uint32_t start_cycles);

/** 把cycles换算为微秒。 */
uint32_t Dwt_CyclesToUs(uint32_t cycles);

/** 获取从指定计数值开始经过的微秒数。 */
uint32_t Dwt_GetElapsedUs(uint32_t start_cycles);

#endif
