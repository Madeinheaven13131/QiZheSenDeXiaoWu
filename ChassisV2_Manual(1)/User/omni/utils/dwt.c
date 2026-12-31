#include "omni/utils/dwt.h"

#include "stm32f4xx.h"

static uint32_t dwt_core_clock_hz;

void Dwt_Init(uint32_t core_clock_hz)
{
    if ((dwt_core_clock_hz != 0U) || (core_clock_hz == 0U))
    {
        return;
    }

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    dwt_core_clock_hz = core_clock_hz;
}

uint32_t Dwt_GetCycles(void)
{
    return DWT->CYCCNT;
}

uint32_t Dwt_GetElapsedCycles(uint32_t start_cycles)
{
    return DWT->CYCCNT - start_cycles;
}

uint32_t Dwt_CyclesToUs(uint32_t cycles)
{
    if (dwt_core_clock_hz == 0U)
    {
        return 0U;
    }

    return (uint32_t)(((uint64_t)cycles * 1000000ULL)
                      / dwt_core_clock_hz);
}

uint32_t Dwt_GetElapsedUs(uint32_t start_cycles)
{
    return Dwt_CyclesToUs(Dwt_GetElapsedCycles(start_cycles));
}
