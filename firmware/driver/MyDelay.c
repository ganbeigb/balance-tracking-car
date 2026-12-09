#include "stm32f4xx.h"

/* DWT 周期计数器做微秒延时，不占用 SysTick（SysTick 留给 1ms 心跳） */

void MyDelay_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
}

void Delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000u);
    while ((DWT->CYCCNT - start) < ticks) { }
}

void Delay_ms(uint32_t ms)
{
    while (ms--) { Delay_us(1000); }
}
