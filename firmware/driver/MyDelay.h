#ifndef __MYDELAY_H
#define __MYDELAY_H

#include "stm32f4xx.h"

void MyDelay_Init(void);
void Delay_us(uint32_t us);
void Delay_ms(uint32_t ms);

#endif
