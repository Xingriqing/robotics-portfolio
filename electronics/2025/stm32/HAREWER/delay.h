#ifndef __DELAY_H
#define __DELAY_H

#include "stm32f10x.h"

void DWT_Init(void);
void delay_ns(uint32_t ns);
void delay_ms(uint32_t ms);
void delay_us(uint32_t us);
#endif
