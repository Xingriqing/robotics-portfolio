#ifndef __KEY_H
#define __KEY_H

#include "stm32f10x.h"

/*
 * Four-key module:
 *
 *   KEY1 -> PC6
 *   KEY2 -> PC7
 *   KEY3 -> PC8
 *   KEY4 -> PC9
 *
 * A pressed key pulls its input low. The GPIO inputs use the STM32
 * internal pull-ups, so an additional external pull-up is not required.
 *
 * PC6, PC7 and PC8 must remain key inputs; do not reconfigure them as
 * timer PWM outputs while this module is in use.
 */
#define KEY_1_PRESSED     ((uint8_t)0x01U)
#define KEY_2_PRESSED     ((uint8_t)0x02U)
#define KEY_3_PRESSED     ((uint8_t)0x04U)
#define KEY_4_PRESSED     ((uint8_t)0x08U)
#define KEY_ALL_PRESSED   ((uint8_t)0x0FU)
#define KEY_NONE_PRESSED  ((uint8_t)0x00U)

void Key_Init(void);
uint8_t Key_ReadRaw(void);
uint8_t Key_Scan(void);
uint8_t Key_TakePressedEvents(void);
/* Called by the 1 ms SysTick interrupt; application code uses Key_Scan(). */
void Key_Tick1ms(void);

#endif
