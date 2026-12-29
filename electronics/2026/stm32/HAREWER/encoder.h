#ifndef __ENCODER_H
#define __ENCODER_H

#include "stm32f10x.h"

/*
 * Encoder inputs routed to the MCU:
 *
 *   CN5 physical left:  A2 -> PA0  (TIM5_CH1)
 *                       B2 -> PA1  (TIM5_CH2)
 *   CN3 physical right: A1 -> PA15 (TIM2_CH1 remap)
 *                       B1 -> PB3  (TIM2_CH2 remap)
 *
 * Both physical wheel encoders are now routed to the MCU. Verify the two
 * count signs with the car lifted before using encoder-based control.
 */
extern volatile int32_t encoder1_count;
extern volatile int32_t encoder2_count;

void Encoder_Left_Init(void);
void Encoder_Right_Init(void);
void Encoder_Init(void);
int16_t Encoder_Left_Get(void);
int16_t Encoder_Right_Get(void);

/* Compatibility with the previous target project. */
void Encoders_Init(void);
void Read_Encoders(int *left_val, int *right_val);

#endif
