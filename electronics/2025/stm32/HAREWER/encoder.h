#ifndef __ENCODER_H
#define __ENCODER_H

#include "stm32f10x.h"

#define ENCODER1_TIM         TIM2
#define ENCODER1_PORT        GPIOA
#define ENCODER1_PIN1        GPIO_Pin_0
#define ENCODER1_PIN2        GPIO_Pin_1

#define ENCODER2_TIM          TIM1
#define ENCODER2_PORT         GPIOA
#define ENCODER2_PIN1         GPIO_Pin_8
#define ENCODER2_PIN2         GPIO_Pin_9

//改引脚前
//#define ENCODER1_TIM          TIM4
//#define ENCODER1_PORT         GPIOB
//#define ENCODER1_PIN1         GPIO_Pin_6
//#define ENCODER1_PIN2         GPIO_Pin_7

//#define ENCODER2_TIM          TIM5
//#define ENCODER2_PORT         GPIOA
//#define ENCODER2_PIN1         GPIO_Pin_0
//#define ENCODER2_PIN2         GPIO_Pin_1
extern volatile int32_t encoder1_count;
extern volatile int32_t encoder2_count;

void Encoders_Init(void);
void Read_Encoders(int* left_val, int* right_val);

#endif
