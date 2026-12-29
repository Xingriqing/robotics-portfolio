#ifndef __SERVO_H
#define __SERVO_H

#include "stm32f10x.h"

// 舵机1定义 (TIM8通道1)
#define SERVO1_TIM             TIM8
#define SERVO1_PIN             GPIO_Pin_6
#define SERVO1_PORT            GPIOC

// 舵机2定义 (TIM8通道2)
#define SERVO2_TIM             TIM8
#define SERVO2_PIN             GPIO_Pin_7
#define SERVO2_PORT            GPIOC

// 舵机3定义 (TIM8通道3)
#define SERVO3_TIM             TIM8
#define SERVO3_PIN             GPIO_Pin_8
#define SERVO3_PORT            GPIOC

// 时钟使能宏
#define RCC_ALL_SERVO_CLK() do { \
        RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC | RCC_APB2Periph_TIM8, ENABLE); \
    } while(0)

// 函数声明
void Servo_Init(u16 arr, u16 psc);
void Set_Servo_Angle(uint8_t servo_id, uint16_t angle);

#endif
