#ifndef __MOTOR_H
#define __MOTOR_H

#include "stm32f10x.h"

//#define MOTOR1_PWM_TIM        TIM3
//#define MOTOR1_PWM_CHANNEL    TIM_Channel_3
//#define MOTOR1_PWM_PIN        GPIO_Pin_0
//#define MOTOR1_DIR1_PIN       GPIO_Pin_8
//#define MOTOR1_DIR2_PIN       GPIO_Pin_9

//#define MOTOR2_PWM_TIM        TIM3
//#define MOTOR2_PWM_CHANNEL    TIM_Channel_4
//#define MOTOR2_PWM_PIN        GPIO_Pin_1
//#define MOTOR2_DIR1_PIN       GPIO_Pin_10
//#define MOTOR2_DIR2_PIN       GPIO_Pin_11

#define MOTOR1_PWM_TIM        TIM3
#define MOTOR1_PWM_CHANNEL    TIM_Channel_1   // 从Channel_3改为Channel_1
#define MOTOR1_PWM_PIN        GPIO_Pin_5      // PB5 (TIM3_CH2)
#define MOTOR1_DIR1_PIN       GPIO_Pin_7      // PB7
#define MOTOR1_DIR2_PIN       GPIO_Pin_8      // PB8

#define MOTOR2_PWM_TIM        TIM3
#define MOTOR2_PWM_CHANNEL    TIM_Channel_2   // 从Channel_4改为Channel_2
#define MOTOR2_PWM_PIN        GPIO_Pin_4      // PB4 (TIM3_CH1)
#define MOTOR2_DIR1_PIN       GPIO_Pin_6      // PB6
#define MOTOR2_DIR2_PIN       GPIO_Pin_9      // PB9

#define MOTOR_PORT            GPIOB

void Motors_Init(void);
void Set_Motors_Speed(int left_speed, int right_speed);

#endif
