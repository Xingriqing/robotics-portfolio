
#ifndef __MOTOR_H
#define __MOTOR_H
#include "zf_common_headfile.h"

#define Left_PWM_Pin                 (PWM_TIM_A0_CH1_B9)
#define Right_PWM_Pin                (PWM_TIM_A0_CH3_B13)
#define Duty_Max       								8000
void Motor_Init();
void Motor_Drive(int16 left_PWM,int16 right_PWM);
#endif