#ifndef __SEVRO_H
#define __SEVRO_H
#include "zf_common_headfile.h"

#define SERVO_MOTOR_PWM             (PWM_TIM_A0_CH2_B4)           // 定义主板上舵机对应引脚
#define SERVO_MOTOR_L_MAX           (4690)		//4690->老车
#define SERVO_MOTOR_R_MAX           (2300)		//2300->老车
#define SERVO_MOTOR_MID				(3240)		//3240->老车
#define SERVO_MOTOR_FREQ            (300 ) 

extern uint16 servo_motor_duty;

void sevro_init();
void servos_turn(uint16 duty);
void test_servos_limit();
void test_servos_motor();


#endif