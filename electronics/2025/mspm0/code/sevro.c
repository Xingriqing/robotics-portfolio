#include "sevro.h"

uint16 servo_motor_duty = SERVO_MOTOR_MID;

void sevro_init()
{
	pwm_init(SERVO_MOTOR_PWM, SERVO_MOTOR_FREQ, 0);
}

void servos_turn (uint16 duty)
{
	servo_motor_duty = duty;
    if(servo_motor_duty >= SERVO_MOTOR_L_MAX){servo_motor_duty = SERVO_MOTOR_L_MAX;}
    if(servo_motor_duty <= SERVO_MOTOR_R_MAX){servo_motor_duty = SERVO_MOTOR_R_MAX;}
    pwm_set_duty(SERVO_MOTOR_PWM,servo_motor_duty);
}

void test_servos_limit()
{
	pwm_set_duty(SERVO_MOTOR_PWM,servo_motor_duty);
	get_key();
	if(key_num==7){servo_motor_duty=servo_motor_duty+50;}
	if(key_num==8){servo_motor_duty=servo_motor_duty-50;}
	if(key_num==5){servo_motor_duty=servo_motor_duty+20;}
	if(key_num==6){servo_motor_duty=servo_motor_duty-20;}
	ips114_show_uint( 0, 16*5, servo_motor_duty , 8);
}
float servo_motor_dir = 1;                                                      // 舵机动作状态
void test_servos_motor()
{
	pwm_set_duty(SERVO_MOTOR_PWM,servo_motor_duty);
	if(servo_motor_dir)
	{
		servo_motor_duty += 5;
		if(servo_motor_duty >= SERVO_MOTOR_R_MAX)
		{
				servo_motor_dir = 0x00;
		}
	}
	else
	{
		servo_motor_duty -= 5;
		if(servo_motor_duty <= SERVO_MOTOR_L_MAX)
		{
				servo_motor_dir = 0x01;
		}
	}
	system_delay_ms(50);         
}
