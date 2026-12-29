#include "motor.h"

void Motor_Init()
{
	pwm_init(Left_PWM_Pin, 17000,0);//左轮初始化
	pwm_init(Right_PWM_Pin,17000,0);//右轮初始化

}
void Motor_Drive(int16 left_PWM,int16 right_PWM)
{
	left_PWM = left_PWM<=Duty_Max ? left_PWM : Duty_Max;    
	pwm_set_duty(Left_PWM_Pin,left_PWM);
	right_PWM = right_PWM<=Duty_Max ? right_PWM : Duty_Max;
	pwm_set_duty(Right_PWM_Pin,right_PWM);

}