#include "demo.h"

void demo_task()
{
	switch(work_num)
	{
		case 1:
			if (circle_num * 4 + 1  != record)
			{
//				Image_process(0);
//				Loc_PID(&Turn_PID_param,ccd_error,0);
				if(Cross_flag != 0)
				{
					Motor_Drive(aim_speed1,aim_speed2);
				}
				else
				{
					Motor_Drive(aim_speed1,aim_speed2);
				}
				servos_turn(SERVO_MOTOR_MID+Turn_PID_param.output);
			}
			else
			{
				Motor_Drive(0 ,0);
				servos_turn(SERVO_MOTOR_MID);
			}
			break;
		case 2:
			break;
		case 3:
			Motor_Drive(0 ,0);
//			servos_turn(SERVO_MOTOR_MID);
			break;
		case 4:
			if (circle_num * 4  != record)
			{
//				servos_turn(SERVO_MOTOR_MID+Turn_PID_param.output);
			}
			else
			{
				Motor_Drive(0 ,0);
//				servos_turn(SERVO_MOTOR_MID);
			}
			break;
	}
}