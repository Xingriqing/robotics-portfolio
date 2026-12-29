#ifndef __MOTOR_H_
#define __MOTOR_H_

#include "headfile.h"

//电机引脚定义
#define Left_PWM_Pin    PWMA_CH2P_P62 
#define Left_DIR_Pin    P66
#define Right_PWM_Pin   PWMA_CH1P_P60
#define Right_DIR_Pin   P64

#define Duty_Max  10000   //占空比限幅最大值

//编码器引脚  占用了定时器TIM0、TIM3、TIM4  
#define Left_Ecoder_Pin1     CTIM3_P04   //CTIM4_P06  CTIM3_P04     //LSB引脚
#define Left_Ecoder_Pin2     P53          //Dir                     方向引脚P07
#define Right_Ecoder_Pin1    CTIM0_P34  //CTIM3_P04   CTIM0_P34    //LSB引脚
#define Right_Ecoder_Pin2    P35        //P05         P30           //Dir方向引脚

extern int16 real_speed;        
extern int16 left_speed;  
extern int16 last_speed;
extern int16 right_speed; 
extern int16 aim_speed;
extern int16 Basic_pwm;
extern int16 All_PWM_left;     //左轮所有PWM输出
extern int16 All_PWM_right;     //右轮所有PWM输出
extern int16 Speed_pwm_left;     //左轮速度环PWM（C车用）
extern int16 Speed_pwm_right;     //右轮速度环PWM（C车用）
extern int16 Speed_pwm_all ;     //左右平均速度环PWM（D车用）

extern int16 turn_Angle;
extern int16 FJ_Angle;
extern int16 AngleSpeed;
extern int16 GORY_acc_Z;
extern int16 GORY_Z;

void My_PWM_Init(void);
void Motor_Drive(int16 left_PWM,int16 right_PWM);
void encoder_init();
void speed_measure();
int16 range_protect(int16 duty, int16 min, int16 max);//限幅保护
int16 get_target_speed(void);//根据不同赛道类型给出相应的目标速度

#endif