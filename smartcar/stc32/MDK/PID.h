#ifndef __PID_H_
#define __PID_H_

#include "headfile.h"

extern float ADC_PWM;

typedef struct 
{
    float SumError;  //误差累积

    float Kp;      //比例系数
    float Ki;      //积分系数
    float Kd;      //微分系数
	float K_gory;

    float LastError;  //上一次误差
    float LLastError; //上上次误差
}PID;

//结构体变量申明
extern PID TurnPID;
extern PID SpeedPID;
extern PID L_SpeedPID;
extern PID R_SpeedPID;
extern PID AngleSpeedPID;

void IncPIDInit(PID* sptr);
void PID_int(void);
float LocP_DCalc(PID*sptr,float Setpoint,float Turepoint);
int16 IncPIDCalc(PID *sptr,int16 Setpoint,int16 Turepoint);
void Motor_output_control(void);
void Speed_control(void);
void imu660ra_turn(void);
float H_LocP_DCalc(float Setpoint,float Turepoint);

#endif