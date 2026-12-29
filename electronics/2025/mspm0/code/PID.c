#include "PID.h"

// ================================================= PID参数定义 ================================================= //

pid_param Turn_PID_param = {0};

// ================================================= PID参数初始化 ================================================= //
float aim_speed1 = 2000.0;//2000
float aim_speed2 = 2400.0;//2400

void PID_Param_Init(void)   // PID参数初始化
{
//    /*--------------------动态零点PID(图像转向)-----------------------*/
    Turn_PID_param.kp=-30  ;  // 0
    Turn_PID_param.ki=0;
    Turn_PID_param.kd=0;      //   0
    Turn_PID_param.Loc_sum=0;
    Turn_PID_param.Last_error=0;
    Turn_PID_param.output = 0;
}

void PID_clear(pid_param* pid)
{
    pid->kp=0;              //
    pid->ki=0;              // 
    pid->kd=0;              //
    pid->Loc_sum=0;
    pid->Last_error=0;
    pid->output = 0;
}



void PID_info(void)     // PID数据显示
{
//    ips200_show_string(10, 120, "Z_Acc");
//    ips200_show_string(10, 140, "Kp:");              ips200_show_float(40, 140, Vertical_Y_Acc_Param.kp, 3, 2);
//    ips200_show_string(10, 160, "Ki:");              ips200_show_float(40, 160, Vertical_Y_Acc_Param.ki, 2, 2);
//    ips200_show_string(10, 180, "Kd:");              ips200_show_float(40, 180, Vertical_Y_Acc_Param.kd, 2, 2);
//
//    ips200_show_string(90, 120, "Angle");
//    ips200_show_string(90, 140, "Kp:");              ips200_show_float(120, 140, Vertical_Angle_Param.kp, 3, 2);
//    ips200_show_string(90, 160, "Ki:");              ips200_show_float(120, 160, Vertical_Angle_Param.ki, 2, 2);
//    ips200_show_string(90, 180, "Kd:");             ips200_show_float(120, 180, Vertical_Angle_Param.kd, 2, 2);
//
//    ips200_show_string(10, 200, "Acc");
//    ips200_show_string(10, 220, "Kp:");              ips200_show_float(40, 220, Vertical_Acc_Param.kp, 3, 2);
//    ips200_show_string(10, 240, "Ki:");              ips200_show_float(40, 240, Vertical_Acc_Param.ki, 2, 2);
//    ips200_show_string(10, 260, "Kd:");               ips200_show_float(40, 260, Vertical_Acc_Param.kd, 2, 2);

}

// ================================================= PID ================================================= //

void Loc_PID(pid_param* pid, float error, int16 limit)
{
    // 计算pid输出
    pid->output = pid->kp * error
                 + pid->ki * pid->Loc_sum
                 + pid->kd * (error - pid->Last_error);

    pid->Loc_sum += error;
    // 积分限幅
    if(pid->Loc_sum >= pid->integralLimit)   pid->Loc_sum = pid->integralLimit;
    if(pid->Loc_sum <= -pid->integralLimit)  pid->Loc_sum = -pid->integralLimit;

    pid->Last_error = error;

    // 输出限幅
    if(limit != 0)
    {
        if(pid->output >= limit) pid->output = limit;
        if(pid->output <= -limit) pid->output = -limit;
    }

}



