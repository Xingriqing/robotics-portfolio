// #ifndef __BSP_CTRL_PID_H
// #define __BSP_CTRL_PID_H
// #include "zf_common_headfile.h"
// #include "zf_common_font.h"
// //#include "bsp_imu963ra.h"

// //增量式速度控制
// typedef struct
// {
//     float set_speed;
//     float actual_speed;
//     float error;
//     float error_last;
//     float kp,ki,kd;
//     float error_diff;
//     float error_diff_last;
//     float integral;
//     float actual_speedmax;
//     float increment_speed;
//     float BangBang_Control;
// }Increment_PID;

// //角速度环控制
// typedef struct
// {
//     double Set;
//     double Actual;
//     double Output;
//     double error;
//     double error_last;
//     double ierror;
//     double derror;
//     double Kp, Ki, Kd;

//     double ierror_sum;
//     double ierror_max;
//     double ierror_sum_max;
//     double ierror_flag;
//     double ierror_remove_max;
// }Position_PID;

// //偏差输入  最外环
// typedef struct{
//     float ERR,last_ERR;       //期望的摄像头偏差(设为0)
//     float ERR_OUTPUT;    //偏差输出
//     float UGYRO_Z;       //陀螺仪Z轴数据
//     float Kp,Kd,Z_Kd;         //PID的KP、KD数值
// }PositionERR_PID;

// typedef struct {
// float v1; // 输出值v1
// float v2; // 输出值v2
// float z1; // 状态观测器参数z1
// float z2; // 状态观测器参数z2
// float z3; // 状态观测器参数z3
// int u;  // 控制量u
// float h;  // 定时时间及时间步长
// float r;  // 跟踪速度参数
// float wc; // 观测器带宽
// float w0; // 状态误差反馈率带宽
// float b0; // 系统参数
// } LADRC_NUM;


// void positionerr_pid_init(PositionERR_PID *PositionERR_PID_struct);
// float positionerr_PID_realise(PositionERR_PID *PositionERR_PID_Input,float ERROR);

// void Position_pid_init(Position_PID *Position_Pid_Input1,Position_PID *Position_Pid_Input2);
// double Position_PID_realised(Position_PID *Pid_Input,float set,float act);

// void Increment_pid_init(Increment_PID *LPid_Input,Increment_PID *RPid_Input);
// float Increment_PID_realised(Increment_PID *Pid_Input,float setspeed,float actspeed);
// float PID_Constrain_Float(float amt, float low, float high);
// extern PositionERR_PID PositionERR_PID_FIR;
// extern Position_PID Position_Controller_Fir,Position_Controller_Sec;
// extern Increment_PID Pid_SpeedL_Controller,Pid_SpeedR_Controller;

// #endif
