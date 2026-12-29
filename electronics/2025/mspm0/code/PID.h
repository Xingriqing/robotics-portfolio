#ifndef CODE_PID_H_
#define CODE_PID_H_
#include "zf_common_headfile.h"

typedef struct pid_param
{
    float kp;    //P
    float kp2;   // 用于二次项误差参数
    float ki;    //I
    float kd;    //D

    float i_max; //integrator_max
    float p_max; //integrator_max
    float d_max; //integrator_max

    float low_pass;
    float Loc_sum;
    float integralZone;
    float integralLimit;

    float error;
    int Last_error;
    float Pre_last_error;

    float output;

} pid_param;

// ========== PID参数全局声明 ========== //
extern pid_param Turn_PID_param;
extern float aim_speed1;
extern float aim_speed2;

void PID_Param_Init(void);// PID参数初始化
void PID_clear(pid_param* pid);

void PID_info(void);     // PID数据显示
void Loc_PID(pid_param* pid, float error, int16 limit);


#endif /* CODE_PID_H_ */
