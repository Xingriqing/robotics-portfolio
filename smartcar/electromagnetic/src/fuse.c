#include "fuse.h"
#include "math.h"

PID SpeedPID = {0};
PID L_SpeedPID ={0};
PID R_SpeedPID ={0};
PID TurnPID ={0};

int16 GORY_Z=0;
/****************************PID参数初始化**************************************
函数：  void PID_int(void)
参数：  void
说明：  PID每个环参数初始化
返回值：void
作者：  heqiu
********************************************************************************/
void PID_int(void)
{
	SpeedPID.Kp=128.5;     //速度环PID参数 
	SpeedPID.Ki=1.15;     //                                 
	SpeedPID.Kd=0;

	
	TurnPID.Kp=750;       //转向环PID参数750 2320  
	TurnPID.Ki=0; 
	TurnPID.Kd=2320;
//	TurnPID.K_gory=1;
}
// 别名
static TASK_COMPONENTS TaskComps[] =
{
    {0,  1,  1, Motor_output_control},         //角速度内环和D车速度环2ms
    {0, 2, 2, Trailing_control},           //转向外环10ms
    {0, 4, 4, Speed_control},              //C车速度环20ms
};
/**************************************************************************************
* FunctionName   : TaskRemarks()
* Description    : 任务标志处理
* EntryParameter : None
* ReturnValue    : None
* attention      : ***在定时器中断中调用此函数即可***
**************************************************************************************/
void TaskRemarks(void)
{
    uint8 i;
    for (i=0; i<TASKS_MAX; i++)          // 逐个任务时间处理
    {
        if (TaskComps[i].Timer)          // 时间不为0
        {
           TaskComps[i].Timer--;         // 减去一个节拍
           if (TaskComps[i].Timer == 0)       // 时间减完了
           {
             TaskComps[i].Timer = TaskComps[i].ItvTime; // 恢复计时器值，从新下一次
             TaskComps[i].Run = 1;           // 任务可以运行
           }
        }
   }
}

/**************************************************************************************
* FunctionName   : TaskProcess()
* Description    : 任务处理|判断什么时候该执行那一个任务
* EntryParameter : None
* ReturnValue    : None
* * attention      : ***放在mian的while(1)即可***
**************************************************************************************/
void TaskProcess(void)
{
    uint8 i; 
	  for (i=0; i<TASKS_MAX; i++)           // 逐个任务时间处理
    {
        if (TaskComps[i].Run)           // 时间不为0
        {
            TaskComps[i].TaskHook();       // 运行任务
            TaskComps[i].Run = 0;          // 标志清0
        }
    }
}
/****************************角速度内环和D车速度环**************************************
函数：  void Motor_output_control()
参数：  void
说明：  角速度内环和D车速度环(D车/三轮车才会用)
返回值：void
作者：  heqiu
***************************************************************************************/
void Motor_output_control()
{
	  imu660ra_get_gyro();   //获取660陀螺仪角速度值 
	  GORY_Z= imu660ra_gyro_transition(imu660ra_gyro_z);         // 单位为°/s
	  speed_measure();       //编码器测量
	  Get_deviation();       //电磁采集并获取赛道偏差
	  timed_task();          //定时操作
	
	  ADC_PWM = PID_Turn_DT(&TurnPID,Current_Dir,GORY_Z);//动态位置式PID  left_real_speed
    ADC_PWM=range_protect(ADC_PWM, -10000, 10000);
	  Speed_pwm_all  = LocP_DCalc(&SpeedPID,aim_speed,real_speed); 
	  All_PWM_left  = real_speed+Speed_pwm_all+ADC_PWM; 
	  All_PWM_right = real_speed+Speed_pwm_all-ADC_PWM;
    go_motor(All_PWM_left,All_PWM_right);                         //动力输出		
		//Out_protect();         //出界保护
}
/****************************转向环（D车转向外环）**************************************
函数：  void Trailing_control()
参数：  void
说明：  转向环（D车转向外环）（C车转向环）
返回值：void
作者：  heqiu
***************************************************************************************/
void Trailing_control()
{
	  //Get_deviation();  //电磁采集并获取赛道偏差
	  //speed_measure();       //编码器测量
	  
		//ADC_PWM = LocP_DCalc(&TurnPID,Current_Dir,GORY_Z);//位置式PD控制转向
	  //ADC_PWM=range_protect(ADC_PWM, -10000, 10000);
	  //Out_protect();         //出界保护
	  //ADC_PWM = PlacePID_Control(&TurnPID,Current_Dir,0);//动态位置式PID控制 
	  //ADC_PWM = PlacePID_Control(&TurnPID,Current_Dir,0);//动态位置式PID控制 (用于转向控制)
	  //Steering_Control_Out(ADC_PWM);//(C车用控制舵机转向)
}
/****************************速度环（C车用）**************************************
函数：  void Speed_control()
参数：  void
说明：  速度环（C车用）
返回值：void
作者：  heqiu
***************************************************************************************/
void Speed_control()
{
	  //timed_task();           //出库定时打开干簧管等
	  //speed_measure();      //编码器测量
	 // aim_speed = 450;      //目标速度
	
	  //Speed_pwm_all = LocP_DCalc(&SpeedPID,aim_speed ,real_speed); //D车速度环（位置式）
	  //Speed_pwm_all += IncPIDCalc(&SpeedPID,aim_speed,real_speed);//D车速度环（增量式）
	  
    //Speed_pwm_left += IncPIDCalc(&L_SpeedPID,aim_speed , left_speed); //C车左轮速度环（位置式）
	  //Speed_pwm_right += IncPIDCalc(&R_SpeedPID, aim_speed, right_speed); //C车右轮速度环（位置式）
	  //go_motor(Speed_pwm_left,Speed_pwm_right);                         //动力输出
}
/***************************************************************************************
函数名：int16 range_protect(int16 duty, int16 min, int16 max)
功  能：限幅保护 
参  数：
返回值：duty
作者：  heqiu
**************************************************************************************/
int16 range_protect(int16 duty, int16 min, int16 max)//限幅保护
{
  if (duty >= max)
  {
    return max;
  }
  if (duty <= min)
  {
    return min;
  }
  else
  {
    return duty;
  }
}
