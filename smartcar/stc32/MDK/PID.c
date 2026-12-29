#include "PID.h"

PID TurnPID; 

float ADC_PWM = 0;


PID TurnPID ={0};
PID SpeedPID = {0};
PID L_SpeedPID ={0};
PID R_SpeedPID ={0};
PID AngleSpeedPID ={0};

void IncPIDInit(PID* sptr)		//PID初始化
{
    sptr->SumError=0;
    sptr->LastError=0;
    sptr->LLastError=0;

    sptr->Kp=0;
    sptr->Ki=0;
    sptr->Kd=0;
}

/****************************PID参数初始化**************************************
函数：  void PID_int(void)
参数：  void
说明：  PID每个环参数初始化
返回值：void
作者：  heqiu
********************************************************************************/
void PID_int(void)
{
	TurnPID.Kp=500;       //转向环PID参数
	TurnPID.Ki=0;
	TurnPID.Kd=1200;
 
	SpeedPID.Kp=115;       //速度环PID参数    5ms--48        2ms--100
	SpeedPID.Ki=0.8;//                        5ms--0.96      2ms--0.74
	SpeedPID.Kd=20;//              			  5ms--20        2ms--30
	
	L_SpeedPID.Kp=3;       //左速度环PID参数 
	L_SpeedPID.Ki=0;
	L_SpeedPID.Kd=0;
	
	R_SpeedPID.Kp=3;       //右速度环PID参数 
	R_SpeedPID.Ki=0;                           
	R_SpeedPID.Kd=0;
	
	AngleSpeedPID.Kp=8;
	AngleSpeedPID.Ki=0;
	AngleSpeedPID.Kd=0;
}

/************************************************
函数名：LocP_DCalc(PID *sptr,int16 Setpoint,int16 Turepoint)
功  能：位置式PID控制
参  数：PID *sptr,int16 Setpoint,int16 Turepoint
返回值：float 
************************************************/
float LocP_DCalc(PID*sptr,float Setpoint,float Turepoint)
{
    float iError,dError;
    float output;

    iError=Setpoint-Turepoint;  //偏差
    sptr->SumError+=iError;            //积分(采样时间很短时，用一阶差分代替一阶微分，用累加代替积分)
    dError=(int16)(iError-(sptr->LastError));     //微分
    sptr->LastError=iError;
    if(sptr->SumError>2000) sptr->SumError=2000;   //积分限幅
    if(sptr->SumError<-2000) sptr->SumError=-2000;
    output=(int16)(sptr->Kp*iError  //比例项
          +(sptr->Ki*sptr->SumError)//积分项
          +sptr->Kd*dError);        //微分项
    return(output);
}

/************************************************
函数名：IncPIDCalc(PID *sptr,int16 Setpoint,int16 Turepoint)
功  能：增量式PID控制
参  数：PID *sptr,int16 Setpoint,int16 Turepoint
返回值：int32 iIncpid
************************************************/
int16 IncPIDCalc(PID *sptr,int16 Setpoint,int16 Turepoint)
{
    int16 iError,iIncpid;
    //当前误差
    iError=Setpoint-Turepoint;      //偏差
     
    iIncpid=sptr->Kp*(iError-sptr->LastError)
             +sptr->Ki*iError;
//    //储存误差，用于下次计算
//    if(iIncpid>=100)   //每次输出增量限幅
//		{			
//			iIncpid=100;
//		}
//	  if(iIncpid<=-100)  
//		{			
//			iIncpid=-100;
//		}
	sptr->LastError=iError;
	return(iIncpid);
}

///****************************角速度内环和D车速度环**************************************
//函数：  void Motor_output_control()
//参数：  void
//说明：  角速度内环和D车速度环(D车/三轮车才会用)
//返回值：void
//作者：  heqiu
//***************************************************************************************/
//void Motor_output_control()
//{
////	speed_measure();      //编码器测量
////	Speed_pwm_all = LocP_DCalc(&SpeedPID,aim_speed,real_speed);
////	range_protect(Speed_pwm_all,-7000,7000);
////	All_PWM_left  = Speed_pwm_all+ADC_PWM;
////	range_protect(All_PWM_left,-9000,9000);
////	All_PWM_right = Speed_pwm_all-ADC_PWM;
////	range_protect(All_PWM_right,-9000,9000);
//	//Out_protect();         //出界保护
////    Motor_Drive(All_PWM_left,All_PWM_right);       //动力输出	
//}

///****************************速度环（C车用）**************************************
//函数：  void Speed_control()
//参数：  void
//说明：  速度环（C车用）
//返回值：void
//作者：  heqiu
//***************************************************************************************/
//void Speed_control()
//{
//	aim_speed = 450;      //目标速度
//	
//	Speed_pwm_all = LocP_DCalc(&SpeedPID,aim_speed,real_speed); //D车速度环（位置式）
////	Speed_pwm_all += IncPIDCalc(&SpeedPID,aim_speed,real_speed);//D车速度环（增量式）
//	
//    Speed_pwm_left += IncPIDCalc(&L_SpeedPID,aim_speed,left_speed); //C车左轮速度环（位置式）
//	Speed_pwm_right += IncPIDCalc(&R_SpeedPID,aim_speed,right_speed); //C车右轮速度环（位置式）
//}

void imu660ra_turn(void)
{
	int i=0;
	for(i=0;i<=250;i++)//积累100次，求取平均值，获取当前零飘
	{
		imu660ra_get_gyro();
		GORY_Z+=imu660ra_gyro_z;
		delay_ms(2);//记得换成本系统的delay
	}
	GORY_acc_Z=GORY_Z/250.0;
}

///****************************新环**************************************
//函数：  void H_LocP_DCalc()
//参数：  
//说明：  PID
//返回值：output
//作者：  
//***************************************************************************************/
float H_LocP_DCalc(float Setpoint,float Turepoint)
{
    float iError;
    float output;

    iError=Setpoint-Turepoint;  //偏差
	
    output=(int16)(TurnPID.Kp*iError  //比例项
          +TurnPID.Kd*(imu660ra_gyro_z)/100);        //微分项
	
    return(output);
}