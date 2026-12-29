#include "motor.h"

int16 real_speed       = 0;    //左右轮平均速度 
int16 left_speed       = 0;    //左轮速度
int16 right_speed      = 0;    //右轮速度
int16 last_speed       = 0;   
int16 aim_speed        = 0;  		//目标速度  
int16 Basic_pwm        = 1900;		//基础pwm值
int16 All_PWM_left     = 0;     //左轮所有PWM输出
int16 All_PWM_right    = 0;     //右轮所有PWM输出
int16 Speed_pwm_left   = 0;     //左轮速度环PWM（C车用）
int16 Speed_pwm_right  = 0;     //右轮速度环PWM（C车用）
int16 Speed_pwm_all    = 0;     //左右平均速度环PWM（D车用）

int16 turn_Angle = 0;
int16 FJ_Angle = 0;
int16 AngleSpeed = 0;
int16 GORY_acc_Z = 0;
int16 GORY_Z = 0;

void My_PWM_Init()
{
	pwm_init(Left_PWM_Pin, 20000,0);//左轮初始化
  	pwm_init(Right_PWM_Pin,20000,0);//右轮初始化
	
	gpio_mode(P6_4,GPO_PP);       // 设置DRV方向引脚为为推挽输出
	gpio_mode(P6_6,GPO_PP);       // 设置DRV方向引脚为为推挽输出
}

void Motor_Drive(int16 left_PWM,int16 right_PWM)
{
	if (left_PWM>0)                     //左轮正转
	{
		left_PWM = left_PWM<=Duty_Max ? left_PWM : Duty_Max;
	    Left_DIR_Pin=0;
        pwm_duty(Left_PWM_Pin,left_PWM);
    } 	
    else                      //左轮反转                  
    {
		left_PWM = left_PWM>=-Duty_Max ? (-left_PWM) : Duty_Max;
		Left_DIR_Pin=1;
		pwm_duty(Left_PWM_Pin,left_PWM);
    }
    if (right_PWM>0)                     //右轮正转
    {
		right_PWM = right_PWM<=Duty_Max ? right_PWM : Duty_Max;
        Right_DIR_Pin=0;
 	    pwm_duty(Right_PWM_Pin,right_PWM);
	}
    else                      //右轮反转
    {
		right_PWM = right_PWM>=-Duty_Max ? (-right_PWM) : Duty_Max;
	    Right_DIR_Pin=1;
	    pwm_duty(Right_PWM_Pin,right_PWM);
    }
}

/****************************编码器初始化****************************
函数：  void encoder_init(void)
功能：  编码器初始化
参数：  无
说明：  ctimer_count_init(CTIM0_P34);
        编码器使用TIM3和TIM4，如更改引脚只需修改宏定义即可 
        编码器使用带方向的编码器（STC不支持正交解码）
返回值：无
作者：  heqiu 
********************************************************************/
void encoder_init()
{
    //左编码器初始化
	ctimer_count_init(Left_Ecoder_Pin1);
	//右编码器初始化
	ctimer_count_init(Right_Ecoder_Pin1);
}  

/***************************速度测量********************************
函数名：speed_measure()
功  能：速度测量，读取编码器的值，不同编码器安装和车的前进方向不对会
        导致采集的值可能是反过来的，只需修改* (-1)就行，改到上面就可
        以了
参  数：void
返回值：void
作者：  heqiu 
******************************************************************/
void speed_measure()
{ 
	int16 temp_L, temp_R;

    temp_L = ctimer_count_read(Left_Ecoder_Pin1); // 左右轮当前速度
    temp_R = ctimer_count_read(Right_Ecoder_Pin1);

    ctimer_count_clean(Left_Ecoder_Pin1); // 编码器清零
    ctimer_count_clean(Right_Ecoder_Pin1);

	if(Left_Ecoder_Pin2 == 1)
		{left_speed = temp_L;}
    else
		{left_speed = (-1) * temp_L;}
    if(Right_Ecoder_Pin2 == 0)
		{right_speed = temp_R;}
    else
        {right_speed = (-1) * temp_R;}

	left_speed*=0.77;
		
	last_speed = (right_speed+left_speed)/2;// 速度平均值
	real_speed*=0.8;            //一阶低通滤波器
	real_speed+=last_speed*0.2; //一阶低通滤波器  left_last_speed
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

/***************************************************************************************
函数名：int16 get_target_speed()
功  能：根据不同赛道类型给出相应的目标速度
参  数：
返回值：aim_speed
作者：  xu
**************************************************************************************/
int16 get_target_speed()
{
    // 默认情况下，aim_speed 设置
    aim_speed = 45;//63

//    if (ADC_value[1]<10&&ADC_value[5]<30)
//    {
//        aim_speed = 110;//120
//    }
//	
//    if (road_type.benzene_ring == 1)
//    {
//        aim_speed = 60;//60
//    }

    return aim_speed;
}
