#include "ADC.h"
#include "math.h"
#include "zf_delay.h"
#define FILTER_N 5 //滤波次数

int16 adc_value[4];                 //储存电感采集值原始值    4个电感 
int16 AD_V[4];                      //储存电感采集值归一化值中间变量 （无需关心，请勿删除）
int16 adc_max[4]={175,110,110,155}; //电感采值最大值 需要自己采集 杭电175,110,110,160
int16 adc_min[4]={1,5,5,1};        //电感采值最小值  1,4,14,1
uint8 Left_Adc,Right_Adc,Left_Shu_Adc,Right_Shu_Adc;//电感值
int8 NM=4;                          //电感个数

//环道参数
uint16 annulus_s      = 0;           //环岛积分距离
uint16 annulus_s2     = 0;           //环岛积分距离2
uint16 annulus_z      = 0;           //环岛第积分打角
uint16 annulus_t      = 0;

uint16 obstacle_annulus_z1=0;
uint16 obstacle_annulus_s1=0;
uint16 obstacle_annulus_z2=0;
uint16 obstacle_annulus_s2=0;
uint16 obstacle_annulus_z3=0;
uint16 obstacle_annulus_s3=0;
uint8 obstacle_switch_1=0;
uint8 obstacle_switch_2=0;
uint8 obstacle_switch_3=0;
uint8 obstacle_switch_4=0;

struct ROAD_TYPE road_type = {0};
float obstacle_Current_Dir[]={ 5.5,5.55,5.6,5.65,5.7,5.75,5.8,5.85,5.9,5.95,
															 6.0,6.05,6.1,6.15,6.2,6.25,6.3,6.35,6.4,6.45,
															-4.55,-4.6,-4.65,-4.7,-4.75,-4.8,-4.85,-4.9,-4.95,-5.0,
															-5.05,-5.1,-5.15,-5.2,-5.25,-5.3,-5.35,-5.4,-5.45,-5.5,
                             };
/***当前位置*************/
float Current_Dir = 0;
int16 Set_gyro=0;
int16 ADC_PWM=0;
uint8 flag_obstacle=0;
uint8 flag_use=0;
uint16 obstacle_time=0;
uint8 flag_out=0;
uint8 temp=0;				 
/***************************电感采集通道初始化****************************
函数：  void ADC_int(void)  
功能：  电感采值进行初始化
参数：  void
说明：  电感采集初始化
返回值；无
日期：  2020-10-27
作者：  heqiu
************************************************************************/
void ADC_int(void)
{
	adc_init(Left_ADC_Pin,ADC_SYSclk_DIV_2);//初始化P0.0为ADC功能
  adc_init(LeftXie_ADC_Pin,ADC_SYSclk_DIV_2);//初始化P0.1为ADC功能
  adc_init(RightXie_ADC_Pin,ADC_SYSclk_DIV_2);//初始化P0.5为ADC功能
  adc_init(Right_ADC_Pin,ADC_SYSclk_DIV_2);//初始化P0.6为ADC功能 
}

/***************************中值滤波函数*********************************
函数：uint16 adc_mid(ADCN_enum adcn,ADCCH_enum ch)  
功能： 3次电感采值进行中值滤波
参数： adcn        选择ADC通道       resolution      分辨率
说明： 8位ADC输出，0~255（2的8次方），5v电压平均分成255份，分辨率为5/255=0.196
返回值；k(uint8)中间那个值
日期：  2020-10-27
作者：  heqiu 
************************************************************************/
//uint16 adc_mid(ADCN_enum adcn,ADCRES_enum ch)
//{
//	uint16 i,j,k,tmp;
//	i=adc_once(adcn,ch);
//	j=adc_once(adcn,ch);
//	k=adc_once(adcn,ch);
//	if(i>j)
//	{
//		tmp=i,i=j,j=tmp;
//	}
//	if(k>j)
//	{
//		tmp=j;
//	}
//	else if(k>i)
//	{
//		tmp=k;
//	}
//	else
//	{
//		tmp=i;
//	}
//	return(tmp);
//}

/***************************均值滤波函数****************************
函数：  uint16 adc_ave(ADCN_enum adcn,ADCCH_enum ch,uint8 N) 
功能：  中值滤波后的5个电感值求平均值
参数：  adcn        选择ADC通道         
说明：  该函数调用中值滤波函数，即电感值是中位置
返回值；tmp
日期：  2020-10-27
作者：  heqiu 
示例：  adc_ave(ADC_P10, ADC_8BIT)-->ADC通道为P-10，分辨率为8bit 
*******************************************************************/
//uint16 adc_ave(ADCN_enum adcn,ADCRES_enum ch,uint8 N)
//{
//	uint32 tmp=0;
//	uint8 i;
//	for(i=0;i<N;i++)
//	{
//	  tmp+=adc_mid(adcn,ch);
//	}
//	tmp=tmp/N;
//	return(tmp);
//}
/**
  * @brief  对电感采值进行冒泡排序滑动滤波
  * @param  None
  * @retval None
  */

uint16 Final_Average_Filter(uint16 *Date)
{
  uint8 i;
  uint16 max,min;
  uint16 sum=0;
  
  max = Date[0];
  min = Date[0];
  
  for(i=0;i<5;i++)
  {
       if(max<Date[i]) max = Date[i];
       if(min>Date[i]) min = Date[i];
       sum += Date[i];
  }       
  sum = (sum-max-min)/(5-2);
  return sum;
}

void ADC_Date_Fitier()
{
   uint8 i;
  
  uint16 filter_buf_L[FILTER_N];  //左横电感储存数组 
  uint16 filter_buf_LC[FILTER_N]; //左斜电感储存数组 
  uint16 filter_buf_RC[FILTER_N];  //右斜电感储存数组
  uint16 filter_buf_R[FILTER_N];  //右横电感储存数组
 
//--------滑动滤波--------------
	for(i=0;i<FILTER_N;i++)//采值 
  {
       filter_buf_L[i]  = adc_mean_filter(Left_ADC_Pin,ADC_8BIT,5); //左横
       filter_buf_LC[i] = adc_mean_filter(LeftXie_ADC_Pin,ADC_8BIT,5); //左竖     
       filter_buf_RC[i] = adc_mean_filter(RightXie_ADC_Pin,ADC_8BIT,5);    //右竖   
       filter_buf_R[i]  = adc_mean_filter(Right_ADC_Pin,ADC_8BIT,5);   //右横  
   }
//--------冒泡排序去极值求平均---------
  adc_value[0] = Final_Average_Filter(filter_buf_L);//左      
	adc_value[1] = Final_Average_Filter(filter_buf_LC);//左斜  
  adc_value[2] = Final_Average_Filter(filter_buf_RC);//右斜  
  adc_value[3] = Final_Average_Filter(filter_buf_R);//右       

}
/**
  * @brief  对电感采值去最大值最小值取平均
  * @param  None
  * @retval None
  */

/***************************电感采值************************************
函数：  void ADC_Collect()   
功能：  电感采值
参数：  void
说明：  8位ADC输出，0~255（2的8次方），5v电压平均分成255份，分辨率为5/255=0.196
返回值；void
日期：  2020-10-27
作者：  heqiu   
***********************************************************************/
void ADC_Collect()
{
//	adc_value[0]=adc_ave(Left_ADC_Pin,ADC_8BIT,5);     //左横电感
//	adc_value[1]=adc_ave(LeftXie_ADC_Pin,ADC_8BIT,5);  //左竖电感
//	adc_value[2]=adc_ave(RightXie_ADC_Pin,ADC_8BIT,5); //右竖电感
//  adc_value[3]=adc_ave(Right_ADC_Pin,ADC_8BIT,5);    //右横电感
}
/*********************************电感采值********************************
函数：  void Data_current_analyze()   
功能：  电感采值原始值归一化（0~100）
参数：  void
说明：  归一化处理
返回值；void
日期：  2023-3-17
作者：  heqiu              
*************************************************************************/
void Data_current_analyze()
{
	uint8 i;
  for(i=0;i < NM; i++)              
  {
//电感采集最大值
//	 if(adc_value[i]<adc_min[i])
//   {
//     adc_min[i]=adc_value[i];
//   }
//	 else if(adc_value[i]>adc_max[i])
//	 {  
//		 adc_max[i]=adc_value[i];
//	 }
   AD_V[i] = ((adc_value[i]-adc_min[i])*100)/(adc_max[i]-adc_min[i]);         
   if(AD_V[i]<=0)
   {
			AD_V[i]=0;
   }
   else if(AD_V[i]>=100)
   {
      AD_V[i]=100;
   }
  }
  Left_Adc = AD_V[0];       //左电感最终值
  Left_Shu_Adc = AD_V[1];   //左竖电感最终值
  Right_Shu_Adc = AD_V[2];  //右竖电感最终值
  Right_Adc = AD_V[3];	    //右电感最终值	
}

/*********************************差比和函数**********************************
函数：  float Cha_bi_he(int16 data1, int16 data2,int16 x)
功能：  差比和求赛道偏差
参数：  int16 data1, int16 data2,int16 x
说明：  差比和求赛道偏差
返回值；result
日期：  2023-3-23
作者：  heqiu              
****************************************************************************/
float Cha_bi_he(int16 data1, int16 data2,int16 x)
{
    float cha;
    float he;
    float result;

    cha = (data1)-(data2);
    he = data1+data2+1;
    result = (cha*x)/(1.0*he);

    return result;
}
/*****************************************舵机初始化*************************************
函数：  void init_PWM(void)
参数：  无
说明：  分母10000，使用，如需修改引脚修改对应宏定义即可
        pwm_init(PWM0_P00, 100, 5000);     //初始化PWM0  使用引脚P0.0  输出PWM频率100HZ   占空比为百分之 5000/PWM_DUTY_MAX*100
				PWM_DUTY_MAX在zf_pwm.h文件中 默认为10000
*注意，先调节舵机，如果舵机为SD05，则频率为200hz ,如果舵机为S3010,频率则为50hz
*频率确定后，先把占空比分母，即PWM_DUTY_MAX确定，一般无需修改了
*然后就开始调节舵机了，调占空比的分子，即调用的函数的最后那个参数，根据经验算一下，大概是1/20的占空比，然后往左往右慢慢试
*计算公式：中值占空比大概是7.5% （和频率精度都有关系） 20ms(1.5ms高电平)
返回值：无  
***************************************************************************************/
void init_Steer_PWM(void)
{
  	pwm_init(Steer_Pin, 50, Steer_Duty_Midle);     //初始化舵机  输出PWM频率50HZ，并设置中值
}

/************************************舵机转向控制输出**********************************
函数：  void Steering_Control_Out(int16 duty)
功能：  舵机转向控制  
参数：  无
说明：  舵机转向控制    注意调好舵机中值后，左右极限也调出来，要修改上面的宏定义
返回值：无 
**************************************************************************************/
void Steering_Control_Out(int16 duty)
{
   duty = Steer_Duty_Midle + duty ;//在舵机中值的基础上进行偏移
   if (duty >= Steer_Duty_Max) 
	 {
		 duty = Steer_Duty_Max;
	 }
   else if(duty <= Steer_Duty_Min) 
	 {
		 duty = Steer_Duty_Min;
	 }
   pwm_duty(Steer_Pin, duty);
}
/*****************************************出界保护函数*************************************
函数：  void Out_protect() 
参数：  无
说明：  防止车冲出赛道后撞坏东西,检测出赛道后中断失能，电机停转，放回赛道中断使能继续跑

*注意：！！！平时调试时可以打开，加了避障处理后需要关闭此函数，不然有可能无法实现避障功能！！！
返回值：无  
作者：  heqiu 
******************************************************************************************/
void Out_protect(void)
{
	if(flag_obstacle==0)
	{
	   if(Left_Adc<OUTSIDE&&Right_Adc<OUTSIDE)
	   {
			 while(1)
			 {
		     go_motor(-2000,-2000);
				 delay_ms(400);
				 while(1)
				 {
					 go_motor(0,0);
				 }
			 }
	   }
  }
}

/*****************************************环岛处理***************************************
函数：  void Annulus_handle(void)
参数：  无
说明：  环岛处理函数

*注意：用两个竖电感引导进环
返回值：无  
作者：  heqiu 
******************************************************************************************/
void Annulus_handle(void)
{
		if((Left_Adc+Right_Adc)>IN_ANNULUS_H_LIMIT&&road_type.annulus==0&&flag_use==0&&Right_Shu_Adc<35&&Left_Shu_Adc<35)
	  {
			road_type.annulus        = 1;
			flag_use==1;
			aim_speed=40;		
		}
	  //左环进环判断 
		if(annulus_s > DISTANCE_ANNULUS_S&&road_type.annulus==1&&road_type.in_annulus_right==0&&road_type.in_annulus_left==0&&Left_Shu_Adc>28) 
		{		  
			road_type.in_annulus_left = 1;
			//BUZZ_ON;
			P52                      = 0;
		}
		//右环进环判断
	  if(annulus_s > DISTANCE_ANNULUS_S&&road_type.annulus==1&&road_type.in_annulus_right==0&&road_type.in_annulus_left==0&&Right_Shu_Adc>35)
		{
			road_type.in_annulus_right = 1;
			//BUZZ_ON;
			P52                      = 0;
		}
		//左环处理
		if(road_type.in_annulus_left == 1 && annulus_z > DISTANCE_ANNULUS_Z && annulus_s2>300 && road_type.on_annulus_left==0)
		{
			
			  road_type.on_annulus_left = 1;
				//BUZZ_ON;	
			  P52                      = 1;
//				aim_speed=0;
//				go_motor(0,0);
//				while(1);
		}
		//右环处理
	  if(road_type.in_annulus_right == 1 && annulus_z > DISTANCE_ANNULUS_Z && annulus_s2>300 && road_type.on_annulus_right==0)
		{
			  road_type.on_annulus_right = 1;
			  //BUZZ_ON;
			  P52                      = 1;
//				aim_speed=0;
//				go_motor(0,0);
//				while(1);
		}
		if((road_type.on_annulus_left == 1||road_type.on_annulus_right == 1)&&road_type.out_annulus == 0 &&(Left_Adc+Right_Adc)>OUT_ANNULUS_S_LIMIT)  
    {
			road_type.out_annulus = 1;
			annulus_s             		 = 0;
			annulus_z                  = 0;
		  annulus_s2                 = 0;
//			aim_speed=0;
//			go_motor(0,0);
//			while(1);
		}
		//出环处理
		if(annulus_t > DISTANCE_ANNULUS_T)
		{				
				road_type.annulus          = 0;
				road_type.in_annulus_left  = 0;
			  road_type.in_annulus_right = 0;
				road_type.on_annulus_left  = 0;
			  road_type.on_annulus_right = 0;
				road_type.out_annulus      = 0;
			  annulus_t                  = 0;
			  BUZZ_OFF;
				aim_speed=50;
//				go_motor(0,0);
//			  while(1);
		}
}
/*************************************环岛辅助函数*************************************
函数：  void Annulus_assist(void)
参数：  无
说明：  过环岛三角区积分，进环积分，出环积分等

*注意： 积分值会会随采样时间的不同而改变，需要自己用手推车去测量用屏幕显示看并记录去修改
返回值：无  
作者：  heqiu 
******************************************************************************************/
void Annulus_assist(void)
{
	 if(road_type.annulus==1&&road_type.in_annulus_left==0&&road_type.in_annulus_right==0)
   {
        annulus_s += fabs(last_speed)*0.1;  
   }
	 if((road_type.in_annulus_left==1 || road_type.in_annulus_right==1) && road_type.on_annulus_left==0&& road_type.on_annulus_right==0)
   {
        annulus_z += fabs(GORY_Z);
		    annulus_s2+= fabs(last_speed)*0.1;
   }
	 if((road_type.on_annulus_left==1 || road_type.on_annulus_right==1) && road_type.out_annulus==1)
   {
//        annulus_t=fabs(last_speed)*0.1;
		      annulus_t=annulus_t+5;
   }
}
/*************************************避障检测函数*************************************
函数：  void obstacle_avoidance(void)
参数：  无
说明：  TFO避障模块检测，使用软件模拟IIC通信，理论上任何引脚都可以使用，但是要注意不能引脚
        复用。
*注意： TOF模块离障碍物越远数值越大，越近数值越小
返回值：无  
作者：  heqiu 
******************************************************************************************/
void obstacle_avoidance(void)
{
	dl1b_get_distance();                                       //距离测量
	if(dl1b_distance_mm<SET_DLLA_DISTANCE&&flag_obstacle==0&&flag_open_reed==1) //测量距离小于设定值标志位成立
	{
//		delay_ms(100);
//		dl1b_get_distance(); 
		if(dl1b_distance_mm<SET_DLLA_DISTANCE)
		{
			flag_obstacle=1;
			flag_use=1;
		}
	}
}
/*************************************分段P*************************************
函数：  void obstacle_avoidance(void)
参数：  无
说明：  TFO避障模块检测，使用软件模拟IIC通信，理论上任何引脚都可以使用，但是要注意不能引脚
        复用。
*注意： TOF模块离障碍物越远数值越大，越近数值越小
返回值：无  
作者：  heqiu 
******************************************************************************************/
void subsection_p(void)
{
  
}
/*************************************避障辅助函数*************************************
函数：  void Annulus_assist(void)
参数：  无
说明：  过环岛三角区积分，进环积分，出环积分等

*注意： 积分值会会随采样时间的不同而改变，需要自己用手推车去测量用屏幕显示看并记录去修改
返回值：无  
作者：  heqiu 
******************************************************************************************/
void Obstacle_assist(void)
{
	 if(flag_obstacle==1)
   {
       obstacle_annulus_z1 += fabs(GORY_Z)*0.1;
		   obstacle_annulus_s1 += fabs(real_speed)*0.1;
   }
	 if(obstacle_switch_1==1&&flag_obstacle==1)
   {
       obstacle_annulus_z2 += fabs(GORY_Z)*0.1;
		   obstacle_annulus_s2 += fabs(real_speed)*0.1;
   }
	 if(obstacle_switch_2==1&&obstacle_switch_1==1&&flag_obstacle==1)
   {
       obstacle_annulus_z3 += fabs(GORY_Z)*0.1;
		   obstacle_annulus_s3 += fabs(real_speed)*0.1;
   }
}
/*************************根据赛道类型选择不同的方向偏差计算方法*************************
函数：  int16 Direction_error(void)
功能：  根据赛道类型选择不同的方向偏差
参数：  无
说明：  根据赛道类型选择不同的方向偏差
返回值：error--返回赛道偏差
作者：  heqiu 
****************************************************************************************/
float Direction_error(void)
{
    float error = 0;
	  //环岛方向偏差计算
    if(road_type.annulus==1)
    {
			  //准备入环岛方向偏差计算
        if(road_type.annulus==1&&road_type.in_annulus_left==0 && road_type.in_annulus_right==0 && road_type.on_annulus_left==0 && road_type.on_annulus_right==0 && road_type.out_annulus==0)
				{
            error = Cha_bi_he(Right_Adc, Left_Adc, 18);
				}
        //入左环岛方向偏差计算
        if(road_type.in_annulus_left ==1 && road_type.on_annulus_left==0 && road_type.out_annulus==0)
				{
				    //error = Cha_bi_he(Right_Shu_Adc, Left_Shu_Adc,13);
					  error = -5.0;//50速度
				}
				//入右环岛方向偏差计算
			  if(road_type.in_annulus_right ==1 && road_type.on_annulus_right==0 && road_type.out_annulus==0)
				{
				    //error = Cha_bi_he(Right_Shu_Adc, Left_Shu_Adc,18);
					  error = 5.1;
				}
				//在环岛偏差
				if((road_type.on_annulus_left==1||road_type.on_annulus_right==1)&&road_type.out_annulus==0)
				{
				    error = Cha_bi_he(Right_Adc, Left_Adc,18);
				}
        //出环岛方向偏差计算
        if(road_type.out_annulus)
				{
				    error = Cha_bi_he(Right_Adc,Left_Adc,18);
				}
    }
		//避障误差处理，向右避障
	  else if(flag_obstacle==1)
		{
				aim_speed=40;
				BUZZ_ON;
				error = 4;//右转
			  //go_motor(0,2000);
			  if(obstacle_annulus_z1>900)//
				{
					obstacle_switch_1=1;
					error = -4; //左转
//          while(1)
//					{
//					  go_motor(0,0);
//					} 					
				}
				if(obstacle_annulus_z2>1800)//&&obstacle_annulus_s2>250
				{
			    obstacle_switch_2=1;
					error = 3;//右转回正赛道
//					while(1)
//					{
//					  go_motor(0,0);//&&obstacle_annulus_s2>400;
//					} 
				}
				if(obstacle_annulus_z3>350) //obstacle_annulus_z3>100&&
				{	
					aim_speed=50;//回到赛道加速
					flag_obstacle=0;
					obstacle_switch_1=0;
					obstacle_switch_2=0;
					obstacle_annulus_z1=0;
					obstacle_annulus_z2=0;
					obstacle_annulus_z3=0;
					obstacle_annulus_s1=0;
					obstacle_annulus_s2=0;
					obstacle_annulus_s3=0;
					
          //BUZZ_OFF;
//					while(1){
//						go_motor(0,0);
//					}
				}	
		} 
		else
		{
			 error = Cha_bi_he(Right_Adc,Left_Adc,18);
		}
    return error;
}

/**********************************电磁所有总处理***************************************
函数：  void Get_deviation(void)
功能：  电磁所有总处理
参数：  无
说明：  放中断调用此函数即可
返回值：无
作者：  heqiu 
****************************************************************************************/
void Get_deviation(void)
{
	ADC_Date_Fitier();           //电感原始值采值
	Data_current_analyze();  //电感值归一化函数
	Annulus_handle();        //环岛处理
	Annulus_assist(); //环岛辅助函数
	obstacle_avoidance();    //障碍物检测
	Obstacle_assist();
	Current_Dir=Direction_error(); //获得赛道偏差 
	
}