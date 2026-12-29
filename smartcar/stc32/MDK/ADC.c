#include "ADC.h"

int16 ADC_value[7];		//储存电感采集值    7个电感 
//uint8 Last_ADC_value[7];		//储存最终电感值
//uint16 ADC_Max[7]={211,223,240,205,262,245,213};			//储存七个电感采集值最大值
uint8 flag_obstacle=0;
uint8 annulus_type=0;
uint8 benzene_ring_type=0;


float Feedback_Value = 0;//读取差比和
float Target_Value = 0; // 理想差比和
float error = 0;

float Fen_zi;
float Fen_mu;
float result;

void My_ADC_Init()		//ADC总初始化
{
	adc_init(Left_ADC_Pin,ADC_SYSclk_DIV_2);
	adc_init(Left_Shu_ADC_Pin,ADC_SYSclk_DIV_2);
	adc_init(Left_Xie_ADC_Pin,ADC_SYSclk_DIV_2);
	adc_init(Heng_ADC_Pin,ADC_SYSclk_DIV_2);
	adc_init(Right_Xie_ADC_Pin,ADC_SYSclk_DIV_2);
	adc_init(Right_Shu_ADC_Pin,ADC_SYSclk_DIV_2);
	adc_init(Right_ADC_Pin,ADC_SYSclk_DIV_2);
}

uint16 ADC_Mid(ADCN_enum adcn,ADCRES_enum ch)		//电感冒泡排序滤波
{
	uint16  ADC[7];
    int i,j,t;
	uint16 tmp;
    for(i=0;i<7;i++)
    {   
    	ADC[i]= adc_once(adcn,ch); 
    }
    for(i=0;i<6;i++)    
    {
    	for(j=0;j<6-i;j++)
    	{
     		 if(ADC[j]>ADC[j+1])
      		{
        		t=ADC[j+1];
       	 		ADC[j+1]=ADC[j];
       	 		ADC[j]=t;
      		}
		}
    }
    tmp=(uint16)((ADC[1]+ADC[2]+ADC[3]+ADC[4]+ADC[5])/5.0);
	return(tmp);
}

uint16 ADC_Ave(ADCN_enum adcn,ADCRES_enum ch,uint8 N)		//电感取平均滤波
{
	uint32 tmp=0;
	uint8 i;
	for(i=0;i<N;i++)
	{
		tmp+=ADC_Mid(adcn,ch);
	}
	tmp=tmp/N;
	return(tmp);
}

//void ADC_GuiYi()		//电感归一化处理
//{
//	uint8 i;
//	for(i=0;i<7;i++)
//	{
//		Last_ADC_value[i] = (ADC_value[i]*100) / ADC_Max[i];
//	}
//}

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

/*********************************差比和函数**********************************
函数：  float Cha_bi_he_4(int16 data1, int16 data2,int16 data3, int16 data4,int16 a,int16 b,int16 c)
功能：  差比和求赛道偏差
参数：  int16 data1, int16 data2,int16 x
说明：  差比和求赛道偏差(增大A/B将增强LR两个电感的作用，增大B/C将提高车“切弯道倾向,B<C)
————————————————

                        
返回值；result
日期：  2023-3-23
作者：  newbee             
****************************************************************************/
float Cha_bi_he_4(int16 data1, int16 data2,int16 data3, int16 data4,int16 a,int16 b,int16 c)
{
    float chaa;
	float chab;
    float he;
    float result;

    chaa = (data1)-(data2);
	chab = (data3)-(data4);
    he = data1+data2+1;
    result = 10.0*((a*chaa+b*chab)/(a*he+c*abs(chab)));

    return result;
}
/*********************************赛道偏差函数**********************************
函数：  float Direction_error(void)
功能：  计算赛道偏差
参数：  void
说明：  差比和求赛道偏差(增大A/B将增强LR两个电感的作用，增大B/C将提高车“切弯道倾向,B<C)
————————————————

                        
返回值；error
日期：  2023-3-23
作者：  newbee             
****************************************************************************/
float Direction_error(void)
{
	float error;
	error = Cha_bi_he_4(ADC_value[0],ADC_value[6],ADC_value[2],ADC_value[4],23,15,18);
	return error;
}

void ADC_Collect()		//电感采集
{
	ADC_value[0]=ADC_Ave(Left_ADC_Pin, ADC_10BIT,3);
	ADC_value[1]=ADC_Ave(Left_Shu_ADC_Pin, ADC_10BIT,3);
	ADC_value[2]=ADC_Ave(Left_Xie_ADC_Pin, ADC_10BIT,3);
	ADC_value[3]=ADC_Ave(Heng_ADC_Pin, ADC_10BIT,3);
	ADC_value[4]=ADC_Ave(Right_Xie_ADC_Pin, ADC_10BIT,3);
	ADC_value[5]=ADC_Ave(Right_Shu_ADC_Pin, ADC_10BIT,3);
	ADC_value[6]=ADC_Ave(Right_ADC_Pin, ADC_10BIT,3);
//	ADC_GuiYi();
}

/*****************************************出界保护函数*************************************
函数：  void Out_protect() 
参数：  无
说明：  防止车冲出赛道后撞坏东西,检测出赛道后中断失能，电机停转，放回赛道中断使能继续跑

*注意：！！！平时调试时可以打开，加了避障处理后需要关闭此函数，不然有可能无法实现避障功能！！！
返回值：无  
作者：  heqiu 
******************************************************************************************/
void Out_protect()
{
	if(flag_obstacle==0)
	{
		if(ADC_value[0]+ADC_value[1]+ADC_value[3]+ADC_value[5]+ADC_value[6]<OUTSIDE)
	    {
			while(1)
			{
				Motor_Drive(-2000,-2000);
				delay_ms(400);
				while(1)
				{
					Motor_Drive(0,0);
					BUZZ_ON;
				}
			}
		}
	}
}

//环道参数
uint16 annulus_s      = 0;           //环岛积分距离
uint16 annulus_s2     = 0;           //环岛积分距离2
uint16 annulus_z      = 0;           //环岛积分打角
uint16 annulus_t      = 0;
uint8 flag_use=0;
uint8 annulus_L_Turn_angle_Flag = 0;			 //左环岛出环打角
uint8 annulus_R_Turn_angle_Flag = 0;			 //右环岛出环打角

struct ROAD_TYPE road_type = {0};
uint32 buzz_timer = 0;
/*****************************************环岛处理***************************************
函数：  void Annulus_handle(void)
参数：  无
说明：  环岛处理函数

*注意：
返回值：无  
作者：  heqiu 
******************************************************************************************/
void Annulus_handle()
{
	//入左环前保持中线
	if(ADC_value[4]>500&&road_type.in_annulus_left==0)
	{
		Target_Value+=4;
	}
	//入右环前保持中线
	if(ADC_value[2]>700&&road_type.in_annulus_right==0)
	{
		Target_Value-=4;
	}
	//环判断
	if((ADC_value[0]+ADC_value[6])>IN_ANNULUS_H_LIMIT&&road_type.annulus==0&&flag_use==0&&ADC_value[3]>700&&ADC_value[3]<900)
	{
		road_type.annulus        = 1;
//		BUZZ_ON;
//		buzz_timer = 50;
//		flag_use==1;
	}
	//左环进环判断
	if(annulus_s > DISTANCE_ANNULUS_S&&road_type.annulus==1&&road_type.in_annulus_right==0&&road_type.in_annulus_left==0&&ADC_value[2]<800&&ADC_value[3]<800&&ADC_value[2]>ADC_value[4])
	{		  
		road_type.in_annulus_left = 1;
		annulus_type=1;
//		BUZZ_ON;
//		buzz_timer = 50;
	}
	//右环进环判断
	if(annulus_s > DISTANCE_ANNULUS_S&&road_type.annulus==1&&road_type.in_annulus_right==0&&road_type.in_annulus_left==0&&ADC_value[2]<550&&ADC_value[4]<750&&ADC_value[2]<ADC_value[4])
	{
		road_type.in_annulus_right = 1;
		annulus_type=2;
//		BUZZ_ON;
//		buzz_timer = 50;
	}
	//左环入环打角
	if(road_type.in_annulus_left==1&&road_type.on_annulus_left==0)
	{
		Target_Value-=7;
	}
	//右环入环打角
	if(road_type.in_annulus_right==1&&road_type.on_annulus_right==0)
	{
		Target_Value+=5;
	}
	//左环处理
	if(road_type.in_annulus_left == 1 && annulus_z > DISTANCE_ANNULUS_LZ && annulus_s2>500 && road_type.on_annulus_left==0)
	{
		road_type.on_annulus_left = 1;
//		BUZZ_ON;
//		buzz_timer = 50;
	}
	//右环处理
	if(road_type.in_annulus_right == 1 && annulus_z > DISTANCE_ANNULUS_RZ && annulus_s2>250 && road_type.on_annulus_right==0)
	{
		road_type.on_annulus_right = 1;
//		BUZZ_ON;
//		buzz_timer = 50;
	}
//	//左环 外切
//	if(road_type.on_annulus_left == 1&&road_type.out_annulus == 0)
//	{
//		Target_Value+=2;
//	}
//	//右环 外切
//	if(road_type.on_annulus_right == 1&&road_type.out_annulus == 0)
//	{
//		Target_Value-=2;
//	}
	//出环
	if((road_type.on_annulus_left == 1||road_type.on_annulus_right == 1)&&road_type.out_annulus == 0 && (ADC_value[1]+ADC_value[5]>300))
	{
		road_type.out_annulus = 1;
		annulus_s             	   = 0;
		annulus_z                  = 0;
		annulus_s2                 = 0;
//		BUZZ_ON;
//		buzz_timer = 50;
	}
	//环出环打角(防止再次入环)
	if(road_type.out_annulus==1&&annulus_t < 1000)
	{
		
		if(ADC_value[3]>750&&annulus_type==1)
		{
			annulus_L_Turn_angle_Flag = 1;
		}
		if(annulus_L_Turn_angle_Flag)
		{
			Target_Value+=3;
//			BUZZ_ON;
		}
		if(ADC_value[3]>750&&annulus_type==2)
		{
			annulus_R_Turn_angle_Flag = 1;
		}
		if(annulus_R_Turn_angle_Flag)
		{
			Target_Value-=4;
//			BUZZ_ON;
		}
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
		annulus_type               = 0;
		annulus_L_Turn_angle_Flag          = 0;
		annulus_R_Turn_angle_Flag          = 0;
//		BUZZ_ON;
//		buzz_timer = 150;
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
void Annulus_assist()
{
	if(road_type.annulus==1&&road_type.in_annulus_left==0&&road_type.in_annulus_right==0)
	{
		annulus_s += fabs(last_speed)*0.1;  
	}
	if((road_type.in_annulus_left==1 || road_type.in_annulus_right==1) && road_type.on_annulus_left==0&& road_type.on_annulus_right==0)
	{
		annulus_z += fabs(imu660ra_gyro_transition(imu660ra_gyro_z));
		annulus_s2+= fabs(last_speed)*0.1;
	}
	if((road_type.on_annulus_left==1 || road_type.on_annulus_right==1) && road_type.out_annulus==1)
	{
//		annulus_t=fabs(last_speed)*0.1;
		annulus_t=annulus_t+5;
	}
}

float Jiaquan_Cha_bi_he(float A, float B,float C,float D,float x)			//加权差比和算法
{
    Fen_zi = A * (ADC_value[0] - ADC_value[6]) + B * (ADC_value[1] - ADC_value[5]);
    Fen_mu = C * (ADC_value[0] + ADC_value[6]) + D * ADC_value[3] + 0.1;
    result = x*(Fen_zi/Fen_mu);
	
    return result;
}

//参数
uint16 benzene_ring_s      = 0;           //苯环积分距离
uint16 benzene_ring_s2     = 0;           //苯环积分距离2
uint16 benzene_ring_z      = 0;           //苯环积分打角
uint16 benzene_ring_t      = 0;
uint8 benzene_ring_L_Turn_angle_Flag = 0;			 //左苯环出环打角
uint8 benzene_ring_R_Turn_angle_Flag = 0;			 //右苯环出环打角
uint16 Turn_t = 0;		//打角计时
/*****************************************苯环处理***************************************
函数：  void benzene_ring_handle(void)
参数：  无
说明：  苯环处理函数

*注意：
返回值：无  
作者：  heqiu 
******************************************************************************************/
void benzene_ring_handle()
{
	//入左环前保持中线
	if(ADC_value[0]>300&&road_type.in_benzene_ring_left==0&&ADC_value[1]>ADC_value[5])
	{
		Target_Value=7;
	}
	//入右环前保持中线
	if(ADC_value[6]>300&&road_type.in_benzene_ring_right==0&&ADC_value[1]<ADC_value[5])
	{
		Target_Value=-4;
	}
	//环判断
	if((ADC_value[0]+ADC_value[6])>IN_benzene_ring_H_LIMIT&&road_type.benzene_ring==0&&ADC_value[3]>550)
	{
		road_type.benzene_ring        = 1;
		BUZZ_ON;
		buzz_timer = 50;
	}
	//左环进环判断
	if(benzene_ring_s > DISTANCE_benzene_ring_S&&road_type.benzene_ring==1&&road_type.in_benzene_ring_right==0&&road_type.in_benzene_ring_left==0&&ADC_value[2]<500&&ADC_value[3]<500&&ADC_value[0]>ADC_value[6])
	{		  
		road_type.in_benzene_ring_left = 1;
		benzene_ring_type=1;
		BUZZ_ON;
		buzz_timer = 50;
	}
	//右环进环判断
	if(benzene_ring_s > DISTANCE_benzene_ring_S&&road_type.benzene_ring==1&&road_type.in_benzene_ring_right==0&&road_type.in_benzene_ring_left==0&&ADC_value[4]<400&&ADC_value[3]<500&&ADC_value[0]<ADC_value[6])
	{
		road_type.in_benzene_ring_right = 1;
		benzene_ring_type=2;
		BUZZ_ON;
		buzz_timer = 50;
	}
	//左环入环打角
	if(road_type.in_benzene_ring_left==1&&road_type.on_benzene_ring_left==0)
	{
		Feedback_Value+=5;
	}
	//右环入环打角
	if(road_type.in_benzene_ring_right==1&&road_type.on_benzene_ring_right==0)
	{
		Feedback_Value-=4;
	}
	//左环处理
	if(road_type.in_benzene_ring_left == 1 && benzene_ring_z > DISTANCE_benzene_ring_LZ && benzene_ring_s2>550 && road_type.on_benzene_ring_left==0)
	{
		road_type.on_benzene_ring_left = 1;
		BUZZ_ON;
		buzz_timer = 50;
	}
	//右环处理
	if(road_type.in_benzene_ring_right == 1 && benzene_ring_z > DISTANCE_benzene_ring_RZ && benzene_ring_s2>300 && road_type.on_benzene_ring_right==0)
	{
		road_type.on_benzene_ring_right = 1;
		BUZZ_ON;
		buzz_timer = 50;
	}
//	//左环 外切
//	if(road_type.on_benzene_ring_left == 1&&road_type.out_benzene_ring == 0)
//	{
//		Target_Value+=2;
//	}
//	//右环 外切
//	if(road_type.on_benzene_ring_right == 1&&road_type.out_benzene_ring == 0)
//	{
//		Target_Value-=2;
//	}
	//出环
	if((road_type.on_benzene_ring_left == 1||road_type.on_benzene_ring_right == 1)&&road_type.out_benzene_ring == 0 && (ADC_value[0]+ADC_value[6]>800))
	{
		road_type.out_benzene_ring = 1;
		benzene_ring_s             	   = 0;
		benzene_ring_z                  = 0;
		benzene_ring_s2                 = 0;
		BUZZ_ON;
		buzz_timer = 50;
	}
	//环出环打角(防止再次入环)
	if(road_type.out_benzene_ring==1&&benzene_ring_t < 1000)
	{
		
		if(ADC_value[3]>400&&benzene_ring_type==1)		//左环
		{
			benzene_ring_L_Turn_angle_Flag = 1;
		}
		if(benzene_ring_L_Turn_angle_Flag)
		{
			Target_Value=7;
//			BUZZ_ON;
		}
		if(ADC_value[3]>520&&benzene_ring_type==2)		//右环
		{
			benzene_ring_R_Turn_angle_Flag = 1;
		}
		if(benzene_ring_R_Turn_angle_Flag)
		{
			Target_Value=-3;
//			BUZZ_ON;
		}
	}
	//出环处理 
	if(benzene_ring_t > DISTANCE_benzene_ring_T)
	{
		road_type.benzene_ring          = 0;
		road_type.in_benzene_ring_left  = 0;
		road_type.in_benzene_ring_right = 0;
		road_type.on_benzene_ring_left  = 0;
		road_type.on_benzene_ring_right = 0;
		road_type.out_benzene_ring      = 0;
		benzene_ring_t                  = 0;
		benzene_ring_type               = 0;
		benzene_ring_L_Turn_angle_Flag          = 0;
		benzene_ring_R_Turn_angle_Flag          = 0;
		BUZZ_ON;
		buzz_timer = 150;
	}
}

/*************************************苯环辅助函数*************************************
函数：  void benzene_ring_assist(void)
参数：  无
说明：  过苯环三角区积分，进环积分，出环积分等

*注意： 积分值会会随采样时间的不同而改变，需要自己用手推车去测量用屏幕显示看并记录去修改
返回值：无  
作者：  heqiu 
******************************************************************************************/
void benzene_ring_assist()
{
	if(road_type.benzene_ring==1&&road_type.in_benzene_ring_left==0&&road_type.in_benzene_ring_right==0)
	{
		benzene_ring_s += fabs(last_speed)*0.1;  
	}
	if((road_type.in_benzene_ring_left==1 || road_type.in_benzene_ring_right==1) && road_type.on_benzene_ring_left==0&& road_type.on_benzene_ring_right==0)
	{
		benzene_ring_z += fabs(imu660ra_gyro_transition(imu660ra_gyro_z));
		benzene_ring_s2+= fabs(last_speed)*0.1;
	}
	if((road_type.on_benzene_ring_left==1 || road_type.on_benzene_ring_right==1) && road_type.out_benzene_ring==1)
	{
//		benzene_ring_t=fabs(last_speed)*0.1;
		benzene_ring_t=benzene_ring_t+5;
	}
}

uint16 Bend_t_Flag = 0;
uint16 Bend_t = 0;
uint16 Bend_t_max = 0;
void Cross_Bend_handle()					//直弯处理函数
{
	if (((ADC_value[2]>500 && ADC_value[4]<200) || (ADC_value[2]<200 && ADC_value[4]>500)) && ADC_value[3]>450 && road_type.cross==0 && Bend_t==0 && road_type.benzene_ring==0 && road_type.bend==0)	// 十字入环
	{
		// 十字路口情况下，不执行弯道处理
		road_type.cross=1;
		Bend_t_max=1500;
		BUZZ_ON;
		buzz_timer = 150;
		Bend_t_Flag=0;
	}
	if(road_type.cross==1 && Bend_t_Flag==0)
	{
		Bend_t=Bend_t+5;
		if(Bend_t >= Bend_t_max)
		{
			Bend_t=0;
			Bend_t_Flag=1;
		}
	}
	if (((ADC_value[2]>500 && ADC_value[4]<200) || (ADC_value[2]<200 && ADC_value[4]>500)) && ADC_value[3]>450 && road_type.cross==1 && Bend_t==0 && road_type.benzene_ring==0 && road_type.bend==0)	// 十字出环
	{
		// 十字路口情况下，不执行弯道处理
		road_type.cross=2;
		Bend_t_max=1500;
		BUZZ_ON;
		buzz_timer = 150;
		Bend_t_Flag=0;
	}
	if(road_type.cross==2 && Bend_t_Flag==0)
	{
		Bend_t=Bend_t+5;
		if(Bend_t >= Bend_t_max)
		{
			Bend_t=0;
			Bend_t_Flag=1;
		}
	}
	if(ADC_value[1]>40 && ADC_value[1]<110 && ADC_value[5]>=5 && ADC_value[2]>380 && ADC_value[3]<400 && Bend_t==0 && road_type.bend==0 && road_type.benzene_ring==0 && road_type.cross==0 && abs(ADC_value[0]-ADC_value[6])<60)		//左直弯
	{
		road_type.bend=1;
		Bend_t_max=800;
		BUZZ_ON;
		buzz_timer = 50;
	}
	if(ADC_value[1]>35 && ADC_value[5]<30 && ADC_value[5]>5 && ADC_value[3]<360 && ADC_value[3]>280 && ADC_value[4]>380 && ADC_value[4]<450 && Bend_t==0 && road_type.bend==0 && road_type.benzene_ring==0 && road_type.cross==0)		//右直弯
	{
		road_type.bend=2;
		Bend_t_max=800;
		BUZZ_ON;
		buzz_timer = 50;
	}
	if(road_type.bend==1 || road_type.bend==2)
	{
		Bend_t=Bend_t+5;
		if(road_type.bend==1)
		{
			Target_Value-=5;
			//Feedback_Value=4;
		}
		if(road_type.bend==2)
		{
			Target_Value+=7;
			//Feedback_Value=-4;
		}
		if(Bend_t >= Bend_t_max)
		{
			road_type.bend=0;
			Bend_t=0;
		}
	}
	if(road_type.cross==2 && Bend_t==0)
	{
		road_type.cross=0;
	}
}