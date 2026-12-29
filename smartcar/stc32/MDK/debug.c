#include "debug.h"

//===============================================蜂鸣器相关=============================================
//蜂鸣器开和关 被写在对应头文件去了，去H文件查看
/*****************蜂鸣器滴滴滴*****************
函数：void BUZZ_DiDiDi()
功能：蜂鸣器滴滴滴
参数：  无
说明：
返回值：无
**********************************************/
void BUZZ_DiDiDi(uint16 ms)
{
	BUZZ_ON;
	delay_ms(ms);
	BUZZ_OFF;
}

void Timer_IRQHandler()			//蜂鸣器定时关闭
{
    if(buzz_timer > 0)
	{
        buzz_timer--;
        if(buzz_timer == 0)
		{
            BUZZ_OFF; // 关闭蜂鸣器
        }
    }
}

unsigned char Switch1=0,Switch2=0,Switch3=0,Switch4=0,Switch5=0,Switch6=0;//拨码

/*****************拨码开关及按键初始化*****************
函数：void Switch_Key_init()
功能：初始化IO
参数：  无
说明： 初始化IO口   gpio_init(D1, GPI, GPIO_HIGH, GPI_PULL_UP); GPO_PUSH_PULL
返回值：无*/
void Switch_Key_init()
{
    //拨码开关初始化
	SWITCH_INT(Switch_Pin_1) ;
	SWITCH_INT(Switch_Pin_2) ;
//	SWITCH_INT(Switch_Pin_3) ;
//	SWITCH_INT(Switch_Pin_4) ;
//	SWITCH_INT(Switch_Pin_5) ;
//	SWITCH_INT(Switch_Pin_6) ;
    
    //按键初始化
	KEY_INT(KEY1);
	KEY_INT(KEY2);
	KEY_INT(KEY3);
	KEY_INT(KEY4);
}

uint8 Clean_Flag=1;
/*****************拨码开关策略选择*****************
函数：void Strategy_Slect()
功能：通过拨码开关调整策略
参数：  无
说明：  6位拨码开关，如果有增加或者减少可对照修改,如果不足6个也不要删除多余的，多余的你随便引脚改个没用的即可
        使用你定义的就好了，其他没有用到的无需关心
返回值：无*/
void Strategy_Slect()
{
	//读取拨码开关状态
	if(READ_GPIO(Switch_Pin_1) && READ_GPIO (Switch_Pin_2))//清屏
	{
		ips114_clear(WHITE);
		Clean_Flag=0;
	}
	else if(!READ_GPIO(Switch_Pin_1))//显示电感处理值,编码器值
	{
		Switch1=1;
		Clean_Flag=1;
		//原始电感值
		ips114_showint16(0,0,ADC_value[0]);	//ips114_showint8(70,0,Last_ADC_value[0]);	//ips114_showstr(0,0,"Left_ADC:");
		ips114_showint16(0,1,ADC_value[1]);	//ips114_showint8(105,1,Last_ADC_value[1]);	//ips114_showstr(0,1,"Left_Shu_ADC:");
		ips114_showint16(0,2,ADC_value[2]);	//ips114_showint8(105,2,Last_ADC_value[2]);	//ips114_showstr(0,2,"Left_Xie_ADC:");
		ips114_showint16(0,3,ADC_value[3]);	//ips114_showint8(75,3,Last_ADC_value[3]);	//ips114_showstr(0,3,"Heng_ADC:");
		ips114_showint16(0,4,ADC_value[4]);	//ips114_showint8(110,4,Last_ADC_value[4]);	//ips114_showstr(0,4,"Right_Xie_ADC:");
		ips114_showint16(0,5,ADC_value[5]);	//ips114_showint8(110,5,Last_ADC_value[5]);	//ips114_showstr(0,5,"Right_Shu_ADC:");
		ips114_showint16(0,6,ADC_value[6]);	//ips114_showint8(80,6,Last_ADC_value[6]);	//ips114_showstr(0,6,"Right_ADC:");
		//差比和
		ips114_showstr(0,7,"ADC_ChaBiHe_Value:");
		ips114_showfloat(150,7,Feedback_Value,4,2);
//		ips114_showfloat(140,2,Fen_zi,4,2);
//		ips114_showfloat(140,3,Fen_mu,4,2);
		//PID计算结果
		ips114_showstr(60,0,"Turn_PID_Output:");
		ips114_showfloat(100,1,ADC_PWM,5,2);
		ips114_showstr(60,2,"L_SPID_E:");
		ips114_showfloat(140,2,Speed_pwm_left,4,2);
		ips114_showstr(60,3,"R_SPID_E:"); 
		ips114_showfloat(140,3,Speed_pwm_right,4,2);
		
		ips114_showint16(60,4,left_speed);	//ips114_showint8(110,5,Last_ADC_value[5]);	//ips114_showstr(0,5,"Right_Shu_ADC:");
		ips114_showint16(60,5,right_speed);	//ips114_showint8(80,6,Last_ADC_value[6]);	//ips114_showstr(0,6,"Right_ADC:");
		
		ips114_showint16(120,5,Speed_pwm_all);
		
		//编码器值
		ips114_showstr(60,6,"Real_Speed:");
		ips114_showint16(150,6,real_speed);
	}
	else if(!READ_GPIO (Switch_Pin_2))//显示PID值，陀螺仪值
	{
		Switch2=1;
		Clean_Flag=1;
		//PID值
		ips114_showstr(0,0,"TP:");
		ips114_showstr(0,1,"TI:");
		ips114_showstr(0,2,"TD:");
		ips114_showstr(75,0,"LSP:");
		ips114_showstr(75,1,"LSI:");
		ips114_showstr(75,2,"LSD:");
		ips114_showstr(150,0,"RSP:");
		ips114_showstr(150,1,"RSI:");
		ips114_showstr(150,2,"RSD:");
		ips114_showint16(22,0,TurnPID.Kp);
		ips114_showint16(22,1,TurnPID.Ki);
		ips114_showint16(22,2,TurnPID.Kd);
		ips114_showint16(99,0,L_SpeedPID.Kp);
		ips114_showint16(99,1,L_SpeedPID.Ki);
		ips114_showint16(99,2,L_SpeedPID.Kd);
		ips114_showint16(177,0,R_SpeedPID.Kp);
		ips114_showint16(177,1,R_SpeedPID.Ki);
		ips114_showint16(177,2,R_SpeedPID.Kd);

		//陀螺仪值
//		ips114_showstr(110,0,"X:");
//		ips114_showstr(110,1,"Y:");
//		ips114_showstr(110,2,"Z:");
//		ips114_showfloat(130,0,imu660ra_gyro_transition(imu660ra_gyro_x),3,1);//翻滚角:表示侧轮绕X轴抬起的角度。正值表示车辆的右侧朝上，负值表示车辆的左侧朝下。
//		ips114_showfloat(130,1,imu660ra_gyro_transition(imu660ra_gyro_y),3,1);//俯仰角:表示车头绕Y轴翘起的角度。正值表示车头朝上，负值表示车头朝下。
//		ips114_showfloat(130,2,imu660ra_gyro_transition(imu660ra_gyro_z),3,1);//航向角:表示车身绕Z轴旋转的角度。正值表示车身逆时针旋转，负值表示顺时针旋转。
		ips114_showstr(0,4,"X:");
		ips114_showstr(0,5,"Y:");
		ips114_showstr(0,6,"Z:");
		ips114_showfloat(20,4,imu660ra_gyro_transition(imu660ra_gyro_x),3,1);//翻滚角:表示侧轮绕X轴抬起的角度。正值表示车辆的右侧朝上，负值表示车辆的左侧朝下。
		ips114_showfloat(20,5,imu660ra_gyro_transition(imu660ra_gyro_y),3,1);//俯仰角:表示车头绕Y轴翘起的角度。正值表示车头朝上，负值表示车头朝下。
		ips114_showfloat(20,6,imu660ra_gyro_transition(imu660ra_gyro_z),3,1);//航向角:表示车身绕Z轴旋转的角度。正值表示车身逆时针旋转，负值表示顺时针旋转。
		
		ips114_showstr(80,4,"Basic_pwm:");		
		ips114_showint16(160,4,Basic_pwm);
	}

//	else if(!READ_GPIO (Switch_Pin_3))
//	{
//		Switch3=1;
//	}
//	else if(!READ_GPIO (Switch_Pin_4))
//	{
//		Switch4=1;
//	}
//	else if(!READ_GPIO (Switch_Pin_5))
//	{
//		Switch5=1;
//	}
//	else if(!READ_GPIO (Switch_Pin_6))
//	{
//		Switch6=1;
//	}
}

//开关状态变量
uint8 key1_status = 1,key2_status = 1,key3_status = 1, key4_status = 1;
//上一次开关状态变量
uint8 key1_last_status, key2_last_status, key3_last_status, key4_last_status;
//开关标志位
uint8 key1_flag=0,key2_flag=0,key3_flag=0, key4_flag=0;
char parameter=0;//参数选择

/*****************按键扫描读取*****************
函数：void  Key_Scan_Deal ()
功能：读取按键并执行对应操作
参数：  无
说明： 参考逐飞例程 ，5位按键，如果有增加或者减少可对照修改
      // 1号为增加键，2号为减小键，3号为选择键，4号为退出调参键。（5号暂无）
     //本次程序没有使用调参，stc单片机下载程序也快，改了烧就可以，如果要加的话自己根据下面的自己加就可以
返回值：无     */
uint8 TC_Flag=0;
void  Key_Scan_Deal()
{
	while(TC_Flag<=1)
	{
		//使用此方法优点在于，不需要使用while(1) 等待，避免处理器资源浪费
		//保存按键状态
		key1_last_status = key1_status;
		key2_last_status = key2_status;
		key3_last_status = key3_status;
		key4_last_status = key4_status;
		//读取当前按键状态
		key1_status = READ_GPIO(KEY1);
		key2_status = READ_GPIO(KEY2);
		key3_status = READ_GPIO(KEY3);
		key4_status = READ_GPIO(KEY4);
		//检测到按键按下之后  并放开置位标志位           (松开按键后falg为1)
		if(key1_status && !key1_last_status)    key1_flag = 1;
		if(key2_status && !key2_last_status)    key2_flag = 1;
		if(key3_status && !key3_last_status)    key3_flag = 1;
		if(key4_status && !key4_last_status)    key4_flag = 1;
		//标志位置位之后，可以使用标志位执行自己想要做的事件

		if(key1_flag) //S1键，参数加
		{
			key1_flag = 0;//使用按键之后，应该清除标志位
			/*以下为用户任务  */
			switch(parameter)
			{
				//-----------------------调参请修改下面--（注意修改对应的显示）----------------------------------------------------------------
				//第一页显示的东西
				case 0:TurnPID.Kp+=10;    break;
				case 1:TurnPID.Ki+=5;    break;
				case 2:TurnPID.Kd+=5;    break;
				case 3:SpeedPID.Kp+=5;   break;
				case 4:SpeedPID.Ki+=5;   break;
				case 5:SpeedPID.Kd+=5;   break;
				//第二页显示的东西 
				case 6:L_SpeedPID.Kp+=1;   break;
				case 7:L_SpeedPID.Ki+=5;   break;
				case 8:L_SpeedPID.Kd+=5;   break;
				case 9:R_SpeedPID.Kp+=5;   break;
				case 10:R_SpeedPID.Ki+=5;  break;
				case 11:R_SpeedPID.Kd+=5;  break;
				//--------------------调参请修改上面------------------------------------------------------------------
			}
		}
		if(key2_flag)//S2键，参数减
		{
			key2_flag = 0;//使用按键之后，应该清除标志位
			/*  以下为用户任务  */
			switch(parameter)
			{
				//----------------------调参请修改下面--（注意修改对应的显示）--------------------------------------------------------------
				//第一页显示的东西
				case 0:TurnPID.Kp-=10;      break;
				case 1:TurnPID.Ki-=5;       break;
				case 2:TurnPID.Kd-=5;      break;
				case 3:SpeedPID.Kp-=5;		break;
				case 4:SpeedPID.Ki-=5;		break;
				case 5:SpeedPID.Kd-=5;		break;
				//第二页显示的东西 
				case 6:L_SpeedPID.Kp-=1;   break;
				case 7:L_SpeedPID.Ki-=5;   break;
				case 8:L_SpeedPID.Kd-=5;   break;
				case 9:R_SpeedPID.Kp-=5;   break;
				case 10:R_SpeedPID.Ki-=5;  break;
				case 11:R_SpeedPID.Kd-=5;  break;
				//--------------------调参请修改上面------------------------------------------------------------------
				
			} 
		}
		if(key3_flag)//S3键，选择调参的参数
		{
			key3_flag = 0;//使用按键之后，应该清除标志位               
			parameter++;
			ips114_clear(WHITE);
			if(parameter>=12) parameter=0;
		}
		if(key4_flag)//S4键，确认按键，按两下退出调参
		{
			key4_flag = 0;//使用按键之后，应该清除标志位
			TC_Flag++;
		}
		//*******************************翻页准备***********************
//		if(parameter==6)
//		{
//			ips114_clear(WHITE);   //清屏           
//		}
		//*******************************屏幕显示第一页***********************
		if(parameter<6)//显示参数0到5，实际显示1到6
		{
			ips114_showstr(0,parameter+1,"->");
			ips114_showstr(20,0,"parameter->");
			ips114_showint8(150,0,parameter);//x为int8类型
			//显示调参过程   行号最后一行为9   只能显示这么多，更多重新翻页显示  一页调6个参数
			ips114_showstr(20,1,"TurnPID.Kp=");    ips114_showfloat(150,1,TurnPID.Kp,4,2);//显示浮点数  
			ips114_showstr(20,2,"TurnPID.Ki=");    ips114_showfloat(150,2,TurnPID.Ki,2,2);//显示浮点数   
			ips114_showstr(20,3,"TurnPID.Kd=");    ips114_showfloat(150,3,TurnPID.Kd,4,2);//显示浮点数   
			ips114_showstr(20,4,"SpeedPID.Kp=");    ips114_showfloat(150,4,SpeedPID.Kp,4,2);//显示浮点数  
			ips114_showstr(20,5,"SpeedPID.Ki=");    ips114_showfloat(150,5,SpeedPID.Ki,2,2);//显示浮点数   
			ips114_showstr(20,6,"SpeedPID.Kd=");    ips114_showfloat(150,6,SpeedPID.Kd,4,2);//显示浮点数   
			ips114_showstr(0,7,"TC_Flag=");    ips114_showint8(70,7,TC_Flag);
		}
		//*******************************屏幕显示第二页**************************************************
		if(parameter>=6&&parameter<=11)//   一页调6个参数  //显示参数6到10，实际显示7到11
		{
			ips114_showstr(0,parameter-5,"->");
			ips114_showstr(20,0,"parameter->");
			ips114_showint8(150,0,parameter);//x为int8类型
//			ips114_showstr(20,1,"L_SpeedPID.Kp=");    ips114_showfloat(150,1,L_SpeedPID.Kp,4,2);//显示浮点数  
//			ips114_showstr(20,2,"L_SpeedPID.Ki=");    ips114_showfloat(150,2,L_SpeedPID.Ki,2,2);//显示浮点数   
//			ips114_showstr(20,3,"L_SpeedPID.Kd=");    ips114_showfloat(150,3,L_SpeedPID.Kd,4,2);//显示浮点数   
//			ips114_showstr(20,4,"R_SpeedPID.Kp=");    ips114_showfloat(150,4,R_SpeedPID.Kp,4,2);//显示浮点数  
//			ips114_showstr(20,5,"R_SpeedPID.Ki=");    ips114_showfloat(150,5,R_SpeedPID.Ki,2,2);//显示浮点数   
//			ips114_showstr(20,6,"R_SpeedPID.Kd=");    ips114_showfloat(150,6,R_SpeedPID.Kd,4,2);//显示浮点数   
			ips114_showstr(0,7,"TC_Flag=");    ips114_showint8(70,7,TC_Flag);
		}
		//*******************************屏幕显示第三页**************************************************
		//    if(parameter>=12&&parameter<=17)
		//    {
		//                  
		//    }
		//###########还需要更多页仿照着写就可以咯######################这里就不写了 结束
		if(TC_Flag>1)
		{
			ips114_clear(WHITE); 
		}
	}
}

//===============================================调试环岛屏幕显示=============================================
//============================================================================================================
/************************************************调试环岛屏幕显示*********************************************
函数：void Roundabout_debugshow(void)
功能：调试环岛时显示相应的标志位，方便调试
参数：  无
说明：
返回值：无 
**************************************************************************************************************/
void Roundabout_debugshow()
{
	if(READ_GPIO(Switch_Pin_1) && READ_GPIO (Switch_Pin_2))//清屏
	{
		ips114_clear(WHITE);
	}
	else if(!READ_GPIO(Switch_Pin_1))//显示环岛数据
	{
		ips114_showint16(0,0,ADC_value[0]);	//ips114_showint8(70,0,Last_ADC_value[0]);	//ips114_showstr(0,0,"Left_ADC:");
		ips114_showint16(0,1,ADC_value[1]);	//ips114_showint8(105,1,Last_ADC_value[1]);	//ips114_showstr(0,1,"Left_Shu_ADC:");
		ips114_showint16(0,2,ADC_value[2]);	//ips114_showint8(105,2,Last_ADC_value[2]);	//ips114_showstr(0,2,"Left_Xie_ADC:");
		ips114_showint16(0,3,ADC_value[3]);	//ips114_showint8(75,3,Last_ADC_value[3]);	//ips114_showstr(0,3,"Heng_ADC:");
		ips114_showint16(0,4,ADC_value[4]);	//ips114_showint8(110,4,Last_ADC_value[4]);	//ips114_showstr(0,4,"Right_Xie_ADC:");
		ips114_showint16(0,5,ADC_value[5]);	//ips114_showint8(110,5,Last_ADC_value[5]);	//ips114_showstr(0,5,"Right_Shu_ADC:");
		ips114_showint16(0,6,ADC_value[6]);	//ips114_showint8(80,6,Last_ADC_value[6]);	//ips114_showstr(0,6,"Right_ADC:");
		//差比和
		ips114_showstr(0,7,"Feedback_Value:");
		ips114_showfloat(150,7,Feedback_Value,4,2);
		
		ips114_showfloat(140,0,Fen_zi,5,3);
		ips114_showfloat(140,1,Fen_mu,5,3);
		ips114_showfloat(140,2,result,5,3);
		
		ips114_showfloat(140,3,ADC_PWM,5,2);
		
//		ips114_showint8(65,0,annulus_type);
//		ips114_showint16(140,4,annulus_s);
//		ips114_showint16(140,5,annulus_z);
//		ips114_showint16(140,6,annulus_s2);
//		ips114_showint16(65,6,annulus_t);

		ips114_showint8(65,0,benzene_ring_type);
		ips114_showint16(140,4,benzene_ring_s);
		ips114_showint16(140,5,benzene_ring_z);
		ips114_showint16(140,6,benzene_ring_s2);
		ips114_showint16(65,6,benzene_ring_t);
		
//		ips114_showint16(65,1,Bend_t);
//		ips114_showint16(65,2,road_type.cross);
//		ips114_showint16(65,3,road_type.bend);
		ips114_showint16(65,1,(imu660ra_gyro_z)/100);
		ips114_showint16(65,2,benzene_ring_type);
		ips114_showint16(65,4,aim_speed);
		ips114_showint16(65,5,road_type.benzene_ring);
	}
}

//===============================================调试速度环幕显示=============================================
//============================================================================================================
/************************************************调试速度环幕显示*********************************************
函数：Speed_debugshow(void)
功能：调试速度环时显示相应左右编码器的值，方便调试（速度环推荐用上位机看波形调试）
参数：  无
说明：
返回值：无 
**************************************************************************************************************/
void Speed_debugshow()
{
	if(READ_GPIO(Switch_Pin_1) && READ_GPIO (Switch_Pin_2))//清屏
	{
		ips114_clear(WHITE);
	}
	else if(!READ_GPIO(Switch_Pin_1))//显示速度环数据
	{
		ips114_showint16(0,0,left_speed);  //左编码器的值
		ips114_showint16(0,1,right_speed); //右编码器的值
		ips114_showint16(0,2,real_speed);       //左右轮平均值
		ips114_showint16(0,3,aim_speed);
		
		ips114_showfloat(0,5,Feedback_Value,4,2);
		ips114_showfloat(0,6,ADC_PWM,5,2);
		
		ips114_showint16(70,0,Speed_pwm_all);       //速度环输出
		ips114_showint16(70,1,All_PWM_left);  		//左电机输出占空比值
		ips114_showint16(70,2,All_PWM_right); 		//右电机输出占空比值
	}
}