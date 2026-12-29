#include "headfile.h"
void main()
{
	DisableGlobalIRQ();     																	//关闭总中断
	board_init();		       																		// 初始化寄存器,勿删除此句代码。
	delay_ms(800);          																	//软件稍微延时一下
	ips114_init();    																				//1.14寸液晶屏初始化
	ADC_int();      																					//ADC采集初始化
	ips114_showstr(0,0,(unsigned char*)"Electromagnetic-Car");//字符串显示
	ips114_showstr(0,1,"interlize...");
	delay_ms(500);                     
	init_PWM(MOTOR_MODE_SELECT);                               //初始化DRV驱动方式（1-DRV/0-BTN）
	encoder_init();                                            //编码器初始化
	uart_init(UART_4, UART4_RX_P02, UART4_TX_P03, 115200, TIM_2);//初始化无线串口
	gpio_pull_set(P2_6,NOPULL);
	gpio_mode(Reed_Switch_Pin,GPI_IMPEDANCE);                  //停车识别的干簧管IO初始化
	PID_int();                                                 //PID参数初始化  
	ips114_showstr(0,2,"imu660_int...");                    
	delay_ms(500);
	imu660ra_init();                                           //陀螺仪初始化
	ips114_showstr(0,3,"imu660_intok...");
	ips114_showstr(0,4,"dlla_int...");                       
	delay_ms(500);
	dl1b_init();                                               //避障模块初始化
	ips114_showstr(0,5,"dlla_intok...");
	pit_timer_ms(TIM_1, 5);                                    //初始化定时器1作为周期中断触发器，1MS进一次中断
	NVIC_SetPriority(TIMER1_IRQn, 3);	                         //设置定时器1中断优先级为 3 级（最高级）
	gpio_mode(P6_7,GPO_PP);                                    //蜂鸣器初始化
	BUZZ_DiDiDi(250);                                          //蜂鸣器滴一声
	ips114_showstr(0,6,"intall_intok...");
	delay_ms(1000);
	ips114_clear(WHITE);                                       //清屏
	EnableGlobalIRQ();                                        //初始化完毕，开启总中断	
	/****下面的测试函数只是测试用，测试结束请注释关闭，一次只允许开一个测试函数！！******/
	//Test_Servo_Hardware();//测试舵机调值
	//Test_Motor_Hardware();//调试电机使用
	//Test_Electric_Hardware();//测试电磁电感采集
	//Test_Encoder();//测试编码器采集
	/*************************************************************************************/

  while(1)
	{	
	 //Key_Scan_Deal();      //按键调参
	 Strategy_Slect();     //拨码开关策略选择
	 Handle_Barn_Out(1);//1为左出库，2为右出库，执行出库函数后flag_start标志位置一才会进中断	 
	 //flag_start=1;         //平时调车直接给1，不用等出库完毕
	 if(flag_start)
	 {
		Reed(); 
		In_park(1);//1入左库 2入右库
		TaskProcess();         //中断任务处理，电磁采集，电机输出等
		datasend();			 //串口发送数据
	 }
  }
}
