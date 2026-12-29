/*********************************************************************************************************************
 * COPYRIGHT NOTICE
 * Copyright (c) 2020,逐飞科技
 * All rights reserved.
 * 技术讨论QQ群：一群：179029047(已满)  二群：244861897(已满)  三群：824575535
 *
 * 以下所有内容版权均属逐飞科技所有，未经允许不得用于商业用途，
 * 欢迎各位使用并传播本程序，修改内容时必须保留逐飞科技的版权声明。
 *
 * @file       		main
 * @company	   		成都逐飞科技有限公司
 * @author     		逐飞科技(QQ790875685)
 * @version    		查看doc内version文件 版本说明
 * @Software 		MDK FOR C251 V5.60
 * @Target core		STC32G12K128
 * @Taobao   		https://seekfree.taobao.com/
 * @date       		2020-12-18
 ********************************************************************************************************************/

#include "headfile.h"

/*
 * 系统频率，可查看board.h中的 FOSC 宏定义修改。
 * board.h文件中FOSC的值设置为0,则程序自动设置系统频率为33.1776MHZ
 * 在board_init中,已经将P54引脚设置为复位
 * 如果需要使用P54引脚,可以在board.c文件中的board_init()函数中删除SET_P54_RESRT即可
 */


void main()
{
//	DisableGlobalIRQ();			//关闭总中断
	
	board_init();		// 初始化寄存器,勿删除此句代码。
	delay_init();
	ips114_init();		// 显示屏初始化
	My_ADC_Init();		// ADC采集初始化
	My_PWM_Init();		// 电机初始化
	encoder_init();		// 编码器初始化
//	imu660ra_init();		// 陀螺仪初始化
//	imu660ra_turn();        // 去零漂
//	Switch_Key_init();		// 按键初始化
	gpio_mode(P6_7,GPO_PP);   //蜂鸣器初始化
	BUZZPin = 0;
//	uart_init(UART_4, UART4_RX_P02, UART4_TX_P03, 115200, TIM_2);//初始化无线串口
	PID_int();
	pit_timer_ms(TIM_1, 5);
	
//	EnableGlobalIRQ();        //初始化完毕，开启总中断	
	while(1)
	{
//		Key_Scan_Deal();			//按键扫描读取
//		Strategy_Slect();			//拨码开关策略选择
//		datasend();					//上位机传输数据
		Roundabout_debugshow();		//调试环岛屏幕显示
//		Speed_debugshow();           //调试速度环幕显示
    }
}
