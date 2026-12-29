#ifndef __DEBUG_H_
#define __DEBUG_H_

#include "headfile.h"

//蜂鸣器引脚
#define BUZZPin     P67

#define BUZZ_ON            BUZZPin = 1;          //开蜂鸣器   
#define BUZZ_OFF           BUZZPin = 0;         //关蜂鸣器
//#define BUZZ_ON           pwm_duty(PWMA_CH4N_P67, 9500);          //开蜂鸣器   
//#define BUZZ_OFF          pwm_duty(PWMA_CH4N_P67, 0);         //关蜂鸣器

//拨码开关引脚宏定义
#define Switch_Pin_1       P75
#define Switch_Pin_2       P76
//#define Switch_Pin_3       P33
//#define Switch_Pin_4       P33
//#define Switch_Pin_5       P33
//#define Switch_Pin_6       P33

//定义按键引脚
#define KEY1    P70
#define KEY2    P71
#define KEY3    P72
#define KEY4    P73

//***************函数宏定义****(下面这些函数请修改宏定义为对应的GPIO库函数操作)***********
#define KEY_INT(key_x)           gpio_pull_set(key_x,NOPULL)//不设置上下拉电阻
#define SWITCH_INT(switch_x)     gpio_pull_set(switch_x,NOPULL)//不设置上下拉电阻
#define READ_GPIO(Pin_X)         Pin_X
#define TiaoCan_DelayMs(M_S)     delay_ms(M_S)   //延时

void BUZZ_DiDiDi(uint16 ms);
void Timer_IRQHandler(void);
void Switch_Key_init(void);
void Strategy_Slect(void);
void  Key_Scan_Deal(void);
void Roundabout_debugshow(void);
void Speed_debugshow(void);

#endif