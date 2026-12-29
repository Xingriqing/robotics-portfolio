#include "stm32f10x.h"
#include "motor.h"
#include "stepper_motor.h"
#include "encoder.h"
#include "usart.h"
#include "servo.h"
#include "delay.h"
#include "ips154.h"
#include "sys.h"
#include <stdio.h>
#include <string.h>

//// 全局变量声明
//extern volatile uint8_t USART_RX_BUF[64];
//extern volatile uint8_t USART_RX_STA;
// int left_encoder, right_encoder;
//int motor_flag = 0;
//int servo_duty=0;
//#define RX_BUF_SIZE 256
//uint8_t usart1_rx_buffer[RX_BUF_SIZE];
//uint16_t len=0;
int main(void) {
    // 首先声明所有变量
    int cmdValue = 0;
    GPIO_InitTypeDef GPIO_InitStructure;
    
    // 然后才是可执行语句
    SystemInit();
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    DWT_Init();
    Motors_Init();
    Stepper_Init();
    Stepper_Enable();
    USART1_Init(115200);
    
    // GPIO初始化
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_7;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOC, &GPIO_InitStructure);
    
    while(1) {
        if(USART1_ProcessCommand(&cmdValue)) {
            // 这里可以根据cmdValue执行相应操作
        }
        
        GPIOC->ODR ^= GPIO_Pin_7;

    }
}




