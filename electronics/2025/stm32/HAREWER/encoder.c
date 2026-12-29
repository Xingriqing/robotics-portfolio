#include "encoder.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_tim.h"

volatile int32_t encoder1_count = 0;
volatile int32_t encoder2_count = 0;


void Encoders_Init(void) {
    GPIO_InitTypeDef GPIO_InitStruct;
    TIM_TimeBaseInitTypeDef TIM_BaseStruct;
    TIM_ICInitTypeDef TIM_ICStruct;
    
    // 1. 修改时钟配置：TIM1在APB2总线
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);  // TIM2在APB1
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO | RCC_APB2Periph_TIM1, ENABLE);
    
    // 2. 初始化编码器1引脚 (TIM2: PA0, PA1)
    GPIO_InitStruct.GPIO_Pin = ENCODER1_PIN1 | ENCODER1_PIN2; // GPIO_Pin_0 | GPIO_Pin_1
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(ENCODER1_PORT, &GPIO_InitStruct);
    
    // 3. 初始化编码器2引脚 (TIM1: PA8, PA9)
    GPIO_InitStruct.GPIO_Pin = ENCODER2_PIN1 | ENCODER2_PIN2; // GPIO_Pin_8 | GPIO_Pin_9
    GPIO_Init(ENCODER2_PORT, &GPIO_InitStruct);
    
    // 4. 通用定时器配置保持不变
    TIM_BaseStruct.TIM_Period = 0xFFFF;
    TIM_BaseStruct.TIM_Prescaler = 0;
    TIM_BaseStruct.TIM_ClockDivision = 0;
    TIM_BaseStruct.TIM_CounterMode = TIM_CounterMode_Up;
    
    // 5. 编码器1配置 (TIM2)
    TIM_TimeBaseInit(ENCODER1_TIM, &TIM_BaseStruct);
    TIM_EncoderInterfaceConfig(ENCODER1_TIM, TIM_EncoderMode_TI12, 
                             TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);
    TIM_ICStruct.TIM_ICFilter = 10;
    
    // 6. 修改：分别配置两个通道
    TIM_ICStruct.TIM_Channel = TIM_Channel_1;
    TIM_ICInit(ENCODER1_TIM, &TIM_ICStruct);
    
    TIM_ICStruct.TIM_Channel = TIM_Channel_2;
    TIM_ICInit(ENCODER1_TIM, &TIM_ICStruct);
    
    TIM_Cmd(ENCODER1_TIM, ENABLE);
    
    // 7. 编码器2配置 (TIM1)
    TIM_TimeBaseInit(ENCODER2_TIM, &TIM_BaseStruct);
    TIM_EncoderInterfaceConfig(ENCODER2_TIM, TIM_EncoderMode_TI12, 
                             TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);
    
    // 8. 修改：分别配置两个通道
    TIM_ICStruct.TIM_Channel = TIM_Channel_1;
    TIM_ICInit(ENCODER2_TIM, &TIM_ICStruct);
    
    TIM_ICStruct.TIM_Channel = TIM_Channel_2;
    TIM_ICInit(ENCODER2_TIM, &TIM_ICStruct);
    
    // 9. 新增：高级定时器需要使能主输出
    TIM_CtrlPWMOutputs(ENCODER2_TIM, ENABLE);
    TIM_Cmd(ENCODER2_TIM, ENABLE);
    
    // 10. 清零计数器
    TIM_SetCounter(ENCODER1_TIM, 0);
    TIM_SetCounter(ENCODER2_TIM, 0);
}
//void Encoders_Init(void) {
//    GPIO_InitTypeDef GPIO_InitStruct;
//    TIM_TimeBaseInitTypeDef TIM_BaseStruct;
//    TIM_ICInitTypeDef TIM_ICStruct;
//    
//    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2 | RCC_APB1Periph_TIM5, ENABLE);
//    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);
//    
//    // 初始化编码器1引脚
//    GPIO_InitStruct.GPIO_Pin = ENCODER1_PIN1 | ENCODER1_PIN2;
//    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_IN_FLOATING;
//    GPIO_Init(ENCODER1_PORT, &GPIO_InitStruct);
//    
//    // 初始化编码器2引脚
//    GPIO_InitStruct.GPIO_Pin = ENCODER2_PIN1 | ENCODER2_PIN2;
//    GPIO_Init(ENCODER2_PORT, &GPIO_InitStruct);
//    
//    // 通用定时器配置
//    TIM_BaseStruct.TIM_Period = 0xFFFF;
//    TIM_BaseStruct.TIM_Prescaler = 0;
//    TIM_BaseStruct.TIM_ClockDivision = 0;
//    TIM_BaseStruct.TIM_CounterMode = TIM_CounterMode_Up;
//    
//    // 编码器1配置
//    TIM_TimeBaseInit(ENCODER1_TIM, &TIM_BaseStruct);
//    TIM_EncoderInterfaceConfig(ENCODER1_TIM, TIM_EncoderMode_TI12, 
//                             TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);
//    TIM_ICStruct.TIM_ICFilter = 10;
//    TIM_ICInit(ENCODER1_TIM, &TIM_ICStruct);
//    TIM_Cmd(ENCODER1_TIM, ENABLE);
//    
//    // 编码器2配置
//    TIM_TimeBaseInit(ENCODER2_TIM, &TIM_BaseStruct);
//    TIM_EncoderInterfaceConfig(ENCODER2_TIM, TIM_EncoderMode_TI12, 
//                             TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);
//    TIM_ICInit(ENCODER2_TIM, &TIM_ICStruct);
//    TIM_Cmd(ENCODER2_TIM, ENABLE);
//}

//void Encoders_Init(void) {
//    GPIO_InitTypeDef GPIO_InitStruct;
//    TIM_TimeBaseInitTypeDef TIM_BaseStruct;
//    TIM_ICInitTypeDef TIM_ICStruct;
//    
//    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM5, ENABLE);
//    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA |  RCC_APB2Periph_AFIO, ENABLE);
//    
//    // 初始化编码器1引脚
//    GPIO_InitStruct.GPIO_Pin = ENCODER1_PIN1 | ENCODER1_PIN2;
//    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_IN_FLOATING;
//    GPIO_Init(ENCODER1_PORT, &GPIO_InitStruct);
//    
//    // 初始化编码器2引脚
//    GPIO_InitStruct.GPIO_Pin = ENCODER2_PIN1 | ENCODER2_PIN2;
//    GPIO_Init(ENCODER2_PORT, &GPIO_InitStruct);
//    
//    // 通用定时器配置
//    TIM_BaseStruct.TIM_Period = 0xFFFF;
//    TIM_BaseStruct.TIM_Prescaler = 0;
//    TIM_BaseStruct.TIM_ClockDivision = 0;
//    TIM_BaseStruct.TIM_CounterMode = TIM_CounterMode_Up;
//    
//    // 编码器1配置
//    TIM_TimeBaseInit(ENCODER1_TIM, &TIM_BaseStruct);
//    TIM_EncoderInterfaceConfig(ENCODER1_TIM, TIM_EncoderMode_TI12, 
//                             TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);
//    TIM_ICStruct.TIM_ICFilter = 10;
//    TIM_ICInit(ENCODER1_TIM, &TIM_ICStruct);
//    TIM_Cmd(ENCODER1_TIM, ENABLE);
//    
//    // 编码器2配置
//    TIM_TimeBaseInit(ENCODER2_TIM, &TIM_BaseStruct);
//    TIM_EncoderInterfaceConfig(ENCODER2_TIM, TIM_EncoderMode_TI12, 
//                             TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);
//    TIM_ICInit(ENCODER2_TIM, &TIM_ICStruct);
//    TIM_Cmd(ENCODER2_TIM, ENABLE);
//}

void Read_Encoders(int* left_val, int* right_val) {
    int16_t enc1 = (int16_t)TIM_GetCounter(ENCODER1_TIM);
    int16_t enc2 = (int16_t)TIM_GetCounter(ENCODER2_TIM);
    
    encoder1_count += enc1;
    encoder2_count += enc2;
    
    *left_val = enc1;
    *right_val = enc2;
    
    TIM_SetCounter(ENCODER1_TIM, 0);
    TIM_SetCounter(ENCODER2_TIM, 0);
}
