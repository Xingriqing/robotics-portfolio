#include "servo.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_tim.h"

// 初始化三个舵机（使用TIM8的三个通道）
void Servo_Init(u16 arr, u16 psc) {
    GPIO_InitTypeDef GPIO_InitStruct;
    TIM_TimeBaseInitTypeDef TIM_BaseStruct;
    TIM_OCInitTypeDef TIM_OCStruct;
    
    // 1. 开启时钟
    RCC_ALL_SERVO_CLK();
    
    // 2. 配置三个舵机引脚
    GPIO_InitStruct.GPIO_Pin = SERVO1_PIN | SERVO2_PIN | SERVO3_PIN;
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_AF_PP;      // 复用推挽输出
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;    // 50MHz速度
    GPIO_Init(GPIOC, &GPIO_InitStruct);               // 所有引脚都在GPIOC
    
    // 3. 配置定时器基本参数
    TIM_BaseStruct.TIM_Period = arr;                  // 自动重装载值
    TIM_BaseStruct.TIM_Prescaler = psc;               // 预分频值
    TIM_BaseStruct.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_BaseStruct.TIM_ClockDivision = 0;
    TIM_BaseStruct.TIM_RepetitionCounter = 0;         // 高级定时器特有参数
    TIM_TimeBaseInit(TIM8, &TIM_BaseStruct);
    
    // 4. 配置三个PWM通道
    TIM_OCStruct.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_OCStruct.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCStruct.TIM_OCPolarity = TIM_OCPolarity_High;
    
    // 通道1 - 舵机1 (PC6)
    TIM_OC1Init(TIM8, &TIM_OCStruct);
    TIM_OC1PreloadConfig(TIM8, TIM_OCPreload_Enable);
    
    // 通道2 - 舵机2 (PC7)
    TIM_OC2Init(TIM8, &TIM_OCStruct);
    TIM_OC2PreloadConfig(TIM8, TIM_OCPreload_Enable);
    
    // 通道3 - 舵机3 (PC8)
    TIM_OC3Init(TIM8, &TIM_OCStruct);
    TIM_OC3PreloadConfig(TIM8, TIM_OCPreload_Enable);
    
    // 5. 启动定时器
    TIM_ARRPreloadConfig(TIM8, ENABLE);
    TIM_CtrlPWMOutputs(TIM8, ENABLE);  // 重要：高级定时器需要此命令
    TIM_Cmd(TIM8, ENABLE);
    
    // 6. 设置初始位置
    Set_Servo_Angle(1, 90);  // 舵机1初始90°
    Set_Servo_Angle(2, 90);  // 舵机2初始90°
    Set_Servo_Angle(3, 90);  // 舵机3初始90°
}

// 设置指定舵机的角度
// servo_id: 1-舵机1, 2-舵机2, 3-舵机3
// angle: 0-180度
void Set_Servo_Angle(uint8_t servo_id, uint16_t angle) {
    uint16_t pulse;
    
    // 角度限幅
    angle = (angle > 180) ? 180 : angle;
    
    // 计算脉宽 (500us-2500us对应0-180°)
    pulse = 500 + angle * 2000 / 180;
    
    // 设置对应通道的比较值
    switch(servo_id) {
        case 1:
            TIM_SetCompare1(TIM8, pulse);  // 舵机1 - TIM8通道1
            break;
        case 2:
            TIM_SetCompare2(TIM8, pulse);  // 舵机2 - TIM8通道2
            break;
        case 3:
            TIM_SetCompare3(TIM8, pulse);  // 舵机3 - TIM8通道3
            break;
        default:
            // 错误处理
            break;
    }
}































//void Servo_Init(u16 arr, u16 psc) {
//    GPIO_InitTypeDef GPIO_InitStruct;
//    TIM_TimeBaseInitTypeDef TIM_BaseStruct;
//    TIM_OCInitTypeDef TIM_OCStruct;
//    
//    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
//    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
//    
//    GPIO_InitStruct.GPIO_Pin = SERVO_PIN;
//    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_AF_PP;
//    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
//    GPIO_Init(SERVO_PORT, &GPIO_InitStruct);
//    
//    TIM_BaseStruct.TIM_Period = arr;
//    TIM_BaseStruct.TIM_Prescaler = psc;
//    TIM_BaseStruct.TIM_CounterMode = TIM_CounterMode_Up;
//    TIM_BaseStruct.TIM_ClockDivision = 0;
//    TIM_TimeBaseInit(SERVO_TIM, &TIM_BaseStruct);
//    
//    TIM_OCStruct.TIM_OCMode = TIM_OCMode_PWM1;
//    TIM_OCStruct.TIM_OutputState = TIM_OutputState_Enable;
//    TIM_OCStruct.TIM_OCPolarity = TIM_OCPolarity_High;
//    TIM_OC3Init(SERVO_TIM, &TIM_OCStruct);
//    
//    TIM_OC3PreloadConfig(SERVO_TIM, TIM_OCPreload_Enable);
//    TIM_ARRPreloadConfig(SERVO_TIM, ENABLE);
//    TIM_Cmd(SERVO_TIM, ENABLE);
//    
//    TIM_SetCompare3(SERVO_TIM, 1500);
//}

//void Set_Servo_Angle(uint16_t angle) {
//    uint16_t pulse = 500 + angle * 2000 / 180;
//    TIM_SetCompare3(SERVO_TIM, pulse);
//}
