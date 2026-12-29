#include "motor.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_tim.h"

//void Motors_Init(void) {
//    GPIO_InitTypeDef GPIO_InitStruct;
//    TIM_TimeBaseInitTypeDef TIM_BaseStruct;
//    TIM_OCInitTypeDef TIM_OCStruct;
//    
//    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
//    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
//    
//    // 方向控制引脚
//    GPIO_InitStruct.GPIO_Pin = MOTOR1_DIR1_PIN | MOTOR1_DIR2_PIN | 
//                              MOTOR2_DIR1_PIN | MOTOR2_DIR2_PIN;
//    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_Out_PP;
//    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
//    GPIO_Init(MOTOR_PORT, &GPIO_InitStruct);
//    
//    // PWM引脚
//    GPIO_InitStruct.GPIO_Pin = MOTOR1_PWM_PIN | MOTOR2_PWM_PIN;
//    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_AF_PP;
//    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
//    GPIO_Init(MOTOR_PORT, &GPIO_InitStruct);
//    
//    // 定时器配置
//    TIM_BaseStruct.TIM_Period = 7200 - 1;
//    TIM_BaseStruct.TIM_Prescaler = 0;
//    TIM_BaseStruct.TIM_ClockDivision = 0;
//    TIM_BaseStruct.TIM_CounterMode = TIM_CounterMode_Up;
//    TIM_TimeBaseInit(MOTOR1_PWM_TIM, &TIM_BaseStruct);
//    
//    // PWM通道配置
//    TIM_OCStruct.TIM_OCMode = TIM_OCMode_PWM1;
//    TIM_OCStruct.TIM_OutputState = TIM_OutputState_Enable;
//    TIM_OCStruct.TIM_OCPolarity = TIM_OCPolarity_High;
//    
//    // 电机1 PWM
//    TIM_OCStruct.TIM_Pulse = 0;
//    TIM_OC3Init(MOTOR1_PWM_TIM, &TIM_OCStruct);
//    
//    // 电机2 PWM
//    TIM_OC4Init(MOTOR1_PWM_TIM, &TIM_OCStruct);
//    
//    // 使能预装载
//    TIM_OC3PreloadConfig(MOTOR1_PWM_TIM, TIM_OCPreload_Enable);
//    TIM_OC4PreloadConfig(MOTOR1_PWM_TIM, TIM_OCPreload_Enable);
//    TIM_ARRPreloadConfig(MOTOR1_PWM_TIM, ENABLE);
//    
//    // 启动定时器
//    TIM_Cmd(MOTOR1_PWM_TIM, ENABLE);
//    
//    // 初始方向
//    GPIO_ResetBits(MOTOR_PORT, MOTOR1_DIR1_PIN);
//    GPIO_SetBits(MOTOR_PORT, MOTOR1_DIR2_PIN);
//    GPIO_ResetBits(MOTOR_PORT, MOTOR2_DIR1_PIN);
//    GPIO_SetBits(MOTOR_PORT, MOTOR2_DIR2_PIN);
//}

void Motors_Init(void) {
    GPIO_InitTypeDef GPIO_InitStruct;
    TIM_TimeBaseInitTypeDef TIM_BaseStruct;
    TIM_OCInitTypeDef TIM_OCStruct;
    
    // 1. 启用时钟（必须包含AFIO）
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);
    
    // 2. 应用TIM3部分重映射（必须在GPIO初始化前）
    GPIO_PinRemapConfig(GPIO_PartialRemap_TIM3, ENABLE);
    
    // 3. 配置方向控制引脚（普通IO）
    GPIO_InitStruct.GPIO_Pin = MOTOR1_DIR1_PIN | MOTOR1_DIR2_PIN | 
                              MOTOR2_DIR1_PIN | MOTOR2_DIR2_PIN;
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(MOTOR_PORT, &GPIO_InitStruct);
    
    // 4. 配置PWM引脚（复用推挽输出）
    GPIO_InitStruct.GPIO_Pin = MOTOR1_PWM_PIN | MOTOR2_PWM_PIN;
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(MOTOR_PORT, &GPIO_InitStruct);
    
    // 5. 定时器基本配置
    TIM_BaseStruct.TIM_Period = 7200 - 1;     // 周期值
    TIM_BaseStruct.TIM_Prescaler = 0;        // 预分频值
    TIM_BaseStruct.TIM_ClockDivision = 0;    // 时钟分频
    TIM_BaseStruct.TIM_CounterMode = TIM_CounterMode_Up; // 向上计数
    TIM_TimeBaseInit(MOTOR1_PWM_TIM, &TIM_BaseStruct);
    
    // 6. PWM通道配置（关键：使用通道1和2而不是3和4）
    TIM_OCStruct.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_OCStruct.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCStruct.TIM_OCPolarity = TIM_OCPolarity_High;
    TIM_OCStruct.TIM_Pulse = 0;  // 初始占空比0
    
    // 电机1 PWM (TIM3通道2 - PB5)
    TIM_OC2Init(MOTOR1_PWM_TIM, &TIM_OCStruct); 
    
    // 电机2 PWM (TIM3通道1 - PB4)
    TIM_OC1Init(MOTOR1_PWM_TIM, &TIM_OCStruct);
    
    // 7. 使能预装载（关键：使用通道1和2的预装载）
    TIM_OC1PreloadConfig(MOTOR1_PWM_TIM, TIM_OCPreload_Enable);
    TIM_OC2PreloadConfig(MOTOR1_PWM_TIM, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(MOTOR1_PWM_TIM, ENABLE); // 使能ARR预装载
    
    // 8. 启动定时器
    TIM_Cmd(MOTOR1_PWM_TIM, ENABLE);
    
    // 9. 设置初始方向（根据您的驱动逻辑调整）
    // MOTOR1方向控制
    GPIO_WriteBit(MOTOR_PORT, MOTOR1_DIR1_PIN, Bit_RESET);
    GPIO_WriteBit(MOTOR_PORT, MOTOR1_DIR2_PIN, Bit_SET);
    
    // MOTOR2方向控制
    GPIO_WriteBit(MOTOR_PORT, MOTOR2_DIR1_PIN, Bit_RESET);
    GPIO_WriteBit(MOTOR_PORT, MOTOR2_DIR2_PIN, Bit_SET);

}

void Set_Motors_Speed(int left_speed, int right_speed) {
    // 设置电机1方向
    if(left_speed > 0) {
        GPIO_ResetBits(MOTOR_PORT, MOTOR1_DIR1_PIN);
        GPIO_SetBits(MOTOR_PORT, MOTOR1_DIR2_PIN);
    } else if(left_speed < 0) {
        GPIO_SetBits(MOTOR_PORT, MOTOR1_DIR1_PIN);
        GPIO_ResetBits(MOTOR_PORT, MOTOR1_DIR2_PIN);
        left_speed = -left_speed;
    } else {
        GPIO_ResetBits(MOTOR_PORT, MOTOR1_DIR1_PIN);
        GPIO_ResetBits(MOTOR_PORT, MOTOR1_DIR2_PIN);
    }
    
    // 设置电机2方向
    if(right_speed > 0) {
        GPIO_ResetBits(MOTOR_PORT, MOTOR2_DIR1_PIN);
        GPIO_SetBits(MOTOR_PORT, MOTOR2_DIR2_PIN);
    } else if(right_speed < 0) {
        GPIO_SetBits(MOTOR_PORT, MOTOR2_DIR1_PIN);
        GPIO_ResetBits(MOTOR_PORT, MOTOR2_DIR2_PIN);
        right_speed = -right_speed;
    } else {
        GPIO_ResetBits(MOTOR_PORT, MOTOR2_DIR1_PIN);
        GPIO_ResetBits(MOTOR_PORT, MOTOR2_DIR2_PIN);
    }
    
    // 限制PWM范围
    if(left_speed > 7200) left_speed = 7200;
    if(right_speed > 7200) right_speed = 7200;
    
    // 设置PWM值
    TIM_SetCompare1(MOTOR1_PWM_TIM, left_speed);
    TIM_SetCompare2(MOTOR1_PWM_TIM, right_speed);
}
