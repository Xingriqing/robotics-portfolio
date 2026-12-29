#include "stepper_motor.h"
#include "delay.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"


// 私有函数声明
static void Set_Horizontal_Direction(uint8_t dir);
static void Set_Vertical_Direction(uint8_t dir);
static void Generate_Step_Pulse(uint16_t step_pin);


void Stepper_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    
    // 使能GPIOA时钟
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);
    
    // 配置DIR和STEP引脚为推挽输出
    GPIO_InitStructure.GPIO_Pin = HORIZONTAL_DIR_PIN | HORIZONTAL_STEP_PIN | 
                                  VERTICAL_DIR_PIN | VERTICAL_STEP_PIN | 
                                  HORIZONTAL_ENABLE_PIN | VERTICAL_ENABLE_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIO_PORT, &GPIO_InitStructure);
    
    // 默认禁用电机(ENABLE低电平有效)
    GPIO_SetBits(GPIO_PORT, HORIZONTAL_ENABLE_PIN);
    GPIO_SetBits(GPIO_PORT, VERTICAL_ENABLE_PIN);
    // 初始化方向引脚
    GPIO_ResetBits(GPIO_PORT, HORIZONTAL_DIR_PIN);
    GPIO_ResetBits(GPIO_PORT, VERTICAL_DIR_PIN);
    
    // 初始化STEP引脚为低电平
    GPIO_ResetBits(GPIO_PORT, HORIZONTAL_STEP_PIN);
    GPIO_ResetBits(GPIO_PORT, VERTICAL_STEP_PIN);
}

// 使能电机
void Stepper_Enable(void)
{
    GPIO_ResetBits(GPIO_PORT, HORIZONTAL_ENABLE_PIN); // 低电平使能
		GPIO_ResetBits(GPIO_PORT, VERTICAL_ENABLE_PIN); // 低电平使能
}

// 禁用电机
void Stepper_Disable(void)
{
    GPIO_SetBits(GPIO_PORT, HORIZONTAL_ENABLE_PIN); // 高电平禁用
	  GPIO_SetBits(GPIO_PORT, VERTICAL_ENABLE_PIN); // 高电平禁用

}

// 设置水平方向
static void Set_Horizontal_Direction(uint8_t dir)
{
    if(dir == DIR_FORWARD)
        GPIO_SetBits(GPIO_PORT, HORIZONTAL_DIR_PIN);
    else
        GPIO_ResetBits(GPIO_PORT, HORIZONTAL_DIR_PIN);
}

// 设置垂直方向
static void Set_Vertical_Direction(uint8_t dir)
{
    if(dir == DIR_FORWARD)
        GPIO_SetBits(GPIO_PORT, VERTICAL_DIR_PIN);
    else
        GPIO_ResetBits(GPIO_PORT, VERTICAL_DIR_PIN);
}

// 产生步进脉冲
static void Generate_Step_Pulse(uint16_t step_pin)
{
    GPIO_SetBits(GPIO_PORT, step_pin);
    delay_us(1);  // 短暂高电平
    GPIO_ResetBits(GPIO_PORT, step_pin);
}

// 水平电机单步运动
void Horizontal_Step(uint8_t dir, uint32_t us)
{
    Set_Horizontal_Direction(dir);
    Generate_Step_Pulse(HORIZONTAL_STEP_PIN);
    delay_us(us);
}

// 垂直电机单步运动
void Vertical_Step(uint8_t dir, uint32_t us)
{
    Set_Vertical_Direction(dir);
    Generate_Step_Pulse(VERTICAL_STEP_PIN);
    delay_us(us);
}

// 水平电机连续运动(指定步数和方向)
void Horizontal_Move(uint8_t dir, uint32_t steps, uint32_t us)
{
	  uint32_t i = 0;
    Set_Horizontal_Direction(dir);
    
    for(i = 0; i < steps; i++)
    {
        Generate_Step_Pulse(HORIZONTAL_STEP_PIN);
        delay_us(us);
    }
}

// 垂直电机连续运动(指定步数和方向)
void Vertical_Move(uint8_t dir, uint32_t steps, uint32_t us)
{
		uint32_t i = 0;
    Set_Vertical_Direction(dir);
    
    for(i = 0; i < steps; i++)
    {
        Generate_Step_Pulse(VERTICAL_STEP_PIN);
        delay_us(us);
    }
}



// 全局变量用于累加
static int sum = 0;

// 自定义函数：处理输入并更新sum
void process_input(int input, uint8_t step, uint32_t us) {
    sum += input;
    
    // 根据sum的值决定移动方向
    if(sum >= 2) {
        Horizontal_Move(DIR_BACKWARD, step, us);
        sum -= 2;
    }
    else if(sum <= -2) {
        Horizontal_Move(DIR_FORWARD, step, us);
        sum += 2;
    }
    
}
