#ifndef __STEPPRT_MOTOR_H
#define __STEPPRT_MOTOR_H

#include "stm32f10x.h"

#include "stm32f10x.h"

// 方向定义
#define DIR_FORWARD  1
#define DIR_BACKWARD 0


// 引脚定义
#define HORIZONTAL_DIR_PIN  	GPIO_Pin_1
#define HORIZONTAL_STEP_PIN 	GPIO_Pin_10
#define HORIZONTAL_ENABLE_PIN GPIO_Pin_12
#define VERTICAL_DIR_PIN    	GPIO_Pin_2
#define VERTICAL_STEP_PIN   	GPIO_Pin_11
#define VERTICAL_ENABLE_PIN   GPIO_Pin_13

#define GPIO_PORT           GPIOB

// 初始化函数
void Stepper_Init(void);

// 使能/禁用函数
void Stepper_Enable(void);
void Stepper_Disable(void);

// 单轴控制函数
void Horizontal_Step(uint8_t dir, uint32_t us);
void Vertical_Step(uint8_t dir, uint32_t us);
void Horizontal_Move(uint8_t dir, uint32_t steps, uint32_t us);
void Vertical_Move(uint8_t dir, uint32_t steps, uint32_t us);


#endif
