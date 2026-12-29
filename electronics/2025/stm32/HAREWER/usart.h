#ifndef __USART_H
#define __USART_H
#include "stm32f10x.h"

// 指令类型枚举
typedef enum {
    CMD_UNKNOWN = 0,
    CMD_MOVE,
    CMD_SPEED,
    CMD_ANGLE,
    // 可以添加更多指令类型
} CommandType;

void USART1_Init(u32 baudrate);
void USART1_SendString(const char* str);
uint16_t USART1_ReceiveString(char* buffer, uint16_t buffer_size);
CommandType USART1_ParseCommand(const char* buffer, int* value); // 新增函数

int USART1_ProcessCommand(int* out_value);  // 返回值表示是否成功处理指令

#endif
