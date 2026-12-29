#include "usart.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>

#define RX_BUFFER_SIZE 256

// 私有变量
static uint8_t rx_buffer[RX_BUFFER_SIZE];
static uint16_t rx_index = 0;
static volatile uint8_t reception_complete = 0;

// 私有函数声明
static void USART1_SendChar(char ch);

void USART1_Init(u32 baudrate) {
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;
    
    // 使能时钟
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1 | RCC_APB2Periph_GPIOA, ENABLE);
    
    // 配置USART1 Tx (PA9) 为复用推挽输出
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
    
    // 配置USART1 Rx (PA10) 为浮空输入
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
    
    // USART 初始化设置
    USART_InitStructure.USART_BaudRate = baudrate;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &USART_InitStructure);
    
    // 配置USART1中断
    NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 3;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 3;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
    
    // 使能接收中断
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
    
    // 使能USART1
    USART_Cmd(USART1, ENABLE);
}

void USART1_SendString(const char* str) {
    while (*str) {
        USART1_SendChar(*str++);
    }
}

//uint16_t USART1_ReceiveString(char* buffer, uint16_t buffer_size) {
//    uint16_t length = 0;
//    
//    // 等待接收完成
//    while (!reception_complete);
//    
//    // 复制数据到用户缓冲区
//    length = rx_index < buffer_size - 1 ? rx_index : buffer_size - 1;
//    memcpy(buffer, rx_buffer, length);
//    buffer[length] = '\0';
//    
//    // 重置接收状态
//    rx_index = 0;
//    reception_complete = 0;
//    
//    return length;
//}

uint16_t USART1_ReceiveString(char* buffer, uint16_t buffer_size) {
    uint16_t length = 0;
    
    if (!reception_complete) {
        buffer[0] = '\0';
        return 0;
    }
    
    // 复制数据到用户缓冲区
    length = rx_index < buffer_size - 1 ? rx_index : buffer_size - 1;
    memcpy(buffer, rx_buffer, length);
    buffer[length] = '\0';
    
    // 重置接收状态
    rx_index = 0;
    reception_complete = 0;
    
    return length;
}

// 私有函数实现
static void USART1_SendChar(char ch) {
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
    USART_SendData(USART1, (uint8_t) ch);
}

// 中断处理函数 - 直接使用标准名称
void USART1_IRQHandler(void) {
    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET) {
        uint8_t received_char = USART_ReceiveData(USART1);
        
        if (received_char == '\r' || received_char == '\n') {
            reception_complete = 1;
        } else if (rx_index < RX_BUFFER_SIZE - 1) {
            rx_buffer[rx_index++] = received_char;
        }
        
        USART_ClearITPendingBit(USART1, USART_IT_RXNE);
    }
}


CommandType USART1_ParseCommand(const char* buffer, int* value) {
    char cmd[32] = {0};
    const char* colon_pos = NULL;
    size_t cmd_len = 0;
    
    // 查找冒号位置
    colon_pos = strchr(buffer, ':');
    
    if (!colon_pos) {
        return CMD_UNKNOWN;
    }
    
    // 提取命令部分
    cmd_len = colon_pos - buffer;
    if (cmd_len >= sizeof(cmd)) {
        cmd_len = sizeof(cmd) - 1;
    }
    strncpy(cmd, buffer, cmd_len);
    cmd[cmd_len] = '\0';
    
    // 提取数值部分
    *value = atoi(colon_pos + 1);
    
    // 命令匹配
    if (strcmp(cmd, "MOVE") == 0) {
        return CMD_MOVE;
    } else if (strcmp(cmd, "SPEED") == 0) {
        return CMD_SPEED;
    } else if (strcmp(cmd, "ANGLE") == 0) {
        return CMD_ANGLE;
    }
    
    return CMD_UNKNOWN;
}

// 新增接口函数实现
int USART1_ProcessCommand(int* out_value) {
    char rxBuffer[256];
    char valueStr[32]; // 用于存储数值的字符串形式
    CommandType commandType;
    uint16_t len;
    int ret = 0;  // 默认失败
    
    len = USART1_ReceiveString(rxBuffer, sizeof(rxBuffer));
    if(len > 0) {
        commandType = USART1_ParseCommand(rxBuffer, out_value);
        
        switch(commandType) {
            case CMD_MOVE:
                USART1_SendString("Move command received\r\n");
                sprintf(valueStr, "Move value: %d\r\n", *out_value);
                USART1_SendString(valueStr);
                ret = 1;
                break;
                
            case CMD_SPEED:
                USART1_SendString("Speed command received\r\n");
                sprintf(valueStr, "Speed value: %d\r\n", *out_value);
                USART1_SendString(valueStr);
                ret = 1;
                break;
                
            case CMD_ANGLE:
                USART1_SendString("Angle command received\r\n");
                sprintf(valueStr, "Angle value: %d\r\n", *out_value);
                USART1_SendString(valueStr);
                ret = 1;
                break;
                
            case CMD_UNKNOWN:
            default:
                USART1_SendString("Unknown command\r\n");
                break;
        }
        
        // 回显接收到的消息
        USART1_SendString("Received: ");
        USART1_SendString(rxBuffer);
        USART1_SendString("\r\n");
    }
    
    return ret;
}

