#ifndef __DATA_SEND_H_
#define __DATA_SEND_H_

#include "headfile.h"


//串口引脚     占用定时器TIM2
#define USER_UART    UART_4          //
#define USER_TX_Pin  UART4_TX_P03   //UART4_TX_P03 
#define USER_RX_Pin  UART4_RX_P02  //UART4_RX_P02 


void Data_Send(UARTN_enum uratn,signed short int *pst);
void datasend();

#endif