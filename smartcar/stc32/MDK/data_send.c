#include "data_send.h"

void Data_Send(UARTN_enum uratn,signed short int *pst)
{
	unsigned char _cnt=0; unsigned char sum = 0;
	unsigned char addcheck=0;
    unsigned char data_to_send[30] = {0};         //发送缓存
    unsigned char i;
    data_to_send[_cnt++]=0xAA;
    data_to_send[_cnt++]=0xFF;
    data_to_send[_cnt++]=0xF1;
    data_to_send[_cnt++]=0x0c; //c 12
    data_to_send[_cnt++]=(unsigned char)pst[0];  //高8位 处理16位
    data_to_send[_cnt++]=(unsigned char)(pst[0]>>8);  //低8位
		
    data_to_send[_cnt++]=(unsigned char)pst[1];
    data_to_send[_cnt++]=(unsigned char)(pst[1]>>8);
		
	data_to_send[_cnt++]=(unsigned char)pst[2];
    data_to_send[_cnt++]=(unsigned char)(pst[2]>>8);
		
	data_to_send[_cnt++]=(unsigned char)pst[3];
    data_to_send[_cnt++]=(unsigned char)(pst[3]>>8);
		
    data_to_send[_cnt++]=(unsigned char)pst[4];	
	data_to_send[_cnt++]=(unsigned char)(pst[4]>>8);

    data_to_send[_cnt++]=(unsigned char)pst[5];
    data_to_send[_cnt++]=(unsigned char)(pst[5]>>8);

//	data_to_send[_cnt++]=pst[6];	
//  data_to_send[_cnt++]=pst[7];


    for(i=0;i<_cnt;i++)
	{
		sum += data_to_send[i];
		addcheck += sum;
	}

	data_to_send[_cnt++] = sum;
	data_to_send[_cnt++] = addcheck;

	for(i=0;i<_cnt;i++)
	uart_putchar(uratn,data_to_send[i]);
}

//===================================================上位机相关的==========================================================
//======================================================================================================================
/****************数据传输******************
函数：void datasend()
参数：  无
说明： 可以同时传输6个数  icm_gyro_x   icm_acc_x ICM_Real.gyro.y  ICM_Real.acc.z   
常看的变量：icm_acc_x  icm_gyro_y  Angle  adc_date[0] Left_Adc

返回值：无
日期：
作者：  */
void datasend()
{  
   short send_data[8];                      

	 send_data[0]= aim_speed;//16位 
	 send_data[1]= ADC_PWM;//
	 send_data[2]= real_speed;//16位
	 send_data[3]= imu660ra_gyro_z;//16位
	 send_data[4]= left_speed; //16位
	 send_data[5]= right_speed; //16位
//	 send_data[6]= Left_Shu_Adc; //8位
//	 send_data[7]= Right_Shu_Adc; //8位

	Data_Send(USER_UART,send_data);
}