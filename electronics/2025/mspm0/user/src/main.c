#include "zf_common_headfile.h"

// **************************** 代码区域 ****************************
int main (void)
{
    clock_init(SYSTEM_CLOCK_80M);   // 时钟配置及系统初始化<务必保留>
    debug_init();					// 调试串口信息初始化
//	FLASH_read();
	Motor_Init();
	ips114_set_dir(IPS114_PORTAIT_180);//
    ips114_set_color(RGB565_WHITE, RGB565_BLACK);
    ips114_init();
//	FLASH_Init();
	key_Init();
//	init_err_pins();
	sevro_init();
	tsl1401_init(0);
	PID_Param_Init();
	servos_turn(SERVO_MOTOR_MID);
	uart_init(UART_0, 115200, UART0_TX_A0, UART0_RX_A1);
	while(true)
    {
		Image_process(0);
		Loc_PID(&Turn_PID_param,ccd_error,0);
		demo_task();
		Screen_Display();
    }
}
