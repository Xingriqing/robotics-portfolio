#include "UI.h"

uint8 clear_flag=0;         //清空标志位
uint8 menu_num[8]={0};      //菜单标注
uint8 storey=0;             //菜单层级
uint8 point[8]={0};         //指针标准
uint8 debuging_num=0;       //指针调参
uint8 select_num=0;         //指针选择
uint8 data_change_int=0;    //调参暂存
uint8 menu_flag=0;
int8 pointer=0;             //尺度

uint8 camera_flag=0;        //摄像头模式标志位
uint8 go_flag = 0;
uint8 test_mode=0;

//**********************外部变量*******************//

uint8 start_flag=0;         //启动标志位
uint8 work_num = 0;					//任务数字
uint8 circle_num = 0;				//圈数
//**********************外部变量*******************//

//屏幕显示
void Screen_Display(void)
{
    if( menu_flag==0)
    {
        if(clear_flag==0)
        {
            ips114_set_color(RGB565_BLACK,RGB565_WHITE);
            ips114_clear();
            clear_flag=1;
        }
        //显示菜单
        menu();
	}
	else
	{
        if(clear_flag==1)
        {
            ips114_set_color(RGB565_WHITE,RGB565_BLACK);
            ips114_clear();
            clear_flag=0;
        }
    }
}

//菜单选择
void menu_select(uint8 point_start,uint8 point_end,uint8 type)
{
    //按键获取
    get_key();

    //上下选择
    if(key_num==5){if(point[storey]==point_start){point[storey]=point_end;  }else{point[storey]--;}ips114_clear();}
    if(key_num==6){if(point[storey]==point_end)  {point[storey]=point_start;}else{point[storey]++;}ips114_clear();}

    //前进后退
    if(key_num==7){if(storey>0){ips114_clear();storey--;}}
    if(key_num==8)
    {
        //菜单选择
        if(storey<8 && type==0)
        {
            ips114_clear();
            menu_num[storey]=point[storey];
            storey++;
        }
        //调参
        else if(storey<8 && type==1)
        {
            debuging_num=point[storey]+1;
        }
        //功能
        else if(storey<8 && type==2)
        {
            select_num=point[storey]+1;
        }
    }
    //打印指针
    ips114_show_string(0,(3+point[storey])*FONT_H,"->");

}
//调参
float menu_debugging(void)
{
    float scales=0;
    get_key();

    if(key_num==7){pointer++;if(pointer>2) {pointer=2;}}
    if(key_num==8){pointer--;if(pointer<-3){pointer=-3;}}
    //打印尺度
    switch(pointer)
    {
        case 2:scales=100;   ips114_show_string(17*FONT_W,1*FONT_H,"100  ");break;
        case 1:scales=10;    ips114_show_string(17*FONT_W,1*FONT_H,"10   ");break;
        case 0:scales=1;     ips114_show_string(17*FONT_W,1*FONT_H,"1    ");break;
        case -1:scales=0.1;  ips114_show_string(17.*FONT_W,1*FONT_H,"0.1  ");break;
        case -2:scales=0.01; ips114_show_string(17*FONT_W,1*FONT_H,"0.01 ");break;
        case -3:scales=0.001;ips114_show_string(17*FONT_W,1*FONT_H,"0.001");break;
    }
    ips114_show_string(15*FONT_W,1*FONT_H,"#:");

    if(key_num==5){return scales;}
    if(key_num==6){return -scales;}

    return 0;
}

//菜单
void menu(void)
{
    if(storey==0)
    {
        main_menu();
    }
    switch(menu_num[0])
    {
	//启动
		case 0:
		{
			if(storey==1)
			{
				start_menu();
			}
			switch(menu_num[1])
			{
				case 0:
				{
					if(storey==2)
					{
						work1_menu();
					}
					break;
				}
				case 1:
				{
					if(storey==2)
					{
						work2_menu();
					}
					break;
				}
				case 2:
				{
					if(storey==2)
					{
						work3_menu();
					}
					break;
				}
				case 3:
				{
					if(storey==2)
					{
						work4_menu();
					}
					break;
				}
			}
			break;
			}
		//调整参数
		case 1:
		{
			if(storey==1)
			{
				Adjust_parameters();
			}
			break;
		}
		case 2:
		{

			if(storey==1)
			{
				Test_parameters();
			}
			break;
		}
		case 3:
		{
			if(storey==1)
			{
				Image_parameters();
			}
			break;
		}
	}
}


void main_menu(void)
{

    ips114_show_string(2*FONT_W,0,"&");
    ips114_show_string(2*FONT_W,1*FONT_H,"Main");

    ips114_show_string(2*FONT_W,3*FONT_H, "1.start");
    ips114_show_string(2*FONT_W,4*FONT_H,"2.Adjust");
    ips114_show_string(2*FONT_W,5*FONT_H,"3.test");
	ips114_show_string(2*FONT_W,6*FONT_H,"4.Image");

    menu_select(0,3,0);

}

void start_menu(void)
{

    ips114_show_string(2*FONT_W,0,"@");ips114_show_uint(4*FONT_W,0,storey,3);
    ips114_show_string(2*FONT_W,1*FONT_H,"Start");

    ips114_show_string(2*FONT_W,3*FONT_H, "1.work_1");
	ips114_show_string(2*FONT_W,4*FONT_H, "2.work_2");
	ips114_show_string(2*FONT_W,5*FONT_H, "3.work_3");
	ips114_show_string(2*FONT_W,6*FONT_H, "4.work_4");

    menu_select(0,3,0);
}

void work1_menu(void)
{
	ips114_show_string(2*FONT_W,0,"@");ips114_show_uint(4*FONT_W,0,storey,3);
	ips114_show_string(2*FONT_W,1*FONT_H,"WORK_1");

	ips114_show_string(2*FONT_W,3*FONT_H, "1.1");
	ips114_show_string(2*FONT_W,4*FONT_H, "2.22");
	ips114_show_string(2*FONT_W,5*FONT_H, "3.333");
	ips114_show_string(2*FONT_W,6*FONT_H, "4.4444");
	ips114_show_string(2*FONT_W,7*FONT_H, "5.55555");

	menu_select(0,4,2);

	if(select_num==1) {start_flag = 1;work_num = 1;menu_flag = 1;circle_num = 1;uart_write_string(UART_0, "work1\r\n");}
	if(select_num==2) {start_flag = 1;work_num = 1;menu_flag = 1;circle_num = 2;uart_write_string(UART_0, "work1\r\n");}
	if(select_num==3) {start_flag = 1;work_num = 1;menu_flag = 1;circle_num = 3;uart_write_string(UART_0, "work1\r\n");}
	if(select_num==4) {start_flag = 1;work_num = 1;menu_flag = 1;circle_num = 4;uart_write_string(UART_0, "work1\r\n");}
	if(select_num==5) {start_flag = 1;work_num = 1;menu_flag = 1;circle_num = 5;uart_write_string(UART_0, "work1\r\n");}
}

void work2_menu(void)
{
	ips114_show_string(2*FONT_W,0,"@");ips114_show_uint(4*FONT_W,0,storey,3);
	ips114_show_string(2*FONT_W,1*FONT_H,"WORK_2");

	ips114_show_string(2*FONT_W,3*FONT_H, "1.start_K230");

	menu_select(0,0,2);

	if(select_num==1) {work_num = 2;menu_flag = 1;circle_num = 0; uart_write_string(UART_0, "work2\r\n");}//串口发送函数放这里
}

void work3_menu(void)
{
	ips114_show_string(2*FONT_W,0,"@");ips114_show_uint(4*FONT_W,0,storey,3);
	ips114_show_string(2*FONT_W,1*FONT_H,"WORK_3");

	ips114_show_string(2*FONT_W,3*FONT_H, "1.start_K230");

	menu_select(0,0,2);

	if(select_num==1) {work_num = 3;menu_flag = 1;circle_num = 0;uart_write_string(UART_0, "work3\r\n");}//串口发送函数放这里
}

void work4_menu(void)
{
	ips114_show_string(2*FONT_W,0,"@");ips114_show_uint(4*FONT_W,0,storey,3);
	ips114_show_string(2*FONT_W,1*FONT_H,"WORK_4");

	ips114_show_string(2*FONT_W,3*FONT_H, "1.E_start_K230");
	ips114_show_string(2*FONT_W,4*FONT_H, "2.E_1_N1");
	ips114_show_string(2*FONT_W,5*FONT_H, "3.E_1_N2");
	ips114_show_string(2*FONT_W,6*FONT_H, "4.E_2");

	menu_select(0,3,2);

	if(select_num==1) {work_num = 4;circle_num = 0;}//串口发送函数放这里
	if(select_num==2) {start_flag = 1;work_num = 4;menu_flag = 1;circle_num = 1;uart_write_string(UART_0, "work4\r\n");}//串口发送函数放这里
	if(select_num==3) {start_flag = 1;work_num = 4;menu_flag = 1;circle_num = 2;uart_write_string(UART_0, "work4\r\n");}//串口发送函数放这里
	if(select_num==4) {start_flag = 1;work_num = 4;menu_flag = 1;circle_num = 1;uart_write_string(UART_0, "work4\r\n");}//串口发送函数放这里
}

void Adjust_parameters(void)
{
    ips114_show_string(2*FONT_W,0,"@");ips114_show_uint(4*FONT_W,0,storey,3);
    ips114_show_string(2*FONT_W,1*FONT_H,"Adjust");
	
	ips114_show_string(2*FONT_W,3*FONT_H,"1.turn_P:");ips114_show_float(13*FONT_W,3*FONT_H,Turn_PID_param.kp,3,3);
	ips114_show_string(2*FONT_W,4*FONT_H,"2.turn_D:");ips114_show_float(13*FONT_W,4*FONT_H,Turn_PID_param.kd,3,3);
	ips114_show_string(2*FONT_W,5*FONT_H,"3.LSpeed:");ips114_show_uint (13*FONT_W,5*FONT_H,aim_speed1,4);
	ips114_show_string(2*FONT_W,6*FONT_H,"4.RSpeed:");ips114_show_uint (13*FONT_W,6*FONT_H,aim_speed2,4);
    
	menu_select(0,3,1);
    
	if(debuging_num==1){while(gpio_get_level(KEY_M)){Turn_PID_param.kp=Turn_PID_param.kp+menu_debugging();ips114_show_float(13*FONT_W,3*FONT_H,Turn_PID_param.kp,3,3);}debuging_num=0;FLASH_write();}
    if(debuging_num==2){while(gpio_get_level(KEY_M)){Turn_PID_param.kd=Turn_PID_param.kd+menu_debugging();ips114_show_float(13*FONT_W,4*FONT_H,Turn_PID_param.kd,3,3);}debuging_num=0;FLASH_write();}
    if(debuging_num==3){while(gpio_get_level(KEY_M)){aim_speed1=aim_speed1+menu_debugging();ips114_show_uint (13*FONT_W,5*FONT_H,aim_speed1,4);}debuging_num=0;FLASH_write();}
    if(debuging_num==4){while(gpio_get_level(KEY_M)){aim_speed2=aim_speed2+menu_debugging();ips114_show_uint (13*FONT_W,6*FONT_H,aim_speed2,4);}debuging_num=0;FLASH_write();}

}

void Test_parameters(void)
{
    ips114_show_string(2*FONT_W,0,"@");ips114_show_uint(4*FONT_W,0,storey,3);
    ips114_show_string(2*FONT_W,1*FONT_H,"Test");

	ips114_show_string(2*FONT_W,3*FONT_H,"1.turn_out:");ips114_show_int(13*FONT_W,3*FONT_H,Turn_PID_param.output,4);
	ips114_show_string(2*FONT_W,4*FONT_H,"2.8-err:");ips114_show_int(13*FONT_W,4*FONT_H,err_sum,2);
	ips114_show_string(2*FONT_W,5*FONT_H,"3.err:");ips114_show_float(13*FONT_W,5*FONT_H,ccd_error,4,1);
	
//	ips114_show_string(2*FONT_W, 6*FONT_H, "Pin States:");
//	ips114_show_string(2*FONT_W, 7*FONT_H, err_bits_str);
	menu_select(0,2,2);

}

void Image_parameters(void)
{
	ips114_show_string(2*FONT_W,1*FONT_H,"1.l:");ips114_show_uint(9*FONT_W,1*FONT_H,ccd_left_index,3);
	ips114_show_string(2*FONT_W,2*FONT_H,"2.r:");ips114_show_uint(9*FONT_W,2*FONT_H,ccd_right_index,3);
	ips114_show_string(2*FONT_W,3*FONT_H,"3.err:");ips114_show_int(9*FONT_W ,3*FONT_H,ccd_error,2);
	ips114_show_string(2*FONT_W,4*FONT_H,"4.cbh:");ips114_show_float(9*FONT_W,4*FONT_H,ccd_cbh_thr,3,2);
	ips114_show_string(2*FONT_W,5*FONT_H,"5.ave:");ips114_show_float(9*FONT_W ,5*FONT_H,threshold_avg,3,2);
	ips114_show_string(2*FONT_W,6*FONT_H,"6.cet:");ips114_show_uint(9*FONT_W ,6*FONT_H,ccd_center,3);
	ips114_show_string(2*FONT_W,7*FONT_H,"7.len:");ips114_show_int(9*FONT_W ,7*FONT_H,ac_road,3);
	
	ips114_show_string(14*FONT_W,1*FONT_H,"8.cro:");ips114_show_uint(20*FONT_W ,1*FONT_H,Cross_flag,3);
	ips114_show_string(14*FONT_W,2*FONT_H,"9.sta:");ips114_show_uint(20*FONT_W ,2*FONT_H,Cross_state,3);
	ips114_show_string(14*FONT_W,3*FONT_H,"10.cot:");ips114_show_uint(21*FONT_W ,3*FONT_H,save_count,3);
	ips114_show_string(14*FONT_W,4*FONT_H,"11.zhi:");ips114_show_uint(21*FONT_W ,4*FONT_H,record,3);
	
	menu_select(0,4,2);
}



