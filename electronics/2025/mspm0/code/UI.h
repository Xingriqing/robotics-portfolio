#ifndef CODE_UI_H_
#define CODE_UI_H_

#include "zf_common_headfile.h"

#define FONT_H  (16)
#define FONT_W  (8)

extern uint8 start_flag;
extern uint8 menu_flag;
extern uint8 test_mode;
extern uint8 work_num ;					//任务数字
extern uint8 circle_num;				//圈数

void Screen_Display(void);
void menu_select(uint8 point_start,uint8 point_end,uint8 type);
float menu_debugging(void);
void menu(void);

void main_menu(void);
void start_menu(void);
void Confirm_start(void);
void Adjust_parameters(void);
void PID_menu(void);

void work1_menu(void);
void work2_menu(void);
void work3_menu(void);
void work4_menu(void);

void data_diaplay(void);
void Test_parameters(void);
void Image_parameters(void);

#endif /* CODE_UI_H_ */
