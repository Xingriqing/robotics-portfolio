#ifndef __CCD_H
#define __CCD_H

#include "zf_common_headfile.h"

extern uint8 ccd_left_index ,ccd_right_index,ccd_center,Cross_flag,Cross_state,save_count;
extern int8 ccd_error,ac_road;
extern float ccd_cbh_thr,threshold_avg,ave_thr;
extern uint8 record;//记录直角次数

void cbh_ccd1_thr(uint8 channel);
void get_average(uint8 channel);
void Image_process(uint8 channel);
void Cross_Detect(uint8 mode);
void save();
void err_cal();


#endif 