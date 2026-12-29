#ifndef __GET_ERR_H
#define __GET_ERR_H

#include "zf_common_headfile.h"

extern int8_t err_sum;
extern char err_bits_str[9];;
void init_err_pins();
int huidu_get_err();


#endif