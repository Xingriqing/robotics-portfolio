#ifndef __KEY_H
#define __KEY_H
#include "zf_common_headfile.h"

#define KEY_UP              (A30)
#define KEY_DOWN            (A31)
#define KEY_L               (B0)
#define KEY_R               (B1)
#define KEY_M               (B15)

void key_Init();
void get_key();
void key_test();

extern uint8 key_num;
extern uint8 key_use;
#endif
