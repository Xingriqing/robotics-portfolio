#include "flash.h"

#define float_sector                1
#define int_sector                  1

float* const data_float[]={
                            &Turn_PID_param.kp,
                            &Turn_PID_param.kd,
							&aim_speed1,
							&aim_speed2,
                            NULL
                            };
uint32* const data_int[]={
                            NULL
                            };
void FLASH_Init(void)
{
    flash_erase_page(0, float_sector);
    flash_erase_page(0, int_sector);

    for(int i=0;data_float[i];++i)
        flash_union_buffer[i].float_type  = *data_float[i];
    //flash_union_buffer[8].float_type  = *data_float[i];
    flash_write_page_from_buffer(0, float_sector);


    for(int i=0;data_int[i];++i)
        flash_union_buffer[i].uint32_type  = *data_int[i];
    flash_write_page_from_buffer(0, int_sector);
}

void FLASH_read(void)
{
    flash_read_page_to_buffer(0,float_sector);
    for(int i=0;data_float[i];++i)
        *data_float[i]=flash_union_buffer[i].float_type;

    flash_read_page_to_buffer(0,int_sector);
    for(int i=0;data_int[i];++i)
        *data_int[i]=flash_union_buffer[i].uint32_type;
}

void FLASH_write(void)
{
    flash_erase_page(0, float_sector);
    flash_erase_page(0, int_sector);

    for(int i=0;data_float[i];++i)
        flash_union_buffer[i].float_type  = *data_float[i];
    flash_write_page_from_buffer(0, float_sector);

    for(int i=0;data_int[i];++i)
        flash_union_buffer[i].uint32_type  = *data_int[i];
    flash_write_page_from_buffer(0, int_sector);
}

