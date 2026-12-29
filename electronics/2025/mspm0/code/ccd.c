#include "ccd.h"

float ccd_cbh_thr = 0;
float cbh_thr = 0.35;
float ave_thr = 0.16;

void cbh_ccd1_thr(uint8 channel)
{
    uint8_t ccd1_max = 0;
    uint8_t ccd1_min = 255;
    
    // 找出数组中的最大值和最小值（跳过前5个和后6个数据点）
    for(int i = 5; i < 122; i++)
    {
        if(ccd1_max < 255 - tsl1401_data[channel][i])
        {
            ccd1_max = 255 - tsl1401_data[channel][i];
        }
        if(ccd1_min > 255 - tsl1401_data[channel][i])
        {
            ccd1_min = 255 - tsl1401_data[channel][i];
        }
    }
    // 计算阈值（使用反转后的数据）
    ccd_cbh_thr = ((abs(ccd1_max - ccd1_min) * 100) / (ccd1_max + ccd1_min + 1)) * cbh_thr;
}

float threshold_avg = 0;

void get_average(uint8 channel)
{
    uint8 i = 0;
    uint32_t sum = 0;
    int16 image_sum = 0;

    for (i = 0; i < 128; i++)
    {
        sum += (255 - tsl1401_data[channel][i]);  // 反转数据后累加
    }
    threshold_avg = sum / 128;
}

int8 ccd_error = 0;
uint8 ccd_error_last = 0;
uint8 ccd_center = 64;
uint8 ccd_mid = 64;
uint8 ccd_center_last = 64;
uint8 ccd_left_index, ccd_right_index, ccd_left_index_last, ccd_right_index_last = 0;

// 修改边界定义
uint8 right_bound = 123;
uint8 left_bound = 4;

uint8 right_start = 20;
uint8 left_start = 108;
uint8 right_end = 113;
uint8 left_end = 14;

int8 ac_road = 0;
float cbh = 0;

void Image_process(uint8 channel)
{
	cbh_ccd1_thr(channel);
    get_average(channel);
    
    ccd_center_last = ccd_center;
    
    // 调整边界限制< 
//    if (right_start < left_bound) { right_start = left_bound; }
//    if (right_end > right_bound) { right_end = right_bound; }
//    if (left_start > right_bound) { left_start = right_bound; }
//    if (left_end < left_bound) { left_end = left_bound; }
	
    // 修改左边检测
    for(int i = left_start; i > left_end; i--)
    {
        uint8_t end = (i - 3 <= left_bound) ? left_bound : i - 3;
        cbh = ((255 - tsl1401_data[channel][i]) - (255 - (tsl1401_data[channel][end]))) * 100 / ((255 - tsl1401_data[channel][i]) + (255 - (tsl1401_data[channel][end])) + 1);
        if ((cbh > ccd_cbh_thr) || (((255 - tsl1401_data[channel][i]) - (255 - (tsl1401_data[channel][end]))) > threshold_avg * ave_thr))
        {
            ccd_left_index_last = ccd_left_index;
            ccd_left_index = end;
            break;
        }
        else if (end == left_end)
        {
            ccd_left_index_last = ccd_left_index;
            ccd_left_index = end;
            break;
        }
    }

    // 修改右边检测
    for (int i = right_start; i < right_end; i++)
    {
        uint8_t end = (i + 3 >= right_bound) ? right_bound : i + 3;
        cbh = ((255 - tsl1401_data[channel][i]) - (255 - (tsl1401_data[channel][end]))) * 100 / ((255 - tsl1401_data[channel][i]) + (255 - (tsl1401_data[channel][end])) + 1);
        if ((cbh > ccd_cbh_thr) || (((255 - tsl1401_data[channel][i]) - (255 - (tsl1401_data[channel][end]))) > threshold_avg * ave_thr))
        {
            ccd_right_index_last = ccd_right_index;
            ccd_right_index = end;
            break;
        } 
        else if (end == right_end)
        {
            ccd_right_index_last = ccd_right_index;
            ccd_right_index = end;
            break;
        }
    }    
//	left_start = ccd_center_last -10;
//	right_start = ccd_center_last + 10;
	ac_road = ccd_right_index - ccd_left_index;
	ccd_center = (int)((ccd_left_index + ccd_right_index) / 2);
	Cross_Detect(1);
	err_cal();
}

uint8 Cross_flag = 0;
uint8 Last_Cross_flag = 0;
uint8 Cross_state = 0;
uint8 Cross_decte = 0;
uint8 Cross_count = 0;
uint8 save_count = 0;
uint8 save_flage = 0;
uint8 record = 0;//记录直角次数
void Cross_Detect(uint8 mode)
{
	Last_Cross_flag = Cross_flag;
	if(ac_road > 50 && ccd_left_index <= 20 && mode == 1)//左拐角
	{
		Cross_decte ++;
		if(Cross_decte >= 2)
		{
			Cross_flag = 1;
			Cross_state = 1;
		}
	}
	else if(ac_road > 50 && ccd_right_index >= 105 && mode == 2)//右拐角
	{
		Cross_decte ++;
		if(Cross_decte >=2)
		{
			Cross_flag = 1;
			Cross_state = 2;
		}
	}
	else if((-15 <= (ccd_center - ccd_mid) && (ccd_center - ccd_mid) <= 15) && Cross_flag == 1)
	{
		save_count++;
		if(save_count >= 66)
		{
			Cross_state = 0;
			Cross_flag = 0;
			Cross_decte = 0;
			save_count = 0;
			if(Last_Cross_flag == 1 && Cross_flag == 0)
			{
				record++;
			}
		}
	}
	else
	{
		save_count = 0;
	}
}

void save()
{
	if (save_flage == 1 && save_count < 20)
	{
		ccd_center = ccd_mid;
		save_count +=1;
	}
	else 
	{
		save_count =0;
		save_flage = 0;
	}
}

void err_cal()
{
	ccd_error = ccd_center - ccd_mid;
	if(ccd_error > 50)
	{
		ccd_error = 50;
	}
	else if(ccd_error < -50)
	{
		ccd_error = -50;
	}
	if(Cross_flag == 1 && Cross_state == 1)
		ccd_error = -50;
}