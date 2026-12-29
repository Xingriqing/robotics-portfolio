#include "get_err.h"

int8_t ERR_WEIGHT[] = {-8,-6,-4,-1,1,4,6,8};
const uint8_t ERR_PINS[] = {
    A26,  
    A27,
    A24,
    A25,
    A17,
    A16,
    B18,
    B17	
};
char err_bits_str[9] = {0}; // 8位 
void init_err_pins()
{
    for (int i = 0; i < 8; i++)
	{
		gpio_init(ERR_PINS[i],   GPI, GPIO_HIGH,  GPI_PULL_UP);
   }
}
int8_t err_sum = 0;
int huidu_get_err() 
{
    err_sum = 0;  // 重置累加器
    for (int i = 0; i < 8; i++) 
	 {
        // 读取引脚电平并乘以权重
        int8_t level = gpio_get_level(ERR_PINS[i]);
        err_sum += ERR_WEIGHT[i] * level;
		err_bits_str[i] = level ? '1' : '0';
    }
	err_bits_str[8] = '\0';
	return err_sum;
}