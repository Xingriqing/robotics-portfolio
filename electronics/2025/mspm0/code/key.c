#include "key.h"
uint8 key_num=0;
uint8 key_use=0;
void key_Init()
{
    gpio_init(KEY_UP,   GPI, GPIO_HIGH,  GPI_PULL_UP);    // 初始化 KEY_UP 输入 默认高电平 上拉输入
    gpio_init(KEY_DOWN, GPI, GPIO_HIGH,  GPI_PULL_UP);    // 初始化 KEY_DOWN 输入 默认高电平 上拉输入
    gpio_init(KEY_L,    GPI, GPIO_HIGH,  GPI_PULL_UP);    // 初始化 KEY_L 输入 默认高电平 上拉输入
    gpio_init(KEY_R,    GPI, GPIO_HIGH,  GPI_PULL_UP);    // 初始化 KEY_R 输入 默认高电平 上拉输入
    gpio_init(KEY_M,    GPI, GPIO_HIGH,  GPI_PULL_UP);    // 初始化 KEY_M 输入 默认高电平 上拉输入

}

void get_key()
{
	key_num=0;
	key_use=0;
	if(gpio_get_level(KEY_UP)==0)  { key_num=5;while(!gpio_get_level(KEY_UP)); 
			key_use=1;}//
	if(gpio_get_level(KEY_DOWN)==0){ key_num=6;while(!gpio_get_level(KEY_DOWN));
			key_use=1;}//
	if(gpio_get_level(KEY_L)==0)   { key_num=7;while(!gpio_get_level(KEY_L));
			key_use=1;}//
	if(gpio_get_level(KEY_R)==0)   { key_num=8;while(!gpio_get_level(KEY_R));
			key_use=1;}//
	if(gpio_get_level(KEY_M)==0)   { key_num=9;while(!gpio_get_level(KEY_M));
			key_use=1;}//

}

void key_test()
{
    while(1)
    {
        get_key();
        ips114_show_string(0,0,"KEY_tast");
        switch(key_num)
        {
            case 5:{ips114_show_string(0,16*1,"KEY_UP  ");break;}
            case 6:{ips114_show_string(0,16*1,"KEY_DOWM");break;}
            case 7:{ips114_show_string(0,16*1,"KEY_L   ");break;}
            case 8:{ips114_show_string(0,16*1,"KEY_R   ");break;}
            case 9:{ips114_show_string(0,16*1,"KEY_M   ");break;}
       }

       ips114_show_uint(0,16*3,key_use,5);

    }
}