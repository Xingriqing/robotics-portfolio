#ifndef __ADC_H_
#define __ADC_H_

#include "headfile.h"

extern int16 ADC_value[7];                 //储存电感采集值    7个电感
//extern uint8 Last_ADC_value[7];				//储存归一化后电感值
extern float Feedback_Value;				//读取差比和
extern float Fen_zi;
extern float Fen_mu;
extern float result;
extern float Target_Value;					// 理想差比和
extern float error;
extern uint8 flag_obstacle;

extern uint8 annulus_type;
extern uint8 benzene_ring_type;

#define Left_ADC_Pin      ADC_P13//13 17 16 14 06 05 01 00
#define Left_Shu_ADC_Pin      ADC_P17
#define Left_Xie_ADC_Pin      ADC_P16
#define Heng_ADC_Pin      ADC_P06
#define Right_Xie_ADC_Pin      ADC_P05
#define Right_Shu_ADC_Pin      ADC_P01
#define Right_ADC_Pin      ADC_P00

//出界判断
#define OUTSIDE                   15

//环岛检测电感阈值
#define IN_ANNULUS_H_LIMIT        900
//出环检测电感阈值
#define OUT_ANNULUS_S_LIMIT       150
//环岛积分距离
#define DISTANCE_ANNULUS_S        500
//环岛左打角积分
#define DISTANCE_ANNULUS_LZ       6000
//环岛右打角积分
#define DISTANCE_ANNULUS_RZ       9000
//环岛定时积分
#define DISTANCE_ANNULUS_T        1400

//苯环检测电感阈值
#define IN_benzene_ring_H_LIMIT        750
//出环检测电感阈值
#define OUT_benzene_ring_S_LIMIT       150
//苯环积分距离
#define DISTANCE_benzene_ring_S        150
//苯环左打角积分
#define DISTANCE_benzene_ring_LZ       4000
//苯环右打角积分
#define DISTANCE_benzene_ring_RZ       4000
//苯环定时积分
#define DISTANCE_benzene_ring_T        2000

//赛道类型判断
struct ROAD_TYPE 
{
	int8 straight;               //直道
	int8 bend;                   //弯道
	int8 cross;                  //十字
	int8 annulus;                //环岛
	int8 in_annulus_left;        //入左环岛
	int8 in_annulus_right;       //入右环道
	int8 on_annulus_left;        //在左环岛
	int8 on_annulus_right;       //在右环岛
	int8 out_annulus;            //出环岛
	int8 benzene_ring;                //苯环
	int8 in_benzene_ring_left;        //入左苯环
	int8 in_benzene_ring_right;       //入右环道
	int8 on_benzene_ring_left;        //在左苯环
	int8 on_benzene_ring_right;       //在右苯环
	int8 out_benzene_ring;            //出苯环
	int8 in_park;                //入库
};
extern struct ROAD_TYPE road_type;
extern uint32 buzz_timer;

//环道参数
extern uint16 annulus_s;           //环岛积分距离
extern uint16 annulus_s2;           //环岛积分距离2
extern uint16 annulus_z;           //环岛积分打角
extern uint16 annulus_t;

extern uint16 benzene_ring_s;           //苯环积分距离
extern uint16 benzene_ring_s2;           //苯环积分距离2
extern uint16 benzene_ring_z;           //苯环积分打角
extern uint16 benzene_ring_t;
extern uint16 Turn_t;		//打角计时

extern uint16 Bend_t_Flag;
extern uint16 Bend_t;
extern uint16 Bend_t_max;

void My_ADC_Init(void);
uint16 ADC_Mid(ADCN_enum adcn,ADCRES_enum ch);
uint16 ADC_Ave(ADCN_enum adcn,ADCRES_enum ch,uint8 N);
void ADC_GuiYi();
float Cha_bi_he(int16 data1, int16 data2,int16 x);
float Cha_bi_he_4(int16 data1, int16 data2,int16 data3, int16 data4,int16 a,int16 b,int16 c);
float Direction_error(void);
void ADC_Collect(void);
void Out_protect(void);
void Annulus_handle(void);
void Annulus_assist(void);
void benzene_ring_handle(void);
void benzene_ring_assist(void);
float Jiaquan_Cha_bi_he(float A, float B,float C,float D,float x);			//加权差比和算法
void Cross_Bend_handle(void);

#endif