#include "encoder.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_tim.h"

volatile int32_t encoder1_count = 0;
volatile int32_t encoder2_count = 0;

static void Encoder_ConfigureTimer(TIM_TypeDef *timer)
{
    TIM_TimeBaseInitTypeDef base;
    TIM_ICInitTypeDef ic;

    TIM_TimeBaseStructInit(&base);
    base.TIM_Period = 0xFFFFU;
    base.TIM_Prescaler = 0U;
    base.TIM_CounterMode = TIM_CounterMode_Up;
    base.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(timer, &base);

    TIM_EncoderInterfaceConfig(timer,
                               TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising,
                               TIM_ICPolarity_Rising);

    TIM_ICStructInit(&ic);
    ic.TIM_ICFilter = 10U;
    ic.TIM_Channel = TIM_Channel_1;
    TIM_ICInit(timer, &ic);
    ic.TIM_Channel = TIM_Channel_2;
    TIM_ICInit(timer, &ic);

    TIM_SetCounter(timer, 0U);
    TIM_Cmd(timer, ENABLE);
}

void Encoder_Left_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM5, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    gpio.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1;
    GPIO_Init(GPIOA, &gpio);

    Encoder_ConfigureTimer(TIM5);
}

void Encoder_Right_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO |
                          RCC_APB2Periph_GPIOA |
                          RCC_APB2Periph_GPIOB,
                          ENABLE);

    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);
    GPIO_PinRemapConfig(GPIO_PartialRemap1_TIM2, ENABLE);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    gpio.GPIO_Pin = GPIO_Pin_15;
    GPIO_Init(GPIOA, &gpio);
    gpio.GPIO_Pin = GPIO_Pin_3;
    GPIO_Init(GPIOB, &gpio);

    Encoder_ConfigureTimer(TIM2);
}

void Encoder_Init(void)
{
    Encoder_Left_Init();
    Encoder_Right_Init();
    encoder1_count = 0;
    encoder2_count = 0;
}

int16_t Encoder_Left_Get(void)
{
    int16_t value = (int16_t)TIM_GetCounter(TIM5);
    TIM_SetCounter(TIM5, 0U);
    encoder1_count += value;
    return value;
}

int16_t Encoder_Right_Get(void)
{
    int16_t value = (int16_t)TIM_GetCounter(TIM2);
    TIM_SetCounter(TIM2, 0U);
    encoder2_count += value;
    return value;
}

void Encoders_Init(void)
{
    Encoder_Init();
}

void Read_Encoders(int *left_val, int *right_val)
{
    int16_t left = Encoder_Left_Get();
    int16_t right = Encoder_Right_Get();

    if (left_val != 0)
    {
        *left_val = (int)left;
    }
    if (right_val != 0)
    {
        *right_val = (int)right;
    }
}
