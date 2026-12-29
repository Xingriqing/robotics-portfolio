#include "motor.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_tim.h"

#define CN3_PWM_PIN         GPIO_Pin_6
#define CN5_PWM_PIN         GPIO_Pin_7
#define CN3_IN1_PIN         GPIO_Pin_4
#define CN3_IN2_PIN         GPIO_Pin_5
#define CN5_IN1_PIN         GPIO_Pin_6
#define CN5_IN2_PIN         GPIO_Pin_7

static uint8_t Motor_LimitMagnitude(int32_t value)
{
    if (value < 0)
    {
        value = -value;
    }
    if (value > 100)
    {
        value = 100;
    }
    return (uint8_t)value;
}

static void Motor_SetDirection(MotorChannel channel, int16_t signed_speed)
{
    uint16_t in1;
    uint16_t in2;
    int32_t electrical_speed;

    if (channel == MOTOR_LEFT_FRONT)
    {
        /* The physical left wheel is connected to CN5 / RF output. */
        in1 = CN5_IN1_PIN;
        in2 = CN5_IN2_PIN;
    }
    else
    {
        /* The physical right wheel is connected to CN3 / LF output. */
        in1 = CN3_IN1_PIN;
        in2 = CN3_IN2_PIN;
    }

    /*
     * CN3 and CN5 use the tested 1/6 motor-output ordering. Both installed
     * motors are opposite to the logical vehicle-forward direction. If the
     * relocated CN5 wheel proves reversed during the lifted-wheel test,
     * change only this channel's sign after confirming its connector order.
     */
    electrical_speed = -(int32_t)signed_speed;

    if (electrical_speed > 0)
    {
        GPIO_SetBits(GPIOB, in1);
        GPIO_ResetBits(GPIOB, in2);
    }
    else if (electrical_speed < 0)
    {
        GPIO_ResetBits(GPIOB, in1);
        GPIO_SetBits(GPIOB, in2);
    }
    else
    {
        GPIO_ResetBits(GPIOB, in1 | in2);
    }
}

void Motor_SafeStartup(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO |
                          RCC_APB2Periph_GPIOA |
                          RCC_APB2Periph_GPIOB,
                          ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);

    /*
     * The TB6612 STBY pins are tied high on this board, so reset-time GPIO
     * floating levels can otherwise create a short wheel impulse. Stop the
     * PWM timer first, preload every related output latch low, then make the
     * pins ordinary low outputs until Motor_Init() has prepared zero-duty PWM.
     */
    TIM_Cmd(TIM3, DISABLE);
    TIM_SetCompare1(TIM3, 0U);
    TIM_SetCompare2(TIM3, 0U);
    GPIO_ResetBits(GPIOA, CN3_PWM_PIN | CN5_PWM_PIN);
    GPIO_ResetBits(GPIOB,
                   CN3_IN1_PIN | CN3_IN2_PIN |
                   CN5_IN1_PIN | CN5_IN2_PIN);

    /*
     * PB4 defaults to JTAG. Keep SWD available while allowing PB4 to become
     * the right-wheel direction output.
     */
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin = CN3_PWM_PIN | CN5_PWM_PIN;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin = CN3_IN1_PIN | CN3_IN2_PIN |
                    CN5_IN1_PIN | CN5_IN2_PIN;
    GPIO_Init(GPIOB, &gpio);
}

void Motor_Init(void)
{
    GPIO_InitTypeDef gpio;
    TIM_TimeBaseInitTypeDef timer;
    TIM_OCInitTypeDef oc;

    Motor_SafeStartup();
    TIM_TimeBaseStructInit(&timer);
    timer.TIM_Prescaler = 71U;
    timer.TIM_Period = 99U;
    timer.TIM_CounterMode = TIM_CounterMode_Up;
    timer.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM3, &timer);

    TIM_OCStructInit(&oc);
    oc.TIM_OCMode = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_OCPolarity = TIM_OCPolarity_High;
    oc.TIM_Pulse = 0U;

    TIM_OC1Init(TIM3, &oc);
    TIM_OC1PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_OC2Init(TIM3, &oc);
    TIM_OC2PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM3, ENABLE);

    TIM_GenerateEvent(TIM3, TIM_EventSource_Update);

    /*
     * Only connect TIM3 to the physical PWM pins after both compare
     * registers and the preload registers contain zero duty.
     */
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin = CN3_PWM_PIN | CN5_PWM_PIN;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    TIM_Cmd(TIM3, ENABLE);
}

void Motor_Set(MotorChannel channel, int16_t signed_speed)
{
    uint8_t pwm = Motor_LimitMagnitude((int32_t)signed_speed);

    Motor_SetDirection(channel, signed_speed);

    if (channel == MOTOR_LEFT_FRONT)
    {
        TIM_SetCompare2(TIM3, pwm);
    }
    else
    {
        TIM_SetCompare1(TIM3, pwm);
    }
}

void Motor_SetPair(int16_t left_speed, int16_t right_speed)
{
    Motor_Set(MOTOR_LEFT_FRONT, left_speed);
    Motor_Set(MOTOR_RIGHT_FRONT, right_speed);
}

void Motor_Coast(MotorChannel channel)
{
    Motor_Set(channel, 0);
}

void Motor_Brake(MotorChannel channel)
{
    if (channel == MOTOR_LEFT_FRONT)
    {
        GPIO_SetBits(GPIOB, CN5_IN1_PIN | CN5_IN2_PIN);
        TIM_SetCompare2(TIM3, 100U);
    }
    else
    {
        GPIO_SetBits(GPIOB, CN3_IN1_PIN | CN3_IN2_PIN);
        TIM_SetCompare1(TIM3, 100U);
    }
}

void Motor_StopAll(void)
{
    Motor_Coast(MOTOR_LEFT_FRONT);
    Motor_Coast(MOTOR_RIGHT_FRONT);
}

void Motor_Test(MotorTestCommand command)
{
    int16_t speed = (int16_t)MOTOR_TEST_DEFAULT_SPEED;

    /*
     * Fixed-PWM test: this bypasses every line-following calculation.
     * If a wheel still stops here, inspect its connector, motor, driver
     * channel and power supply rather than the steering algorithm.
     */
    switch (command)
    {
        case MOTOR_TEST_LEFT_FORWARD:
            Motor_SetPair(speed, 0);
            break;

        case MOTOR_TEST_LEFT_REVERSE:
            Motor_SetPair(-speed, 0);
            break;

        case MOTOR_TEST_RIGHT_FORWARD:
            Motor_SetPair(0, speed);
            break;

        case MOTOR_TEST_RIGHT_REVERSE:
            Motor_SetPair(0, -speed);
            break;

        case MOTOR_TEST_BOTH_FORWARD:
            Motor_SetPair(speed, speed);
            break;

        case MOTOR_TEST_BOTH_REVERSE:
            Motor_SetPair(-speed, -speed);
            break;

        case MOTOR_TEST_STOP:
        default:
            Motor_StopAll();
            break;
    }
}

void control_car(int left, int right)
{
    Motor_SetPair((int16_t)left, (int16_t)right);
}

void MotorB_Init(void)
{
    Motor_Init();
}

void MotorB_SetSpeed(uint8_t speed)
{
    if (speed > 100U)
    {
        speed = 100U;
    }
    TIM_SetCompare2(TIM3, speed);
}

void MotorB_Forward(uint8_t speed)
{
    Motor_Set(MOTOR_LEFT_FRONT, (int16_t)speed);
}

void MotorB_Reverse(uint8_t speed)
{
    Motor_Set(MOTOR_LEFT_FRONT, -(int16_t)speed);
}

void MotorB_Stop(void)
{
    Motor_Coast(MOTOR_LEFT_FRONT);
}

void MotorB_Brake(void)
{
    Motor_Brake(MOTOR_LEFT_FRONT);
}

void MotorB_Disable(void)
{
    MotorB_Stop();
}

void MotorB_Enable(void)
{
    /* U4 STBY is tied high on the expansion board. */
}
