#ifndef __MOTOR_H
#define __MOTOR_H

#include "stm32f10x.h"

/*
 * Front two-wheel TB6612 mapping after installation direction calibration:
 *
 *   Physical right wheel: CN3 (the same motor output is also on U12)
 *     PA6 -> LF_PWM (TIM3_CH1)
 *     PB4 -> LF_IN1
 *     PB5 -> LF_IN2
 *
 *   Physical left wheel: CN5 (the same motor output is also on U14)
 *     PA7 -> RF_PWM (TIM3_CH2)
 *     PB6 -> RF_IN1
 *     PB7 -> RF_IN2
 *
 * U3 and U4 STBY are tied to VCC on the expansion board.
 * The selected ZDT UART header shares PA6/PB4/PB5 with CN3; stepper mode
 * holds those three pins static and controls the ZDT driver on PB10/PB11.
 * CN5 encoder A2/B2 is routed to PA0/PA1 (TIM5 encoder mode).
 *
 * CN5 direction uses PB6/PB7, so the line sensor must not use the default
 * I2C1 pins on PB6/PB7. The current track-sensor driver shares the OLED
 * software-I2C bus on PB8/PB9 instead.
 * Signed speed range: -100 .. 100. A positive speed always means that
 * the physical wheel drives the car forward; a negative speed means
 * reverse. The driver compensates for the installed motor polarity.
 */
typedef enum
{
    MOTOR_LEFT_FRONT = 0,
    MOTOR_RIGHT_FRONT
} MotorChannel;

typedef enum
{
    MOTOR_TEST_STOP = 0,
    MOTOR_TEST_LEFT_FORWARD,
    MOTOR_TEST_LEFT_REVERSE,
    MOTOR_TEST_RIGHT_FORWARD,
    MOTOR_TEST_RIGHT_REVERSE,
    MOTOR_TEST_BOTH_FORWARD,
    MOTOR_TEST_BOTH_REVERSE
} MotorTestCommand;

#define MOTOR_TEST_DEFAULT_SPEED  25U

#define MOTOR_LEFT_CN5   MOTOR_LEFT_FRONT
#define MOTOR_RIGHT_CN3  MOTOR_RIGHT_FRONT

/*
 * Call this before displays, sensors, delays, or other lengthy startup work.
 * It forces both TB6612 channels to a non-driving state without starting PWM.
 */
void Motor_SafeStartup(void);
void Motor_Init(void);
void Motor_Set(MotorChannel channel, int16_t signed_speed);
void Motor_SetPair(int16_t left_speed, int16_t right_speed);
void Motor_Coast(MotorChannel channel);
void Motor_Brake(MotorChannel channel);
void Motor_StopAll(void);
void Motor_Test(MotorTestCommand command);

/* Compatibility with the packaged project. */
void control_car(int left, int right);

/* Compatibility wrappers; they now operate the CN5 physical left wheel. */
void MotorB_Init(void);
void MotorB_SetSpeed(uint8_t speed);
void MotorB_Forward(uint8_t speed);
void MotorB_Reverse(uint8_t speed);
void MotorB_Stop(void);
void MotorB_Brake(void);
void MotorB_Disable(void);
void MotorB_Enable(void);

#endif
