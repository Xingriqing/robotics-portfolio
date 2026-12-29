#ifndef __STEPPER_MOTOR_H
#define __STEPPER_MOTOR_H

#include "stm32f10x.h"

/*
 * ZDT X42S running the Emm_V5 firmware, connected through USART3:
 *
 *   pin 1  +12V
 *   pin 2  GND
 *   pin 3  3.3V (COM)
 *   pin 4  L_IN1 -> PB4  (shared with the right-wheel direction channel)
 *   pin 5  L_PWM -> PA6  (shared with the right-wheel PWM channel)
 *   pin 6  L_IN2 -> PB5  (shared with the right-wheel direction channel)
 *   pin 7  USART3_TX -> PB10
 *   pin 8  USART3_RX -> PB11
 *
 * Every ball-control task drives the stepper only through USART3. The UART
 * driver deliberately never reconfigures PB4/PB5/PA6, allowing TASK 4/5/6
 * to run both wheel motors and the stepper at the same time.
 *
 * Required EMM V5 settings:
 *   P_Serial = UART_FUN
 *   P_Pul    = PUL_OFF
 *   UartBaud = 115200
 *   ID_Addr  = 1
 *   Checksum = 0x6B
 *   Response = Receive (recommended, so the OLED can show replies)
 *   En       = Hold (required while the car wheel channel is active)
 *
 * Pin 4/5/6 share the CN3/right-wheel control channel. P_Pul=PUL_OFF and
 * En=Hold make the EMM ignore those changing wheel signals; USART3 enable,
 * velocity, native-position and stop commands remain authoritative. Do not
 * use PUL_ON or an external active-high/low En mode while the car is driving.
 *   Microstep = 16 (3200 input pulses per motor revolution)
 */
#define ZDT_STEPPER_ADDRESS          1U
#define ZDT_STEPPER_BAUD_RATE        115200UL
/* 0 disables the driver's speed ramp for the lowest command latency. */
#define ZDT_STEPPER_ACCELERATION      0U
#define ZDT_STEPPER_CHECKSUM         0x6BU

#define STEPPER_DIR_FORWARD          1U
#define STEPPER_DIR_REVERSE          0U

#define STEPPER_RESPONSE_OK          0x02U
#define STEPPER_RESPONSE_BLOCKED     0xE2U
#define STEPPER_RESPONSE_ERROR       0xEEU

/* EMM V5 CPOS uses 65536 position units for one motor revolution. */
#define STEPPER_POSITION_UNITS_PER_REVOLUTION 65536L
/* Vendor position command uses input pulses, not CPOS encoder units. */
#define STEPPER_INPUT_PULSES_PER_REVOLUTION     3200L

/*
 * Calibrated with the mechanism horizontal before driver power-up:
 * upward motion decreases CPOS and downward motion increases CPOS.
 * A guard is applied before the measured mechanical limits so UART query
 * and immediate-stop latency cannot carry the mechanism past +/-45000.
 */
#define STEPPER_POSITION_UPPER_LIMIT       (-45000L)
#define STEPPER_POSITION_LOWER_LIMIT         45000L
#define STEPPER_POSITION_BRAKE_MARGIN         1000L

#define STEPPER_LIMIT_NONE                      0U
#define STEPPER_LIMIT_UPPER                     1U
#define STEPPER_LIMIT_LOWER                     2U
#define STEPPER_LIMIT_POSITION_UNKNOWN          3U

void Stepper_Init(void);
uint8_t Stepper_StartContinuous(uint8_t direction,
                                uint16_t speed_rpm);
/* Native EMM 0xFD absolute-position mode; converts CPOS to input pulses. */
uint8_t Stepper_MoveAbsoluteCpos(int32_t target_cpos,
                                 uint16_t speed_rpm);
void Stepper_Stop(void);
void Stepper_Shutdown(void);
uint8_t Stepper_IsRunning(void);
uint32_t Stepper_GetResponseCount(void);
void Stepper_ClearResponseCount(void);
uint8_t Stepper_GetLastResponseStatus(void);
void Stepper_RequestPosition(void);
uint8_t Stepper_GetPosition(int32_t *position,
                            uint32_t *sample_count);
/* Call every 1 ms while the stepper is owned; returns 1 after a limit stop. */
uint8_t Stepper_Service(void);
uint8_t Stepper_GetLimitState(void);

#endif
