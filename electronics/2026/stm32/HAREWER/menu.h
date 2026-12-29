#ifndef __MENU_H
#define __MENU_H

#include "stm32f10x.h"

/*
 * Dashboard: hold KEY4 alone for one second while not tracking to enter.
 * Task/parameter lists: KEY1 up, KEY2 down, KEY3 exit/back, KEY4 select.
 * Parameter edit: KEY1 increase, KEY2 decrease, KEY3 cancel, KEY4 accept.
 * GLOBAL SET: KEY1/KEY2 adjust the shared START MS in 500 ms steps;
 * SAVE ALL PARAM persists it together with every task profile.
 * Gyro data: KEY4 cycles angle/rate/damping-test/setting pages. On the
 * damping test page, keep the wheels lifted and the chassis still until
 * READY, then KEY1 arms and KEY2 stops. On setting, KEY1/KEY2 adjust the
 * global damping gain. KEY3 returns from every gyro page.
 * ROS UART data: KEY4 cycles link/counter, error, and last-frame pages;
 * KEY3 returns. ROS means a valid UART4 protocol frame arrived recently.
 * Motor test: KEY4 selects left/right/both, hold KEY1 forward or KEY2
 * reverse, release to stop, KEY3 stops and returns.
 * Stepper test uses native absolute-position control: KEY1 targets CPOS
 * +30000, KEY2 targets -30000 and KEY4 targets zero, all at 80 RPM. Pressing
 * KEY1+KEY2 stops immediately. The OLED shows target/actual CPOS plus
 * MOVE/HOLD and UPLIM/DNLIM/NOPOS safety state. KEY3 stops and returns.
 * USART3 on PB10/PB11 controls the ZDT driver. KEY3 immediately stops,
 * restores the temporarily held CN3 motor pins, and returns.
 * Encoder route measurement: KEY1 clears both encoders and starts normal
 * line tracking without automatic finish/deceleration. KEY2 captures the
 * final delta, brakes, and freezes LEFT/RIGHT/AVG. KEY3 stops and returns.
 */
void Menu_Init(void);
void Menu_Update(uint8_t key_state, uint8_t newly_pressed);
uint8_t Menu_IsActive(void);
uint8_t Menu_NeedsFastPolling(void);
/* Returns each confirmed task once; TASK6 target uses signed 0.1 cm units. */
uint8_t Menu_TakeTaskSelection(uint8_t *task_number,
                               int16_t *target_tenths_cm);

#endif
