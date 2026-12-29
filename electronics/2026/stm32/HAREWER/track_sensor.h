#ifndef __TRACK_SENSOR_H
#define __TRACK_SENSOR_H

#include "stm32f10x.h"

#define TRACK_SENSOR_COUNT              6U
#define TRACK_SENSOR_VALID_MASK         ((uint8_t)0x3FU)

/*
 * AiBlock LineFollower_6CH I2C protocol from the supplied example.
 *
 * CN5 motor direction occupies the STM32F1 default I2C1 pins PB6/PB7.
 * Connect the line-follower SCL/SDA to PB8/PB9 instead; the sensor shares
 * the OLED's software-I2C bus. Their 7-bit addresses (0x5C and 0x3C/0x3D)
 * do not conflict.
 */
#define TRACK_SENSOR_I2C_ADDRESS        0x5CU
#define TRACK_SENSOR_STATE_REGISTER     0x05U

/*
 * Actual on-car OLED test shows that the module state bit is 1 when its
 * probe detects the black line. Keep that polarity so the controller and
 * the OLED B: field consistently use 1 = black/active.
 */
#define TRACK_SENSOR_TARGET_IS_ONE      1U

/*
 * On-car probe order matches the module state bits:
 * bit 0 = physical left/S1, bit 5 = physical right/S6.
 * The OLED prints bit 0 first, so S1..S6 appears left to right.
 */
typedef enum
{
    TRACK_SCENARIO_STRAIGHT = 0,
    TRACK_SCENARIO_LEFT,
    TRACK_SCENARIO_RIGHT,
    TRACK_SCENARIO_CROSS,
    TRACK_SCENARIO_LOST
} TrackSensorScenario;

void TrackSensor_Init(void);
uint8_t TrackSensor_ReadRaw(void);
uint8_t TrackSensor_RawToActive(uint8_t raw);
uint8_t TrackSensor_ReadActive(void);
uint8_t TrackSensor_CommunicationOK(void);
uint8_t TrackSensor_IsActive(uint8_t active_data, uint8_t sensor_index);
uint8_t TrackSensor_ActiveCount(uint8_t active_data);
float TrackSensor_GetError(uint8_t active_data);
TrackSensorScenario TrackSensor_GetScenario(uint8_t active_data);

/* Compatibility aliases for the packaged project. */
typedef TrackSensorScenario TraceScenario;
#define TRACE_STRAIGHT     TRACK_SCENARIO_STRAIGHT
#define TRACE_CURVE_LEFT   TRACK_SCENARIO_LEFT
#define TRACE_CURVE_RIGHT  TRACK_SCENARIO_RIGHT
#define TRACE_CROSS        TRACK_SCENARIO_CROSS
#define TRACE_LOST         TRACK_SCENARIO_LOST

void Trace_Init(void);
uint8_t Trace_Get(void);
float Trace_GetError(uint8_t sensor_data);
TraceScenario Trace_GetScenario(uint8_t sensor_data);

#endif
