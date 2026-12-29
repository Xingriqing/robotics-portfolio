#ifndef __LINE_FOLLOW_H
#define __LINE_FOLLOW_H

#include "stm32f10x.h"

/*
 * Call LineFollow_Update() once every 10 ms.
 * The six I2C probes are ordered from the car's left to its right.
 */
#define LINE_FOLLOW_UPDATE_MS                   10U

/*
 * Weighted position PID with automatic curve slowdown. Every tracking task
 * rejects one-frame position spikes, filters the six-probe position and the
 * D term, then limits the correction change per 10 ms update. A small centre
 * deadband removes left/right chatter when the line alternates between the
 * two middle probes. Curve-entry shaping keeps both wheels moving forward
 * while steering builds, and prevents the outer wheel from accelerating
 * above straight-line speed. TASK 2 may reverse the inner wheel only after
 * a sustained curve is confirmed; the other tasks let it coast instead.
 *
 * Only KP/KI/KD are menu-tunable. TASK 2/4/5/6 each owns an independent
 * PID profile in CarConfig.
 */
#define LINE_FOLLOW_MIN_CURVE_SPEED             16
#define LINE_FOLLOW_CURVE_SLOWDOWN               5.0f
#define LINE_FOLLOW_MIN_SPEED                  (-40)
#define LINE_FOLLOW_MAX_SPEED                   60
#define LINE_FOLLOW_SENSOR_MEDIAN_SAMPLES        3U
#define LINE_FOLLOW_ERROR_NEW_WEIGHT             0.45f
#define LINE_FOLLOW_CENTER_DEADBAND               0.12f
#define LINE_FOLLOW_DERIVATIVE_NEW_WEIGHT        0.30f
#define LINE_FOLLOW_CORRECTION_SLEW_PER_UPDATE    4.0f
#define LINE_FOLLOW_CORRECTION_RETURN_SLEW         5.0f
#define LINE_FOLLOW_CURVE_ENTRY_CORRECTION_SLEW    2.0f
#define LINE_FOLLOW_CURVE_ENTRY_ERROR              0.75f
#define LINE_FOLLOW_CURVE_ENTRY_CONFIRM_SAMPLES       8U
#define LINE_FOLLOW_CURVE_ENTRY_MIN_INNER_SPEED     4.0f
#define LINE_FOLLOW_MOTOR_COMMAND_RISE_PER_UPDATE      4
#define LINE_FOLLOW_MOTOR_COMMAND_FALL_PER_UPDATE      6
#define LINE_FOLLOW_INTEGRAL_LIMIT              12.0f
#define LINE_FOLLOW_CORRECTION_LIMIT            55.0f

/*
 * Vehicle longitudinal-acceleration estimator used by the ball controller.
 * The drivetrain uses 65 mm wheels and 1320 quadrature counts per complete
 * wheel revolution. Wheel speed is sampled at 20 ms; its derivative is
 * filtered before it is sent to the Orange Pi.
 *
 * The chassis is driven by signed PWM instead of wheel-speed PI. The initial
 * PWM-to-speed conversion is refined slowly from encoder measurements after
 * the launch ramp has completed.
 */
#define LINE_FOLLOW_WHEEL_DIAMETER_MM             65.0f
#define LINE_FOLLOW_ENCODER_COUNTS_PER_REV       1320.0f
#define LINE_FOLLOW_SPEED_SAMPLE_MS                  20U
#define LINE_FOLLOW_ACCELERATION_FILTER_DIVISOR       4L
#define LINE_FOLLOW_COMMAND_MM_S_PER_UNIT_INITIAL    13.5f
#define LINE_FOLLOW_COMMAND_MM_S_PER_UNIT_MIN         5.0f
#define LINE_FOLLOW_COMMAND_MM_S_PER_UNIT_MAX        25.0f
#define LINE_FOLLOW_COMMAND_SCALE_NEW_WEIGHT          0.02f
#define LINE_FOLLOW_ACCELERATION_RAW_LIMIT_MM_S2    3000L
#define LINE_FOLLOW_ACCELERATION_COAST_UPDATES         50U

/*
 * TASK 4/5/6 use the same rounded-trapezoidal soft start after KEY1. The
 * complete left/right command is ramped, including line PID and gyro
 * correction, so neither wheel can bypass the ramp with a first-cycle turn.
 * TASK 2 enters its normal line-following command immediately.
 * Increase START MS in GLOBAL SET for a gentler launch; decrease it to
 * save task time.
 * Manual stop and fault paths deliberately bypass this launch ramp.
 */

/*
 * TASK 2/4/5/6 add JY901S Z-axis angular-rate damping on straights.
 * The shared signed menu parameter "GYRO K" selects both strength and
 * direction. Positive is correct for a normally mounted, Z-axis-up JY901S;
 * use a negative value if the physical module reports the opposite yaw sign.
 */
#define LINE_FOLLOW_GYRO_FILTER_NEW_WEIGHT        0.50f
#define LINE_FOLLOW_GYRO_BIAS_NEW_WEIGHT          0.10f
#define LINE_FOLLOW_GYRO_BIAS_MIN_SAMPLES            5U
#define LINE_FOLLOW_GYRO_BIAS_SAMPLE_LIMIT          100U
#define LINE_FOLLOW_GYRO_STALE_UPDATE_LIMIT          25U
#define LINE_FOLLOW_GYRO_RATE_DEADBAND_DPS          0.8f
#define LINE_FOLLOW_GYRO_FULL_DAMPING_ERROR         0.75f
#define LINE_FOLLOW_GYRO_DISABLE_DAMPING_ERROR      1.75f

/*
 * TASK 2 lap finish-line detector: after leaving the start bar and the minimum
 * lap time, at least three black probes must be present for three consecutive
 * samples, then TASK 2 brakes at A. TASK 4/5/6 do not run endpoint detection;
 * they remain in TRACKING until KEY2 is pressed.
 */
#define LINE_FOLLOW_FINISH_MIN_LAP_MS          2000UL
#define LINE_FOLLOW_FINISH_MIN_ACTIVE             3U
#define LINE_FOLLOW_FINISH_CONFIRM_SAMPLES         2U

/*
 * Tolerate brief motor-start interference, but brake after about 100 ms
 * of consecutive failed I2C frames.
 */
#define LINE_FOLLOW_SENSOR_ERROR_LIMIT            10U
#define LINE_FOLLOW_SENSOR_RECOVERY_SAMPLES         3U
#define LINE_FOLLOW_SENSOR_START_RETRIES            5U
#define LINE_FOLLOW_SENSOR_RUNTIME_RETRIES          2U
#define LINE_FOLLOW_SENSOR_RETRY_DELAY_MS            2U

typedef enum
{
    LINE_FOLLOW_STOPPED = 0,
    LINE_FOLLOW_TRACKING,
    LINE_FOLLOW_SENSOR_ERROR,
    LINE_FOLLOW_CONFIG_ERROR,
    LINE_FOLLOW_FINISHED
} LineFollowState;

void LineFollow_Init(void);
void LineFollow_Start(void);
/* Manual route measurement: normal tracking, but no automatic finish/stop. */
void LineFollow_StartEncoderTest(void);
/* Capture the last encoder delta and brake immediately. */
void LineFollow_StopEncoderTest(void);
void LineFollow_Stop(void);
void LineFollow_Update(void);

LineFollowState LineFollow_GetState(void);
uint8_t LineFollow_GetActiveSensors(void);
uint8_t LineFollow_GetDisplaySensors(void);
float LineFollow_GetError(void);
int16_t LineFollow_GetLeftCommand(void);
int16_t LineFollow_GetRightCommand(void);
uint32_t LineFollow_GetElapsedMs(void);
uint32_t LineFollow_GetEncoderCounts(void);
uint32_t LineFollow_GetLeftEncoderCounts(void);
uint32_t LineFollow_GetRightEncoderCounts(void);
/* Planned/wheel longitudinal acceleration for the 0x32 telemetry frame. */
int16_t LineFollow_GetVehicleAccelerationMg(void);
uint8_t LineFollow_AccelerationUsesPlan(void);
uint8_t LineFollow_AccelerationHasWheelSample(void);

#endif
