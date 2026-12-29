#include "line_follow.h"
#include "car_config.h"
#include "delay.h"
#include "encoder.h"
#include "jy901s.h"
#include "motor.h"
#include "track_sensor.h"

#define DWT_CYCLE_COUNTER        (*(volatile uint32_t *)0xE0001004UL)
#define DWT_CYCLES_PER_MS         72000UL

static LineFollowState line_state = LINE_FOLLOW_STOPPED;
static uint8_t line_active_sensors = 0U;
static uint8_t line_display_sensors = 0U;
static float line_error = 0.0f;
static float line_error_filtered = 0.0f;
static float line_previous_error = 0.0f;
static float line_last_valid_measured_error = 0.0f;
static float line_measured_error_history[
    LINE_FOLLOW_SENSOR_MEDIAN_SAMPLES];
static uint8_t line_measured_error_history_index = 0U;
static float line_derivative_filtered = 0.0f;
static float line_correction_output = 0.0f;
static float line_integral = 0.0f;
static int8_t line_curve_entry_direction = 0;
static uint8_t line_curve_entry_count = 0U;
static int16_t line_left_command = 0;
static int16_t line_right_command = 0;
static uint32_t line_time_last_cycles = 0U;
static uint32_t line_time_remainder_cycles = 0U;
static uint32_t line_elapsed_ms = 0U;
static uint32_t line_left_encoder_counts = 0U;
static uint32_t line_right_encoder_counts = 0U;
static uint8_t line_timer_running = 0U;
static uint8_t line_sensor_error_count = 0U;
static uint8_t line_sensor_recovery_count = 0U;
static uint8_t line_finish_armed = 0U;
static uint8_t line_finish_confirm_count = 0U;
static uint8_t line_encoder_test_mode = 0U;
static uint8_t line_soft_start_complete = 0U;
static float line_gyro_bias_dps = 0.0f;
static float line_gyro_rate_filtered_dps = 0.0f;
static uint32_t line_gyro_last_frame_count = 0U;
static uint16_t line_gyro_stale_updates =
    LINE_FOLLOW_GYRO_STALE_UPDATE_LIMIT;
static uint16_t line_gyro_bias_samples = 0U;
static int32_t line_speed_sample_left_counts = 0L;
static int32_t line_speed_sample_right_counts = 0L;
static uint16_t line_speed_sample_elapsed_ms = 0U;
static int32_t line_vehicle_speed_mm_s = 0L;
static int32_t line_previous_vehicle_speed_mm_s = 0L;
static int32_t line_vehicle_acceleration_mm_s2 = 0L;
static int32_t line_planned_acceleration_mm_s2 = 0L;
static float line_command_mm_s_per_unit =
    LINE_FOLLOW_COMMAND_MM_S_PER_UNIT_INITIAL;
static uint8_t line_vehicle_speed_sample_valid = 0U;
static uint8_t line_planned_acceleration_active = 0U;
static uint8_t line_acceleration_coast_updates = 0U;

/*
 * With six probes the desired centre is halfway between probe 3 and 4.
 *
 *   S1     S2     S3    S4     S5     S6
 *  -2.50  -1.25  -0.40 +0.40  +1.25  +2.50
 *
 * On this car, B:100000 means the leftmost probe sees black, so the car is
 * to the right of the track and must correct left (negative correction).
 * A positive value still commands a right correction.
 *
 * The centre weights deliberately change more gently than equal geometric
 * spacing. A narrow line can jump directly from S3 to S2 (or S4 to S5)
 * without producing an intermediate two-probe frame; the softer inner step
 * prevents that digital transition from becoming a large steering kick.
 */
static const int16_t line_correction_weights_x100[TRACK_SENSOR_COUNT] =
{
    -250, -125, -40, 40, 125, 250
};

static int16_t LineFollow_Clamp(int32_t value)
{
    if (value < LINE_FOLLOW_MIN_SPEED)
    {
        return LINE_FOLLOW_MIN_SPEED;
    }
    if (value > LINE_FOLLOW_MAX_SPEED)
    {
        return LINE_FOLLOW_MAX_SPEED;
    }
    return (int16_t)value;
}

static float LineFollow_ClampFloat(float value, float minimum, float maximum)
{
    if (value < minimum)
    {
        return minimum;
    }
    if (value > maximum)
    {
        return maximum;
    }
    return value;
}

static int32_t LineFollow_RoundFloat(float value)
{
    return (value >= 0.0f) ?
           (int32_t)(value + 0.5f) :
           (int32_t)(value - 0.5f);
}

static int32_t LineFollow_ClampAcceleration(int32_t value)
{
    if (value > LINE_FOLLOW_ACCELERATION_RAW_LIMIT_MM_S2)
    {
        return LINE_FOLLOW_ACCELERATION_RAW_LIMIT_MM_S2;
    }
    if (value < -LINE_FOLLOW_ACCELERATION_RAW_LIMIT_MM_S2)
    {
        return -LINE_FOLLOW_ACCELERATION_RAW_LIMIT_MM_S2;
    }
    return value;
}

static void LineFollow_ResetAccelerationEstimator(void)
{
    line_speed_sample_left_counts = 0L;
    line_speed_sample_right_counts = 0L;
    line_speed_sample_elapsed_ms = 0U;
    line_vehicle_speed_mm_s = 0L;
    line_previous_vehicle_speed_mm_s = 0L;
    line_vehicle_acceleration_mm_s2 = 0L;
    line_planned_acceleration_mm_s2 = 0L;
    line_vehicle_speed_sample_valid = 0U;
    line_planned_acceleration_active = 0U;
    line_acceleration_coast_updates = 0U;
}

static void LineFollow_BeginAccelerationCoast(void)
{
    line_planned_acceleration_mm_s2 = 0L;
    line_planned_acceleration_active = 0U;
    line_acceleration_coast_updates =
        LINE_FOLLOW_ACCELERATION_COAST_UPDATES;
}

static void LineFollow_UpdateVehicleAcceleration(int32_t left_delta,
                                                 int32_t right_delta)
{
    float average_counts;
    float speed_mm_s_float;
    float command_magnitude;
    float observed_scale;
    int32_t acceleration_raw_mm_s2;

    /* Vehicle-forward encoder polarity is left negative/right positive. */
    line_speed_sample_left_counts -= left_delta;
    line_speed_sample_right_counts += right_delta;
    line_speed_sample_elapsed_ms = (uint16_t)(
        line_speed_sample_elapsed_ms + LINE_FOLLOW_UPDATE_MS);
    if (line_speed_sample_elapsed_ms < LINE_FOLLOW_SPEED_SAMPLE_MS)
    {
        return;
    }

    average_counts =
        0.5f * (float)(line_speed_sample_left_counts +
                       line_speed_sample_right_counts);
    speed_mm_s_float =
        average_counts * 3.14159265f *
        LINE_FOLLOW_WHEEL_DIAMETER_MM * 1000.0f /
        (LINE_FOLLOW_ENCODER_COUNTS_PER_REV *
         (float)line_speed_sample_elapsed_ms);
    line_vehicle_speed_mm_s =
        LineFollow_RoundFloat(speed_mm_s_float);

    if (line_vehicle_speed_sample_valid != 0U)
    {
        acceleration_raw_mm_s2 = (int32_t)(
            ((line_vehicle_speed_mm_s -
              line_previous_vehicle_speed_mm_s) * 1000L) /
            (int32_t)line_speed_sample_elapsed_ms);
        acceleration_raw_mm_s2 =
            LineFollow_ClampAcceleration(acceleration_raw_mm_s2);
        line_vehicle_acceleration_mm_s2 +=
            (acceleration_raw_mm_s2 -
             line_vehicle_acceleration_mm_s2) /
            LINE_FOLLOW_ACCELERATION_FILTER_DIVISOR;
    }
    else
    {
        line_vehicle_acceleration_mm_s2 = 0L;
        line_vehicle_speed_sample_valid = 1U;
    }
    line_previous_vehicle_speed_mm_s = line_vehicle_speed_mm_s;

    /* Refine the PWM-to-speed scale only during settled straight running. */
    command_magnitude =
        0.5f * ((float)((line_left_command < 0) ?
                        -line_left_command : line_left_command) +
                (float)((line_right_command < 0) ?
                        -line_right_command : line_right_command));
    if ((line_state == LINE_FOLLOW_TRACKING) &&
        (line_soft_start_complete != 0U) &&
        (command_magnitude >= 10.0f) &&
        (line_vehicle_acceleration_mm_s2 > -200L) &&
        (line_vehicle_acceleration_mm_s2 < 200L))
    {
        observed_scale =
            (float)((line_vehicle_speed_mm_s < 0) ?
                    -line_vehicle_speed_mm_s : line_vehicle_speed_mm_s) /
            command_magnitude;
        if ((observed_scale >= LINE_FOLLOW_COMMAND_MM_S_PER_UNIT_MIN) &&
            (observed_scale <= LINE_FOLLOW_COMMAND_MM_S_PER_UNIT_MAX))
        {
            line_command_mm_s_per_unit +=
                LINE_FOLLOW_COMMAND_SCALE_NEW_WEIGHT *
                (observed_scale - line_command_mm_s_per_unit);
        }
    }

    line_speed_sample_left_counts = 0L;
    line_speed_sample_right_counts = 0L;
    line_speed_sample_elapsed_ms = 0U;
}

static float LineFollow_Median3(float first, float second, float third)
{
    float temporary;

    if (first > second)
    {
        temporary = first;
        first = second;
        second = temporary;
    }
    if (second > third)
    {
        temporary = second;
        second = third;
        third = temporary;
    }
    if (first > second)
    {
        second = first;
    }

    return second;
}

static float LineFollow_ApplyCenterDeadband(float value)
{
    if (value > LINE_FOLLOW_CENTER_DEADBAND)
    {
        return value - LINE_FOLLOW_CENTER_DEADBAND;
    }
    if (value < -LINE_FOLLOW_CENTER_DEADBAND)
    {
        return value + LINE_FOLLOW_CENTER_DEADBAND;
    }
    return 0.0f;
}

static void LineFollow_ResetErrorFilter(float measured_error)
{
    uint8_t index;

    for (index = 0U;
         index < LINE_FOLLOW_SENSOR_MEDIAN_SAMPLES;
         ++index)
    {
        line_measured_error_history[index] = measured_error;
    }
    line_measured_error_history_index = 0U;
    line_error_filtered = measured_error;
    line_error = LineFollow_ApplyCenterDeadband(measured_error);
}

static float LineFollow_FilterMeasuredError(float measured_error)
{
    float median_error;

    line_measured_error_history[line_measured_error_history_index] =
        measured_error;
    ++line_measured_error_history_index;
    if (line_measured_error_history_index >=
        LINE_FOLLOW_SENSOR_MEDIAN_SAMPLES)
    {
        line_measured_error_history_index = 0U;
    }

    /*
     * A real curve remains present in the next sample and passes this
     * three-sample median after only 10 ms. A single noisy outer-probe frame
     * is discarded completely instead of becoming a large steering kick.
     */
    median_error = LineFollow_Median3(
        line_measured_error_history[0],
        line_measured_error_history[1],
        line_measured_error_history[2]);
    line_error_filtered =
        LINE_FOLLOW_ERROR_NEW_WEIGHT * median_error +
        (1.0f - LINE_FOLLOW_ERROR_NEW_WEIGHT) * line_error_filtered;

    return LineFollow_ApplyCenterDeadband(line_error_filtered);
}

static uint8_t LineFollow_UpdateCurveEntry(float error)
{
    int8_t direction = 0;

    if (error > LINE_FOLLOW_CURVE_ENTRY_ERROR)
    {
        direction = 1;
    }
    else if (error < -LINE_FOLLOW_CURVE_ENTRY_ERROR)
    {
        direction = -1;
    }

    if (direction == 0)
    {
        line_curve_entry_direction = 0;
        line_curve_entry_count = 0U;
        return 0U;
    }

    if (direction != line_curve_entry_direction)
    {
        line_curve_entry_direction = direction;
        line_curve_entry_count = 1U;
    }
    else if (line_curve_entry_count <
             LINE_FOLLOW_CURVE_ENTRY_CONFIRM_SAMPLES)
    {
        ++line_curve_entry_count;
    }

    return (line_curve_entry_count >=
            LINE_FOLLOW_CURVE_ENTRY_CONFIRM_SAMPLES) ? 1U : 0U;
}

static float LineFollow_CalculateError(uint8_t active_sensors)
{
    int16_t weighted_sum = 0;
    uint8_t active_count = 0U;
    uint8_t sensor_index;

    active_sensors &= TRACK_SENSOR_VALID_MASK;
    for (sensor_index = 0U;
         sensor_index < TRACK_SENSOR_COUNT;
         ++sensor_index)
    {
        if ((active_sensors & (uint8_t)(1U << sensor_index)) != 0U)
        {
            weighted_sum += line_correction_weights_x100[sensor_index];
            ++active_count;
        }
    }

    if (active_count == 0U)
    {
        /* A one-frame gap must not snap the steering command back to zero. */
        return line_last_valid_measured_error;
    }
    line_last_valid_measured_error =
        (float)weighted_sum / ((float)active_count * 100.0f);
    return line_last_valid_measured_error;
}

static void LineFollow_Drive(int16_t left_speed, int16_t right_speed)
{
    line_left_command = left_speed;
    line_right_command = right_speed;
    Motor_SetPair(left_speed, right_speed);
}

static void LineFollow_StopMotors(void)
{
    line_left_command = 0;
    line_right_command = 0;
    Motor_StopAll();
}

static uint8_t LineFollow_ReadSensorsWithRetry(uint8_t attempts)
{
    uint8_t active_count;
    uint8_t display_count;

    if (attempts == 0U)
    {
        attempts = 1U;
    }

    while (attempts != 0U)
    {
        line_active_sensors = TrackSensor_ReadActive();
        if (TrackSensor_CommunicationOK() != 0U)
        {
            /*
             * Preserve the real frame with the most simultaneous black
             * probes until the slower OLED refresh consumes it. This is a
             * display diagnostic only; PID and finish detection continue to
             * use every current 10 ms sample directly.
             */
            active_count = TrackSensor_ActiveCount(line_active_sensors);
            display_count = TrackSensor_ActiveCount(line_display_sensors);
            if (active_count >= display_count)
            {
                line_display_sensors = line_active_sensors;
            }
            return 1U;
        }

        --attempts;
        if (attempts != 0U)
        {
            delay_ms(LINE_FOLLOW_SENSOR_RETRY_DELAY_MS);
        }
    }

    return 0U;
}

static void LineFollow_UpdateGyro(void)
{
    JY901S_Data imu;
    float corrected_rate;

    (void)JY901S_GetData(&imu);
    if (((imu.valid_flags & JY901S_DATA_ANGULAR_VELOCITY) == 0U) ||
        (imu.angular_velocity_frame_count ==
         line_gyro_last_frame_count))
    {
        if (line_gyro_stale_updates <
            LINE_FOLLOW_GYRO_STALE_UPDATE_LIMIT)
        {
            ++line_gyro_stale_updates;
        }
        if (line_gyro_stale_updates >=
            LINE_FOLLOW_GYRO_STALE_UPDATE_LIMIT)
        {
            line_gyro_rate_filtered_dps = 0.0f;
        }
        return;
    }

    line_gyro_last_frame_count =
        imu.angular_velocity_frame_count;
    line_gyro_stale_updates = 0U;

    /*
     * Learn residual zero-rate bias only while the motors are stopped.
     * The first sample seeds the estimate; later samples slowly refine it.
     */
    if (line_state != LINE_FOLLOW_TRACKING)
    {
        if (line_gyro_bias_samples == 0U)
        {
            line_gyro_bias_dps = imu.angular_velocity_z_dps;
        }
        else
        {
            line_gyro_bias_dps +=
                LINE_FOLLOW_GYRO_BIAS_NEW_WEIGHT *
                (imu.angular_velocity_z_dps - line_gyro_bias_dps);
        }
        if (line_gyro_bias_samples <
            LINE_FOLLOW_GYRO_BIAS_SAMPLE_LIMIT)
        {
            ++line_gyro_bias_samples;
        }
        line_gyro_rate_filtered_dps = 0.0f;
        return;
    }

    if (line_gyro_bias_samples <
        LINE_FOLLOW_GYRO_BIAS_MIN_SAMPLES)
    {
        line_gyro_rate_filtered_dps = 0.0f;
        return;
    }

    corrected_rate =
        imu.angular_velocity_z_dps - line_gyro_bias_dps;
    if ((corrected_rate >
         -LINE_FOLLOW_GYRO_RATE_DEADBAND_DPS) &&
        (corrected_rate <
         LINE_FOLLOW_GYRO_RATE_DEADBAND_DPS))
    {
        corrected_rate = 0.0f;
    }

    line_gyro_rate_filtered_dps =
        LINE_FOLLOW_GYRO_FILTER_NEW_WEIGHT * corrected_rate +
        (1.0f - LINE_FOLLOW_GYRO_FILTER_NEW_WEIGHT) *
        line_gyro_rate_filtered_dps;
}

static float LineFollow_CalculateGyroDamping(void)
{
    const CarParameters *parameters = CarConfig_Get();
    float curve_magnitude;
    float straight_weight;
    float gyro_gain;

    if ((line_gyro_bias_samples <
         LINE_FOLLOW_GYRO_BIAS_MIN_SAMPLES) ||
        (line_gyro_stale_updates >=
         LINE_FOLLOW_GYRO_STALE_UPDATE_LIMIT))
    {
        return 0.0f;
    }

    curve_magnitude =
        (line_error < 0.0f) ? -line_error : line_error;
    if (curve_magnitude <=
        LINE_FOLLOW_GYRO_FULL_DAMPING_ERROR)
    {
        straight_weight = 1.0f;
    }
    else if (curve_magnitude >=
             LINE_FOLLOW_GYRO_DISABLE_DAMPING_ERROR)
    {
        return 0.0f;
    }
    else
    {
        straight_weight =
            (LINE_FOLLOW_GYRO_DISABLE_DAMPING_ERROR -
             curve_magnitude) /
            (LINE_FOLLOW_GYRO_DISABLE_DAMPING_ERROR -
             LINE_FOLLOW_GYRO_FULL_DAMPING_ERROR);
    }

    gyro_gain =
        (float)parameters->gyro_damping_x100 / 100.0f;
    return gyro_gain * line_gyro_rate_filtered_dps *
           straight_weight;
}

static uint32_t LineFollow_ReadElapsedMs(void)
{
    uint32_t current_cycles;
    uint32_t delta_cycles;

    if (line_timer_running == 0U)
    {
        return line_elapsed_ms;
    }

    current_cycles = DWT_CYCLE_COUNTER;
    delta_cycles = current_cycles - line_time_last_cycles;
    line_time_last_cycles = current_cycles;

    /*
     * Accumulate short DWT deltas instead of measuring once from START.
     * CYCCNT wraps every 59.65 s at 72 MHz; the unsigned delta remains valid
     * across each wrap because LineFollow_Update() runs every few ms.
     */
    line_elapsed_ms += delta_cycles / DWT_CYCLES_PER_MS;
    line_time_remainder_cycles += delta_cycles % DWT_CYCLES_PER_MS;
    if (line_time_remainder_cycles >= DWT_CYCLES_PER_MS)
    {
        line_time_remainder_cycles -= DWT_CYCLES_PER_MS;
        ++line_elapsed_ms;
    }

    return line_elapsed_ms;
}

static float LineFollow_GetSoftStartScale(void)
{
    uint8_t selected_task =
        (uint8_t)CarConfig_Get()->selected_task;
    int32_t duration_ms =
        CarConfig_Get()->soft_start_duration_ms;
    float progress;
    float remaining;
    float scale_derivative_per_second;
    float planned_acceleration;
    const TaskPidParameters *pid = CarConfig_GetSelectedPid();
    const float rounding_fraction = 0.125f;
    const float maximum_slope = 1.0f / (1.0f - rounding_fraction);

    /* TASK 2 starts normal tracking immediately; only ball tasks ramp up. */
    if ((selected_task != (uint8_t)CAR_TASK_4) &&
        (selected_task != (uint8_t)CAR_TASK_5) &&
        (selected_task != (uint8_t)CAR_TASK_6))
    {
        line_soft_start_complete = 1U;
        line_planned_acceleration_mm_s2 = 0L;
        line_planned_acceleration_active = 0U;
        return 1.0f;
    }

    if (line_soft_start_complete != 0U)
    {
        line_planned_acceleration_mm_s2 = 0L;
        line_planned_acceleration_active = 0U;
        return 1.0f;
    }
    if (duration_ms <= 0)
    {
        line_soft_start_complete = 1U;
        line_planned_acceleration_mm_s2 = 0L;
        line_planned_acceleration_active = 0U;
        return 1.0f;
    }

    progress =
        (float)LineFollow_ReadElapsedMs() /
        (float)duration_ms;
    if (progress >= 1.0f)
    {
        line_soft_start_complete = 1U;
        line_planned_acceleration_mm_s2 = 0L;
        line_planned_acceleration_active = 0U;
        return 1.0f;
    }

    if (progress < rounding_fraction)
    {
        scale_derivative_per_second =
            maximum_slope * progress /
            (rounding_fraction * ((float)duration_ms / 1000.0f));
    }
    else if (progress <= (1.0f - rounding_fraction))
    {
        scale_derivative_per_second =
            maximum_slope / ((float)duration_ms / 1000.0f);
    }
    else
    {
        scale_derivative_per_second =
            maximum_slope * (1.0f - progress) /
            (rounding_fraction * ((float)duration_ms / 1000.0f));
    }
    planned_acceleration =
        ((pid != 0) ? (float)pid->speed : 0.0f) *
        line_command_mm_s_per_unit * scale_derivative_per_second;
    line_planned_acceleration_mm_s2 =
        LineFollow_ClampAcceleration(
            LineFollow_RoundFloat(planned_acceleration));
    line_planned_acceleration_active =
        (line_planned_acceleration_mm_s2 != 0L) ? 1U : 0U;

    /*
     * Rounded trapezoidal speed ramp. During the first and final 1/8 of the
     * launch, acceleration changes linearly; through the long middle section,
     * speed rises at one deliberately low constant rate. With the default
     * 4 s duration, this caps the scale rise at about 28.6% per second instead
     * of the quintic curve's former 62.5% per second mid-ramp peak.
     */
    if (progress < rounding_fraction)
    {
        return 0.5f * maximum_slope * progress * progress /
               rounding_fraction;
    }
    if (progress <= (1.0f - rounding_fraction))
    {
        return maximum_slope *
               (progress - 0.5f * rounding_fraction);
    }

    remaining = 1.0f - progress;
    return 1.0f -
           0.5f * maximum_slope * remaining * remaining /
           rounding_fraction;
}

static int16_t LineFollow_ScaleCommand(int16_t command, float scale)
{
    float scaled_command = (float)command * scale;

    return (scaled_command >= 0.0f) ?
           (int16_t)(scaled_command + 0.5f) :
           (int16_t)(scaled_command - 0.5f);
}

static int16_t LineFollow_LimitMotorCommandRate(int16_t target,
                                                int16_t previous)
{
    int32_t effective_target = (int32_t)target;
    int32_t previous_value = (int32_t)previous;
    int32_t target_magnitude;
    int32_t previous_magnitude;
    int32_t maximum_delta;
    int32_t delta;

    /* A direction change must spend at least one update coasting at zero. */
    if (((target > 0) && (previous < 0)) ||
        ((target < 0) && (previous > 0)))
    {
        effective_target = 0;
    }

    target_magnitude = (effective_target < 0) ?
                       -effective_target : effective_target;
    previous_magnitude = (previous_value < 0) ?
                         -previous_value : previous_value;
    maximum_delta =
        (target_magnitude > previous_magnitude) ?
        LINE_FOLLOW_MOTOR_COMMAND_RISE_PER_UPDATE :
        LINE_FOLLOW_MOTOR_COMMAND_FALL_PER_UPDATE;

    delta = effective_target - previous_value;
    if (delta > maximum_delta)
    {
        return (int16_t)(previous_value + maximum_delta);
    }
    if (delta < -maximum_delta)
    {
        return (int16_t)(previous_value - maximum_delta);
    }
    return (int16_t)effective_target;
}

static void LineFollow_UpdateEncoderCount(void)
{
    int32_t left_delta = (int32_t)Encoder_Left_Get();
    int32_t right_delta = (int32_t)Encoder_Right_Get();
    int32_t left_magnitude = left_delta;
    int32_t right_magnitude = right_delta;

    LineFollow_UpdateVehicleAcceleration(left_delta, right_delta);

    if (left_magnitude < 0)
    {
        left_magnitude = -left_magnitude;
    }
    if (right_magnitude < 0)
    {
        right_magnitude = -right_magnitude;
    }

    if (line_left_encoder_counts <=
        (0xFFFFFFFFUL - (uint32_t)left_magnitude))
    {
        line_left_encoder_counts += (uint32_t)left_magnitude;
    }
    else
    {
        line_left_encoder_counts = 0xFFFFFFFFUL;
    }

    if (line_right_encoder_counts <=
        (0xFFFFFFFFUL - (uint32_t)right_magnitude))
    {
        line_right_encoder_counts += (uint32_t)right_magnitude;
    }
    else
    {
        line_right_encoder_counts = 0xFFFFFFFFUL;
    }
}

static uint32_t LineFollow_GetAverageEncoderCountsInternal(void)
{
    /*
     * Calculate floor((left + right) / 2) without overflowing uint32_t.
     * Absolute wheel increments preserve the existing TASK 4 calibration
     * regardless of the opposite raw encoder polarities on the two wheels.
     */
    return (line_left_encoder_counts / 2U) +
           (line_right_encoder_counts / 2U) +
           (((line_left_encoder_counts & 1U) +
             (line_right_encoder_counts & 1U)) / 2U);
}

static void LineFollow_BrakeMotors(void)
{
    line_left_command = 0;
    line_right_command = 0;
    Motor_Brake(MOTOR_LEFT_FRONT);
    Motor_Brake(MOTOR_RIGHT_FRONT);
}

static uint8_t LineFollow_IsFinishShape(uint8_t active_sensors)
{
    uint8_t active_count;

    active_sensors &= TRACK_SENSOR_VALID_MASK;
    active_count = TrackSensor_ActiveCount(active_sensors);

    return (active_count >= LINE_FOLLOW_FINISH_MIN_ACTIVE) ? 1U : 0U;
}

static uint8_t LineFollow_IsTask2(void)
{
    uint8_t selected_task =
        (uint8_t)CarConfig_Get()->selected_task;

    if (selected_task == (uint8_t)CAR_TASK_2)
    {
        return 1U;
    }

    /* TASK 3 has no wheel profile; use TASK 2 if this test is opened there. */
    return ((line_encoder_test_mode != 0U) &&
            (selected_task == (uint8_t)CAR_TASK_3)) ? 1U : 0U;
}

static uint8_t LineFollow_UpdateLapFinishDetector(void)
{
    uint32_t elapsed_ms;
    uint8_t finish_shape;

    elapsed_ms = LineFollow_ReadElapsedMs();
    finish_shape = LineFollow_IsFinishShape(line_active_sensors);

    if (line_finish_armed == 0U)
    {
        if (finish_shape == 0U)
        {
            line_finish_armed = 1U;
        }
        line_finish_confirm_count = 0U;
        return 0U;
    }

    if (elapsed_ms < LINE_FOLLOW_FINISH_MIN_LAP_MS)
    {
        line_finish_confirm_count = 0U;
        return 0U;
    }

    if (finish_shape != 0U)
    {
        if (line_finish_confirm_count <
            LINE_FOLLOW_FINISH_CONFIRM_SAMPLES)
        {
            ++line_finish_confirm_count;
        }
    }
    else
    {
        line_finish_confirm_count = 0U;
    }

    return (line_finish_confirm_count >=
            LINE_FOLLOW_FINISH_CONFIRM_SAMPLES) ? 1U : 0U;
}

static void LineFollow_CompleteFinish(void)
{
    line_elapsed_ms = LineFollow_ReadElapsedMs();
    line_timer_running = 0U;
    line_integral = 0.0f;
    line_derivative_filtered = 0.0f;
    line_correction_output = 0.0f;
    line_state = LINE_FOLLOW_FINISHED;
    LineFollow_BrakeMotors();
    LineFollow_BeginAccelerationCoast();
}

static void LineFollow_SetSensorError(void)
{
    if (line_timer_running != 0U)
    {
        line_elapsed_ms = LineFollow_ReadElapsedMs();
        line_timer_running = 0U;
    }

    line_integral = 0.0f;
    line_derivative_filtered = 0.0f;
    line_correction_output = 0.0f;
    line_sensor_recovery_count = 0U;
    line_state = LINE_FOLLOW_SENSOR_ERROR;
    LineFollow_BrakeMotors();
    LineFollow_BeginAccelerationCoast();
}

static void LineFollow_RunTracking(void)
{
    const TaskPidParameters *pid = CarConfig_GetSelectedPid();
    uint8_t use_backup_task_2 = LineFollow_IsTask2();
    uint8_t curve_confirmed;
    float measured_error;
    float kp;
    float ki;
    float kd;
    float derivative_raw;
    float derivative;
    float correction_float;
    float correction_delta;
    float correction_slew_limit;
    float correction_target_magnitude;
    float correction_output_magnitude;
    float entry_correction_limit;
    float outer_wheel_correction_limit;
    float gyro_damping;
    float curve_magnitude;
    float base_speed_float;
    float minimum_curve_speed;
    float soft_start_scale;
    int16_t correction;
    int16_t base_speed;
    int16_t left_speed;
    int16_t right_speed;
    int32_t left_target;
    int32_t right_target;
    int32_t outer_speed_limit;
    int32_t target_shift;

    if (pid == 0)
    {
        pid = &CarConfig_Get()->task_2_pid;
    }

    measured_error = LineFollow_CalculateError(line_active_sensors);
    kp = (float)pid->kp_x100 / 100.0f;
    ki = (float)pid->ki_x100 / 100.0f;
    kd = (float)pid->kd_x100 / 100.0f;

    /* Reject one-frame spikes, then low-pass and centre-deadband position. */
    line_error = LineFollow_FilterMeasuredError(measured_error);
    curve_confirmed = LineFollow_UpdateCurveEntry(line_error);

    curve_magnitude = (line_error < 0.0f) ? -line_error : line_error;
    base_speed_float = (float)pid->speed -
                       LINE_FOLLOW_CURVE_SLOWDOWN * curve_magnitude;
    minimum_curve_speed =
        (pid->speed < LINE_FOLLOW_MIN_CURVE_SPEED) ?
        (float)pid->speed :
        (float)LINE_FOLLOW_MIN_CURVE_SPEED;
    if (base_speed_float < minimum_curve_speed)
    {
        base_speed_float = minimum_curve_speed;
    }
    base_speed = (int16_t)base_speed_float;

    /*
     * Reset accumulated bias when the line crosses the center. This keeps
     * the small integral term from pushing the car toward the old side.
     */
    if (((line_error > 0.0f) && (line_previous_error < 0.0f)) ||
        ((line_error < 0.0f) && (line_previous_error > 0.0f)))
    {
        line_integral = 0.0f;
    }

    line_integral += line_error;
    line_integral = LineFollow_ClampFloat(
        line_integral,
        -LINE_FOLLOW_INTEGRAL_LIMIT,
        LINE_FOLLOW_INTEGRAL_LIMIT);

    derivative_raw = line_error - line_previous_error;
    line_derivative_filtered =
        LINE_FOLLOW_DERIVATIVE_NEW_WEIGHT * derivative_raw +
        (1.0f - LINE_FOLLOW_DERIVATIVE_NEW_WEIGHT) *
        line_derivative_filtered;
    derivative = line_derivative_filtered;
    correction_float = kp * line_error +
                       ki * line_integral +
                       kd * derivative;
    gyro_damping = LineFollow_CalculateGyroDamping();
    correction_float += gyro_damping;
    correction_float = LineFollow_ClampFloat(
        correction_float,
        -LINE_FOLLOW_CORRECTION_LIMIT,
        LINE_FOLLOW_CORRECTION_LIMIT);

    /*
     * During the first confirmed samples of a curve, steering is limited so
     * the inner wheel remains forward even after the outer-wheel speed cap is
     * applied. This removes the straight-to-pivot step that swings the tail.
     */
    if (curve_confirmed == 0U)
    {
        entry_correction_limit =
            base_speed_float -
            LINE_FOLLOW_CURVE_ENTRY_MIN_INNER_SPEED;
        outer_wheel_correction_limit =
            ((float)pid->speed -
             LINE_FOLLOW_CURVE_ENTRY_MIN_INNER_SPEED) * 0.5f;
        if (entry_correction_limit > outer_wheel_correction_limit)
        {
            entry_correction_limit = outer_wheel_correction_limit;
        }
        if (entry_correction_limit < 0.0f)
        {
            entry_correction_limit = 0.0f;
        }
        correction_float = LineFollow_ClampFloat(
            correction_float,
            -entry_correction_limit,
            entry_correction_limit);
    }

    /*
     * Build steering slowly on curve entry, but remove stale steering faster
     * when the line returns toward centre. A requested direction reversal is
     * forced through zero before torque is applied in the opposite direction.
     */
    correction_target_magnitude =
        (correction_float < 0.0f) ? -correction_float : correction_float;
    correction_output_magnitude =
        (line_correction_output < 0.0f) ?
        -line_correction_output : line_correction_output;
    correction_slew_limit = LINE_FOLLOW_CORRECTION_SLEW_PER_UPDATE;
    if ((line_correction_output * correction_float) < 0.0f)
    {
        correction_slew_limit = LINE_FOLLOW_CORRECTION_RETURN_SLEW;
    }
    else if (correction_target_magnitude < correction_output_magnitude)
    {
        correction_slew_limit = LINE_FOLLOW_CORRECTION_RETURN_SLEW;
    }
    else if (curve_confirmed == 0U)
    {
        correction_slew_limit =
            LINE_FOLLOW_CURVE_ENTRY_CORRECTION_SLEW;
    }

    correction_delta = correction_float - line_correction_output;
    if (((line_correction_output * correction_float) < 0.0f) &&
        (correction_output_magnitude <= correction_slew_limit))
    {
        line_correction_output = 0.0f;
    }
    else if (correction_delta > correction_slew_limit)
    {
        line_correction_output += correction_slew_limit;
    }
    else if (correction_delta < -correction_slew_limit)
    {
        line_correction_output -= correction_slew_limit;
    }
    else
    {
        line_correction_output = correction_float;
    }
    correction = (int16_t)line_correction_output;

    /*
     * Positive correction commands a right turn: speed up the physical
     * left wheel and slow the physical right wheel.
     */
    left_target = (int32_t)base_speed + correction;
    right_target = (int32_t)base_speed - correction;

    /*
     * Never accelerate the outer wheel above the configured straight-line
     * speed. Shift both targets together first, retaining their difference
     * while reducing forward momentum at curve entry.
     */
    outer_speed_limit = (int32_t)pid->speed;
    if (left_target > outer_speed_limit)
    {
        target_shift = left_target - outer_speed_limit;
        left_target -= target_shift;
        right_target -= target_shift;
    }
    else if (right_target > outer_speed_limit)
    {
        target_shift = right_target - outer_speed_limit;
        left_target -= target_shift;
        right_target -= target_shift;
    }

    /*
     * TASK 2 may reverse its inner wheel only after the curve direction has
     * remained stable for the confirmation window. Other tasks keep the
     * inner wheel coasting and transfer only the authority that fits below
     * the straight-line outer-wheel limit.
     */
    if ((use_backup_task_2 == 0U) && (left_target < 0))
    {
        right_target -= left_target;
        if (right_target > outer_speed_limit)
        {
            right_target = outer_speed_limit;
        }
        left_target = 0;
    }
    if ((use_backup_task_2 == 0U) && (right_target < 0))
    {
        left_target -= right_target;
        if (left_target > outer_speed_limit)
        {
            left_target = outer_speed_limit;
        }
        right_target = 0;
    }
    if ((use_backup_task_2 != 0U) && (curve_confirmed == 0U))
    {
        if (left_target < 0)
        {
            left_target = 0;
        }
        if (right_target < 0)
        {
            right_target = 0;
        }
    }

    left_speed = LineFollow_Clamp(left_target);
    right_speed = LineFollow_Clamp(right_target);

    /* TASK 4/5/6 ramp the complete command; TASK 2 returns scale 1.0. */
    soft_start_scale = LineFollow_GetSoftStartScale();
    left_speed =
        LineFollow_ScaleCommand(left_speed, soft_start_scale);
    right_speed =
        LineFollow_ScaleCommand(right_speed, soft_start_scale);

    /* Final actuator guard also covers speed reduction and target mixing. */
    left_speed = LineFollow_LimitMotorCommandRate(
        left_speed,
        line_left_command);
    right_speed = LineFollow_LimitMotorCommandRate(
        right_speed,
        line_right_command);

    LineFollow_Drive(left_speed, right_speed);
    line_previous_error = line_error;
}

void LineFollow_Init(void)
{
    Motor_Init();
    TrackSensor_Init();
    Encoder_Init();
    LineFollow_StopMotors();

    line_sensor_error_count = 0U;
    line_sensor_recovery_count = 0U;
    line_display_sensors = 0U;
    if (LineFollow_ReadSensorsWithRetry(
            LINE_FOLLOW_SENSOR_START_RETRIES) == 0U)
    {
        line_sensor_error_count = LINE_FOLLOW_SENSOR_ERROR_LIMIT;
    }
    LineFollow_ResetErrorFilter(0.0f);
    line_previous_error = 0.0f;
    line_last_valid_measured_error = 0.0f;
    line_derivative_filtered = 0.0f;
    line_correction_output = 0.0f;
    line_integral = 0.0f;
    line_curve_entry_direction = 0;
    line_curve_entry_count = 0U;
    line_time_last_cycles = 0U;
    line_time_remainder_cycles = 0U;
    line_elapsed_ms = 0U;
    line_left_encoder_counts = 0U;
    line_right_encoder_counts = 0U;
    line_timer_running = 0U;
    line_finish_armed = 0U;
    line_finish_confirm_count = 0U;
    line_encoder_test_mode = 0U;
    line_soft_start_complete = 0U;
    line_gyro_bias_dps = 0.0f;
    line_gyro_rate_filtered_dps = 0.0f;
    line_gyro_last_frame_count = 0U;
    line_gyro_stale_updates =
        LINE_FOLLOW_GYRO_STALE_UPDATE_LIMIT;
    line_gyro_bias_samples = 0U;
    line_command_mm_s_per_unit =
        LINE_FOLLOW_COMMAND_MM_S_PER_UNIT_INITIAL;
    LineFollow_ResetAccelerationEstimator();
    line_state = (line_sensor_error_count == 0U) ?
                 LINE_FOLLOW_STOPPED :
                 LINE_FOLLOW_SENSOR_ERROR;
}

static void LineFollow_StartInternal(uint8_t encoder_test_mode)
{
    line_encoder_test_mode = encoder_test_mode;
    line_display_sensors = 0U;
    line_last_valid_measured_error = 0.0f;
    if (LineFollow_ReadSensorsWithRetry(
            LINE_FOLLOW_SENSOR_START_RETRIES) == 0U)
    {
        line_sensor_error_count = LINE_FOLLOW_SENSOR_ERROR_LIMIT;
        LineFollow_SetSensorError();
        return;
    }

    line_sensor_error_count = 0U;
    line_sensor_recovery_count = 0U;
    line_integral = 0.0f;
    (void)Encoder_Left_Get();
    (void)Encoder_Right_Get();
    line_left_encoder_counts = 0U;
    line_right_encoder_counts = 0U;
    LineFollow_ResetAccelerationEstimator();

    line_time_last_cycles = DWT_CYCLE_COUNTER;
    line_time_remainder_cycles = 0U;
    line_elapsed_ms = 0U;
    line_timer_running = 1U;
    line_soft_start_complete = 0U;

    LineFollow_ResetErrorFilter(
        LineFollow_CalculateError(line_active_sensors));
    line_previous_error = line_error;
    line_derivative_filtered = 0.0f;
    line_correction_output = 0.0f;
    line_curve_entry_direction = 0;
    line_curve_entry_count = 0U;
    line_finish_armed =
        (LineFollow_IsFinishShape(line_active_sensors) != 0U) ? 0U : 1U;
    line_finish_confirm_count = 0U;
    line_state = LINE_FOLLOW_TRACKING;
}

void LineFollow_Start(void)
{
    LineFollow_StartInternal(0U);
}

void LineFollow_StartEncoderTest(void)
{
    LineFollow_StartInternal(1U);
}

void LineFollow_StopEncoderTest(void)
{
    uint8_t was_moving =
        ((line_state == LINE_FOLLOW_TRACKING) ||
         (line_left_command != 0) ||
         (line_right_command != 0)) ? 1U : 0U;

    if ((line_timer_running != 0U) &&
        (line_state == LINE_FOLLOW_TRACKING))
    {
        /* Capture motion since the previous 10 ms control update. */
        LineFollow_UpdateEncoderCount();
    }
    if (line_timer_running != 0U)
    {
        line_elapsed_ms = LineFollow_ReadElapsedMs();
        line_timer_running = 0U;
    }

    line_integral = 0.0f;
    line_derivative_filtered = 0.0f;
    line_correction_output = 0.0f;
    line_sensor_recovery_count = 0U;
    line_encoder_test_mode = 0U;
    line_state = LINE_FOLLOW_STOPPED;
    LineFollow_BrakeMotors();
    if ((uint8_t)CarConfig_Get()->selected_task ==
        (uint8_t)CAR_TASK_3)
    {
        /* TASK 3 does not run this 10 ms line-follow sampling loop. */
        LineFollow_ResetAccelerationEstimator();
    }
    else if (was_moving != 0U)
    {
        LineFollow_BeginAccelerationCoast();
    }
}

void LineFollow_Stop(void)
{
    uint8_t was_moving =
        ((line_state == LINE_FOLLOW_TRACKING) ||
         (line_left_command != 0) ||
         (line_right_command != 0)) ? 1U : 0U;

    if (line_timer_running != 0U)
    {
        line_elapsed_ms = LineFollow_ReadElapsedMs();
        line_timer_running = 0U;
    }
    LineFollow_StopMotors();
    line_integral = 0.0f;
    line_derivative_filtered = 0.0f;
    line_correction_output = 0.0f;
    line_sensor_recovery_count = 0U;
    line_encoder_test_mode = 0U;
    line_state = LINE_FOLLOW_STOPPED;
    if ((uint8_t)CarConfig_Get()->selected_task ==
        (uint8_t)CAR_TASK_3)
    {
        LineFollow_ResetAccelerationEstimator();
    }
    else if (was_moving != 0U)
    {
        LineFollow_BeginAccelerationCoast();
    }
}

void LineFollow_Update(void)
{
    uint8_t sensor_sample_valid = 1U;

    LineFollow_UpdateGyro();

    /* Keep the stopwatch continuous even after soft start has completed. */
    if (line_timer_running != 0U)
    {
        (void)LineFollow_ReadElapsedMs();
    }

    if (line_state == LINE_FOLLOW_CONFIG_ERROR)
    {
        LineFollow_StopMotors();
        return;
    }

    if ((line_state == LINE_FOLLOW_TRACKING) ||
        (line_acceleration_coast_updates != 0U))
    {
        LineFollow_UpdateEncoderCount();
        if ((line_state != LINE_FOLLOW_TRACKING) &&
            (line_acceleration_coast_updates != 0U))
        {
            --line_acceleration_coast_updates;
            if (line_acceleration_coast_updates == 0U)
            {
                line_vehicle_speed_mm_s = 0L;
                line_previous_vehicle_speed_mm_s = 0L;
                line_vehicle_acceleration_mm_s2 = 0L;
            }
        }
    }

    /*
     * Continue sampling in every state so a hand-pushed sensor test remains
     * live after FINISH. The separate display peak latch preserves a short
     * finish-line frame even though the current sample keeps changing.
     */
    sensor_sample_valid = LineFollow_ReadSensorsWithRetry(
        LINE_FOLLOW_SENSOR_RUNTIME_RETRIES);

    if (line_state != LINE_FOLLOW_FINISHED)
    {
        if (sensor_sample_valid != 0U)
        {
            line_sensor_error_count = 0U;

            /*
             * SENSOR_ERROR is deliberately latched while communication is
             * uncertain. Three consecutive valid frames clear the latch to
             * STOPPED only; the operator must press START again, so a bus
             * recovery can never make the car move unexpectedly.
             */
            if (line_state == LINE_FOLLOW_SENSOR_ERROR)
            {
                if (line_sensor_recovery_count <
                    LINE_FOLLOW_SENSOR_RECOVERY_SAMPLES)
                {
                    ++line_sensor_recovery_count;
                }
                if (line_sensor_recovery_count >=
                    LINE_FOLLOW_SENSOR_RECOVERY_SAMPLES)
                {
                    line_sensor_recovery_count = 0U;
                    line_integral = 0.0f;
                    line_state = LINE_FOLLOW_STOPPED;
                    LineFollow_StopMotors();
                }
            }
            else
            {
                line_sensor_recovery_count = 0U;
            }
        }
        else
        {
            line_sensor_recovery_count = 0U;
            if (line_sensor_error_count <
                LINE_FOLLOW_SENSOR_ERROR_LIMIT)
            {
                ++line_sensor_error_count;
            }

            /*
             * Never let an invalid repeated sample add finish-confirm
             * time. During a brief disturbance, keep steering from the
             * last valid sample; at the configured error limit, brake.
             */
            if (line_sensor_error_count >=
                LINE_FOLLOW_SENSOR_ERROR_LIMIT)
            {
                LineFollow_SetSensorError();
                return;
            }
        }
    }

    if ((line_state == LINE_FOLLOW_TRACKING) &&
        (line_encoder_test_mode == 0U) &&
        (LineFollow_IsTask2() != 0U) &&
        (sensor_sample_valid != 0U) &&
        (LineFollow_UpdateLapFinishDetector() != 0U))
    {
        /* Refresh the displayed error from the triggering finish-line frame. */
        LineFollow_ResetErrorFilter(
            LineFollow_CalculateError(line_active_sensors));
        line_previous_error = line_error;
        LineFollow_CompleteFinish();
        return;
    }

    switch (line_state)
    {
        case LINE_FOLLOW_TRACKING:
            LineFollow_RunTracking();
            break;

        case LINE_FOLLOW_SENSOR_ERROR:
            LineFollow_BrakeMotors();
            break;

        case LINE_FOLLOW_CONFIG_ERROR:
            LineFollow_StopMotors();
            break;

        case LINE_FOLLOW_FINISHED:
            LineFollow_BrakeMotors();
            break;

        case LINE_FOLLOW_STOPPED:
        default:
            LineFollow_StopMotors();
            break;
    }
}

LineFollowState LineFollow_GetState(void)
{
    return line_state;
}

uint8_t LineFollow_GetActiveSensors(void)
{
    return line_active_sensors;
}

uint8_t LineFollow_GetDisplaySensors(void)
{
    uint8_t display_sensors = line_display_sensors;

    /* Start the next display window from the latest control sample. */
    line_display_sensors = line_active_sensors;
    return display_sensors;
}

float LineFollow_GetError(void)
{
    return line_error;
}

int16_t LineFollow_GetLeftCommand(void)
{
    return line_left_command;
}

int16_t LineFollow_GetRightCommand(void)
{
    return line_right_command;
}

uint32_t LineFollow_GetElapsedMs(void)
{
    if (line_timer_running != 0U)
    {
        return LineFollow_ReadElapsedMs();
    }
    return line_elapsed_ms;
}

uint32_t LineFollow_GetEncoderCounts(void)
{
    return LineFollow_GetAverageEncoderCountsInternal();
}

uint32_t LineFollow_GetLeftEncoderCounts(void)
{
    return line_left_encoder_counts;
}

uint32_t LineFollow_GetRightEncoderCounts(void)
{
    return line_right_encoder_counts;
}

int16_t LineFollow_GetVehicleAccelerationMg(void)
{
    int32_t acceleration_mm_s2;
    int32_t acceleration_mg;

    if (line_planned_acceleration_active != 0U)
    {
        /* Planning leads launch; wheel acceleration corrects its scale. */
        acceleration_mm_s2 =
            (4L * line_planned_acceleration_mm_s2 +
             line_vehicle_acceleration_mm_s2) / 5L;
    }
    else if ((line_state == LINE_FOLLOW_TRACKING) ||
             (line_acceleration_coast_updates != 0U))
    {
        acceleration_mm_s2 = line_vehicle_acceleration_mm_s2;
    }
    else
    {
        acceleration_mm_s2 = 0L;
    }

    /* One milli-g is 9.80665 mm/s^2. */
    acceleration_mg = LineFollow_RoundFloat(
        (float)acceleration_mm_s2 / 9.80665f);
    if (acceleration_mg > 32767L)
    {
        acceleration_mg = 32767L;
    }
    else if (acceleration_mg < -32768L)
    {
        acceleration_mg = -32768L;
    }
    return (int16_t)acceleration_mg;
}

uint8_t LineFollow_AccelerationUsesPlan(void)
{
    return line_planned_acceleration_active;
}

uint8_t LineFollow_AccelerationHasWheelSample(void)
{
    return line_vehicle_speed_sample_valid;
}
