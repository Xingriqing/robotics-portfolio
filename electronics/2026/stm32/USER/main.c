#include "stm32f10x.h"
#include "ball_control.h"
#include "car_config.h"
#include "delay.h"
#include "jy901s.h"
#include "key.h"
#include "line_follow.h"
#include "menu.h"
#include "misc.h"
#include "motor.h"
#include "oled.h"

#define DISPLAY_UPDATE_MS      200U
#define STATE_RETRY_MS        1000U
#define TASK_COMMAND_RETRY_MS  300U
#define CONTROL_FAST_POLL_MS     1U
#define STEPPER_POLL_MS          1U
#define BALL_STATE_CODE_BASE   0x80U
#define APP_STATE_WAIT_CONFIRM 0x70U
#define APP_STATE_WAIT_HOST    0x71U
#define APP_STATE_WAIT_ACK     0x72U
#define DWT_CYCLE_COUNTER       (*(volatile uint32_t *)0xE0001004UL)
#define DWT_CYCLES_PER_MS         72000UL
#define LINE_FOLLOW_UPDATE_CYCLES \
    ((uint32_t)LINE_FOLLOW_UPDATE_MS * DWT_CYCLES_PER_MS)

static uint8_t app_host_task_finished = 0U;
static uint32_t app_task_time_last_cycles = 0UL;
static uint32_t app_task_time_remainder_cycles = 0UL;
static uint32_t app_task_elapsed_ms = 0UL;
static uint8_t app_task_timer_running = 0U;
static uint8_t app_task_confirmed = 0U;
static uint8_t app_confirmed_task = 0U;
static int16_t app_confirmed_target_tenths_cm = 0;
static uint8_t app_start_pending = 0U;

/*
 * The dashboard stopwatch belongs to the whole selected task.  Keep it in
 * main instead of switching between the line-follow and ball-control clocks:
 * TASK 4/5/6 can use both controllers during one run.  Accumulating short DWT
 * deltas also keeps the time continuous across CYCCNT's roughly 60 s wrap.
 */
static uint32_t App_ReadTaskElapsedMs(void)
{
    uint32_t current_cycles;
    uint32_t delta_cycles;

    if (app_task_timer_running == 0U)
    {
        return app_task_elapsed_ms;
    }

    current_cycles = DWT_CYCLE_COUNTER;
    delta_cycles = current_cycles - app_task_time_last_cycles;
    app_task_time_last_cycles = current_cycles;

    app_task_elapsed_ms += delta_cycles / DWT_CYCLES_PER_MS;
    app_task_time_remainder_cycles +=
        delta_cycles % DWT_CYCLES_PER_MS;
    if (app_task_time_remainder_cycles >= DWT_CYCLES_PER_MS)
    {
        app_task_time_remainder_cycles -= DWT_CYCLES_PER_MS;
        ++app_task_elapsed_ms;
    }

    return app_task_elapsed_ms;
}

static void App_ResetTaskTimer(void)
{
    app_task_time_last_cycles = DWT_CYCLE_COUNTER;
    app_task_time_remainder_cycles = 0UL;
    app_task_elapsed_ms = 0UL;
    app_task_timer_running = 0U;
}

static void App_StartTaskTimer(void)
{
    app_task_time_last_cycles = DWT_CYCLE_COUNTER;
    app_task_time_remainder_cycles = 0UL;
    app_task_elapsed_ms = 0UL;
    app_task_timer_running = 1U;
}

static void App_StopTaskTimer(void)
{
    if (app_task_timer_running != 0U)
    {
        app_task_elapsed_ms = App_ReadTaskElapsedMs();
        app_task_timer_running = 0U;
    }
}

static const char *App_GetStateText(LineFollowState state)
{
    switch (state)
    {
        case LINE_FOLLOW_TRACKING:
            return "TRACK";
        case LINE_FOLLOW_SENSOR_ERROR:
            return "I2C ERR";
        case LINE_FOLLOW_CONFIG_ERROR:
            return "SET DIST";
        case LINE_FOLLOW_FINISHED:
            return "FINISH";
        case LINE_FOLLOW_STOPPED:
        default:
            return "STOP";
    }
}

static uint8_t App_GetSelectedTask(void)
{
    return (uint8_t)CarConfig_Get()->selected_task;
}

static uint8_t App_ReportTaskSelection(uint8_t task_number,
                                       int16_t target_tenths_cm)
{
    app_host_task_finished = 0U;
    app_task_confirmed = 1U;
    app_confirmed_task = task_number;
    app_confirmed_target_tenths_cm = target_tenths_cm;
    app_start_pending = 0U;
    return BallControl_SendTaskSelection(task_number,
                                         target_tenths_cm);
}

static uint8_t App_IsSelectedTaskReady(void)
{
    BallControlHostStatus host_status;
    uint8_t task_number = App_GetSelectedTask();

    if ((app_task_confirmed == 0U) ||
        (app_confirmed_task != task_number) ||
        (BallControl_IsHostProgramReady() == 0U))
    {
        return 0U;
    }
    BallControl_GetHostStatus(&host_status);
    return (host_status.current_task == task_number) ? 1U : 0U;
}

static uint8_t App_IsBallControlAuthorized(void)
{
    BallControlHostStatus host_status;
    uint8_t task_number = App_GetSelectedTask();

    /*
     * A running Orange Pi can retain and resend the previous TASK6 motor
     * stream while the STM32 is rebooting.  Never let that stale task move
     * the ball until this boot has explicitly confirmed the same task.
     */
    if ((app_task_confirmed == 0U) ||
        (app_confirmed_task != task_number))
    {
        return 0U;
    }

    /* TASK3 is host-only. The chassis tasks are armed by KEY1. */
    if ((task_number != (uint8_t)CAR_TASK_3) &&
        (app_task_timer_running == 0U))
    {
        return 0U;
    }

    BallControl_GetHostStatus(&host_status);
    return ((host_status.connected != 0U) &&
            (host_status.status_fresh != 0U) &&
            (host_status.current_task == task_number) &&
            ((host_status.flags & BALL_HOST_STATUS_REQUIRED_READY) ==
             BALL_HOST_STATUS_REQUIRED_READY)) ? 1U : 0U;
}

static void App_RetryTaskSelection(void)
{
    if ((app_task_confirmed != 0U) &&
        (App_IsSelectedTaskReady() == 0U) &&
        (BallControl_IsHostProgramReady() != 0U))
    {
        (void)BallControl_SendTaskSelection(
            app_confirmed_task,
            app_confirmed_target_tenths_cm);
    }
}

static const char *App_GetBallStateText(BallControlState state)
{
    switch (state)
    {
        case BALL_CONTROL_WAITING_HOST:
            return "WAIT RPM";
        case BALL_CONTROL_DRIVING_POSITIVE:
            return "RPM +";
        case BALL_CONTROL_DRIVING_NEGATIVE:
            return "RPM -";
        case BALL_CONTROL_HOLDING:
            return "RPM 0";
        case BALL_CONTROL_SAFETY_LIMIT:
            return "POS LIMIT";
        case BALL_CONTROL_LINK_ERROR:
            return "ROS LOST";
        case BALL_CONTROL_STOPPED:
        default:
            return "STOP";
    }
}

static uint8_t App_GetCurrentStateCode(void)
{
    uint8_t task_number = App_GetSelectedTask();
    BallControlState ball_state = BallControl_GetState();

    if (app_host_task_finished != 0U)
    {
        return (uint8_t)LINE_FOLLOW_FINISHED;
    }
    if ((app_task_confirmed == 0U) ||
        (app_confirmed_task != task_number))
    {
        return APP_STATE_WAIT_CONFIRM;
    }
    if (BallControl_IsHostProgramReady() == 0U)
    {
        return APP_STATE_WAIT_HOST;
    }
    if (App_IsSelectedTaskReady() == 0U)
    {
        return APP_STATE_WAIT_ACK;
    }

    if (task_number == (uint8_t)CAR_TASK_3)
    {
        return (uint8_t)(BALL_STATE_CODE_BASE + (uint8_t)ball_state);
    }
    return (uint8_t)LineFollow_GetState();
}

static const char *App_GetCurrentStateText(uint8_t state_code)
{
    if (state_code == APP_STATE_WAIT_CONFIRM)
    {
        return "CONFIRM";
    }
    if (state_code == APP_STATE_WAIT_HOST)
    {
        return "WAIT PI";
    }
    if (state_code == APP_STATE_WAIT_ACK)
    {
        return "WAIT ACK";
    }
    if ((state_code & BALL_STATE_CODE_BASE) != 0U)
    {
        return App_GetBallStateText(
            (BallControlState)(state_code - BALL_STATE_CODE_BASE));
    }
    return App_GetStateText((LineFollowState)state_code);
}

static void App_ShowLayout(void)
{
    OLED_Clear();
    OLED_ShowString(0U, 0U, "PI:LOST ROS:STOP    ");
    OLED_ShowString(0U, 2U, "T2 STATE:           ");
    OLED_ShowString(0U, 4U, "B:000000");
    OLED_ShowString(0U, 6U, "TIME:00000.000s");
}

static void App_ShowHostStatus(void)
{
    BallControlHostStatus status;

    BallControl_GetHostStatus(&status);
    if (status.connected == 0U)
    {
        OLED_ShowString(0U, 0U, "PI:LOST ROS:STOP    ");
    }
    else if (status.program_running == 0U)
    {
        OLED_ShowString(0U, 0U, "PI:LINK ROS:BOOT    ");
    }
    else if (BallControl_IsHostProgramReady() == 0U)
    {
        OLED_ShowString(0U, 0U, "PI:LINK ROS:WAIT    ");
    }
    else if (status.task_active != 0U)
    {
        OLED_ShowString(0U, 0U, "PI:LINK ROS:RUN     ");
    }
    else
    {
        OLED_ShowString(0U, 0U, "PI:LINK ROS:READY   ");
    }
}

static void App_ShowStateText(const char *text)
{
    char prefix[] = "T2 STATE:           ";

    prefix[1] = (char)('0' + App_GetSelectedTask());
    OLED_ShowString(0U, 2U, prefix);
    OLED_ShowString(54U, 2U, text);
}

static void App_ShowState(uint8_t state_code)
{
    App_ShowStateText(App_GetCurrentStateText(state_code));
}

static void App_ShowSensors(uint8_t active_sensors)
{
    char sensor_text[] = "B:000000";
    uint8_t sensor_index;

    for (sensor_index = 0U; sensor_index < 6U; ++sensor_index)
    {
        /*
         * Display the exact logical pattern used by line following and
         * finish detection: 1 = black/active, 0 = white/inactive.
         */
        sensor_text[(uint8_t)(sensor_index + 2U)] =
            ((active_sensors & (uint8_t)(1U << sensor_index)) != 0U) ?
            '1' : '0';
    }

    OLED_ShowString(0U, 4U, sensor_text);
}

static void App_ShowBallData(void)
{
    char text[] = "U:+000 RPM RX:00000 ";
    int16_t command_rpm = BallControl_GetCommandRpm();
    uint16_t magnitude;
    uint32_t frames = BallControl_GetFrameCount() % 100000UL;

    if (BallControl_HasCommand() == 0U)
    {
        OLED_ShowString(0U, 4U, "U:WAIT RPM           ");
        return;
    }

    if (command_rpm < 0)
    {
        text[2] = '-';
        magnitude = (uint16_t)(-command_rpm);
    }
    else
    {
        magnitude = (uint16_t)command_rpm;
    }
    if (magnitude > 999U)
    {
        magnitude = 999U;
    }

    text[3] = (char)('0' + ((magnitude / 100U) % 10U));
    text[4] = (char)('0' + ((magnitude / 10U) % 10U));
    text[5] = (char)('0' + (magnitude % 10U));
    text[14] = (char)('0' + ((frames / 10000UL) % 10UL));
    text[15] = (char)('0' + ((frames / 1000UL) % 10UL));
    text[16] = (char)('0' + ((frames / 100UL) % 10UL));
    text[17] = (char)('0' + ((frames / 10UL) % 10UL));
    text[18] = (char)('0' + (frames % 10UL));
    OLED_ShowString(0U, 4U, text);
}

static void App_ShowCurrentData(void)
{
    uint8_t task_number = App_GetSelectedTask();

    if (task_number == (uint8_t)CAR_TASK_3)
    {
        App_ShowBallData();
    }
    else
    {
        /* TASK 2/5/6 share this exact sensor frame and finish detector. */
        App_ShowSensors(LineFollow_GetDisplaySensors());
    }
}

static uint32_t App_GetCurrentElapsedMs(void)
{
    return App_ReadTaskElapsedMs();
}

static void App_StartSelectedTask(void)
{
    uint8_t task_number = App_GetSelectedTask();

    app_start_pending = 1U;
    app_host_task_finished = 0U;

    if (App_IsSelectedTaskReady() == 0U)
    {
        /* Keep the KEY1 request until the host acknowledges this task. */
        return;
    }
    app_start_pending = 0U;

    if (task_number == (uint8_t)CAR_TASK_3)
    {
        /* TASK3 is armed by confirmation and remains fully host-controlled. */
        LineFollow_Stop();
        App_StartTaskTimer();
        return;
    }

    /* TASK 2/4/5/6 KEY1 starts only the selected chassis profile. */
    LineFollow_Start();
    if (LineFollow_GetState() == LINE_FOLLOW_TRACKING)
    {
        App_StartTaskTimer();
    }
    else
    {
        App_ResetTaskTimer();
    }
}

static void App_StopSelectedTask(void)
{
    app_start_pending = 0U;
    App_StopTaskTimer();
    app_host_task_finished = 0U;
    /* Clearing the chassis timer also closes its host motor-command gate. */
    LineFollow_Stop();
}

static void App_StopTimerOnLineTerminalState(void)
{
    LineFollowState state;

    if (app_task_timer_running == 0U)
    {
        return;
    }

    /* TASK 3 is fully host-owned, so a lost link terminates its timer. */
    if ((App_GetSelectedTask() == (uint8_t)CAR_TASK_3) &&
        (BallControl_GetState() == BALL_CONTROL_LINK_ERROR))
    {
        App_StopTaskTimer();
        return;
    }

    if (App_GetSelectedTask() == (uint8_t)CAR_TASK_3)
    {
        return;
    }

    state = LineFollow_GetState();
    if ((state == LINE_FOLLOW_FINISHED) ||
        (state == LINE_FOLLOW_SENSOR_ERROR) ||
        (state == LINE_FOLLOW_CONFIG_ERROR))
    {
        App_StopTaskTimer();
    }
}

static void App_ServiceHostTaskCompletion(void)
{
    uint8_t result;
    uint8_t task_number;

    task_number = App_GetSelectedTask();
    if (BallControl_TakeTaskCompletion(task_number,
                                       &result) == 0U)
    {
        return;
    }

    /* Only TASK3 completion is consumed here; its host status closes motion. */
    if (task_number != (uint8_t)CAR_TASK_3)
    {
        return;
    }

    App_StopTaskTimer();
    app_host_task_finished =
        (result == BALL_TASK_RESULT_OK) ? 1U : 0U;
}

static void App_ShowElapsedTime(uint32_t elapsed_ms)
{
    char time_text[] = "TIME:00000.000s      ";
    uint32_t seconds = elapsed_ms / 1000UL;
    uint16_t milliseconds = (uint16_t)(elapsed_ms % 1000UL);

    if (seconds > 99999UL)
    {
        seconds = 99999UL;
        milliseconds = 999U;
    }

    time_text[5] = (char)('0' + ((seconds / 10000UL) % 10UL));
    time_text[6] = (char)('0' + ((seconds / 1000UL) % 10UL));
    time_text[7] = (char)('0' + ((seconds / 100UL) % 10UL));
    time_text[8] = (char)('0' + ((seconds / 10UL) % 10UL));
    time_text[9] = (char)('0' + (seconds % 10UL));
    time_text[11] = (char)('0' + (milliseconds / 100U));
    time_text[12] = (char)('0' + ((milliseconds / 10U) % 10U));
    time_text[13] = (char)('0' + (milliseconds % 10U));

    OLED_ShowString(0U, 6U, time_text);
}

int main(void)
{
    uint8_t key_state;
    uint8_t newly_pressed;
    uint16_t display_elapsed_ms = 0U;
    uint16_t state_retry_elapsed_ms = 0U;
    uint16_t task_command_retry_elapsed_ms = 0U;
    uint32_t line_update_last_cycles;
    uint32_t line_update_current_cycles;
    uint8_t loop_period_ms;
    uint8_t task_number;
    int16_t task_target_tenths_cm;
    uint8_t menu_was_active;
    uint8_t displayed_state;
    uint8_t current_state;

    /*
     * The TB6612 STBY pins are hard-wired high. Force PWM and direction
     * outputs low before the OLED's 100 ms startup delay or any sensor work.
     */
    Motor_SafeStartup();
    DWT_Init();
    App_ResetTaskTimer();
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    Key_Init();
    (void)OLED_Init();
    (void)CarConfig_Init();
    JY901S_Init();
    BallControl_Init();
    LineFollow_Init();
    Menu_Init();
    App_ShowLayout();

    (void)Key_Scan();
    App_ShowHostStatus();
    displayed_state = App_GetCurrentStateCode();
    App_ShowState(displayed_state);
    App_ShowCurrentData();
    App_ShowElapsedTime(App_GetCurrentElapsedMs());
    line_update_last_cycles = DWT_CYCLE_COUNTER;

    while (1)
    {
        newly_pressed = Key_TakePressedEvents();
        key_state = (uint8_t)(Key_Scan() | newly_pressed);
        task_number = App_GetSelectedTask();

        /*
         * The menu and the per-boot task gate take priority over host 0x21
         * motor frames.  This keeps startup at the neutral position even if
         * the Orange Pi is still transmitting the previous TASK6 command.
         */
        if ((Menu_IsActive() != 0U) ||
            ((app_task_timer_running == 0U) &&
             (LineFollow_GetState() != LINE_FOLLOW_TRACKING) &&
             (key_state == KEY_4_PRESSED)) ||
            (App_IsBallControlAuthorized() == 0U))
        {
            if (BallControl_IsActive() != 0U)
            {
                BallControl_Stop();
            }
        }
        else
        {
            BallControl_Update();
        }
        /* Latest-value 50 Hz planned/wheel acceleration is queued through the
         * UART4 TXE IRQ; it never blocks incoming 0x21 control commands. */
        BallControl_ServiceAccelerationTelemetry();
        App_ServiceHostTaskCompletion();

        /*
         * While not tracking, hold K4 alone for one second to enter.
         * K3 and K4 have no dashboard motor-test actions.
         */
        menu_was_active = Menu_IsActive();
        Menu_Update(key_state, newly_pressed);
        if (Menu_IsActive() != 0U)
        {
            app_start_pending = 0U;
        }
        if (Menu_TakeTaskSelection(&task_number,
                                   &task_target_tenths_cm) != 0U)
        {
            App_ResetTaskTimer();
            (void)App_ReportTaskSelection(task_number,
                                          task_target_tenths_cm);
            task_command_retry_elapsed_ms = 0U;
        }
        if ((menu_was_active != 0U) ||
            (Menu_IsActive() != 0U))
        {
            if ((menu_was_active != 0U) &&
                (Menu_IsActive() == 0U))
            {
                App_ShowLayout();
                App_ShowHostStatus();
                displayed_state = App_GetCurrentStateCode();
                App_ShowState(displayed_state);
                App_ShowCurrentData();
                App_ShowElapsedTime(App_GetCurrentElapsedMs());
                display_elapsed_ms = 0U;
                state_retry_elapsed_ms = 0U;
                line_update_last_cycles = DWT_CYCLE_COUNTER;
            }

            delay_ms((Menu_NeedsFastPolling() != 0U) ?
                     STEPPER_POLL_MS :
                     LINE_FOLLOW_UPDATE_MS);
            continue;
        }

        /* STOP has priority if START and STOP are pressed together. */
        if ((key_state & KEY_2_PRESSED) != 0U)
        {
            App_StopSelectedTask();
        }
        else
        {
            if ((newly_pressed & KEY_1_PRESSED) != 0U)
            {
                app_start_pending = 1U;
            }
            if (app_start_pending != 0U)
            {
                App_StartSelectedTask();
                line_update_last_cycles = DWT_CYCLE_COUNTER;
            }
        }

        task_number = App_GetSelectedTask();
        /* Keep UART4/EMM service at 1 ms for every selected menu task. */
        loop_period_ms = CONTROL_FAST_POLL_MS;

        if (task_number != (uint8_t)CAR_TASK_3)
        {
            line_update_current_cycles = DWT_CYCLE_COUNTER;
            if ((uint32_t)(line_update_current_cycles -
                           line_update_last_cycles) >=
                LINE_FOLLOW_UPDATE_CYCLES)
            {
                /*
                 * Schedule from real elapsed time, not loop iterations.
                 * OLED and UART service occasionally lengthen one loop; they
                 * must not permanently stretch the nominal 10 ms controller.
                 */
                line_update_last_cycles = line_update_current_cycles;
                LineFollow_Update();
            }
        }
        else
        {
            line_update_last_cycles = DWT_CYCLE_COUNTER;
        }

        App_StopTimerOnLineTerminalState();

        current_state = App_GetCurrentStateCode();
        if (current_state != displayed_state)
        {
            App_ShowState(current_state);
            App_ShowCurrentData();
            App_ShowElapsedTime(App_GetCurrentElapsedMs());
            displayed_state = current_state;
            state_retry_elapsed_ms = 0U;
        }

        if (display_elapsed_ms < DISPLAY_UPDATE_MS)
        {
            display_elapsed_ms =
                (uint16_t)(display_elapsed_ms + loop_period_ms);
        }
        if (display_elapsed_ms >= DISPLAY_UPDATE_MS)
        {
            App_ShowHostStatus();
            App_ShowCurrentData();
            App_ShowElapsedTime(App_GetCurrentElapsedMs());
            display_elapsed_ms = 0U;
        }

        if (App_IsSelectedTaskReady() != 0U)
        {
            task_command_retry_elapsed_ms = 0U;
        }
        else
        {
            if (task_command_retry_elapsed_ms < TASK_COMMAND_RETRY_MS)
            {
                task_command_retry_elapsed_ms =
                    (uint16_t)(task_command_retry_elapsed_ms +
                               loop_period_ms);
            }
            if (task_command_retry_elapsed_ms >= TASK_COMMAND_RETRY_MS)
            {
                App_RetryTaskSelection();
                task_command_retry_elapsed_ms = 0U;
            }
        }

        if (state_retry_elapsed_ms < STATE_RETRY_MS)
        {
            state_retry_elapsed_ms =
                (uint16_t)(state_retry_elapsed_ms + loop_period_ms);
        }
        if ((state_retry_elapsed_ms >= STATE_RETRY_MS) &&
            (BallControl_IsActive() == 0U))
        {
            /*
             * Keep the recovery write, but only once per second so routine
             * OLED traffic cannot periodically stretch the tracking loop.
             */
            App_ShowState(current_state);
            displayed_state = current_state;
            state_retry_elapsed_ms = 0U;
        }

        delay_ms(loop_period_ms);
    }
}
