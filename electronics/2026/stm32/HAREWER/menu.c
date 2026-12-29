#include "menu.h"
#include "ball_control.h"
#include "car_config.h"
#include "encoder.h"
#include "jy901s.h"
#include "key.h"
#include "line_follow.h"
#include "motor.h"
#include "oled.h"
#include "stepper_motor.h"

#define MENU_ENTER_HOLD_TICKS      1000U
#define MENU_ENTER_HOLD_FAST_TICKS 1000U
#define MENU_NOTICE_TICKS            80U
#define MENU_DATA_REFRESH_TICKS      10U
#define MENU_GYRO_STALE_REFRESHES    10U
#define MENU_GYRO_PAGE_COUNT          4U
#define MENU_GYRO_DAMP_TEST_PAGE      2U
#define MENU_GYRO_SETTING_PAGE        3U
#define MENU_GYRO_TEST_MAX_PWM       35
#define MENU_GYRO_TEST_MAX_ARM_TICKS 1500U
#define MENU_VISIBLE_ITEMS            3U
#define MENU_TASK_COUNT                5U
#define MENU_MAIN_ITEM_COUNT          13U
#define MENU_MAIN_GLOBAL_ITEM          5U
#define MENU_MAIN_GYRO_ITEM            6U
#define MENU_MAIN_UART_ITEM            7U
#define MENU_MAIN_MOTOR_ITEM           8U
#define MENU_MAIN_STEPPER_ITEM          9U
#define MENU_MAIN_ENCODER_ITEM         10U
#define MENU_MAIN_SAVE_ITEM            11U
#define MENU_MAIN_EXIT_ITEM            12U
#define MENU_UART_PAGE_COUNT            3U
#define MENU_PID_PARAMETER_COUNT      4U
#define MENU_TASK6_TARGET_ITEM          4U
#define MENU_HOST_REFRESH_TICKS        50U
#define MENU_REPEAT_DELAY_TICKS        50U
#define MENU_REPEAT_INTERVAL_TICKS      8U
#define MENU_LINE_CHARACTERS         21U
#define MENU_STEPPER_DISPLAY_REFRESH_TICKS 100U
#define MENU_STEPPER_TEST_TARGET_CPOS 30000L
#define MENU_STEPPER_TEST_SPEED_RPM      80U
#define MENU_STEPPER_TEST_DEADBAND_CPOS  80L
#define MENU_SOFT_START_STEP_MS      500

typedef enum
{
    MENU_MODE_MAIN = 0,
    MENU_MODE_TASK,
    MENU_MODE_TASK_CONFIRM,
    MENU_MODE_EDIT,
    MENU_MODE_EXIT_CONFIRM,
    MENU_MODE_NOTICE,
    MENU_MODE_GLOBAL,
    MENU_MODE_GYRO,
    MENU_MODE_UART,
    MENU_MODE_MOTOR,
    MENU_MODE_STEPPER,
    MENU_MODE_ENCODER
} MenuMode;

typedef enum
{
    MENU_MOTOR_LEFT = 0,
    MENU_MOTOR_RIGHT,
    MENU_MOTOR_BOTH
} MenuMotorSelection;

typedef enum
{
    MENU_MOTOR_STOPPED = 0,
    MENU_MOTOR_FORWARD,
    MENU_MOTOR_REVERSE
} MenuMotorMotion;

typedef enum
{
    MENU_ENCODER_READY = 0,
    MENU_ENCODER_RUNNING,
    MENU_ENCODER_DONE,
    MENU_ENCODER_ERROR
} MenuEncoderState;

typedef struct
{
    const char *name;
    int32_t minimum;
    int32_t maximum;
    int32_t step;
} MenuParameterDefinition;

static const uint8_t menu_task_numbers[MENU_TASK_COUNT] =
{
    (uint8_t)CAR_TASK_2,
    (uint8_t)CAR_TASK_3,
    (uint8_t)CAR_TASK_4,
    (uint8_t)CAR_TASK_5,
    (uint8_t)CAR_TASK_6
};

static const MenuParameterDefinition menu_parameter_definitions[4] =
{
    {"KP", 0, 5000, 50},
    {"KI", 0, 1000, 10},
    {"KD", 0, 3000, 50},
    {"SPEED", CAR_CONFIG_SPEED_MIN, CAR_CONFIG_SPEED_MAX, 1}
};

static const MenuParameterDefinition menu_task6_target_definition =
{
    "TARGET CM",
    BALL_TASK6_TARGET_MIN_TENTHS_CM,
    BALL_TASK6_TARGET_MAX_TENTHS_CM,
    5
};

static uint8_t menu_active = 0U;
static MenuMode menu_mode = MENU_MODE_MAIN;
static uint8_t menu_main_item = 0U;
static uint8_t menu_task_item = 0U;
static uint8_t menu_open_task = (uint8_t)CAR_TASK_2;
static uint8_t menu_selected_task_event = 0U;
static int16_t menu_selected_task_target_tenths_cm = 0;
static int32_t menu_task6_target_tenths_cm = 0;
static uint16_t menu_enter_hold_ticks = 0U;
static uint16_t menu_repeat_ticks = 0U;
static uint8_t menu_repeat_key = KEY_NONE_PRESSED;
static uint16_t menu_notice_ticks = 0U;
static uint8_t menu_exit_after_notice = 0U;
static uint16_t menu_page_refresh_ticks = 0U;
static uint8_t menu_uart_page = 0U;
static uint8_t menu_gyro_page = 0U;
static uint8_t menu_gyro_receiving = 0U;
static uint8_t menu_gyro_stale_refreshes = 0U;
static uint32_t menu_gyro_last_frame_count = 0U;
static uint8_t menu_gyro_test_armed = 0U;
static uint16_t menu_gyro_test_arm_ticks = 0U;
static uint16_t menu_gyro_test_stale_updates =
    LINE_FOLLOW_GYRO_STALE_UPDATE_LIMIT;
static uint16_t menu_gyro_test_bias_samples = 0U;
static uint32_t menu_gyro_test_last_rate_frame = 0U;
static float menu_gyro_test_bias_dps = 0.0f;
static float menu_gyro_test_rate_dps = 0.0f;
static int16_t menu_gyro_test_command = 0;
static MenuMotorSelection menu_motor_selection = MENU_MOTOR_BOTH;
static MenuMotorMotion menu_motor_motion = MENU_MOTOR_STOPPED;
static uint8_t menu_stepper_target_valid = 0U;
static uint8_t menu_stepper_command_pending = 0U;
static uint8_t menu_stepper_position_valid = 0U;
static uint8_t menu_stepper_display_refresh_ticks = 0U;
static int32_t menu_stepper_target_cpos = 0L;
static int32_t menu_stepper_position = 0;
static uint32_t menu_stepper_position_sample_count = 0U;
static uint32_t menu_encoder_left_count = 0U;
static uint32_t menu_encoder_right_count = 0U;
static MenuEncoderState menu_encoder_state = MENU_ENCODER_READY;
static int32_t menu_edit_original = 0;
static CarParameters menu_working_parameters;
static uint16_t menu_rendered_screen = 0xFFFFU;

static void Menu_ShowLine(uint8_t page, const char *text)
{
    char padded_text[MENU_LINE_CHARACTERS + 1U];
    uint8_t position;

    for (position = 0U;
         position < MENU_LINE_CHARACTERS;
         ++position)
    {
        padded_text[position] = ' ';
    }
    padded_text[MENU_LINE_CHARACTERS] = '\0';

    if (text != 0)
    {
        position = 0U;
        while ((text[position] != '\0') &&
               (position < MENU_LINE_CHARACTERS))
        {
            padded_text[position] = text[position];
            ++position;
        }
    }

    OLED_ShowString(0U, page, padded_text);
}

/*
 * Clearing the whole OLED before every periodic redraw leaves the panel blank
 * long enough to be visible on the software-I2C connection.  Only clear when
 * the logical screen really changes; live values then overwrite their padded
 * text rows in place without flashing.
 */
static void Menu_BeginScreen(MenuMode mode, uint8_t variant)
{
    uint16_t screen = (uint16_t)(((uint16_t)mode << 8) | variant);

    if (screen != menu_rendered_screen)
    {
        OLED_Clear();
        menu_rendered_screen = screen;
    }
}

static void Menu_AppendChar(char *text,
                            uint8_t *position,
                            uint8_t maximum,
                            char character)
{
    if (*position < maximum)
    {
        text[*position] = character;
        ++(*position);
        text[*position] = '\0';
    }
}

static void Menu_AppendText(char *text,
                            uint8_t *position,
                            uint8_t maximum,
                            const char *addition)
{
    while ((*addition != '\0') && (*position < maximum))
    {
        Menu_AppendChar(text, position, maximum, *addition);
        ++addition;
    }
}

static void Menu_AppendUnsigned(char *text,
                                uint8_t *position,
                                uint8_t maximum,
                                uint32_t value)
{
    char reversed[10];
    uint8_t digit_count = 0U;

    do
    {
        reversed[digit_count] = (char)('0' + (value % 10U));
        ++digit_count;
        value /= 10U;
    }
    while ((value != 0U) && (digit_count < sizeof(reversed)));

    while (digit_count != 0U)
    {
        --digit_count;
        Menu_AppendChar(text,
                        position,
                        maximum,
                        reversed[digit_count]);
    }
}

static void Menu_AppendSignedInteger(char *text,
                                     uint8_t *position,
                                     uint8_t maximum,
                                     int32_t value)
{
    uint32_t magnitude;

    if (value < 0)
    {
        Menu_AppendChar(text, position, maximum, '-');
        magnitude = (uint32_t)(-(value + 1)) + 1U;
    }
    else
    {
        Menu_AppendChar(text, position, maximum, '+');
        magnitude = (uint32_t)value;
    }

    Menu_AppendUnsigned(text, position, maximum, magnitude);
}

static void Menu_AppendPidValue(char *text,
                                uint8_t *position,
                                uint8_t maximum,
                                int32_t value)
{
    uint32_t magnitude;

    if (value < 0)
    {
        Menu_AppendChar(text, position, maximum, '-');
        magnitude = (uint32_t)(-value);
    }
    else
    {
        magnitude = (uint32_t)value;
    }

    Menu_AppendUnsigned(text,
                        position,
                        maximum,
                        magnitude / 100U);
    Menu_AppendChar(text, position, maximum, '.');
    Menu_AppendChar(text,
                    position,
                    maximum,
                    (char)('0' + ((magnitude / 10U) % 10U)));
    Menu_AppendChar(text,
                    position,
                    maximum,
                    (char)('0' + (magnitude % 10U)));
}

static void Menu_AppendSignedTenths(char *text,
                                    uint8_t *position,
                                    uint8_t maximum,
                                    float value,
                                    uint8_t integer_digits)
{
    float magnitude;
    uint32_t integer_limit = 1U;
    uint32_t scaled_value;
    uint32_t integer_value;
    uint32_t divisor = 1U;
    uint8_t digit_index;

    if (value < 0.0f)
    {
        Menu_AppendChar(text, position, maximum, '-');
        magnitude = -value;
    }
    else
    {
        Menu_AppendChar(text, position, maximum, '+');
        magnitude = value;
    }

    for (digit_index = 0U;
         digit_index < integer_digits;
         ++digit_index)
    {
        integer_limit *= 10U;
    }

    scaled_value = (uint32_t)(magnitude * 10.0f + 0.5f);
    if (scaled_value >= (integer_limit * 10U))
    {
        scaled_value = integer_limit * 10U - 1U;
    }

    integer_value = scaled_value / 10U;
    for (digit_index = 1U;
         digit_index < integer_digits;
         ++digit_index)
    {
        divisor *= 10U;
    }

    for (digit_index = 0U;
         digit_index < integer_digits;
         ++digit_index)
    {
        Menu_AppendChar(
            text,
            position,
            maximum,
            (char)('0' + ((integer_value / divisor) % 10U)));
        if (divisor > 1U)
        {
            divisor /= 10U;
        }
    }

    Menu_AppendChar(text, position, maximum, '.');
    Menu_AppendChar(text,
                    position,
                    maximum,
                    (char)('0' + (scaled_value % 10U)));
}

static TaskPidParameters *Menu_GetOpenTaskPid(void)
{
    return CarConfig_GetTaskPid(&menu_working_parameters,
                                menu_open_task);
}

static int32_t *Menu_GetParameterValue(uint8_t parameter_item)
{
    TaskPidParameters *pid;

    if ((menu_open_task == (uint8_t)CAR_TASK_6) &&
        (parameter_item == MENU_TASK6_TARGET_ITEM))
    {
        return &menu_task6_target_tenths_cm;
    }

    pid = Menu_GetOpenTaskPid();
    if (parameter_item == 0U)
    {
        return &pid->kp_x100;
    }
    if (parameter_item == 1U)
    {
        return &pid->ki_x100;
    }
    if (parameter_item == 2U)
    {
        return &pid->kd_x100;
    }
    return &pid->speed;
}

static const MenuParameterDefinition *Menu_GetParameterDefinition(
    uint8_t parameter_item)
{
    if ((menu_open_task == (uint8_t)CAR_TASK_6) &&
        (parameter_item == MENU_TASK6_TARGET_ITEM))
    {
        return &menu_task6_target_definition;
    }
    return &menu_parameter_definitions[parameter_item];
}

static uint8_t Menu_GetTaskConfirmItem(void)
{
    if (menu_open_task == (uint8_t)CAR_TASK_3)
    {
        return 0U;
    }
    if (menu_open_task == (uint8_t)CAR_TASK_6)
    {
        return 5U;
    }
    return 4U;
}

static uint8_t Menu_GetTaskBackItem(void)
{
    return (uint8_t)(Menu_GetTaskConfirmItem() + 1U);
}

static uint8_t Menu_GetTaskItemCount(void)
{
    return (uint8_t)(Menu_GetTaskBackItem() + 1U);
}

static uint8_t Menu_IsTaskParameter(uint8_t item)
{
    if (menu_open_task == (uint8_t)CAR_TASK_3)
    {
        return 0U;
    }
    if (item < MENU_PID_PARAMETER_COUNT)
    {
        return 1U;
    }
    if ((menu_open_task == (uint8_t)CAR_TASK_6) &&
        (item == MENU_TASK6_TARGET_ITEM))
    {
        return 1U;
    }
    return 0U;
}

static void Menu_DrawMainItem(uint8_t page,
                              uint8_t item,
                              uint8_t selected)
{
    char text[MENU_LINE_CHARACTERS + 1U];
    uint8_t position = 0U;
    uint8_t task_number;

    text[0] = '\0';
    Menu_AppendChar(text,
                    &position,
                    MENU_LINE_CHARACTERS,
                    (selected != 0U) ? '-' : ' ');

    if (item < MENU_TASK_COUNT)
    {
        task_number = menu_task_numbers[item];
        Menu_AppendText(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        "TASK ");
        Menu_AppendUnsigned(text,
                            &position,
                            MENU_LINE_CHARACTERS,
                            task_number);
        if ((uint8_t)menu_working_parameters.selected_task ==
            task_number)
        {
            Menu_AppendText(text,
                            &position,
                            MENU_LINE_CHARACTERS,
                            " ACTIVE");
        }
    }
    else if (item == MENU_MAIN_GLOBAL_ITEM)
    {
        Menu_AppendText(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        "GLOBAL SET");
    }
    else if (item == MENU_MAIN_SAVE_ITEM)
    {
        Menu_AppendText(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        "SAVE ALL PARAM");
    }
    else if (item == MENU_MAIN_GYRO_ITEM)
    {
        Menu_AppendText(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        "GYRO DATA");
    }
    else if (item == MENU_MAIN_UART_ITEM)
    {
        Menu_AppendText(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        "ROS UART DATA");
    }
    else if (item == MENU_MAIN_MOTOR_ITEM)
    {
        Menu_AppendText(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                         "MOTOR TEST");
    }
    else if (item == MENU_MAIN_STEPPER_ITEM)
    {
        Menu_AppendText(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        "STEPPER TEST");
    }
    else if (item == MENU_MAIN_ENCODER_ITEM)
    {
        Menu_AppendText(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        "ENCODER TEST");
    }
    else
    {
        Menu_AppendText(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        "EXIT MENU");
    }

    Menu_ShowLine(page, text);
}

static void Menu_DrawMain(void)
{
    BallControlHostStatus host_status;
    const char *host_line;
    uint8_t first_item;
    uint8_t row;
    uint8_t item;

    first_item = (uint8_t)(
        (menu_main_item / MENU_VISIBLE_ITEMS) *
        MENU_VISIBLE_ITEMS);

    Menu_BeginScreen(MENU_MODE_MAIN, 0U);
    BallControl_GetHostStatus(&host_status);
    if (host_status.connected == 0U)
    {
        host_line = "PI:LOST ROS:STOP";
    }
    else if (host_status.program_running == 0U)
    {
        host_line = "PI:LINK ROS:BOOT";
    }
    else if ((BallControl_IsHostProgramReady() != 0U) &&
             (host_status.task_active != 0U))
    {
        host_line = "PI:LINK ROS:RUN";
    }
    else if (BallControl_IsHostProgramReady() != 0U)
    {
        host_line = "PI:LINK ROS:READY";
    }
    else
    {
        host_line = "PI:LINK ROS:WAIT";
    }
    Menu_ShowLine(0U, host_line);

    for (row = 0U; row < MENU_VISIBLE_ITEMS; ++row)
    {
        item = (uint8_t)(first_item + row);
        if (item < MENU_MAIN_ITEM_COUNT)
        {
            Menu_DrawMainItem((uint8_t)(2U + row * 2U),
                              item,
                              (item == menu_main_item) ? 1U : 0U);
        }
    }
}

static void Menu_DrawGlobal(void)
{
    char text[MENU_LINE_CHARACTERS + 1U];
    uint8_t position = 0U;

    Menu_BeginScreen(MENU_MODE_GLOBAL, 0U);
    Menu_ShowLine(0U,
                  (CarConfig_IsDirty() != 0U) ?
                  "GLOBAL UNSAVED" :
                  "GLOBAL SETTING");

    text[0] = '\0';
    Menu_AppendText(text,
                    &position,
                    MENU_LINE_CHARACTERS,
                    "START MS:");
    Menu_AppendUnsigned(
        text,
        &position,
        MENU_LINE_CHARACTERS,
        (uint32_t)menu_working_parameters.soft_start_duration_ms);
    Menu_ShowLine(2U, text);
    Menu_ShowLine(4U, "CAR TASK 4/5/6");
    Menu_ShowLine(6U, "K1 +500  K2 -500");
    Menu_ShowLine(7U, "K3 BACK SAVE IN MAIN");
}

static void Menu_DrawUart(void)
{
    BallControlUartStatus status;
    char text[MENU_LINE_CHARACTERS + 1U];
    uint8_t position;

    Menu_BeginScreen(MENU_MODE_UART, menu_uart_page);
    BallControl_GetUartStatus(&status);

    if (menu_uart_page == 0U)
    {
        Menu_ShowLine(0U, "ROS UART4 STATUS");

        position = 0U;
        text[0] = '\0';
        Menu_AppendText(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        (status.connected != 0U) ?
                        "LINK:ROS A:" : "LINK:NORMAL A:");
        if (status.valid_frame_count == 0UL)
        {
            Menu_AppendText(text,
                            &position,
                            MENU_LINE_CHARACTERS,
                            "--");
        }
        else
        {
            Menu_AppendUnsigned(text,
                                &position,
                                MENU_LINE_CHARACTERS,
                                status.last_frame_age_ms);
            if (status.connected == 0U)
            {
                Menu_AppendChar(text,
                                &position,
                                MENU_LINE_CHARACTERS,
                                '+');
            }
        }
        Menu_ShowLine(2U, text);

        position = 0U;
        text[0] = '\0';
        Menu_AppendText(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        "BYTE:");
        Menu_AppendUnsigned(text,
                            &position,
                            MENU_LINE_CHARACTERS,
                            status.received_byte_count % 1000000UL);
        Menu_AppendText(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        " FRM:");
        Menu_AppendUnsigned(text,
                            &position,
                            MENU_LINE_CHARACTERS,
                            status.valid_frame_count % 100000UL);
        Menu_ShowLine(4U, text);
    }
    else if (menu_uart_page == 1U)
    {
        Menu_ShowLine(0U, "ROS UART4 ERRORS");

        position = 0U;
        text[0] = '\0';
        Menu_AppendText(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        "BAD FRAME:");
        Menu_AppendUnsigned(text,
                            &position,
                            MENU_LINE_CHARACTERS,
                            status.invalid_frame_count % 1000000UL);
        Menu_ShowLine(2U, text);

        position = 0U;
        text[0] = '\0';
        Menu_AppendText(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        "HW ERROR:");
        Menu_AppendUnsigned(text,
                            &position,
                            MENU_LINE_CHARACTERS,
                            status.uart_error_count % 1000000UL);
        Menu_ShowLine(4U, text);
    }
    else
    {
        Menu_ShowLine(0U, "ROS UART4 LAST FRAME");
        if (status.valid_frame_count == 0UL)
        {
            Menu_ShowLine(2U, "NO VALID FRAME");
            Menu_ShowLine(4U, "WAITING FOR ROS DATA");
        }
        else
        {
            position = 0U;
            text[0] = '\0';
            if (status.last_frame_type == BALL_FRAME_TYPE_TASK_EVENT)
            {
                Menu_AppendText(text,
                                &position,
                                MENU_LINE_CHARACTERS,
                                "TASK:");
                Menu_AppendUnsigned(text,
                                    &position,
                                    MENU_LINE_CHARACTERS,
                                    status.last_task_number);
                Menu_AppendText(text,
                                &position,
                                MENU_LINE_CHARACTERS,
                                " EVT:");
                Menu_AppendUnsigned(text,
                                    &position,
                                    MENU_LINE_CHARACTERS,
                                    status.last_task_event);
            }
            else
            {
                Menu_AppendText(text,
                                &position,
                                MENU_LINE_CHARACTERS,
                                "TYPE:");
                Menu_AppendUnsigned(text,
                                    &position,
                                    MENU_LINE_CHARACTERS,
                                    status.last_frame_type);
                Menu_AppendText(text,
                                &position,
                                MENU_LINE_CHARACTERS,
                                " RPM:");
                Menu_AppendSignedInteger(text,
                                         &position,
                                         MENU_LINE_CHARACTERS,
                                         status.last_control_rpm);
            }
            Menu_ShowLine(2U, text);

            position = 0U;
            text[0] = '\0';
            Menu_AppendText(text,
                            &position,
                            MENU_LINE_CHARACTERS,
                            "SEQ:");
            Menu_AppendUnsigned(text,
                                &position,
                                MENU_LINE_CHARACTERS,
                                status.last_sequence);
            Menu_AppendText(
                text,
                &position,
                MENU_LINE_CHARACTERS,
                (status.last_frame_type == BALL_FRAME_TYPE_TASK_EVENT) ?
                " RESULT:" : " AUX:");
            Menu_AppendUnsigned(text,
                                &position,
                                MENU_LINE_CHARACTERS,
                                status.last_aux);
            Menu_ShowLine(4U, text);
        }
    }

    Menu_ShowLine(6U, "K4 NEXT       K3 BACK");
}

static void Menu_DrawTaskItem(uint8_t page,
                              uint8_t item,
                              uint8_t selected)
{
    char text[MENU_LINE_CHARACTERS + 1U];
    uint8_t position = 0U;
    int32_t *value;
    const MenuParameterDefinition *definition;

    text[0] = '\0';
    Menu_AppendChar(text,
                    &position,
                    MENU_LINE_CHARACTERS,
                    (selected != 0U) ? '-' : ' ');
    if (Menu_IsTaskParameter(item) != 0U)
    {
        definition = Menu_GetParameterDefinition(item);
        Menu_AppendText(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        definition->name);
        Menu_AppendChar(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        ':');
        value = Menu_GetParameterValue(item);
        if (item == MENU_TASK6_TARGET_ITEM)
        {
            Menu_AppendSignedTenths(text,
                                    &position,
                                    MENU_LINE_CHARACTERS,
                                    (float)(*value) / 10.0f,
                                    2U);
        }
        else if (item == 3U)
        {
            Menu_AppendUnsigned(text,
                                &position,
                                MENU_LINE_CHARACTERS,
                                (uint32_t)(*value));
        }
        else
        {
            Menu_AppendPidValue(text,
                                &position,
                                MENU_LINE_CHARACTERS,
                                *value);
        }
    }
    else if (item == Menu_GetTaskConfirmItem())
    {
        Menu_AppendText(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        "CONFIRM TASK");
    }
    else
    {
        Menu_AppendText(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        "BACK TO TASKS");
    }
    Menu_ShowLine(page, text);
}

static void Menu_DrawTask(void)
{
    char title[MENU_LINE_CHARACTERS + 1U];
    uint8_t position = 0U;
    uint8_t first_item;
    uint8_t row;
    uint8_t item;

    title[0] = '\0';
    Menu_AppendText(title,
                    &position,
                    MENU_LINE_CHARACTERS,
                    "TASK ");
    Menu_AppendUnsigned(title,
                        &position,
                        MENU_LINE_CHARACTERS,
                        menu_open_task);
    Menu_AppendText(title,
                    &position,
                    MENU_LINE_CHARACTERS,
                    (menu_open_task == (uint8_t)CAR_TASK_3) ?
                    " HOST CTRL" : " PARAM");

    first_item = (uint8_t)(
        (menu_task_item / MENU_VISIBLE_ITEMS) *
        MENU_VISIBLE_ITEMS);
    Menu_BeginScreen(MENU_MODE_TASK, 0U);
    Menu_ShowLine(0U, title);
    for (row = 0U; row < MENU_VISIBLE_ITEMS; ++row)
    {
        item = (uint8_t)(first_item + row);
        if (item < Menu_GetTaskItemCount())
        {
            Menu_DrawTaskItem((uint8_t)(2U + row * 2U),
                              item,
                              (item == menu_task_item) ? 1U : 0U);
        }
    }
}

static void Menu_DrawEdit(void)
{
    char text[MENU_LINE_CHARACTERS + 1U];
    uint8_t position = 0U;
    int32_t *value;
    const MenuParameterDefinition *definition;

    Menu_BeginScreen(MENU_MODE_EDIT, 0U);
    definition = Menu_GetParameterDefinition(menu_task_item);
    text[0] = '\0';
    Menu_AppendText(text,
                    &position,
                    MENU_LINE_CHARACTERS,
                    "TASK ");
    Menu_AppendUnsigned(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        menu_open_task);
    Menu_AppendChar(text, &position, MENU_LINE_CHARACTERS, ' ');
    Menu_AppendText(text,
                    &position,
                    MENU_LINE_CHARACTERS,
                    definition->name);
    Menu_ShowLine(0U, text);

    position = 0U;
    text[0] = '\0';
    Menu_AppendText(text,
                    &position,
                    MENU_LINE_CHARACTERS,
                    "VALUE:");
    value = Menu_GetParameterValue(menu_task_item);
    if (menu_task_item == MENU_TASK6_TARGET_ITEM)
    {
        Menu_AppendSignedTenths(text,
                                &position,
                                MENU_LINE_CHARACTERS,
                                (float)(*value) / 10.0f,
                                2U);
        Menu_AppendText(text, &position, MENU_LINE_CHARACTERS, " CM");
    }
    else if (menu_task_item == 3U)
    {
        Menu_AppendUnsigned(text,
                            &position,
                            MENU_LINE_CHARACTERS,
                            (uint32_t)(*value));
    }
    else
    {
        Menu_AppendPidValue(text,
                            &position,
                            MENU_LINE_CHARACTERS,
                            *value);
    }
    Menu_ShowLine(2U, text);
    Menu_ShowLine(4U, "K1 UP  K2 DOWN");
    Menu_ShowLine(6U, "K4 OK  K3 CANCEL");
}

static void Menu_DrawTaskConfirm(void)
{
    char text[MENU_LINE_CHARACTERS + 1U];
    uint8_t position = 0U;

    Menu_BeginScreen(MENU_MODE_TASK_CONFIRM, 0U);
    text[0] = '\0';
    Menu_AppendText(text, &position, MENU_LINE_CHARACTERS, "CONFIRM TASK ");
    Menu_AppendUnsigned(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        menu_open_task);
    Menu_ShowLine(0U, text);

    if (menu_open_task == (uint8_t)CAR_TASK_6)
    {
        position = 0U;
        text[0] = '\0';
        Menu_AppendText(text, &position, MENU_LINE_CHARACTERS, "TARGET:");
        Menu_AppendSignedTenths(text,
                                &position,
                                MENU_LINE_CHARACTERS,
                                (float)menu_task6_target_tenths_cm / 10.0f,
                                2U);
        Menu_AppendText(text, &position, MENU_LINE_CHARACTERS, " CM");
        Menu_ShowLine(2U, text);
    }
    else
    {
        Menu_ShowLine(2U, "TARGET: TASK DEFAULT");
    }

    Menu_ShowLine(4U,
                  (BallControl_IsHostProgramReady() != 0U) ?
                  "HOST READY" : "WAIT PI/ROS READY");
    Menu_ShowLine(6U, "K4 YES  K3 CANCEL");
}

static void Menu_DrawExitConfirm(void)
{
    Menu_BeginScreen(MENU_MODE_EXIT_CONFIRM, 0U);
    Menu_ShowLine(0U, "UNSAVED PARAM");
    Menu_ShowLine(2U, "K4 SAVE AND EXIT");
    Menu_ShowLine(4U, "K3 EXIT NO SAVE");
    Menu_ShowLine(6U, "K1 BACK");
}

static void Menu_DrawGyroValue(char *text,
                               uint8_t *position,
                               float value,
                               uint8_t integer_digits,
                               uint8_t valid)
{
    if (valid != 0U)
    {
        Menu_AppendSignedTenths(text,
                                position,
                                MENU_LINE_CHARACTERS,
                                value,
                                integer_digits);
    }
    else if (integer_digits == 4U)
    {
        Menu_AppendText(text,
                        position,
                        MENU_LINE_CHARACTERS,
                        "-----.-");
    }
    else if (integer_digits == 3U)
    {
        Menu_AppendText(text,
                        position,
                        MENU_LINE_CHARACTERS,
                        "----.-");
    }
    else
    {
        Menu_AppendText(text,
                        position,
                        MENU_LINE_CHARACTERS,
                        "---.-");
    }
}

static void Menu_StopGyroTest(void)
{
    menu_gyro_test_armed = 0U;
    menu_gyro_test_arm_ticks = 0U;
    menu_gyro_test_rate_dps = 0.0f;
    menu_gyro_test_command = 0;
    Motor_StopAll();
}

static void Menu_ResetGyroTestCalibration(void)
{
    JY901S_Data imu;

    Menu_StopGyroTest();
    (void)JY901S_GetData(&imu);
    menu_gyro_test_last_rate_frame =
        imu.angular_velocity_frame_count;
    menu_gyro_test_stale_updates =
        LINE_FOLLOW_GYRO_STALE_UPDATE_LIMIT;
    menu_gyro_test_bias_samples = 0U;
    menu_gyro_test_bias_dps = 0.0f;
}

static uint8_t Menu_GyroTestReady(void)
{
    return ((menu_gyro_test_bias_samples >=
             LINE_FOLLOW_GYRO_BIAS_MIN_SAMPLES) &&
            (menu_gyro_test_stale_updates <
             LINE_FOLLOW_GYRO_STALE_UPDATE_LIMIT)) ? 1U : 0U;
}

static void Menu_UpdateGyroTestSample(void)
{
    const CarParameters *parameters = CarConfig_Get();
    JY901S_Data imu;
    float corrected_rate;
    float command_float;

    (void)JY901S_GetData(&imu);
    if (((imu.valid_flags & JY901S_DATA_ANGULAR_VELOCITY) == 0U) ||
        (imu.angular_velocity_frame_count ==
         menu_gyro_test_last_rate_frame))
    {
        if (menu_gyro_test_stale_updates <
            LINE_FOLLOW_GYRO_STALE_UPDATE_LIMIT)
        {
            ++menu_gyro_test_stale_updates;
        }
        if (menu_gyro_test_stale_updates >=
            LINE_FOLLOW_GYRO_STALE_UPDATE_LIMIT)
        {
            Menu_StopGyroTest();
        }
        return;
    }

    menu_gyro_test_last_rate_frame =
        imu.angular_velocity_frame_count;
    menu_gyro_test_stale_updates = 0U;

    if (menu_gyro_test_armed == 0U)
    {
        if (menu_gyro_test_bias_samples == 0U)
        {
            menu_gyro_test_bias_dps =
                imu.angular_velocity_z_dps;
        }
        else
        {
            menu_gyro_test_bias_dps +=
                LINE_FOLLOW_GYRO_BIAS_NEW_WEIGHT *
                (imu.angular_velocity_z_dps -
                 menu_gyro_test_bias_dps);
        }
        if (menu_gyro_test_bias_samples <
            LINE_FOLLOW_GYRO_BIAS_SAMPLE_LIMIT)
        {
            ++menu_gyro_test_bias_samples;
        }
        menu_gyro_test_rate_dps = 0.0f;
        menu_gyro_test_command = 0;
        return;
    }

    if (Menu_GyroTestReady() == 0U)
    {
        Menu_StopGyroTest();
        return;
    }

    corrected_rate =
        imu.angular_velocity_z_dps - menu_gyro_test_bias_dps;
    if ((corrected_rate >
         -LINE_FOLLOW_GYRO_RATE_DEADBAND_DPS) &&
        (corrected_rate <
         LINE_FOLLOW_GYRO_RATE_DEADBAND_DPS))
    {
        corrected_rate = 0.0f;
    }

    menu_gyro_test_rate_dps =
        LINE_FOLLOW_GYRO_FILTER_NEW_WEIGHT * corrected_rate +
        (1.0f - LINE_FOLLOW_GYRO_FILTER_NEW_WEIGHT) *
        menu_gyro_test_rate_dps;
    command_float =
        ((float)parameters->gyro_damping_x100 / 100.0f) *
        menu_gyro_test_rate_dps;

    if (command_float > (float)MENU_GYRO_TEST_MAX_PWM)
    {
        command_float = (float)MENU_GYRO_TEST_MAX_PWM;
    }
    if (command_float < -(float)MENU_GYRO_TEST_MAX_PWM)
    {
        command_float = -(float)MENU_GYRO_TEST_MAX_PWM;
    }

    menu_gyro_test_command =
        (command_float >= 0.0f) ?
        (int16_t)(command_float + 0.5f) :
        (int16_t)(command_float - 0.5f);
    Motor_SetPair(menu_gyro_test_command,
                  (int16_t)(-menu_gyro_test_command));
}

static void Menu_DrawGyroTestData(void)
{
    const CarParameters *parameters = CarConfig_Get();
    char text[MENU_LINE_CHARACTERS + 1U];
    uint8_t position;
    uint8_t ready = Menu_GyroTestReady();
    int32_t command_magnitude =
        (int32_t)menu_gyro_test_command;

    text[0] = '\0';
    position = 0U;
    Menu_AppendText(text,
                    &position,
                    MENU_LINE_CHARACTERS,
                    "DAMP TEST ");
    if (menu_gyro_test_armed != 0U)
    {
        Menu_AppendText(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        "ARMED");
    }
    else
    {
        Menu_AppendText(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        (ready != 0U) ? "READY" : "WAIT");
    }
    Menu_ShowLine(0U, text);

    text[0] = '\0';
    position = 0U;
    Menu_AppendText(text,
                    &position,
                    MENU_LINE_CHARACTERS,
                    "GZ:");
    Menu_DrawGyroValue(text,
                       &position,
                       menu_gyro_test_rate_dps,
                       4U,
                       ready);
    Menu_AppendText(text,
                    &position,
                    MENU_LINE_CHARACTERS,
                    " K:");
    if (parameters->gyro_damping_x100 >= 0)
    {
        Menu_AppendChar(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        '+');
    }
    Menu_AppendPidValue(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        parameters->gyro_damping_x100);
    Menu_ShowLine(2U, text);

    if (command_magnitude < 0)
    {
        command_magnitude = -command_magnitude;
    }
    text[0] = '\0';
    position = 0U;
    Menu_AppendText(text,
                    &position,
                    MENU_LINE_CHARACTERS,
                    "CMD:");
    Menu_AppendChar(text,
                    &position,
                    MENU_LINE_CHARACTERS,
                    (menu_gyro_test_command < 0) ? '-' : '+');
    Menu_AppendUnsigned(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        (uint32_t)command_magnitude);
    if (menu_gyro_test_command > 0)
    {
        Menu_AppendText(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        " L+ R-");
    }
    else if (menu_gyro_test_command < 0)
    {
        Menu_AppendText(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        " L- R+");
    }
    else
    {
        Menu_AppendText(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        " STOP");
    }
    Menu_ShowLine(4U, text);
}

static void Menu_DrawGyroSettingData(void)
{
    const CarParameters *parameters = CarConfig_Get();
    char text[MENU_LINE_CHARACTERS + 1U];
    uint8_t position = 0U;

    Menu_ShowLine(0U, "GYRO SETTING");

    text[0] = '\0';
    Menu_AppendText(text,
                    &position,
                    MENU_LINE_CHARACTERS,
                    "GLOBAL K:");
    if (parameters->gyro_damping_x100 >= 0)
    {
        Menu_AppendChar(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        '+');
    }
    Menu_AppendPidValue(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        parameters->gyro_damping_x100);
    Menu_ShowLine(2U, text);
    Menu_ShowLine(4U, "TASK 2/4/5/6");
}

static void Menu_DrawGyroData(void)
{
    JY901S_Data imu;
    char text[MENU_LINE_CHARACTERS + 1U];
    uint8_t position;
    uint8_t valid_flags;
    uint8_t angle_valid;
    uint8_t rate_valid;

    if (menu_gyro_page == MENU_GYRO_DAMP_TEST_PAGE)
    {
        Menu_DrawGyroTestData();
        return;
    }
    if (menu_gyro_page == MENU_GYRO_SETTING_PAGE)
    {
        Menu_DrawGyroSettingData();
        return;
    }

    valid_flags = JY901S_GetData(&imu);
    angle_valid =
        ((valid_flags & JY901S_DATA_ANGLE) != 0U) ? 1U : 0U;
    rate_valid =
        ((valid_flags & JY901S_DATA_ANGULAR_VELOCITY) != 0U) ? 1U : 0U;

    text[0] = '\0';
    position = 0U;
    Menu_AppendText(text,
                    &position,
                    MENU_LINE_CHARACTERS,
                    (menu_gyro_page == 0U) ?
                    "JY901S ANGLE" :
                    "JY901S GYRO");
    Menu_AppendText(text,
                    &position,
                    MENU_LINE_CHARACTERS,
                    (menu_gyro_receiving != 0U) ?
                    " RX:OK" :
                    " RX:WAIT");
    Menu_ShowLine(0U, text);

    text[0] = '\0';
    position = 0U;
    if (menu_gyro_page == 0U)
    {
        Menu_AppendText(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        "R:");
        Menu_DrawGyroValue(text,
                           &position,
                           imu.roll_deg,
                           3U,
                           angle_valid);
        Menu_AppendText(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        " P:");
        Menu_DrawGyroValue(text,
                           &position,
                           imu.pitch_deg,
                           3U,
                           angle_valid);
    }
    else
    {
        Menu_AppendText(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        "GX:");
        Menu_DrawGyroValue(text,
                           &position,
                           imu.angular_velocity_x_dps,
                           4U,
                           rate_valid);
        Menu_AppendText(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        " GY:");
        Menu_DrawGyroValue(text,
                           &position,
                           imu.angular_velocity_y_dps,
                           4U,
                           rate_valid);
    }
    Menu_ShowLine(2U, text);

    text[0] = '\0';
    position = 0U;
    if (menu_gyro_page == 0U)
    {
        Menu_AppendText(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        "Y:");
        Menu_DrawGyroValue(text,
                           &position,
                           imu.yaw_deg,
                           3U,
                           angle_valid);
        Menu_AppendText(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        " T:");
        Menu_DrawGyroValue(text,
                           &position,
                           imu.temperature_c,
                           2U,
                           (valid_flags != 0U) ? 1U : 0U);
    }
    else
    {
        Menu_AppendText(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        "GZ:");
        Menu_DrawGyroValue(text,
                           &position,
                           imu.angular_velocity_z_dps,
                           4U,
                           rate_valid);
    }
    Menu_ShowLine(4U, text);
}

static void Menu_DrawGyro(void)
{
    Menu_BeginScreen(MENU_MODE_GYRO, menu_gyro_page);
    Menu_DrawGyroData();
    if (menu_gyro_page == MENU_GYRO_DAMP_TEST_PAGE)
    {
        Menu_ShowLine(6U, "K1 ARM  K2 STOP");
        Menu_ShowLine(7U, "K4 PAGE  K3 BACK");
    }
    else if (menu_gyro_page == MENU_GYRO_SETTING_PAGE)
    {
        Menu_ShowLine(6U, "K1 +0.01 K2 -0.01");
        Menu_ShowLine(7U, "K4 PAGE  K3 BACK");
    }
    else
    {
        Menu_ShowLine(6U, "K4 PAGE  K3 BACK");
    }
}

static void Menu_UpdateGyroReception(void)
{
    JY901S_Data imu;

    (void)JY901S_GetData(&imu);
    if (imu.valid_frame_count != menu_gyro_last_frame_count)
    {
        menu_gyro_last_frame_count = imu.valid_frame_count;
        menu_gyro_stale_refreshes = 0U;
        menu_gyro_receiving = 1U;
    }
    else
    {
        if (menu_gyro_stale_refreshes <
            MENU_GYRO_STALE_REFRESHES)
        {
            ++menu_gyro_stale_refreshes;
        }
        if (menu_gyro_stale_refreshes >=
            MENU_GYRO_STALE_REFRESHES)
        {
            menu_gyro_receiving = 0U;
        }
    }
}

static const char *Menu_GetMotorSelectionText(void)
{
    if (menu_motor_selection == MENU_MOTOR_LEFT)
    {
        return "LEFT";
    }
    if (menu_motor_selection == MENU_MOTOR_RIGHT)
    {
        return "RIGHT";
    }
    return "BOTH";
}

static const char *Menu_GetMotorMotionText(void)
{
    if (menu_motor_motion == MENU_MOTOR_FORWARD)
    {
        return "FWD";
    }
    if (menu_motor_motion == MENU_MOTOR_REVERSE)
    {
        return "REV";
    }
    return "STOP";
}

static void Menu_DrawMotor(void)
{
    char text[MENU_LINE_CHARACTERS + 1U];
    uint8_t position = 0U;

    Menu_BeginScreen(MENU_MODE_MOTOR, 0U);
    text[0] = '\0';
    Menu_AppendText(text,
                    &position,
                    MENU_LINE_CHARACTERS,
                    "MOTOR TEST ");
    Menu_AppendUnsigned(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        MOTOR_TEST_DEFAULT_SPEED);
    Menu_AppendChar(text,
                    &position,
                    MENU_LINE_CHARACTERS,
                    '%');
    Menu_ShowLine(0U, text);

    position = 0U;
    text[0] = '\0';
    Menu_AppendText(text,
                    &position,
                    MENU_LINE_CHARACTERS,
                    Menu_GetMotorSelectionText());
    Menu_AppendChar(text,
                    &position,
                    MENU_LINE_CHARACTERS,
                    ':');
    Menu_AppendText(text,
                    &position,
                    MENU_LINE_CHARACTERS,
                    Menu_GetMotorMotionText());
    Menu_ShowLine(2U, text);
    Menu_ShowLine(4U, "HOLD K1 FWD K2 REV");
    Menu_ShowLine(6U, "K4 SELECT K3 BACK");
}

static const char *Menu_GetStepperReplyText(void)
{
    uint8_t limit_state = Stepper_GetLimitState();
    uint8_t status = Stepper_GetLastResponseStatus();

    if (limit_state == STEPPER_LIMIT_UPPER)
    {
        return "UPLIM";
    }
    if (limit_state == STEPPER_LIMIT_LOWER)
    {
        return "DNLIM";
    }
    if (limit_state == STEPPER_LIMIT_POSITION_UNKNOWN)
    {
        return "NOPOS";
    }
    if (status == STEPPER_RESPONSE_OK)
    {
        return "OK";
    }
    if (status == STEPPER_RESPONSE_BLOCKED)
    {
        return "BLOCK";
    }
    if (status == STEPPER_RESPONSE_ERROR)
    {
        return "ERR";
    }
    return "WAIT";
}

static const char *Menu_GetStepperMotionText(void)
{
    int32_t error;

    if (menu_stepper_target_valid == 0U)
    {
        return "IDLE";
    }
    if ((menu_stepper_command_pending != 0U) ||
        (menu_stepper_position_valid == 0U))
    {
        return "WAIT";
    }

    error = menu_stepper_target_cpos - menu_stepper_position;
    if ((error >= -MENU_STEPPER_TEST_DEADBAND_CPOS) &&
        (error <= MENU_STEPPER_TEST_DEADBAND_CPOS))
    {
        return "HOLD";
    }
    return "MOVE";
}

static void Menu_DrawStepperData(void)
{
    char text[MENU_LINE_CHARACTERS + 1U];
    uint8_t position;

    position = 0U;
    text[0] = '\0';
    Menu_AppendText(text, &position, MENU_LINE_CHARACTERS, "POS CTRL ");
    Menu_AppendUnsigned(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        MENU_STEPPER_TEST_SPEED_RPM);
    Menu_AppendText(text, &position, MENU_LINE_CHARACTERS, "RPM");
    Menu_ShowLine(0U, text);

    position = 0U;
    text[0] = '\0';
    Menu_AppendText(text, &position, MENU_LINE_CHARACTERS, "T:");
    if (menu_stepper_target_valid != 0U)
    {
        Menu_AppendSignedInteger(text,
                                 &position,
                                 MENU_LINE_CHARACTERS,
                                 menu_stepper_target_cpos);
    }
    else
    {
        Menu_AppendText(text, &position, MENU_LINE_CHARACTERS, "----");
    }
    Menu_AppendText(text, &position, MENU_LINE_CHARACTERS, " P:");
    if (menu_stepper_position_valid != 0U)
    {
        Menu_AppendSignedInteger(text,
                                 &position,
                                 MENU_LINE_CHARACTERS,
                                 menu_stepper_position);
    }
    else
    {
        Menu_AppendText(text, &position, MENU_LINE_CHARACTERS, "WAIT");
    }
    Menu_ShowLine(2U, text);

    position = 0U;
    text[0] = '\0';
    Menu_AppendText(text,
                    &position,
                    MENU_LINE_CHARACTERS,
                    Menu_GetStepperMotionText());
    Menu_AppendText(text, &position, MENU_LINE_CHARACTERS, " ");
    Menu_AppendText(text,
                    &position,
                    MENU_LINE_CHARACTERS,
                    Menu_GetStepperReplyText());
    Menu_AppendText(text, &position, MENU_LINE_CHARACTERS, " RX:");
    Menu_AppendUnsigned(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        Stepper_GetResponseCount());
    Menu_ShowLine(4U, text);
    Menu_ShowLine(6U, "K1+ K2- K4ZERO K3BK");
}

static void Menu_DrawStepper(void)
{
    Menu_BeginScreen(MENU_MODE_STEPPER, 0U);
    Menu_DrawStepperData();
}

static void Menu_DrawEncoderData(void)
{
    char text[MENU_LINE_CHARACTERS + 1U];
    uint8_t position;
    uint32_t average_count;

    average_count = (menu_encoder_left_count / 2U) +
                    (menu_encoder_right_count / 2U) +
                    (((menu_encoder_left_count & 1U) +
                      (menu_encoder_right_count & 1U)) / 2U);

    position = 0U;
    text[0] = '\0';
    Menu_AppendText(text,
                    &position,
                    MENU_LINE_CHARACTERS,
                    "AVG COUNT:");
    Menu_AppendUnsigned(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        average_count);
    Menu_ShowLine(1U, text);

    position = 0U;
    text[0] = '\0';
    Menu_AppendText(text,
                    &position,
                    MENU_LINE_CHARACTERS,
                    "LEFT COUNT:");
    Menu_AppendUnsigned(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        menu_encoder_left_count);
    Menu_ShowLine(2U, text);

    position = 0U;
    text[0] = '\0';
    Menu_AppendText(text,
                    &position,
                    MENU_LINE_CHARACTERS,
                    "RIGHT COUNT:");
    Menu_AppendUnsigned(text,
                        &position,
                        MENU_LINE_CHARACTERS,
                        menu_encoder_right_count);
    Menu_ShowLine(4U, text);
}

static void Menu_DrawEncoder(void)
{
    Menu_BeginScreen(MENU_MODE_ENCODER, 0U);
    if (menu_encoder_state == MENU_ENCODER_RUNNING)
    {
        Menu_ShowLine(0U, "ENCODER MEASURING");
    }
    else if (menu_encoder_state == MENU_ENCODER_DONE)
    {
        Menu_ShowLine(0U, "ENCODER RESULT");
    }
    else if (menu_encoder_state == MENU_ENCODER_ERROR)
    {
        Menu_ShowLine(0U, "ENCODER SENSOR ERR");
    }
    else
    {
        Menu_ShowLine(0U, "ENCODER READY");
    }
    Menu_DrawEncoderData();
    Menu_ShowLine(6U, "K1 START  K2 STOP");
    Menu_ShowLine(7U, "K3 BACK");
}

static void Menu_CopyEncoderCounts(void)
{
    menu_encoder_left_count =
        LineFollow_GetLeftEncoderCounts();
    menu_encoder_right_count =
        LineFollow_GetRightEncoderCounts();
}

static void Menu_ApplyMotorTest(void)
{
    MotorTestCommand command = MOTOR_TEST_STOP;

    if (menu_motor_motion == MENU_MOTOR_FORWARD)
    {
        if (menu_motor_selection == MENU_MOTOR_LEFT)
        {
            command = MOTOR_TEST_LEFT_FORWARD;
        }
        else if (menu_motor_selection == MENU_MOTOR_RIGHT)
        {
            command = MOTOR_TEST_RIGHT_FORWARD;
        }
        else
        {
            command = MOTOR_TEST_BOTH_FORWARD;
        }
    }
    else if (menu_motor_motion == MENU_MOTOR_REVERSE)
    {
        if (menu_motor_selection == MENU_MOTOR_LEFT)
        {
            command = MOTOR_TEST_LEFT_REVERSE;
        }
        else if (menu_motor_selection == MENU_MOTOR_RIGHT)
        {
            command = MOTOR_TEST_RIGHT_REVERSE;
        }
        else
        {
            command = MOTOR_TEST_BOTH_REVERSE;
        }
    }

    Motor_Test(command);
}

static void Menu_StartNotice(const char *line_1,
                             const char *line_2,
                             uint8_t exit_after_notice)
{
    menu_mode = MENU_MODE_NOTICE;
    Menu_BeginScreen(MENU_MODE_NOTICE, 0U);
    Menu_ShowLine(0U, line_1);
    Menu_ShowLine(2U, line_2);
    Menu_ShowLine(6U, "PLEASE WAIT");
    menu_notice_ticks = MENU_NOTICE_TICKS;
    menu_exit_after_notice = exit_after_notice;
}

static void Menu_Save(uint8_t exit_after_save)
{
    CarConfigSaveResult save_result;

    CarConfig_Apply(&menu_working_parameters);
    menu_working_parameters = *CarConfig_Get();
    save_result = CarConfig_Save();
    if (save_result == CAR_CONFIG_SAVE_OK)
    {
        Menu_StartNotice("ALL PARAM SAVED",
                         "RESET SAFE",
                         exit_after_save);
    }
    else
    {
        Menu_StartNotice("SAVE FAILED",
                         "PARAM STILL ACTIVE",
                         0U);
    }
}

static void Menu_RequestExit(void)
{
    Motor_StopAll();
    if (CarConfig_IsDirty() != 0U)
    {
        menu_mode = MENU_MODE_EXIT_CONFIRM;
        Menu_DrawExitConfirm();
    }
    else
    {
        menu_active = 0U;
    }
}

static void Menu_Enter(void)
{
    uint8_t task_index;

    BallControl_Stop();
    LineFollow_Stop();
    Motor_StopAll();
    menu_working_parameters = *CarConfig_Get();
    menu_main_item = 0U;
    menu_task_item = 0U;
    menu_open_task =
        (uint8_t)menu_working_parameters.selected_task;
    for (task_index = 0U; task_index < MENU_TASK_COUNT; ++task_index)
    {
        if (menu_task_numbers[task_index] == menu_open_task)
        {
            menu_main_item = task_index;
            break;
        }
    }
    menu_mode = MENU_MODE_MAIN;
    menu_repeat_ticks = 0U;
    menu_repeat_key = KEY_NONE_PRESSED;
    menu_page_refresh_ticks = 0U;
    menu_active = 1U;
    Menu_DrawMain();
}

static void Menu_OpenTask(uint8_t task_number)
{
    menu_open_task = task_number;
    menu_task_item = 0U;
    menu_mode = MENU_MODE_TASK;
    Menu_DrawTask();
}

static void Menu_OpenGlobal(void)
{
    menu_mode = MENU_MODE_GLOBAL;
    Menu_DrawGlobal();
}

static void Menu_OpenGyro(void)
{
    JY901S_Data imu;

    menu_gyro_page = 0U;
    menu_page_refresh_ticks = 0U;
    menu_gyro_stale_refreshes = 0U;
    (void)JY901S_GetData(&imu);
    menu_gyro_last_frame_count = imu.valid_frame_count;
    menu_gyro_receiving =
        (imu.valid_frame_count != 0U) ? 1U : 0U;
    Menu_ResetGyroTestCalibration();
    menu_mode = MENU_MODE_GYRO;
    Menu_DrawGyro();
}

static void Menu_OpenUart(void)
{
    menu_uart_page = 0U;
    menu_page_refresh_ticks = 0U;
    menu_mode = MENU_MODE_UART;
    Menu_DrawUart();
}

static void Menu_OpenMotor(void)
{
    Motor_StopAll();
    menu_motor_selection = MENU_MOTOR_BOTH;
    menu_motor_motion = MENU_MOTOR_STOPPED;
    menu_mode = MENU_MODE_MOTOR;
    Menu_DrawMotor();
}

static void Menu_OpenStepper(void)
{
    Motor_StopAll();
    Stepper_Init();
    Stepper_ClearResponseCount();
    menu_stepper_target_valid = 0U;
    menu_stepper_command_pending = 0U;
    menu_stepper_position_valid = 0U;
    menu_stepper_display_refresh_ticks = 0U;
    menu_stepper_target_cpos = 0L;
    menu_stepper_position = 0;
    menu_stepper_position_sample_count = 0U;
    menu_page_refresh_ticks = 0U;
    menu_mode = MENU_MODE_STEPPER;
    Menu_DrawStepper();
}

static void Menu_CloseStepper(void)
{
    Stepper_Shutdown();
    menu_stepper_target_valid = 0U;
    menu_stepper_command_pending = 0U;

    /*
     * The UART connector's pin 4/5/6 temporarily hold the CN3 channel in a
     * static non-driving state. Restore its PWM/direction configuration.
     */
    Motor_Init();
}

static void Menu_OpenEncoder(void)
{
    Motor_StopAll();
    (void)Encoder_Left_Get();
    (void)Encoder_Right_Get();
    menu_encoder_left_count = 0U;
    menu_encoder_right_count = 0U;
    menu_encoder_state = MENU_ENCODER_READY;
    menu_page_refresh_ticks = 0U;
    menu_mode = MENU_MODE_ENCODER;
    Menu_DrawEncoder();
}

static void Menu_StartEncoderMeasurement(void)
{
    Motor_StopAll();
    menu_encoder_left_count = 0U;
    menu_encoder_right_count = 0U;
    menu_page_refresh_ticks = 0U;

    LineFollow_StartEncoderTest();
    Menu_CopyEncoderCounts();
    menu_encoder_state =
        (LineFollow_GetState() == LINE_FOLLOW_TRACKING) ?
        MENU_ENCODER_RUNNING : MENU_ENCODER_ERROR;
    Menu_DrawEncoder();
}

static void Menu_StopEncoderMeasurement(void)
{
    LineFollow_StopEncoderTest();
    Menu_CopyEncoderCounts();
    menu_encoder_state = MENU_ENCODER_DONE;
    Menu_DrawEncoder();
}

static void Menu_AdjustParameter(int8_t direction)
{
    const MenuParameterDefinition *definition;
    int32_t *value;
    int32_t new_value;

    definition = Menu_GetParameterDefinition(menu_task_item);
    value = Menu_GetParameterValue(menu_task_item);
    new_value = *value + (int32_t)direction * definition->step;
    if (new_value < definition->minimum)
    {
        new_value = definition->minimum;
    }
    if (new_value > definition->maximum)
    {
        new_value = definition->maximum;
    }
    if (new_value != *value)
    {
        *value = new_value;
        Menu_DrawEdit();
    }
}

static void Menu_UpdateRepeat(uint8_t key_state,
                              uint8_t newly_pressed)
{
    uint8_t direction_key = KEY_NONE_PRESSED;
    int8_t direction = 0;

    if (key_state == KEY_1_PRESSED)
    {
        direction_key = KEY_1_PRESSED;
        direction = 1;
    }
    else if (key_state == KEY_2_PRESSED)
    {
        direction_key = KEY_2_PRESSED;
        direction = -1;
    }

    if (direction_key == KEY_NONE_PRESSED)
    {
        menu_repeat_key = KEY_NONE_PRESSED;
        menu_repeat_ticks = 0U;
        return;
    }

    if ((newly_pressed & direction_key) != 0U)
    {
        menu_repeat_key = direction_key;
        menu_repeat_ticks = 0U;
        Menu_AdjustParameter(direction);
        return;
    }

    if (menu_repeat_key != direction_key)
    {
        menu_repeat_key = direction_key;
        menu_repeat_ticks = 0U;
        return;
    }

    if (menu_repeat_ticks < 0xFFFFU)
    {
        ++menu_repeat_ticks;
    }
    if ((menu_repeat_ticks == MENU_REPEAT_DELAY_TICKS) ||
        ((menu_repeat_ticks > MENU_REPEAT_DELAY_TICKS) &&
         (((menu_repeat_ticks - MENU_REPEAT_DELAY_TICKS) %
           MENU_REPEAT_INTERVAL_TICKS) == 0U)))
    {
        Menu_AdjustParameter(direction);
    }
}

static void Menu_AdjustSoftStart(int8_t direction)
{
    int32_t new_duration =
        menu_working_parameters.soft_start_duration_ms +
        (int32_t)direction * MENU_SOFT_START_STEP_MS;

    if (new_duration < CAR_CONFIG_SOFT_START_MIN_MS)
    {
        new_duration = CAR_CONFIG_SOFT_START_MIN_MS;
    }
    if (new_duration > CAR_CONFIG_SOFT_START_MAX_MS)
    {
        new_duration = CAR_CONFIG_SOFT_START_MAX_MS;
    }
    if (new_duration !=
        menu_working_parameters.soft_start_duration_ms)
    {
        menu_working_parameters.soft_start_duration_ms =
            new_duration;
        CarConfig_Apply(&menu_working_parameters);
        menu_working_parameters = *CarConfig_Get();
        Menu_DrawGlobal();
    }
}

static void Menu_UpdateGlobal(uint8_t newly_pressed)
{
    if ((newly_pressed & KEY_3_PRESSED) != 0U)
    {
        menu_mode = MENU_MODE_MAIN;
        Menu_DrawMain();
    }
    else if ((newly_pressed & KEY_1_PRESSED) != 0U)
    {
        Menu_AdjustSoftStart(1);
    }
    else if ((newly_pressed & KEY_2_PRESSED) != 0U)
    {
        Menu_AdjustSoftStart(-1);
    }
}

static void Menu_UpdateUart(uint8_t newly_pressed)
{
    if ((newly_pressed & KEY_3_PRESSED) != 0U)
    {
        menu_mode = MENU_MODE_MAIN;
        Menu_DrawMain();
        return;
    }
    if ((newly_pressed & KEY_4_PRESSED) != 0U)
    {
        menu_uart_page = (uint8_t)(
            (menu_uart_page + 1U) % MENU_UART_PAGE_COUNT);
        menu_page_refresh_ticks = 0U;
        Menu_DrawUart();
        return;
    }

    if (menu_page_refresh_ticks < MENU_DATA_REFRESH_TICKS)
    {
        ++menu_page_refresh_ticks;
    }
    if (menu_page_refresh_ticks >= MENU_DATA_REFRESH_TICKS)
    {
        menu_page_refresh_ticks = 0U;
        Menu_DrawUart();
    }
}

static void Menu_UpdateMain(uint8_t newly_pressed)
{
    if ((newly_pressed & KEY_1_PRESSED) != 0U)
    {
        if (menu_main_item == 0U)
        {
            menu_main_item = MENU_MAIN_ITEM_COUNT - 1U;
        }
        else
        {
            --menu_main_item;
        }
        Menu_DrawMain();
    }
    else if ((newly_pressed & KEY_2_PRESSED) != 0U)
    {
        ++menu_main_item;
        if (menu_main_item >= MENU_MAIN_ITEM_COUNT)
        {
            menu_main_item = 0U;
        }
        Menu_DrawMain();
    }
    else if ((newly_pressed & KEY_3_PRESSED) != 0U)
    {
        Menu_RequestExit();
    }
    else if ((newly_pressed & KEY_4_PRESSED) != 0U)
    {
        if (menu_main_item < MENU_TASK_COUNT)
        {
            Menu_OpenTask(menu_task_numbers[menu_main_item]);
        }
        else if (menu_main_item == MENU_MAIN_GLOBAL_ITEM)
        {
            Menu_OpenGlobal();
        }
        else if (menu_main_item == MENU_MAIN_GYRO_ITEM)
        {
            Menu_OpenGyro();
        }
        else if (menu_main_item == MENU_MAIN_UART_ITEM)
        {
            Menu_OpenUart();
        }
        else if (menu_main_item == MENU_MAIN_MOTOR_ITEM)
        {
            Menu_OpenMotor();
        }
        else if (menu_main_item == MENU_MAIN_STEPPER_ITEM)
        {
            Menu_OpenStepper();
        }
        else if (menu_main_item == MENU_MAIN_ENCODER_ITEM)
        {
            Menu_OpenEncoder();
        }
        else if (menu_main_item == MENU_MAIN_SAVE_ITEM)
        {
            Menu_Save(0U);
        }
        else
        {
            Menu_RequestExit();
        }
    }

    if (menu_mode != MENU_MODE_MAIN)
    {
        return;
    }

    if (menu_page_refresh_ticks < MENU_HOST_REFRESH_TICKS)
    {
        ++menu_page_refresh_ticks;
    }
    if (menu_page_refresh_ticks >= MENU_HOST_REFRESH_TICKS)
    {
        menu_page_refresh_ticks = 0U;
        Menu_DrawMain();
    }
}

static void Menu_UpdateTask(uint8_t newly_pressed)
{
    int32_t *value;
    uint8_t item_count = Menu_GetTaskItemCount();

    if ((newly_pressed & KEY_1_PRESSED) != 0U)
    {
        if (menu_task_item == 0U)
        {
            menu_task_item = item_count - 1U;
        }
        else
        {
            --menu_task_item;
        }
        Menu_DrawTask();
    }
    else if ((newly_pressed & KEY_2_PRESSED) != 0U)
    {
        ++menu_task_item;
        if (menu_task_item >= item_count)
        {
            menu_task_item = 0U;
        }
        Menu_DrawTask();
    }
    else if ((newly_pressed & KEY_3_PRESSED) != 0U)
    {
        menu_mode = MENU_MODE_MAIN;
        Menu_DrawMain();
    }
    else if ((newly_pressed & KEY_4_PRESSED) != 0U)
    {
        if (Menu_IsTaskParameter(menu_task_item) != 0U)
        {
            value = Menu_GetParameterValue(menu_task_item);
            menu_edit_original = *value;
            menu_mode = MENU_MODE_EDIT;
            menu_repeat_key = KEY_NONE_PRESSED;
            menu_repeat_ticks = 0U;
            Menu_DrawEdit();
        }
        else if (menu_task_item == Menu_GetTaskConfirmItem())
        {
            menu_mode = MENU_MODE_TASK_CONFIRM;
            menu_page_refresh_ticks = 0U;
            Menu_DrawTaskConfirm();
        }
        else
        {
            menu_mode = MENU_MODE_MAIN;
            Menu_DrawMain();
        }
    }
}

static void Menu_UpdateTaskConfirm(uint8_t newly_pressed)
{
    if ((newly_pressed & KEY_3_PRESSED) != 0U)
    {
        menu_mode = MENU_MODE_TASK;
        menu_page_refresh_ticks = 0U;
        Menu_DrawTask();
        return;
    }
    if ((newly_pressed & KEY_4_PRESSED) != 0U)
    {
        if (BallControl_IsHostProgramReady() == 0U)
        {
            Menu_DrawTaskConfirm();
            return;
        }

        menu_working_parameters.selected_task = menu_open_task;
        CarConfig_Sanitize(&menu_working_parameters);
        CarConfig_Apply(&menu_working_parameters);
        menu_working_parameters = *CarConfig_Get();
        menu_selected_task_event = menu_open_task;
        menu_selected_task_target_tenths_cm =
            (menu_open_task == (uint8_t)CAR_TASK_6) ?
            (int16_t)menu_task6_target_tenths_cm : 0;
        menu_active = 0U;
        menu_mode = MENU_MODE_MAIN;
        return;
    }

    if (menu_page_refresh_ticks < MENU_HOST_REFRESH_TICKS)
    {
        ++menu_page_refresh_ticks;
    }
    if (menu_page_refresh_ticks >= MENU_HOST_REFRESH_TICKS)
    {
        menu_page_refresh_ticks = 0U;
        Menu_DrawTaskConfirm();
    }
}

static void Menu_UpdateEdit(uint8_t key_state,
                            uint8_t newly_pressed)
{
    int32_t *value;

    if ((newly_pressed & KEY_3_PRESSED) != 0U)
    {
        value = Menu_GetParameterValue(menu_task_item);
        *value = menu_edit_original;
        menu_mode = MENU_MODE_TASK;
        Menu_DrawTask();
        return;
    }
    if ((newly_pressed & KEY_4_PRESSED) != 0U)
    {
        CarConfig_Sanitize(&menu_working_parameters);
        CarConfig_Apply(&menu_working_parameters);
        menu_working_parameters = *CarConfig_Get();
        menu_mode = MENU_MODE_TASK;
        Menu_DrawTask();
        return;
    }
    Menu_UpdateRepeat(key_state, newly_pressed);
}

static void Menu_UpdateGyro(uint8_t newly_pressed)
{
    int32_t new_damping;

    if ((newly_pressed & KEY_3_PRESSED) != 0U)
    {
        Menu_StopGyroTest();
        menu_mode = MENU_MODE_MAIN;
        Menu_DrawMain();
        return;
    }

    if ((newly_pressed & KEY_4_PRESSED) != 0U)
    {
        Menu_StopGyroTest();
        menu_gyro_page =
            (uint8_t)((menu_gyro_page + 1U) %
                      MENU_GYRO_PAGE_COUNT);
        if (menu_gyro_page == MENU_GYRO_DAMP_TEST_PAGE)
        {
            Menu_ResetGyroTestCalibration();
        }
        menu_page_refresh_ticks = 0U;
        Menu_DrawGyro();
        return;
    }

    if (menu_gyro_page == MENU_GYRO_SETTING_PAGE)
    {
        new_damping = menu_working_parameters.gyro_damping_x100;
        if ((newly_pressed & KEY_1_PRESSED) != 0U)
        {
            ++new_damping;
        }
        else if ((newly_pressed & KEY_2_PRESSED) != 0U)
        {
            --new_damping;
        }
        if (new_damping < CAR_CONFIG_GYRO_DAMPING_MIN)
        {
            new_damping = CAR_CONFIG_GYRO_DAMPING_MIN;
        }
        if (new_damping > CAR_CONFIG_GYRO_DAMPING_MAX)
        {
            new_damping = CAR_CONFIG_GYRO_DAMPING_MAX;
        }
        if (new_damping !=
            menu_working_parameters.gyro_damping_x100)
        {
            menu_working_parameters.gyro_damping_x100 =
                new_damping;
            CarConfig_Apply(&menu_working_parameters);
            menu_working_parameters = *CarConfig_Get();
            menu_page_refresh_ticks = 0U;
            Menu_DrawGyroData();
            return;
        }
    }

    if (menu_gyro_page == MENU_GYRO_DAMP_TEST_PAGE)
    {
        Menu_UpdateGyroTestSample();

        if ((newly_pressed & KEY_2_PRESSED) != 0U)
        {
            Menu_StopGyroTest();
            menu_page_refresh_ticks = 0U;
            Menu_DrawGyroData();
            return;
        }
        if (((newly_pressed & KEY_1_PRESSED) != 0U) &&
            (menu_gyro_test_armed == 0U) &&
            (Menu_GyroTestReady() != 0U))
        {
            menu_gyro_test_armed = 1U;
            menu_gyro_test_arm_ticks = 0U;
            menu_gyro_test_rate_dps = 0.0f;
            menu_gyro_test_command = 0;
            menu_page_refresh_ticks = 0U;
            Menu_DrawGyroData();
            return;
        }

        if (menu_gyro_test_armed != 0U)
        {
            if (menu_gyro_test_arm_ticks <
                MENU_GYRO_TEST_MAX_ARM_TICKS)
            {
                ++menu_gyro_test_arm_ticks;
            }
            if (menu_gyro_test_arm_ticks >=
                MENU_GYRO_TEST_MAX_ARM_TICKS)
            {
                Menu_StopGyroTest();
                menu_page_refresh_ticks = 0U;
                Menu_DrawGyroData();
                return;
            }
        }
    }

    if (menu_page_refresh_ticks < MENU_DATA_REFRESH_TICKS)
    {
        ++menu_page_refresh_ticks;
    }
    if (menu_page_refresh_ticks >= MENU_DATA_REFRESH_TICKS)
    {
        menu_page_refresh_ticks = 0U;
        Menu_UpdateGyroReception();
        Menu_DrawGyroData();
    }
}

static void Menu_UpdateMotor(uint8_t key_state,
                             uint8_t newly_pressed)
{
    MenuMotorMotion requested_motion;

    if ((newly_pressed & KEY_3_PRESSED) != 0U)
    {
        Motor_StopAll();
        menu_motor_motion = MENU_MOTOR_STOPPED;
        menu_mode = MENU_MODE_MAIN;
        Menu_DrawMain();
        return;
    }

    if ((newly_pressed & KEY_4_PRESSED) != 0U)
    {
        Motor_StopAll();
        menu_motor_motion = MENU_MOTOR_STOPPED;
        if (menu_motor_selection == MENU_MOTOR_BOTH)
        {
            menu_motor_selection = MENU_MOTOR_LEFT;
        }
        else
        {
            menu_motor_selection =
                (MenuMotorSelection)(menu_motor_selection + 1);
        }
        Menu_DrawMotor();
        return;
    }

    requested_motion = MENU_MOTOR_STOPPED;
    if ((key_state & (KEY_1_PRESSED | KEY_2_PRESSED)) ==
        KEY_1_PRESSED)
    {
        requested_motion = MENU_MOTOR_FORWARD;
    }
    else if ((key_state & (KEY_1_PRESSED | KEY_2_PRESSED)) ==
             KEY_2_PRESSED)
    {
        requested_motion = MENU_MOTOR_REVERSE;
    }

    if (requested_motion != menu_motor_motion)
    {
        menu_motor_motion = requested_motion;
        Menu_ApplyMotorTest();
        Menu_DrawMotor();
    }
}

static void Menu_UpdateStepper(uint8_t key_state,
                               uint8_t newly_pressed)
{
    uint8_t command_display_changed = 0U;
    uint8_t position_available;
    uint32_t position_sample_count;
    int32_t sampled_position;

    if ((newly_pressed & KEY_3_PRESSED) != 0U)
    {
        Menu_CloseStepper();
        menu_mode = MENU_MODE_MAIN;
        Menu_DrawMain();
        return;
    }

    if (Stepper_Service() != 0U)
    {
        menu_stepper_command_pending = 0U;
        menu_stepper_display_refresh_ticks = 0U;
        Menu_DrawStepperData();
    }

    position_available =
        Stepper_GetPosition(&sampled_position,
                            &position_sample_count);
    if ((position_available != 0U) &&
        (position_sample_count != menu_stepper_position_sample_count))
    {
        menu_stepper_position = sampled_position;
        menu_stepper_position_sample_count = position_sample_count;
        if (menu_stepper_position_valid == 0U)
        {
            menu_stepper_position_valid = 1U;
        }
    }

    if (((key_state & (KEY_1_PRESSED | KEY_2_PRESSED)) ==
         (KEY_1_PRESSED | KEY_2_PRESSED)) &&
        ((newly_pressed & (KEY_1_PRESSED | KEY_2_PRESSED)) != 0U))
    {
        Stepper_Stop();
        menu_stepper_target_valid = 0U;
        menu_stepper_command_pending = 0U;
        command_display_changed = 1U;
    }
    else if ((newly_pressed & KEY_1_PRESSED) != 0U)
    {
        menu_stepper_target_cpos = MENU_STEPPER_TEST_TARGET_CPOS;
        menu_stepper_target_valid = 1U;
        menu_stepper_command_pending = 1U;
        command_display_changed = 1U;
    }
    else if ((newly_pressed & KEY_2_PRESSED) != 0U)
    {
        menu_stepper_target_cpos = -MENU_STEPPER_TEST_TARGET_CPOS;
        menu_stepper_target_valid = 1U;
        menu_stepper_command_pending = 1U;
        command_display_changed = 1U;
    }
    else if ((newly_pressed & KEY_4_PRESSED) != 0U)
    {
        menu_stepper_target_cpos = 0L;
        menu_stepper_target_valid = 1U;
        menu_stepper_command_pending = 1U;
        command_display_changed = 1U;
    }

    if (menu_stepper_command_pending != 0U)
    {
        if (Stepper_MoveAbsoluteCpos(menu_stepper_target_cpos,
                                     MENU_STEPPER_TEST_SPEED_RPM) != 0U)
        {
            menu_stepper_command_pending = 0U;
            command_display_changed = 1U;
        }
    }

    if (command_display_changed != 0U)
    {
        menu_stepper_display_refresh_ticks = 0U;
        Menu_DrawStepperData();
    }

    if (menu_stepper_display_refresh_ticks <
        MENU_STEPPER_DISPLAY_REFRESH_TICKS)
    {
        ++menu_stepper_display_refresh_ticks;
    }
    if (menu_stepper_display_refresh_ticks >=
        MENU_STEPPER_DISPLAY_REFRESH_TICKS)
    {
        menu_stepper_display_refresh_ticks = 0U;
        Menu_DrawStepperData();
    }
}

static void Menu_UpdateEncoder(uint8_t newly_pressed)
{
    if ((newly_pressed & KEY_3_PRESSED) != 0U)
    {
        if (menu_encoder_state == MENU_ENCODER_RUNNING)
        {
            LineFollow_StopEncoderTest();
        }
        else
        {
            LineFollow_Stop();
        }
        Motor_StopAll();
        (void)Encoder_Left_Get();
        (void)Encoder_Right_Get();
        menu_encoder_state = MENU_ENCODER_READY;
        menu_mode = MENU_MODE_MAIN;
        Menu_DrawMain();
        return;
    }

    if (menu_encoder_state == MENU_ENCODER_RUNNING)
    {
        if ((newly_pressed & KEY_2_PRESSED) != 0U)
        {
            Menu_StopEncoderMeasurement();
            return;
        }

        LineFollow_Update();
        Menu_CopyEncoderCounts();
        if (LineFollow_GetState() != LINE_FOLLOW_TRACKING)
        {
            menu_encoder_state = MENU_ENCODER_ERROR;
            Menu_DrawEncoder();
        }
        return;
    }

    if ((newly_pressed & KEY_1_PRESSED) != 0U)
    {
        Menu_StartEncoderMeasurement();
    }
}

void Menu_Init(void)
{
    menu_active = 0U;
    menu_mode = MENU_MODE_MAIN;
    menu_main_item = 0U;
    menu_task_item = 0U;
    menu_open_task = (uint8_t)CAR_TASK_2;
    menu_selected_task_event = 0U;
    menu_selected_task_target_tenths_cm = 0;
    menu_task6_target_tenths_cm = 0;
    menu_enter_hold_ticks = 0U;
    menu_repeat_ticks = 0U;
    menu_repeat_key = KEY_NONE_PRESSED;
    menu_notice_ticks = 0U;
    menu_exit_after_notice = 0U;
    menu_page_refresh_ticks = 0U;
    menu_uart_page = 0U;
    menu_gyro_page = 0U;
    menu_gyro_receiving = 0U;
    menu_gyro_stale_refreshes = 0U;
    menu_gyro_last_frame_count = 0U;
    menu_gyro_test_armed = 0U;
    menu_gyro_test_arm_ticks = 0U;
    menu_gyro_test_stale_updates =
        LINE_FOLLOW_GYRO_STALE_UPDATE_LIMIT;
    menu_gyro_test_bias_samples = 0U;
    menu_gyro_test_last_rate_frame = 0U;
    menu_gyro_test_bias_dps = 0.0f;
    menu_gyro_test_rate_dps = 0.0f;
    menu_gyro_test_command = 0;
    menu_motor_selection = MENU_MOTOR_BOTH;
    menu_motor_motion = MENU_MOTOR_STOPPED;
    menu_stepper_target_valid = 0U;
    menu_stepper_command_pending = 0U;
    menu_stepper_position_valid = 0U;
    menu_stepper_display_refresh_ticks = 0U;
    menu_stepper_target_cpos = 0L;
    menu_stepper_position = 0;
    menu_stepper_position_sample_count = 0U;
    menu_encoder_left_count = 0U;
    menu_encoder_right_count = 0U;
    menu_encoder_state = MENU_ENCODER_READY;
    menu_rendered_screen = 0xFFFFU;
}

uint8_t Menu_IsActive(void)
{
    return menu_active;
}

uint8_t Menu_NeedsFastPolling(void)
{
    return ((menu_active != 0U) &&
            (menu_mode == MENU_MODE_STEPPER)) ? 1U : 0U;
}

uint8_t Menu_TakeTaskSelection(uint8_t *task_number,
                               int16_t *target_tenths_cm)
{
    if ((menu_selected_task_event == 0U) ||
        (task_number == 0) ||
        (target_tenths_cm == 0))
    {
        return 0U;
    }

    *task_number = menu_selected_task_event;
    *target_tenths_cm = menu_selected_task_target_tenths_cm;
    menu_selected_task_event = 0U;
    menu_selected_task_target_tenths_cm = 0;
    return 1U;
}

void Menu_Update(uint8_t key_state, uint8_t newly_pressed)
{
    uint16_t enter_hold_target;

    if (menu_active == 0U)
    {
        enter_hold_target =
            ((uint8_t)CarConfig_Get()->selected_task !=
             (uint8_t)CAR_TASK_2) ?
            MENU_ENTER_HOLD_FAST_TICKS :
            MENU_ENTER_HOLD_TICKS;
        if ((LineFollow_GetState() != LINE_FOLLOW_TRACKING) &&
            (BallControl_IsActive() == 0U) &&
            (key_state == KEY_4_PRESSED))
        {
            if (menu_enter_hold_ticks < enter_hold_target)
            {
                ++menu_enter_hold_ticks;
            }
            if (menu_enter_hold_ticks >= enter_hold_target)
            {
                menu_enter_hold_ticks = 0U;
                Menu_Enter();
            }
        }
        else
        {
            menu_enter_hold_ticks = 0U;
        }
        return;
    }

    if (menu_mode == MENU_MODE_NOTICE)
    {
        if (menu_notice_ticks != 0U)
        {
            --menu_notice_ticks;
        }
        else if (menu_exit_after_notice != 0U)
        {
            menu_active = 0U;
        }
        else
        {
            menu_mode = MENU_MODE_MAIN;
            Menu_DrawMain();
        }
        return;
    }

    if (menu_mode == MENU_MODE_MAIN)
    {
        Menu_UpdateMain(newly_pressed);
    }
    else if (menu_mode == MENU_MODE_TASK)
    {
        Menu_UpdateTask(newly_pressed);
    }
    else if (menu_mode == MENU_MODE_TASK_CONFIRM)
    {
        Menu_UpdateTaskConfirm(newly_pressed);
    }
    else if (menu_mode == MENU_MODE_EDIT)
    {
        Menu_UpdateEdit(key_state, newly_pressed);
    }
    else if (menu_mode == MENU_MODE_GLOBAL)
    {
        Menu_UpdateGlobal(newly_pressed);
    }
    else if (menu_mode == MENU_MODE_GYRO)
    {
        Menu_UpdateGyro(newly_pressed);
    }
    else if (menu_mode == MENU_MODE_UART)
    {
        Menu_UpdateUart(newly_pressed);
    }
    else if (menu_mode == MENU_MODE_MOTOR)
    {
        Menu_UpdateMotor(key_state, newly_pressed);
    }
    else if (menu_mode == MENU_MODE_STEPPER)
    {
        Menu_UpdateStepper(key_state, newly_pressed);
    }
    else if (menu_mode == MENU_MODE_ENCODER)
    {
        Menu_UpdateEncoder(newly_pressed);
    }
    else
    {
        if ((newly_pressed & KEY_4_PRESSED) != 0U)
        {
            Menu_Save(1U);
        }
        else if ((newly_pressed & KEY_3_PRESSED) != 0U)
        {
            menu_active = 0U;
        }
        else if ((newly_pressed & KEY_1_PRESSED) != 0U)
        {
            menu_mode = MENU_MODE_MAIN;
            Menu_DrawMain();
        }
    }
}
