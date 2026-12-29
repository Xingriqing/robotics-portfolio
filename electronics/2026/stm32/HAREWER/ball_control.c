#include "ball_control.h"
#include "delay.h"
#include "line_follow.h"
#include "misc.h"
#include "stepper_motor.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_usart.h"

#define BALL_UART                         UART4
#define BALL_UART_IRQn                    UART4_IRQn
#define BALL_UART_TX_PORT                 GPIOC
#define BALL_UART_TX_PIN                  GPIO_Pin_10
#define BALL_UART_RX_PORT                 GPIOC
#define BALL_UART_RX_PIN                  GPIO_Pin_11

#define BALL_FRAME_HEADER_1               0xAAU
#define BALL_FRAME_HEADER_2               0x55U
#define BALL_FRAME_LENGTH                    8U
#define BALL_FRAME_TYPE_CAR_ACCELERATION   0x32U
#define BALL_ACCELERATION_AUX_VALID         0x01U
#define BALL_ACCELERATION_AUX_PLANNED       0x02U
#define BALL_ACCELERATION_AUX_WHEEL         0x04U
#define BALL_ACCELERATION_AUX_ESTIMATOR_V1  0x08U
#define BALL_MIN_TASK_NUMBER                 2U
#define BALL_MAX_TASK_NUMBER                 6U

#define BALL_TX_KIND_TELEMETRY                0U
#define BALL_TX_KIND_TASK                     1U
#define BALL_ACCELERATION_PERIOD_MS          20U

#define DWT_CYCLE_COUNTER       (*(volatile uint32_t *)0xE0001004UL)
#define DWT_CYCLES_PER_MS                    72000UL
#define BALL_CYCLES(ms)         ((uint32_t)(ms) * DWT_CYCLES_PER_MS)

static volatile uint8_t ball_rx_frame[BALL_FRAME_LENGTH];
static volatile uint8_t ball_rx_index = 0U;
static volatile int16_t ball_rx_control_rpm = 0;
static volatile uint8_t ball_rx_motor_sequence = 0U;
static volatile uint8_t ball_rx_motor_aux = 0U;
static volatile uint32_t ball_rx_motor_cycles = 0UL;
static volatile uint32_t ball_rx_motor_frame_count = 0UL;
static volatile uint8_t ball_rx_task_number = 0U;
static volatile uint8_t ball_rx_task_event = 0U;
static volatile uint8_t ball_rx_task_result = 0U;
static volatile uint32_t ball_rx_task_frame_count = 0UL;
static volatile uint16_t ball_rx_host_status_flags = 0U;
static volatile uint8_t ball_rx_host_task_number = 0U;
static volatile uint32_t ball_rx_host_status_cycles = 0UL;
static volatile uint32_t ball_rx_host_status_frame_count = 0UL;
static volatile uint8_t ball_rx_last_type = 0U;
static volatile uint8_t ball_rx_last_sequence = 0U;
static volatile uint8_t ball_rx_last_aux = 0U;
static volatile uint32_t ball_rx_valid_frame_count = 0UL;
static volatile uint32_t ball_rx_byte_count = 0UL;
static volatile uint32_t ball_rx_invalid_frame_count = 0UL;
static volatile uint32_t ball_rx_uart_error_count = 0UL;
static volatile uint32_t ball_tx_frame_count = 0UL;
static volatile uint8_t ball_tx_active_frame[BALL_FRAME_LENGTH];
static volatile uint8_t ball_tx_active_index = 0U;
static volatile uint8_t ball_tx_active = 0U;
static volatile uint8_t ball_tx_task_pending = 0U;
static volatile uint8_t ball_tx_acceleration_pending = 0U;
static uint8_t ball_tx_task_frame[BALL_FRAME_LENGTH];
static uint8_t ball_tx_acceleration_frame[BALL_FRAME_LENGTH];
static uint8_t ball_tx_sequence = 0U;
static uint32_t ball_consumed_task_frame_count = 0UL;
static uint32_t ball_acceleration_last_send_cycles = 0UL;

static uint32_t ball_link_last_service_cycles = 0UL;
static uint32_t ball_link_age_cycles =
    BALL_CYCLES(BALL_CONTROL_HOST_LINK_TIMEOUT_MS);
static uint32_t ball_link_observed_frame_count = 0UL;

static BallControlState ball_state = BALL_CONTROL_STOPPED;
static uint8_t ball_active = 0U;
static int32_t ball_target_cpos = 0L;
static uint8_t ball_last_host_sequence = 0U;
static uint8_t ball_last_host_sequence_valid = 0U;
static uint8_t ball_command_valid = 0U;
static uint8_t ball_stepper_owned = 0U;
static uint8_t ball_motion_active = 0U;
static int16_t ball_control_rpm = 0;
static uint32_t ball_start_cycles = 0UL;
static uint32_t ball_last_matching_frame_cycles = 0UL;
static uint32_t ball_processed_frame_count = 0UL;
static uint32_t ball_elapsed_ms = 0UL;

static uint8_t BallControl_Crc8(const uint8_t *data, uint8_t length)
{
    uint8_t crc = 0U;
    uint8_t byte_index;
    uint8_t bit_index;

    for (byte_index = 0U; byte_index < length; ++byte_index)
    {
        crc ^= data[byte_index];
        for (bit_index = 0U; bit_index < 8U; ++bit_index)
        {
            if ((crc & 0x80U) != 0U)
            {
                crc = (uint8_t)((crc << 1) ^ 0x07U);
            }
            else
            {
                crc <<= 1;
            }
        }
    }
    return crc;
}

static uint8_t BallControl_IsTaskNumberValid(uint8_t task_number)
{
    return ((task_number >= BALL_MIN_TASK_NUMBER) &&
            (task_number <= BALL_MAX_TASK_NUMBER)) ? 1U : 0U;
}

static void BallControl_CopyFrame(volatile uint8_t *destination,
                                  const uint8_t *source)
{
    uint8_t index;

    for (index = 0U; index < BALL_FRAME_LENGTH; ++index)
    {
        destination[index] = source[index];
    }
}

static void BallControl_StartNextTxLocked(void)
{
    if (ball_tx_active != 0U)
    {
        return;
    }

    if (ball_tx_task_pending != 0U)
    {
        BallControl_CopyFrame(ball_tx_active_frame, ball_tx_task_frame);
        ball_tx_task_pending = 0U;
    }
    else if (ball_tx_acceleration_pending != 0U)
    {
        BallControl_CopyFrame(ball_tx_active_frame,
                              ball_tx_acceleration_frame);
        ball_tx_acceleration_pending = 0U;
    }
    else
    {
        USART_ITConfig(BALL_UART, USART_IT_TXE, DISABLE);
        return;
    }

    ball_tx_active_index = 0U;
    ball_tx_active = 1U;
    USART_ITConfig(BALL_UART, USART_IT_TXE, ENABLE);
}

static uint8_t BallControl_QueueFrame(const uint8_t *frame,
                                      uint8_t kind)
{
    uint32_t interrupt_mask = __get_PRIMASK();
    uint8_t accepted = 1U;

    __disable_irq();
    if (kind == BALL_TX_KIND_TASK)
    {
        if (ball_tx_task_pending != 0U)
        {
            accepted = 0U;
        }
        else
        {
            BallControl_CopyFrame(ball_tx_task_frame, frame);
            ball_tx_task_pending = 1U;
        }
    }
    else
    {
        /* Telemetry is latest-value data: replace, never accumulate. */
        BallControl_CopyFrame(ball_tx_acceleration_frame, frame);
        ball_tx_acceleration_pending = 1U;
    }
    if (accepted != 0U)
    {
        BallControl_StartNextTxLocked();
    }
    __set_PRIMASK(interrupt_mask);
    return accepted;
}

static void BallControl_ProcessReceivedByte(uint8_t received_byte)
{
    uint8_t index = ball_rx_index;

    if (index == 0U)
    {
        if (received_byte != BALL_FRAME_HEADER_1)
        {
            return;
        }
        ball_rx_frame[0] = received_byte;
        ball_rx_index = 1U;
        return;
    }

    if (index == 1U)
    {
        if (received_byte != BALL_FRAME_HEADER_2)
        {
            ball_rx_index = (received_byte == BALL_FRAME_HEADER_1) ? 1U : 0U;
            return;
        }
        ball_rx_frame[1] = received_byte;
        ball_rx_index = 2U;
        return;
    }

    ball_rx_frame[index] = received_byte;
    ++index;
    ball_rx_index = index;

    if (index >= BALL_FRAME_LENGTH)
    {
        ball_rx_index = 0U;
        if (BallControl_Crc8((const uint8_t *)ball_rx_frame,
                             BALL_FRAME_LENGTH - 1U) !=
            ball_rx_frame[BALL_FRAME_LENGTH - 1U])
        {
            ++ball_rx_invalid_frame_count;
        }
        else if (ball_rx_frame[2] == BALL_FRAME_TYPE_MOTOR_CONTROL)
        {
            ball_rx_control_rpm =
                (int16_t)((uint16_t)ball_rx_frame[3] |
                          ((uint16_t)ball_rx_frame[4] << 8));
            ball_rx_motor_sequence = ball_rx_frame[5];
            ball_rx_motor_aux = ball_rx_frame[6];
            ball_rx_motor_cycles = DWT_CYCLE_COUNTER;
            ball_rx_last_type = ball_rx_frame[2];
            ball_rx_last_sequence = ball_rx_frame[5];
            ball_rx_last_aux = ball_rx_frame[6];
            ++ball_rx_motor_frame_count;
            ++ball_rx_valid_frame_count;
        }
        else if ((ball_rx_frame[2] == BALL_FRAME_TYPE_TASK_EVENT) &&
                 (BallControl_IsTaskNumberValid(ball_rx_frame[3]) != 0U) &&
                 (ball_rx_frame[4] == BALL_TASK_EVENT_COMPLETED))
        {
            ball_rx_task_number = ball_rx_frame[3];
            ball_rx_task_event = ball_rx_frame[4];
            ball_rx_task_result = ball_rx_frame[6];
            ball_rx_last_type = ball_rx_frame[2];
            ball_rx_last_sequence = ball_rx_frame[5];
            ball_rx_last_aux = ball_rx_frame[6];
            ++ball_rx_task_frame_count;
            ++ball_rx_valid_frame_count;
        }
        else if ((ball_rx_frame[2] == BALL_FRAME_TYPE_HOST_STATUS) &&
                 ((ball_rx_frame[6] == 0U) ||
                  (BallControl_IsTaskNumberValid(ball_rx_frame[6]) != 0U)))
        {
            ball_rx_host_status_flags =
                (uint16_t)ball_rx_frame[3] |
                ((uint16_t)ball_rx_frame[4] << 8);
            ball_rx_host_task_number = ball_rx_frame[6];
            ball_rx_host_status_cycles = DWT_CYCLE_COUNTER;
            ball_rx_last_type = ball_rx_frame[2];
            ball_rx_last_sequence = ball_rx_frame[5];
            ball_rx_last_aux = ball_rx_frame[6];
            ++ball_rx_host_status_frame_count;
            ++ball_rx_valid_frame_count;
        }
        else
        {
            ++ball_rx_invalid_frame_count;
        }
    }
}

static uint8_t BallControl_ServiceHostLink(uint32_t frame_count)
{
    uint32_t now = DWT_CYCLE_COUNTER;
    uint32_t elapsed_cycles =
        (uint32_t)(now - ball_link_last_service_cycles);
    const uint32_t timeout_cycles =
        BALL_CYCLES(BALL_CONTROL_HOST_LINK_TIMEOUT_MS);

    ball_link_last_service_cycles = now;
    if (frame_count != ball_link_observed_frame_count)
    {
        ball_link_observed_frame_count = frame_count;
        ball_link_age_cycles = 0UL;
    }
    else if (ball_link_age_cycles < timeout_cycles)
    {
        if (elapsed_cycles >=
            (uint32_t)(timeout_cycles - ball_link_age_cycles))
        {
            ball_link_age_cycles = timeout_cycles;
        }
        else
        {
            ball_link_age_cycles += elapsed_cycles;
        }
    }

    return ((frame_count != 0UL) &&
            (ball_link_age_cycles < timeout_cycles)) ? 1U : 0U;
}

static void BallControl_GetMotorSnapshot(uint32_t *frame_count,
                                      int16_t *control_rpm,
                                      uint8_t *sequence,
                                      uint8_t *aux,
                                      uint32_t *rx_cycles)
{
    uint32_t count_before;
    uint32_t count_after;

    do
    {
        count_before = ball_rx_motor_frame_count;
        *control_rpm = ball_rx_control_rpm;
        *sequence = ball_rx_motor_sequence;
        *aux = ball_rx_motor_aux;
        *rx_cycles = ball_rx_motor_cycles;
        count_after = ball_rx_motor_frame_count;
    }
    while (count_before != count_after);

    *frame_count = count_after;
}

static void BallControl_StopMotion(void)
{
    if (ball_motion_active != 0U)
    {
        Stepper_Stop();
        ball_motion_active = 0U;
    }
}

static int16_t BallControl_ClampRpm(int16_t control_rpm)
{
    if (control_rpm > (int16_t)BALL_CONTROL_MAX_SPEED_RPM)
    {
        return (int16_t)BALL_CONTROL_MAX_SPEED_RPM;
    }
    if (control_rpm < -(int16_t)BALL_CONTROL_MAX_SPEED_RPM)
    {
        return -(int16_t)BALL_CONTROL_MAX_SPEED_RPM;
    }
    return control_rpm;
}

static uint8_t BallControl_DriveFromCommand(int16_t received_rpm,
                                            uint32_t now)
{
    int32_t current_cpos;
    int32_t position_error;
    uint32_t position_sample_count;
    int16_t control_rpm = BallControl_ClampRpm(received_rpm);

    /*
     * The UART contract is deliberately unchanged: DATA0/DATA1 still carry
     * the host's signed -120..120 controller output and AUX remains the task
     * phase. Only the motor-side execution changes. Scale that existing
     * value to a bounded absolute position and let EMM V5 close its position
     * loop, so a constant command holds an angle instead of running forever.
     */
    ball_control_rpm = control_rpm;
    /* Positive host output previously selected FORWARD, i.e. decreasing CPOS. */
    ball_target_cpos =
        -(((int32_t)control_rpm * BALL_CONTROL_MAX_TARGET_CPOS) /
          (int32_t)BALL_CONTROL_MAX_SPEED_RPM);

    if (Stepper_MoveAbsoluteCpos(ball_target_cpos,
                                 BALL_POSITION_MOVE_SPEED_RPM) == 0U)
    {
        Stepper_RequestPosition();
        ball_command_valid = 0U;
        ball_motion_active = 0U;
        ball_state = BALL_CONTROL_SAFETY_LIMIT;
        return 0U;
    }

    ball_command_valid = 1U;
    ball_motion_active = 1U;

    if (Stepper_GetPosition(&current_cpos, &position_sample_count) == 0U)
    {
        ball_state = BALL_CONTROL_WAITING_HOST;
        return 1U;
    }
    position_error = (int32_t)ball_target_cpos - current_cpos;
    if ((position_error >= -BALL_POSITION_DEADBAND_CPOS) &&
        (position_error <= BALL_POSITION_DEADBAND_CPOS))
    {
        ball_state = BALL_CONTROL_HOLDING;
        return 1U;
    }

    ball_state = (position_error < 0L) ?
                 BALL_CONTROL_DRIVING_POSITIVE :
                 BALL_CONTROL_DRIVING_NEGATIVE;
    (void)now;
    (void)position_sample_count;
    return 1U;
}

static void BallControl_ReleaseStepper(void)
{
    BallControl_StopMotion();
    if (ball_stepper_owned != 0U)
    {
        Stepper_Shutdown();
        ball_stepper_owned = 0U;
    }
}

static void BallControl_Activate(void)
{
    uint32_t now;

    if (ball_active != 0U)
    {
        return;
    }

    if (ball_stepper_owned == 0U)
    {
        Stepper_Init();
        ball_stepper_owned = 1U;
    }
    else
    {
        Stepper_Stop();
    }

    now = DWT_CYCLE_COUNTER;
    ball_start_cycles = now;
    ball_elapsed_ms = 0UL;
    ball_state = BALL_CONTROL_WAITING_HOST;
    ball_active = 1U;
    ball_command_valid = 0U;
    ball_control_rpm = 0;
    ball_target_cpos = 0L;
    ball_motion_active = 0U;
    ball_last_host_sequence_valid = 0U;
    ball_last_matching_frame_cycles = now;
}

void BallControl_Init(void)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef usart;
    NVIC_InitTypeDef nvic;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO |
                          RCC_APB2Periph_GPIOC,
                          ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART4, ENABLE);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin = BALL_UART_TX_PIN;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BALL_UART_TX_PORT, &gpio);

    gpio.GPIO_Pin = BALL_UART_RX_PIN;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(BALL_UART_RX_PORT, &gpio);

    USART_DeInit(BALL_UART);
    USART_StructInit(&usart);
    usart.USART_BaudRate = BALL_CONTROL_UART_BAUD_RATE;
    usart.USART_WordLength = USART_WordLength_8b;
    usart.USART_StopBits = USART_StopBits_1;
    usart.USART_Parity = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(BALL_UART, &usart);

    nvic.NVIC_IRQChannel = BALL_UART_IRQn;
    /* UART4 must preempt the sensor/stepper receive paths. */
    nvic.NVIC_IRQChannelPreemptionPriority = 0U;
    nvic.NVIC_IRQChannelSubPriority = 0U;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

    ball_rx_index = 0U;
    ball_rx_motor_frame_count = 0UL;
    ball_rx_task_frame_count = 0UL;
    ball_rx_host_status_flags = 0U;
    ball_rx_host_task_number = 0U;
    ball_rx_host_status_cycles = 0UL;
    ball_rx_host_status_frame_count = 0UL;
    ball_rx_valid_frame_count = 0UL;
    ball_rx_byte_count = 0UL;
    ball_rx_invalid_frame_count = 0UL;
    ball_rx_uart_error_count = 0UL;
    ball_rx_control_rpm = 0;
    ball_rx_motor_sequence = 0U;
    ball_rx_motor_aux = 0U;
    ball_rx_motor_cycles = 0UL;
    ball_rx_task_number = 0U;
    ball_rx_task_event = 0U;
    ball_rx_task_result = 0U;
    ball_rx_last_type = 0U;
    ball_rx_last_sequence = 0U;
    ball_rx_last_aux = 0U;
    ball_tx_frame_count = 0UL;
    ball_tx_active_index = 0U;
    ball_tx_active = 0U;
    ball_tx_task_pending = 0U;
    ball_tx_acceleration_pending = 0U;
    ball_tx_sequence = 0U;
    ball_consumed_task_frame_count = 0UL;
    ball_acceleration_last_send_cycles = DWT_CYCLE_COUNTER;
    ball_link_last_service_cycles = DWT_CYCLE_COUNTER;
    ball_link_age_cycles =
        BALL_CYCLES(BALL_CONTROL_HOST_LINK_TIMEOUT_MS);
    ball_link_observed_frame_count = 0UL;
    ball_state = BALL_CONTROL_STOPPED;
    ball_active = 0U;
    ball_target_cpos = 0L;
    ball_stepper_owned = 0U;
    ball_command_valid = 0U;
    ball_elapsed_ms = 0UL;

    USART_ITConfig(BALL_UART, USART_IT_TXE, DISABLE);
    USART_ITConfig(BALL_UART, USART_IT_RXNE, ENABLE);
    USART_Cmd(BALL_UART, ENABLE);
}

void BallControl_Stop(void)
{
    if ((ball_active == 0U) && (ball_stepper_owned == 0U))
    {
        ball_state = BALL_CONTROL_STOPPED;
        return;
    }

    if (ball_active != 0U)
    {
        ball_elapsed_ms =
            (uint32_t)(DWT_CYCLE_COUNTER - ball_start_cycles) /
            DWT_CYCLES_PER_MS;
    }
    ball_active = 0U;
    ball_control_rpm = 0;
    ball_target_cpos = 0L;
    ball_command_valid = 0U;
    BallControl_ReleaseStepper();
    ball_state = BALL_CONTROL_STOPPED;
}

void BallControl_Update(void)
{
    uint32_t now;
    uint32_t frame_count;
    uint32_t rx_cycles;
    int16_t control_rpm;
    uint8_t sequence;
    uint8_t aux;

    /*
     * main.c calls this service only while the current task is authorized.
     * Once admitted, do not discard the triggering 0x21 frame: it is retried
     * until the driver's first CPOS reply makes position control available.
     */
    if (ball_active == 0U)
    {
        BallControl_GetMotorSnapshot(&frame_count,
                                     &control_rpm,
                                     &sequence,
                                     &aux,
                                     &rx_cycles);
        if (frame_count == ball_processed_frame_count)
        {
            return;
        }

        /*
         * Frames can accumulate while the menu owns the controls.  Never
         * execute a cached target after leaving the menu unless the newest
         * frame is still within the normal command freshness window.
         */
        now = DWT_CYCLE_COUNTER;
        if ((uint32_t)(now - rx_cycles) >=
            BALL_CYCLES(BALL_CONTROL_STALE_STOP_MS))
        {
            ball_processed_frame_count = frame_count;
            return;
        }
        BallControl_Activate();
    }

    if (Stepper_Service() != 0U)
    {
        ball_motion_active = 0U;
        ball_control_rpm = 0;
        ball_state = BALL_CONTROL_SAFETY_LIMIT;
    }

    now = DWT_CYCLE_COUNTER;
    ball_elapsed_ms =
        (uint32_t)(now - ball_start_cycles) / DWT_CYCLES_PER_MS;

    BallControl_GetMotorSnapshot(&frame_count,
                              &control_rpm,
                              &sequence,
                              &aux,
                              &rx_cycles);
    if (frame_count != ball_processed_frame_count)
    {
        if ((ball_last_host_sequence_valid != 0U) &&
            (sequence == ball_last_host_sequence))
        {
            /* Consume a retransmitted sequence without executing it twice. */
            ball_processed_frame_count = frame_count;
        }
        else
        {
            ball_last_matching_frame_cycles = rx_cycles;
            if (BallControl_DriveFromCommand(control_rpm, now) != 0U)
            {
                ball_last_host_sequence = sequence;
                ball_last_host_sequence_valid = 1U;
                ball_processed_frame_count = frame_count;
            }
        }
    }
    (void)aux;

    if ((uint32_t)(now - ball_last_matching_frame_cycles) >=
        BALL_CYCLES(BALL_CONTROL_STALE_STOP_MS))
    {
        ball_control_rpm = 0;
        ball_command_valid = 0U;
        BallControl_StopMotion();
        ball_state = BALL_CONTROL_WAITING_HOST;
    }
    if ((uint32_t)(now - ball_last_matching_frame_cycles) >=
        BALL_CYCLES(BALL_CONTROL_LINK_ERROR_MS))
    {
        ball_state = BALL_CONTROL_LINK_ERROR;
    }
}

BallControlState BallControl_GetState(void)
{
    return ball_state;
}

uint8_t BallControl_IsActive(void)
{
    return ball_active;
}

uint8_t BallControl_HasCommand(void)
{
    return ball_command_valid;
}

uint8_t BallControl_IsHostConnected(void)
{
    return BallControl_ServiceHostLink(ball_rx_valid_frame_count);
}

void BallControl_GetHostStatus(BallControlHostStatus *status)
{
    uint32_t count_before;
    uint32_t count_after;
    uint32_t status_cycles;
    uint16_t flags;
    uint8_t current_task;
    uint8_t fresh;

    if (status == 0)
    {
        return;
    }

    do
    {
        count_before = ball_rx_host_status_frame_count;
        flags = ball_rx_host_status_flags;
        current_task = ball_rx_host_task_number;
        status_cycles = ball_rx_host_status_cycles;
        count_after = ball_rx_host_status_frame_count;
    }
    while (count_before != count_after);

    fresh = ((count_after != 0UL) &&
             ((uint32_t)(DWT_CYCLE_COUNTER - status_cycles) <
              BALL_CYCLES(BALL_CONTROL_HOST_LINK_TIMEOUT_MS))) ? 1U : 0U;
    if (fresh == 0U)
    {
        flags = 0U;
        current_task = 0U;
    }

    status->connected = BallControl_IsHostConnected();
    status->status_fresh = fresh;
    status->flags = flags;
    status->program_running =
        ((flags & BALL_HOST_STATUS_PROGRAM_RUNNING) != 0U) ? 1U : 0U;
    status->vision_ready =
        ((flags & BALL_HOST_STATUS_VISION_READY) != 0U) ? 1U : 0U;
    status->controller_ready =
        ((flags & BALL_HOST_STATUS_CONTROLLER_READY) != 0U) ? 1U : 0U;
    status->task_active =
        ((flags & BALL_HOST_STATUS_TASK_ACTIVE) != 0U) ? 1U : 0U;
    status->control_enabled =
        ((flags & BALL_HOST_STATUS_CONTROL_ENABLED) != 0U) ? 1U : 0U;
    status->current_task = current_task;
}

uint8_t BallControl_IsHostProgramReady(void)
{
    BallControlHostStatus status;

    BallControl_GetHostStatus(&status);
    return ((status.connected != 0U) &&
            (status.status_fresh != 0U) &&
            ((status.flags & BALL_HOST_STATUS_REQUIRED_READY) ==
             BALL_HOST_STATUS_REQUIRED_READY)) ? 1U : 0U;
}

uint8_t BallControl_SendTaskSelection(uint8_t task_number,
                                      int16_t target_tenths_cm)
{
    uint8_t frame[BALL_FRAME_LENGTH];

    if (BallControl_IsTaskNumberValid(task_number) == 0U)
    {
        return 0U;
    }
    if (task_number != BALL_MAX_TASK_NUMBER)
    {
        if (target_tenths_cm != 0)
        {
            return 0U;
        }
    }
    else if ((target_tenths_cm <
              (int16_t)BALL_TASK6_TARGET_MIN_TENTHS_CM) ||
             (target_tenths_cm >
              (int16_t)BALL_TASK6_TARGET_MAX_TENTHS_CM))
    {
        return 0U;
    }

    frame[0] = BALL_FRAME_HEADER_1;
    frame[1] = BALL_FRAME_HEADER_2;
    frame[2] = BALL_FRAME_TYPE_TASK_COMMAND;
    frame[3] = (uint8_t)((uint16_t)target_tenths_cm & 0x00FFU);
    frame[4] =
        (uint8_t)(((uint16_t)target_tenths_cm >> 8) & 0x00FFU);
    frame[5] = ball_tx_sequence;
    frame[6] = task_number;
    frame[7] = BallControl_Crc8(frame, BALL_FRAME_LENGTH - 1U);
    if (BallControl_QueueFrame(frame, BALL_TX_KIND_TASK) == 0U)
    {
        return 0U;
    }
    ++ball_tx_sequence;
    return 1U;
}

void BallControl_ServiceAccelerationTelemetry(void)
{
    uint8_t frame[BALL_FRAME_LENGTH];
    uint8_t flags = BALL_ACCELERATION_AUX_VALID |
                    BALL_ACCELERATION_AUX_ESTIMATOR_V1;
    uint32_t now = DWT_CYCLE_COUNTER;
    int16_t acceleration_mg;

    if ((uint32_t)(now - ball_acceleration_last_send_cycles) <
        BALL_CYCLES(BALL_ACCELERATION_PERIOD_MS))
    {
        return;
    }
    ball_acceleration_last_send_cycles = now;

    acceleration_mg = LineFollow_GetVehicleAccelerationMg();
    if (LineFollow_AccelerationUsesPlan() != 0U)
    {
        flags |= BALL_ACCELERATION_AUX_PLANNED;
    }
    if (LineFollow_AccelerationHasWheelSample() != 0U)
    {
        flags |= BALL_ACCELERATION_AUX_WHEEL;
    }

    frame[0] = BALL_FRAME_HEADER_1;
    frame[1] = BALL_FRAME_HEADER_2;
    frame[2] = BALL_FRAME_TYPE_CAR_ACCELERATION;
    frame[3] = (uint8_t)((uint16_t)acceleration_mg & 0x00FFU);
    frame[4] = (uint8_t)(((uint16_t)acceleration_mg >> 8) & 0x00FFU);
    frame[5] = ball_tx_sequence;
    frame[6] = flags;
    frame[7] = BallControl_Crc8(frame, BALL_FRAME_LENGTH - 1U);
    (void)BallControl_QueueFrame(frame, BALL_TX_KIND_TELEMETRY);
    ++ball_tx_sequence;
}

uint8_t BallControl_TakeTaskCompletion(uint8_t expected_task_number,
                                       uint8_t *result)
{
    uint32_t count_before;
    uint32_t count_after;
    uint8_t task_number;
    uint8_t task_event;
    uint8_t task_result;

    do
    {
        count_before = ball_rx_task_frame_count;
        task_number = ball_rx_task_number;
        task_event = ball_rx_task_event;
        task_result = ball_rx_task_result;
        count_after = ball_rx_task_frame_count;
    }
    while (count_before != count_after);

    if (count_after == ball_consumed_task_frame_count)
    {
        return 0U;
    }
    ball_consumed_task_frame_count = count_after;

    if ((task_number != expected_task_number) ||
        (task_event != BALL_TASK_EVENT_COMPLETED))
    {
        return 0U;
    }
    if (result != 0)
    {
        *result = task_result;
    }
    return 1U;
}

void BallControl_GetUartStatus(BallControlUartStatus *status)
{
    uint32_t frame_count;
    uint32_t rx_cycles;
    int16_t control_rpm;
    uint8_t sequence;
    uint8_t aux;
    uint32_t valid_count_before;
    uint32_t valid_count_after;

    if (status == 0)
    {
        return;
    }

    BallControl_GetMotorSnapshot(&frame_count,
                              &control_rpm,
                              &sequence,
                              &aux,
                              &rx_cycles);
    do
    {
        valid_count_before = ball_rx_valid_frame_count;
        status->last_frame_type = ball_rx_last_type;
        status->last_sequence = ball_rx_last_sequence;
        status->last_aux = ball_rx_last_aux;
        status->last_task_number = ball_rx_task_number;
        status->last_task_event = ball_rx_task_event;
        status->last_task_result = ball_rx_task_result;
        valid_count_after = ball_rx_valid_frame_count;
    }
    while (valid_count_before != valid_count_after);
    status->connected = BallControl_ServiceHostLink(valid_count_after);
    status->last_control_rpm = control_rpm;
    status->received_byte_count = ball_rx_byte_count;
    status->valid_frame_count = valid_count_after;
    status->motor_frame_count = frame_count;
    status->task_frame_count = ball_rx_task_frame_count;
    status->transmitted_frame_count = ball_tx_frame_count;
    status->invalid_frame_count = ball_rx_invalid_frame_count;
    status->uart_error_count = ball_rx_uart_error_count;
    status->last_frame_age_ms =
        (valid_count_after == 0UL) ? 0xFFFFFFFFUL :
        (ball_link_age_cycles / DWT_CYCLES_PER_MS);
    (void)sequence;
    (void)aux;
    (void)rx_cycles;
}

int16_t BallControl_GetCommandRpm(void)
{
    return ball_control_rpm;
}

uint32_t BallControl_GetFrameCount(void)
{
    return ball_rx_motor_frame_count;
}

uint32_t BallControl_GetElapsedMs(void)
{
    if (ball_active != 0U)
    {
        return (uint32_t)(DWT_CYCLE_COUNTER - ball_start_cycles) /
               DWT_CYCLES_PER_MS;
    }
    return ball_elapsed_ms;
}

void UART4_IRQHandler(void)
{
    uint32_t status;
    uint8_t received_byte;
    uint8_t tx_index;

    status = BALL_UART->SR;
    if ((status & (USART_SR_RXNE | USART_SR_ORE |
                   USART_SR_NE | USART_SR_FE | USART_SR_PE)) != 0U)
    {
        received_byte = (uint8_t)BALL_UART->DR;
        if ((status & (USART_SR_ORE | USART_SR_NE |
                       USART_SR_FE | USART_SR_PE)) == 0U)
        {
            ++ball_rx_byte_count;
            BallControl_ProcessReceivedByte(received_byte);
        }
        else
        {
            ++ball_rx_uart_error_count;
            ball_rx_index = 0U;
        }
    }

    if (USART_GetITStatus(BALL_UART, USART_IT_TXE) != RESET)
    {
        if (ball_tx_active == 0U)
        {
            USART_ITConfig(BALL_UART, USART_IT_TXE, DISABLE);
        }
        else
        {
            tx_index = ball_tx_active_index;
            USART_SendData(BALL_UART, ball_tx_active_frame[tx_index]);
            ++tx_index;
            ball_tx_active_index = tx_index;
            if (tx_index >= BALL_FRAME_LENGTH)
            {
                USART_ITConfig(BALL_UART, USART_IT_TXE, DISABLE);
                ball_tx_active = 0U;
                ++ball_tx_frame_count;
                BallControl_StartNextTxLocked();
            }
        }
    }
}
