#include "stepper_motor.h"
#include "delay.h"
#include "misc.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_usart.h"

#define ZDT_USART_TX_PIN             GPIO_Pin_10
#define ZDT_USART_RX_PIN             GPIO_Pin_11

#define ZDT_COMMAND_ENABLE           0xF3U
#define ZDT_COMMAND_ENABLE_KEY       0xABU
#define ZDT_COMMAND_READ_POSITION    0x36U
#define ZDT_COMMAND_VELOCITY         0xF6U
#define ZDT_COMMAND_POSITION         0xFDU
#define ZDT_COMMAND_STOP             0xFEU
#define ZDT_COMMAND_STOP_KEY         0x98U
#define ZDT_NO_SYNCHRONIZATION       0x00U
#define ZDT_POSITION_ABSOLUTE        0x01U
#define ZDT_COMMAND_RESPONSE_LENGTH  4U
#define ZDT_POSITION_RESPONSE_LENGTH 8U
#define ZDT_MAX_RESPONSE_LENGTH      ZDT_POSITION_RESPONSE_LENGTH
#define ZDT_MIN_SPEED_RPM            1U
#define ZDT_MAX_SPEED_RPM            3000U
#define STEPPER_POSITION_QUERY_TICKS         20U
#define STEPPER_POSITION_QUERY_TIMEOUT_TICKS 5U
#define STEPPER_POSITION_STALE_TICKS         120U
#define STEPPER_MOTION_ACK_TIMEOUT_TICKS     10U
#define STEPPER_MOTION_MAX_RETRIES            2U

static volatile uint8_t stepper_initialized = 0U;
static volatile uint8_t stepper_enabled = 0U;
static volatile uint8_t stepper_running = 0U;
static volatile uint8_t stepper_rx_index = 0U;
static volatile uint8_t stepper_rx_expected_length =
    ZDT_COMMAND_RESPONSE_LENGTH;
static volatile uint8_t stepper_rx_frame[ZDT_MAX_RESPONSE_LENGTH];
static volatile uint8_t stepper_last_response_status = 0U;
static volatile uint32_t stepper_response_count = 0U;
static volatile int32_t stepper_position = 0;
static volatile uint32_t stepper_position_sample_count = 0U;
static volatile uint8_t stepper_limit_state = STEPPER_LIMIT_NONE;
static uint8_t stepper_running_direction = STEPPER_DIR_FORWARD;
static uint8_t stepper_target_direction = STEPPER_DIR_REVERSE;
static uint16_t stepper_running_speed_rpm = 0U;
static uint8_t stepper_position_query_ticks = 0U;
static volatile uint8_t stepper_position_query_pending = 0U;
static volatile uint8_t stepper_position_query_timeout_ticks = 0U;
static volatile uint8_t stepper_motion_send_pending = 0U;
static volatile uint8_t stepper_motion_ack_pending = 0U;
static volatile uint8_t stepper_motion_ack_ticks = 0U;
static volatile uint8_t stepper_motion_retry_count = 0U;
static uint8_t stepper_motion_command = ZDT_COMMAND_VELOCITY;
static uint32_t stepper_target_pulses = 0UL;
static int32_t stepper_target_cpos = 0L;
static uint8_t stepper_target_cpos_valid = 0U;
static uint8_t stepper_position_stale_ticks =
    STEPPER_POSITION_STALE_TICKS;
static uint32_t stepper_safety_sample_count = 0U;

static uint8_t Stepper_PositionBlocksDirection(uint8_t direction,
                                                int32_t position)
{
    if (direction == STEPPER_DIR_FORWARD)
    {
        return (position <=
                (STEPPER_POSITION_UPPER_LIMIT +
                 STEPPER_POSITION_BRAKE_MARGIN)) ? 1U : 0U;
    }

    return (position >=
            (STEPPER_POSITION_LOWER_LIMIT -
             STEPPER_POSITION_BRAKE_MARGIN)) ? 1U : 0U;
}

static uint8_t Stepper_GetDirectionLimit(uint8_t direction)
{
    return (direction == STEPPER_DIR_FORWARD) ?
           STEPPER_LIMIT_UPPER : STEPPER_LIMIT_LOWER;
}

static void Stepper_SendByte(uint8_t data)
{
    while (USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET)
    {
    }
    USART_SendData(USART3, data);
}

static void Stepper_SendFrame(const uint8_t *frame, uint8_t length)
{
    uint8_t index;

    for (index = 0U; index < length; ++index)
    {
        Stepper_SendByte(frame[index]);
    }

    while (USART_GetFlagStatus(USART3, USART_FLAG_TC) == RESET)
    {
    }
}

static void Stepper_SendEnable(uint8_t enabled)
{
    uint8_t frame[6];

    frame[0] = ZDT_STEPPER_ADDRESS;
    frame[1] = ZDT_COMMAND_ENABLE;
    frame[2] = ZDT_COMMAND_ENABLE_KEY;
    frame[3] = (enabled != 0U) ? 1U : 0U;
    frame[4] = ZDT_NO_SYNCHRONIZATION;
    frame[5] = ZDT_STEPPER_CHECKSUM;
    Stepper_SendFrame(frame, (uint8_t)sizeof(frame));
}

static void Stepper_SendVelocity(uint8_t direction,
                                 uint16_t speed_rpm)
{
    uint8_t frame[8];

    frame[0] = ZDT_STEPPER_ADDRESS;
    frame[1] = ZDT_COMMAND_VELOCITY;
    frame[2] = (direction == STEPPER_DIR_FORWARD) ? 1U : 0U;
    frame[3] = (uint8_t)(speed_rpm >> 8);
    frame[4] = (uint8_t)speed_rpm;
    frame[5] = ZDT_STEPPER_ACCELERATION;
    frame[6] = ZDT_NO_SYNCHRONIZATION;
    frame[7] = ZDT_STEPPER_CHECKSUM;
    Stepper_SendFrame(frame, (uint8_t)sizeof(frame));
}

/* Exact EMM V5 Emm_V5_Pos_Control(..., raF=1, snF=false) layout. */
static void Stepper_SendAbsolutePosition(uint8_t direction,
                                         uint16_t speed_rpm,
                                         uint32_t pulses)
{
    uint8_t frame[13];

    frame[0] = ZDT_STEPPER_ADDRESS;
    frame[1] = ZDT_COMMAND_POSITION;
    frame[2] = (direction == STEPPER_DIR_FORWARD) ? 1U : 0U;
    frame[3] = (uint8_t)(speed_rpm >> 8);
    frame[4] = (uint8_t)speed_rpm;
    frame[5] = ZDT_STEPPER_ACCELERATION;
    frame[6] = (uint8_t)(pulses >> 24);
    frame[7] = (uint8_t)(pulses >> 16);
    frame[8] = (uint8_t)(pulses >> 8);
    frame[9] = (uint8_t)pulses;
    frame[10] = ZDT_POSITION_ABSOLUTE;
    frame[11] = ZDT_NO_SYNCHRONIZATION;
    frame[12] = ZDT_STEPPER_CHECKSUM;
    Stepper_SendFrame(frame, (uint8_t)sizeof(frame));
}

static void Stepper_TransmitPendingMotion(void)
{
    stepper_motion_send_pending = 0U;
    stepper_motion_ack_pending = 1U;
    stepper_motion_ack_ticks = 0U;
    if (stepper_motion_command == ZDT_COMMAND_POSITION)
    {
        Stepper_SendAbsolutePosition(stepper_target_direction,
                                     stepper_running_speed_rpm,
                                     stepper_target_pulses);
    }
    else
    {
        Stepper_SendVelocity(stepper_running_direction,
                             stepper_running_speed_rpm);
    }
}

static void Stepper_SendImmediateStop(void)
{
    const uint8_t frame[5] =
    {
        ZDT_STEPPER_ADDRESS,
        ZDT_COMMAND_STOP,
        ZDT_COMMAND_STOP_KEY,
        ZDT_NO_SYNCHRONIZATION,
        ZDT_STEPPER_CHECKSUM
    };

    Stepper_SendFrame(frame, (uint8_t)sizeof(frame));
}

static void Stepper_SavePositionResponse(void)
{
    uint32_t magnitude;
    int32_t position;

    magnitude = ((uint32_t)stepper_rx_frame[3] << 24) |
                ((uint32_t)stepper_rx_frame[4] << 16) |
                ((uint32_t)stepper_rx_frame[5] << 8) |
                (uint32_t)stepper_rx_frame[6];

    /*
     * CPOS is sign plus a 32-bit magnitude. Saturation keeps the public
     * signed value well-defined even after an unrealistically long run.
     */
    if (stepper_rx_frame[2] != 0U)
    {
        if (magnitude >= 0x80000000UL)
        {
            position = (int32_t)0x80000000UL;
        }
        else
        {
            position = -(int32_t)magnitude;
        }
    }
    else if (magnitude > 0x7FFFFFFFUL)
    {
        position = (int32_t)0x7FFFFFFFUL;
    }
    else
    {
        position = (int32_t)magnitude;
    }

    stepper_position = position;
    ++stepper_position_sample_count;
}

static void Stepper_ProcessReceivedByte(uint8_t received_byte)
{
    if (stepper_rx_index == 0U)
    {
        if (received_byte != ZDT_STEPPER_ADDRESS)
        {
            return;
        }

        stepper_rx_expected_length = ZDT_COMMAND_RESPONSE_LENGTH;
    }

    stepper_rx_frame[stepper_rx_index] = received_byte;
    ++stepper_rx_index;

    if (stepper_rx_index == 2U)
    {
        if (stepper_rx_frame[1] == ZDT_COMMAND_READ_POSITION)
        {
            stepper_rx_expected_length =
                ZDT_POSITION_RESPONSE_LENGTH;
        }
        else if ((stepper_rx_frame[1] == ZDT_COMMAND_ENABLE) ||
                 (stepper_rx_frame[1] == ZDT_COMMAND_VELOCITY) ||
                 (stepper_rx_frame[1] == ZDT_COMMAND_POSITION) ||
                 (stepper_rx_frame[1] == ZDT_COMMAND_STOP))
        {
            stepper_rx_expected_length =
                ZDT_COMMAND_RESPONSE_LENGTH;
        }
        else
        {
            /* Unknown command byte: abandon this partial frame now. */
            stepper_rx_index = 0U;
            return;
        }
    }

    if (stepper_rx_index >= stepper_rx_expected_length)
    {
        if (stepper_rx_frame[stepper_rx_expected_length - 1U] ==
            ZDT_STEPPER_CHECKSUM)
        {
            if ((stepper_rx_frame[1] == ZDT_COMMAND_READ_POSITION) &&
                (stepper_rx_expected_length ==
                 ZDT_POSITION_RESPONSE_LENGTH))
            {
                Stepper_SavePositionResponse();
                stepper_position_query_pending = 0U;
                stepper_position_query_timeout_ticks = 0U;
            }
            else if ((stepper_rx_frame[1] == ZDT_COMMAND_VELOCITY) ||
                     (stepper_rx_frame[1] == ZDT_COMMAND_POSITION))
            {
                /* The test page reports the result of the motion command. */
                stepper_last_response_status = stepper_rx_frame[2];
                stepper_motion_ack_pending = 0U;
                stepper_motion_ack_ticks = 0U;

                if (stepper_rx_frame[2] == STEPPER_RESPONSE_OK)
                {
                    /* Preserve a newer target queued while this ACK arrived. */
                    stepper_motion_retry_count = 0U;
                }
                else if ((stepper_running != 0U) &&
                         (stepper_motion_retry_count <
                          STEPPER_MOTION_MAX_RETRIES))
                {
                    ++stepper_motion_retry_count;
                    stepper_motion_send_pending = 1U;
                }
            }
            ++stepper_response_count;
        }
        stepper_rx_index = 0U;
    }
}

void Stepper_Init(void)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef usart;
    NVIC_InitTypeDef nvic;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO |
                          RCC_APB2Periph_GPIOB,
                          ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin = ZDT_USART_TX_PIN;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);

    gpio.GPIO_Pin = ZDT_USART_RX_PIN;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOB, &gpio);

    USART_DeInit(USART3);
    USART_StructInit(&usart);
    usart.USART_BaudRate = ZDT_STEPPER_BAUD_RATE;
    usart.USART_WordLength = USART_WordLength_8b;
    usart.USART_StopBits = USART_StopBits_1;
    usart.USART_Parity = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART3, &usart);

    nvic.NVIC_IRQChannel = USART3_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 2U;
    nvic.NVIC_IRQChannelSubPriority = 1U;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

    stepper_running = 0U;
    stepper_enabled = 0U;
    stepper_rx_index = 0U;
    stepper_rx_expected_length = ZDT_COMMAND_RESPONSE_LENGTH;
    stepper_last_response_status = 0U;
    stepper_response_count = 0U;
    stepper_position = 0;
    stepper_position_sample_count = 0U;
    stepper_limit_state = STEPPER_LIMIT_NONE;
    stepper_running_direction = STEPPER_DIR_FORWARD;
    stepper_target_direction = STEPPER_DIR_REVERSE;
    stepper_running_speed_rpm = 0U;
    stepper_position_query_ticks = 0U;
    stepper_position_query_pending = 0U;
    stepper_position_query_timeout_ticks = 0U;
    stepper_motion_send_pending = 0U;
    stepper_motion_ack_pending = 0U;
    stepper_motion_ack_ticks = 0U;
    stepper_motion_retry_count = 0U;
    stepper_motion_command = ZDT_COMMAND_VELOCITY;
    stepper_target_pulses = 0UL;
    stepper_target_cpos = 0L;
    stepper_target_cpos_valid = 0U;
    stepper_position_stale_ticks = STEPPER_POSITION_STALE_TICKS;
    stepper_safety_sample_count = 0U;
    stepper_initialized = 1U;

    USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);
    USART_Cmd(USART3, ENABLE);

    Stepper_SendImmediateStop();
    delay_ms(1U);
    Stepper_SendEnable(1U);
    delay_ms(2U);
    stepper_enabled = 1U;
    Stepper_RequestPosition();
}

uint8_t Stepper_StartContinuous(uint8_t direction,
                                uint16_t speed_rpm)
{
    uint32_t position_sample_count;
    int32_t position;

    if (stepper_initialized == 0U)
    {
        return 0U;
    }

    if ((Stepper_GetPosition(&position, &position_sample_count) == 0U) ||
        (stepper_position_stale_ticks >=
         STEPPER_POSITION_STALE_TICKS))
    {
        stepper_limit_state = STEPPER_LIMIT_POSITION_UNKNOWN;
        if (stepper_running != 0U)
        {
            Stepper_Stop();
        }
        Stepper_RequestPosition();
        return 0U;
    }

    if (Stepper_PositionBlocksDirection(direction, position) != 0U)
    {
        stepper_limit_state = Stepper_GetDirectionLimit(direction);
        if (stepper_running != 0U)
        {
            Stepper_Stop();
        }
        return 0U;
    }

    if (speed_rpm < ZDT_MIN_SPEED_RPM)
    {
        speed_rpm = ZDT_MIN_SPEED_RPM;
    }
    if (speed_rpm > ZDT_MAX_SPEED_RPM)
    {
        speed_rpm = ZDT_MAX_SPEED_RPM;
    }

    /*
     * Keep USART3 and the drive enabled while this test page is open. A
     * speed or direction change only needs one velocity frame; there is no
     * stop/disable/re-enable sequence on every key transition.
     */
    if (stepper_enabled == 0U)
    {
        Stepper_SendEnable(1U);
        delay_ms(2U);
        stepper_enabled = 1U;
    }

    stepper_running = 1U;
    stepper_running_direction = direction;
    stepper_running_speed_rpm = speed_rpm;
    stepper_last_response_status = 0U;
    stepper_motion_command = ZDT_COMMAND_VELOCITY;
    stepper_target_cpos_valid = 0U;
    stepper_motion_ack_pending = 0U;
    stepper_motion_ack_ticks = 0U;
    stepper_motion_retry_count = 0U;
    stepper_motion_send_pending = 1U;

    /*
     * A CPOS request may have been transmitted earlier in this same 1 ms
     * menu/control pass. Queue the velocity frame until that reply arrives
     * instead of making the drive process two commands back-to-back.
     */
    if (stepper_position_query_pending == 0U)
    {
        Stepper_TransmitPendingMotion();
    }
    stepper_limit_state = STEPPER_LIMIT_NONE;
    return 1U;
}

uint8_t Stepper_MoveAbsoluteCpos(int32_t target_cpos,
                                 uint16_t speed_rpm)
{
    uint32_t position_sample_count;
    uint32_t magnitude;
    int32_t current_cpos;

    if (stepper_initialized == 0U)
    {
        return 0U;
    }

    if ((Stepper_GetPosition(&current_cpos, &position_sample_count) == 0U) ||
        (stepper_position_stale_ticks >= STEPPER_POSITION_STALE_TICKS))
    {
        stepper_limit_state = STEPPER_LIMIT_POSITION_UNKNOWN;
        Stepper_RequestPosition();
        return 0U;
    }

    if ((target_cpos <=
         (STEPPER_POSITION_UPPER_LIMIT + STEPPER_POSITION_BRAKE_MARGIN)) ||
        (target_cpos >=
         (STEPPER_POSITION_LOWER_LIMIT - STEPPER_POSITION_BRAKE_MARGIN)))
    {
        stepper_limit_state = (target_cpos < 0L) ?
                              STEPPER_LIMIT_UPPER : STEPPER_LIMIT_LOWER;
        return 0U;
    }

    if ((stepper_target_cpos_valid != 0U) &&
        (stepper_motion_command == ZDT_COMMAND_POSITION) &&
        (target_cpos == stepper_target_cpos) &&
        ((stepper_motion_send_pending != 0U) ||
         (stepper_motion_ack_pending != 0U) ||
         (stepper_last_response_status == STEPPER_RESPONSE_OK)))
    {
        stepper_limit_state = STEPPER_LIMIT_NONE;
        return 1U;
    }

    if (speed_rpm < ZDT_MIN_SPEED_RPM)
    {
        speed_rpm = ZDT_MIN_SPEED_RPM;
    }
    if (speed_rpm > ZDT_MAX_SPEED_RPM)
    {
        speed_rpm = ZDT_MAX_SPEED_RPM;
    }

    if (stepper_enabled == 0U)
    {
        Stepper_SendEnable(1U);
        delay_ms(2U);
        stepper_enabled = 1U;
    }

    magnitude = (target_cpos < 0L) ?
                (uint32_t)(-target_cpos) : (uint32_t)target_cpos;
    magnitude =
        (magnitude * (uint32_t)STEPPER_INPUT_PULSES_PER_REVOLUTION +
         ((uint32_t)STEPPER_POSITION_UNITS_PER_REVOLUTION / 2UL)) /
        (uint32_t)STEPPER_POSITION_UNITS_PER_REVOLUTION;
    if ((target_cpos != 0L) && (magnitude == 0UL))
    {
        magnitude = 1UL;
    }

    /* 0xFD DIR is target sign; safety needs actual travel direction. */
    stepper_target_direction = (target_cpos < 0L) ?
                               STEPPER_DIR_FORWARD : STEPPER_DIR_REVERSE;
    stepper_running_direction = (target_cpos < current_cpos) ?
                                STEPPER_DIR_FORWARD : STEPPER_DIR_REVERSE;
    stepper_running_speed_rpm = speed_rpm;
    stepper_target_pulses = magnitude;
    stepper_target_cpos = target_cpos;
    stepper_target_cpos_valid = 1U;
    stepper_motion_command = ZDT_COMMAND_POSITION;
    stepper_running = 1U;
    stepper_last_response_status = 0U;
    stepper_motion_retry_count = 0U;
    stepper_motion_send_pending = 1U;

    /* Do not overlap an earlier ACK or a CPOS query on the same UART. */
    if ((stepper_motion_ack_pending == 0U) &&
        (stepper_position_query_pending == 0U))
    {
        Stepper_TransmitPendingMotion();
    }
    stepper_limit_state = STEPPER_LIMIT_NONE;
    (void)position_sample_count;
    return 1U;
}

void Stepper_Stop(void)
{
    if (stepper_initialized == 0U)
    {
        return;
    }

    /* Cancel a queued start before putting the stop frames on the wire. */
    stepper_running = 0U;
    stepper_running_speed_rpm = 0U;
    stepper_motion_send_pending = 0U;
    stepper_motion_ack_pending = 0U;
    stepper_motion_ack_ticks = 0U;
    stepper_motion_retry_count = 0U;
    stepper_target_cpos_valid = 0U;

    /* Send twice so one disturbed UART frame cannot leave the motor moving. */
    Stepper_SendImmediateStop();
    delay_ms(1U);
    Stepper_SendImmediateStop();
    /* Also discard a late velocity reply received during the stop pair. */
    stepper_motion_send_pending = 0U;
    stepper_motion_ack_pending = 0U;
    stepper_motion_ack_ticks = 0U;
    stepper_motion_retry_count = 0U;
    stepper_last_response_status = 0U;
}

void Stepper_Shutdown(void)
{
    if (stepper_initialized == 0U)
    {
        return;
    }

    if (stepper_running != 0U)
    {
        Stepper_SendImmediateStop();
        delay_ms(1U);
    }
    if (stepper_enabled != 0U)
    {
        Stepper_SendEnable(0U);
    }
    stepper_running = 0U;
    stepper_enabled = 0U;
    stepper_initialized = 0U;
    stepper_position_query_pending = 0U;
    stepper_position_query_timeout_ticks = 0U;
    stepper_motion_send_pending = 0U;
    stepper_motion_ack_pending = 0U;
    stepper_motion_ack_ticks = 0U;
    stepper_motion_retry_count = 0U;
    stepper_target_cpos_valid = 0U;
    stepper_position_stale_ticks = STEPPER_POSITION_STALE_TICKS;
}

uint8_t Stepper_IsRunning(void)
{
    return stepper_running;
}

uint32_t Stepper_GetResponseCount(void)
{
    return stepper_response_count;
}

void Stepper_ClearResponseCount(void)
{
    stepper_response_count = 0U;
    stepper_last_response_status = 0U;
}

uint8_t Stepper_GetLastResponseStatus(void)
{
    return stepper_last_response_status;
}

void Stepper_RequestPosition(void)
{
    const uint8_t frame[3] =
    {
        ZDT_STEPPER_ADDRESS,
        ZDT_COMMAND_READ_POSITION,
        ZDT_STEPPER_CHECKSUM
    };

    if (stepper_initialized == 0U)
    {
        return;
    }

    if ((stepper_position_query_pending != 0U) ||
        (stepper_motion_send_pending != 0U) ||
        (stepper_motion_ack_pending != 0U))
    {
        return;
    }

    stepper_position_query_pending = 1U;
    stepper_position_query_timeout_ticks = 0U;
    Stepper_SendFrame(frame, (uint8_t)sizeof(frame));
}

uint8_t Stepper_GetPosition(int32_t *position,
                            uint32_t *sample_count)
{
    uint32_t count_before;
    uint32_t count_after;
    int32_t sampled_position;

    if ((position == 0) || (sample_count == 0))
    {
        return 0U;
    }

    do
    {
        count_before = stepper_position_sample_count;
        sampled_position = stepper_position;
        count_after = stepper_position_sample_count;
    }
    while (count_before != count_after);

    *position = sampled_position;
    *sample_count = count_after;
    return (count_after != 0U) ? 1U : 0U;
}

uint8_t Stepper_Service(void)
{
    uint8_t position_available;
    uint32_t position_sample_count;
    int32_t position;

    if (stepper_initialized == 0U)
    {
        return 0U;
    }

    if (stepper_position_query_pending != 0U)
    {
        if (stepper_position_query_timeout_ticks <
            STEPPER_POSITION_QUERY_TIMEOUT_TICKS)
        {
            ++stepper_position_query_timeout_ticks;
        }
        else
        {
            /* Permit a retry if one CPOS response was lost. */
            stepper_position_query_pending = 0U;
            stepper_position_query_timeout_ticks = 0U;
            stepper_rx_index = 0U;
            stepper_rx_expected_length = ZDT_COMMAND_RESPONSE_LENGTH;
        }
    }

    if (stepper_motion_ack_pending != 0U)
    {
        if (stepper_motion_ack_ticks <
            STEPPER_MOTION_ACK_TIMEOUT_TICKS)
        {
            ++stepper_motion_ack_ticks;
        }
        else
        {
            stepper_motion_ack_pending = 0U;
            stepper_motion_ack_ticks = 0U;
            if ((stepper_running != 0U) &&
                (stepper_motion_retry_count <
                 STEPPER_MOTION_MAX_RETRIES))
            {
                ++stepper_motion_retry_count;
                stepper_motion_send_pending = 1U;
            }
        }
    }

    position_available =
        Stepper_GetPosition(&position, &position_sample_count);
    if ((position_available != 0U) &&
        (position_sample_count != stepper_safety_sample_count))
    {
        stepper_safety_sample_count = position_sample_count;
        stepper_position_stale_ticks = 0U;
    }
    else if (stepper_position_stale_ticks <
             STEPPER_POSITION_STALE_TICKS)
    {
        ++stepper_position_stale_ticks;
    }

    if (stepper_running == 0U)
    {
        ++stepper_position_query_ticks;
        if (stepper_position_query_ticks >=
            STEPPER_POSITION_QUERY_TICKS)
        {
            stepper_position_query_ticks = 0U;
            Stepper_RequestPosition();
        }
        return 0U;
    }

    if ((position_available == 0U) ||
        (stepper_position_stale_ticks >=
         STEPPER_POSITION_STALE_TICKS))
    {
        stepper_limit_state = STEPPER_LIMIT_POSITION_UNKNOWN;
        Stepper_Stop();
        return 1U;
    }

    if (Stepper_PositionBlocksDirection(stepper_running_direction,
                                        position) != 0U)
    {
        stepper_limit_state =
            Stepper_GetDirectionLimit(stepper_running_direction);
        Stepper_Stop();
        return 1U;
    }

    /* Motion commands take priority over the next periodic CPOS query. */
    if ((stepper_running != 0U) &&
        (stepper_motion_send_pending != 0U) &&
        (stepper_motion_ack_pending == 0U) &&
        (stepper_position_query_pending == 0U))
    {
        Stepper_TransmitPendingMotion();
    }

    ++stepper_position_query_ticks;
    if ((stepper_position_query_ticks >=
         STEPPER_POSITION_QUERY_TICKS) &&
        (stepper_motion_send_pending == 0U) &&
        (stepper_motion_ack_pending == 0U))
    {
        stepper_position_query_ticks = 0U;
        Stepper_RequestPosition();
    }

    return 0U;
}

uint8_t Stepper_GetLimitState(void)
{
    return stepper_limit_state;
}

void USART3_IRQHandler(void)
{
    uint8_t received_byte;

    if ((USART_GetFlagStatus(USART3, USART_FLAG_ORE) != RESET) ||
        (USART_GetFlagStatus(USART3, USART_FLAG_NE) != RESET) ||
        (USART_GetFlagStatus(USART3, USART_FLAG_FE) != RESET))
    {
        (void)USART_ReceiveData(USART3);
        stepper_rx_index = 0U;
        stepper_rx_expected_length = ZDT_COMMAND_RESPONSE_LENGTH;
        stepper_position_query_pending = 0U;
        stepper_position_query_timeout_ticks = 0U;
        return;
    }

    if (USART_GetITStatus(USART3, USART_IT_RXNE) != RESET)
    {
        received_byte = (uint8_t)USART_ReceiveData(USART3);
        Stepper_ProcessReceivedByte(received_byte);
    }
}
