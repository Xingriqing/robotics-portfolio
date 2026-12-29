#include "jy901s.h"
#include "misc.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_usart.h"

#define JY901S_FRAME_HEADER              0x55U
#define JY901S_FRAME_LENGTH                11U
#define JY901S_PACKET_ACCELERATION       0x51U
#define JY901S_PACKET_ANGULAR_VELOCITY   0x52U
#define JY901S_PACKET_ANGLE              0x53U

#define JY901S_ACCELERATION_SCALE_G      (16.0f / 32768.0f)
#define JY901S_ANGULAR_RATE_SCALE_DPS    (2000.0f / 32768.0f)
#define JY901S_ANGLE_SCALE_DEG           (180.0f / 32768.0f)
#define JY901S_TEMPERATURE_SCALE_C       (1.0f / 100.0f)

static uint8_t jy901s_rx_frame[JY901S_FRAME_LENGTH];
static uint8_t jy901s_rx_index = 0U;

static volatile int16_t jy901s_acceleration_raw[3];
static volatile int16_t jy901s_angular_velocity_raw[3];
static volatile int16_t jy901s_angle_raw[3];
static volatile int16_t jy901s_temperature_raw = 0;
static volatile uint8_t jy901s_valid_flags = 0U;
static volatile uint32_t jy901s_valid_frame_count = 0U;
static volatile uint32_t jy901s_acceleration_frame_count = 0U;
static volatile uint32_t jy901s_angular_velocity_frame_count = 0U;
static volatile uint32_t jy901s_checksum_error_count = 0U;
static volatile uint32_t jy901s_overrun_error_count = 0U;

static int16_t JY901S_ReadS16(const uint8_t *bytes)
{
    uint16_t value;

    value = (uint16_t)bytes[0];
    value |= (uint16_t)((uint16_t)bytes[1] << 8);
    return (int16_t)value;
}

static void JY901S_DecodeFrame(const uint8_t *frame)
{
    int16_t value_x;
    int16_t value_y;
    int16_t value_z;
    int16_t temperature;

    value_x = JY901S_ReadS16(&frame[2]);
    value_y = JY901S_ReadS16(&frame[4]);
    value_z = JY901S_ReadS16(&frame[6]);
    temperature = JY901S_ReadS16(&frame[8]);

    switch (frame[1])
    {
        case JY901S_PACKET_ACCELERATION:
            jy901s_acceleration_raw[0] = value_x;
            jy901s_acceleration_raw[1] = value_y;
            jy901s_acceleration_raw[2] = value_z;
            jy901s_temperature_raw = temperature;
            jy901s_valid_flags |= JY901S_DATA_ACCELERATION;
            ++jy901s_acceleration_frame_count;
            break;

        case JY901S_PACKET_ANGULAR_VELOCITY:
            jy901s_angular_velocity_raw[0] = value_x;
            jy901s_angular_velocity_raw[1] = value_y;
            jy901s_angular_velocity_raw[2] = value_z;
            jy901s_temperature_raw = temperature;
            jy901s_valid_flags |= JY901S_DATA_ANGULAR_VELOCITY;
            ++jy901s_angular_velocity_frame_count;
            break;

        case JY901S_PACKET_ANGLE:
            jy901s_angle_raw[0] = value_x;
            jy901s_angle_raw[1] = value_y;
            jy901s_angle_raw[2] = value_z;
            jy901s_temperature_raw = temperature;
            jy901s_valid_flags |= JY901S_DATA_ANGLE;
            break;

        default:
            /* Other valid WIT packet types are intentionally ignored. */
            break;
    }
}

static void JY901S_ProcessReceivedByte(uint8_t received_byte)
{
    uint8_t checksum;
    uint8_t index;

    if (jy901s_rx_index == 0U)
    {
        if (received_byte != JY901S_FRAME_HEADER)
        {
            return;
        }

        jy901s_rx_frame[0] = received_byte;
        jy901s_rx_index = 1U;
        return;
    }

    jy901s_rx_frame[jy901s_rx_index] = received_byte;
    ++jy901s_rx_index;

    if (jy901s_rx_index < JY901S_FRAME_LENGTH)
    {
        return;
    }

    checksum = 0U;
    for (index = 0U; index < (JY901S_FRAME_LENGTH - 1U); ++index)
    {
        checksum = (uint8_t)(checksum + jy901s_rx_frame[index]);
    }

    if (checksum == jy901s_rx_frame[JY901S_FRAME_LENGTH - 1U])
    {
        ++jy901s_valid_frame_count;
        JY901S_DecodeFrame(jy901s_rx_frame);
    }
    else
    {
        ++jy901s_checksum_error_count;
    }

    jy901s_rx_index = 0U;
}

static void JY901S_SendByte(uint8_t data)
{
    while (USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET)
    {
    }

    USART_SendData(USART2, data);
}

void JY901S_Init(void)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef usart;
    NVIC_InitTypeDef nvic;

    jy901s_rx_index = 0U;
    jy901s_valid_flags = 0U;
    jy901s_valid_frame_count = 0U;
    jy901s_acceleration_frame_count = 0U;
    jy901s_angular_velocity_frame_count = 0U;
    jy901s_checksum_error_count = 0U;
    jy901s_overrun_error_count = 0U;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin = GPIO_Pin_2;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin = GPIO_Pin_3;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &gpio);

    USART_DeInit(USART2);
    USART_StructInit(&usart);
    usart.USART_BaudRate = JY901S_USART_BAUD_RATE;
    usart.USART_WordLength = USART_WordLength_8b;
    usart.USART_StopBits = USART_StopBits_1;
    usart.USART_Parity = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART2, &usart);

    nvic.NVIC_IRQChannel = USART2_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 2U;
    nvic.NVIC_IRQChannelSubPriority = 0U;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
    USART_Cmd(USART2, ENABLE);
}

uint8_t JY901S_GetData(JY901S_Data *data)
{
    int16_t acceleration_raw[3];
    int16_t angular_velocity_raw[3];
    int16_t angle_raw[3];
    int16_t temperature_raw;
    uint8_t valid_flags;
    uint32_t valid_frame_count;
    uint32_t acceleration_frame_count;
    uint32_t angular_velocity_frame_count;
    uint32_t checksum_error_count;
    uint32_t overrun_error_count;
    uint32_t interrupt_mask;

    if (data == 0)
    {
        return 0U;
    }

    interrupt_mask = __get_PRIMASK();
    __disable_irq();

    acceleration_raw[0] = jy901s_acceleration_raw[0];
    acceleration_raw[1] = jy901s_acceleration_raw[1];
    acceleration_raw[2] = jy901s_acceleration_raw[2];
    angular_velocity_raw[0] = jy901s_angular_velocity_raw[0];
    angular_velocity_raw[1] = jy901s_angular_velocity_raw[1];
    angular_velocity_raw[2] = jy901s_angular_velocity_raw[2];
    angle_raw[0] = jy901s_angle_raw[0];
    angle_raw[1] = jy901s_angle_raw[1];
    angle_raw[2] = jy901s_angle_raw[2];
    temperature_raw = jy901s_temperature_raw;
    valid_flags = jy901s_valid_flags;
    valid_frame_count = jy901s_valid_frame_count;
    acceleration_frame_count = jy901s_acceleration_frame_count;
    angular_velocity_frame_count =
        jy901s_angular_velocity_frame_count;
    checksum_error_count = jy901s_checksum_error_count;
    overrun_error_count = jy901s_overrun_error_count;

    __set_PRIMASK(interrupt_mask);

    data->acceleration_x_g =
        (float)acceleration_raw[0] * JY901S_ACCELERATION_SCALE_G;
    data->acceleration_y_g =
        (float)acceleration_raw[1] * JY901S_ACCELERATION_SCALE_G;
    data->acceleration_z_g =
        (float)acceleration_raw[2] * JY901S_ACCELERATION_SCALE_G;
    data->angular_velocity_x_dps =
        (float)angular_velocity_raw[0] * JY901S_ANGULAR_RATE_SCALE_DPS;
    data->angular_velocity_y_dps =
        (float)angular_velocity_raw[1] * JY901S_ANGULAR_RATE_SCALE_DPS;
    data->angular_velocity_z_dps =
        (float)angular_velocity_raw[2] * JY901S_ANGULAR_RATE_SCALE_DPS;
    data->roll_deg = (float)angle_raw[0] * JY901S_ANGLE_SCALE_DEG;
    data->pitch_deg = (float)angle_raw[1] * JY901S_ANGLE_SCALE_DEG;
    data->yaw_deg = (float)angle_raw[2] * JY901S_ANGLE_SCALE_DEG;
    data->temperature_c =
        (float)temperature_raw * JY901S_TEMPERATURE_SCALE_C;
    data->valid_flags = valid_flags;
    data->valid_frame_count = valid_frame_count;
    data->acceleration_frame_count = acceleration_frame_count;
    data->angular_velocity_frame_count =
        angular_velocity_frame_count;
    data->checksum_error_count = checksum_error_count;
    data->overrun_error_count = overrun_error_count;

    return valid_flags;
}

uint8_t JY901S_HasData(uint8_t required_flags)
{
    return ((jy901s_valid_flags & required_flags) == required_flags) ?
           1U : 0U;
}

uint8_t JY901S_IsReceiving(void)
{
    return (jy901s_valid_frame_count != 0U) ? 1U : 0U;
}

void JY901S_WriteRegister(uint8_t register_address, uint16_t value)
{
    JY901S_SendByte(0xFFU);
    JY901S_SendByte(0xAAU);
    JY901S_SendByte(register_address);
    JY901S_SendByte((uint8_t)(value & 0x00FFU));
    JY901S_SendByte((uint8_t)(value >> 8));

    while (USART_GetFlagStatus(USART2, USART_FLAG_TC) == RESET)
    {
    }
}

void USART2_IRQHandler(void)
{
    uint16_t status;
    uint8_t received_byte;

    status = USART2->SR;

    if ((status & USART_SR_ORE) != 0U)
    {
        ++jy901s_overrun_error_count;
    }

    if ((status & USART_SR_RXNE) != 0U)
    {
        /*
         * Reading SR above and DR here clears RXNE and any simultaneous
         * overrun condition on STM32F1.
         */
        received_byte = (uint8_t)USART2->DR;
        JY901S_ProcessReceivedByte(received_byte);
    }
    else if ((status & USART_SR_ORE) != 0U)
    {
        /* Complete the SR/DR read sequence when only ORE is pending. */
        received_byte = (uint8_t)USART2->DR;
        (void)received_byte;
    }
}
