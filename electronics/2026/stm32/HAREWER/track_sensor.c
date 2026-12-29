#include "track_sensor.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"

static const int8_t track_weights_x10[TRACK_SENSOR_COUNT] =
{
    -25, -12, -7, 7, 12, 25
};

#define TRACK_I2C_SCL_PIN             GPIO_Pin_8
#define TRACK_I2C_SDA_PIN             GPIO_Pin_9
#define TRACK_I2C_STRETCH_TIMEOUT     2000U

#define TRACK_I2C_SCL_LOW()     (GPIOB->BRR  = TRACK_I2C_SCL_PIN)
#define TRACK_I2C_SCL_HIGH()    (GPIOB->BSRR = TRACK_I2C_SCL_PIN)
#define TRACK_I2C_SDA_LOW()     (GPIOB->BRR  = TRACK_I2C_SDA_PIN)
#define TRACK_I2C_SDA_HIGH()    (GPIOB->BSRR = TRACK_I2C_SDA_PIN)
#define TRACK_I2C_SCL_READ()    ((GPIOB->IDR & TRACK_I2C_SCL_PIN) != 0U)
#define TRACK_I2C_SDA_READ()    ((GPIOB->IDR & TRACK_I2C_SDA_PIN) != 0U)

static uint8_t track_sensor_raw = 0U;
static uint8_t track_sensor_communication_ok = 0U;

static void TrackSensor_I2CDelay(void)
{
    volatile uint16_t count;

    for (count = 0U; count < 100U; ++count)
    {
        __NOP();
    }
}

static void TrackSensor_I2CConfigure(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin = TRACK_I2C_SCL_PIN | TRACK_I2C_SDA_PIN;
    gpio.GPIO_Mode = GPIO_Mode_Out_OD;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);

    TRACK_I2C_SCL_HIGH();
    TRACK_I2C_SDA_HIGH();
    TrackSensor_I2CDelay();
}

static uint8_t TrackSensor_I2CClockHigh(void)
{
    uint16_t timeout = TRACK_I2C_STRETCH_TIMEOUT;

    TRACK_I2C_SCL_HIGH();
    while (TRACK_I2C_SCL_READ() == 0U)
    {
        if (timeout == 0U)
        {
            return 0U;
        }
        --timeout;
    }
    TrackSensor_I2CDelay();
    return 1U;
}

static void TrackSensor_I2CStop(void)
{
    TRACK_I2C_SDA_LOW();
    TrackSensor_I2CDelay();
    (void)TrackSensor_I2CClockHigh();
    TRACK_I2C_SDA_HIGH();
    TrackSensor_I2CDelay();
}

static void TrackSensor_I2CRecover(void)
{
    uint8_t pulse;

    TRACK_I2C_SDA_HIGH();
    for (pulse = 0U; pulse < 9U; ++pulse)
    {
        TRACK_I2C_SCL_LOW();
        TrackSensor_I2CDelay();
        (void)TrackSensor_I2CClockHigh();
    }
    TrackSensor_I2CStop();
}

static uint8_t TrackSensor_I2CStart(void)
{
    TRACK_I2C_SDA_HIGH();
    if (TrackSensor_I2CClockHigh() == 0U)
    {
        return 0U;
    }

    if (TRACK_I2C_SDA_READ() == 0U)
    {
        return 0U;
    }

    TRACK_I2C_SDA_LOW();
    TrackSensor_I2CDelay();
    TRACK_I2C_SCL_LOW();
    TrackSensor_I2CDelay();
    return 1U;
}

static uint8_t TrackSensor_I2CWriteByte(uint8_t data)
{
    uint8_t bit_index;
    uint8_t acknowledged;

    for (bit_index = 0U; bit_index < 8U; ++bit_index)
    {
        if ((data & 0x80U) != 0U)
        {
            TRACK_I2C_SDA_HIGH();
        }
        else
        {
            TRACK_I2C_SDA_LOW();
        }
        TrackSensor_I2CDelay();

        if (TrackSensor_I2CClockHigh() == 0U)
        {
            TRACK_I2C_SCL_LOW();
            TRACK_I2C_SDA_HIGH();
            return 0U;
        }
        TRACK_I2C_SCL_LOW();
        TrackSensor_I2CDelay();
        data <<= 1;
    }

    TRACK_I2C_SDA_HIGH();
    TrackSensor_I2CDelay();
    if (TrackSensor_I2CClockHigh() == 0U)
    {
        TRACK_I2C_SCL_LOW();
        return 0U;
    }
    acknowledged = (TRACK_I2C_SDA_READ() == 0U) ? 1U : 0U;
    TRACK_I2C_SCL_LOW();
    TrackSensor_I2CDelay();

    return acknowledged;
}

static uint8_t TrackSensor_I2CReadByte(uint8_t *value)
{
    uint8_t bit_index;
    uint8_t data = 0U;

    TRACK_I2C_SDA_HIGH();
    for (bit_index = 0U; bit_index < 8U; ++bit_index)
    {
        data <<= 1;
        if (TrackSensor_I2CClockHigh() == 0U)
        {
            TRACK_I2C_SCL_LOW();
            return 0U;
        }
        if (TRACK_I2C_SDA_READ() != 0U)
        {
            data |= 1U;
        }
        TRACK_I2C_SCL_LOW();
        TrackSensor_I2CDelay();
    }

    /*
     * This transaction reads one byte, so release SDA to send NACK on the
     * ninth clock before STOP.
     */
    TRACK_I2C_SDA_HIGH();
    if (TrackSensor_I2CClockHigh() == 0U)
    {
        TRACK_I2C_SCL_LOW();
        return 0U;
    }
    TRACK_I2C_SCL_LOW();
    TrackSensor_I2CDelay();

    *value = data;
    return 1U;
}

static uint8_t TrackSensor_ReadRegister(uint8_t register_address,
                                        uint8_t *value)
{
    uint8_t read_value;
    uint8_t write_address =
        (uint8_t)(TRACK_SENSOR_I2C_ADDRESS << 1);
    uint8_t read_address = (uint8_t)(write_address | 1U);

    if (value == 0)
    {
        return 0U;
    }

    if ((TrackSensor_I2CStart() == 0U) ||
        (TrackSensor_I2CWriteByte(write_address) == 0U) ||
        (TrackSensor_I2CWriteByte(register_address) == 0U) ||
        (TrackSensor_I2CStart() == 0U) ||
        (TrackSensor_I2CWriteByte(read_address) == 0U) ||
        (TrackSensor_I2CReadByte(&read_value) == 0U))
    {
        TrackSensor_I2CStop();
        TrackSensor_I2CRecover();
        return 0U;
    }

    TrackSensor_I2CStop();
    *value = read_value;
    return 1U;
}

void TrackSensor_Init(void)
{
    TrackSensor_I2CConfigure();
    track_sensor_raw = 0U;
    track_sensor_communication_ok = 0U;
}

uint8_t TrackSensor_ReadRaw(void)
{
    uint8_t new_raw;

    if (TrackSensor_ReadRegister(TRACK_SENSOR_STATE_REGISTER, &new_raw) != 0U)
    {
        new_raw &= TRACK_SENSOR_VALID_MASK;
        /*
         * Direct on-car mapping:
         * module bit 0 (physical left/S1)  -> controller bit 0 / OLED left;
         * module bit 5 (physical right/S6) -> controller bit 5 / OLED right.
         * Keep the module bit order unchanged.
         */
        track_sensor_raw = new_raw;
        track_sensor_communication_ok = 1U;
    }
    else
    {
        /*
         * Keep the previous valid sample so a single disturbed I2C frame
         * cannot look like six simultaneous line changes. The control layer
         * separately checks CommunicationOK and stops after repeated errors.
         */
        track_sensor_communication_ok = 0U;
    }

    return track_sensor_raw;
}

uint8_t TrackSensor_RawToActive(uint8_t raw)
{
#if TRACK_SENSOR_TARGET_IS_ONE
    return (uint8_t)(raw & TRACK_SENSOR_VALID_MASK);
#else
    return (uint8_t)(((uint8_t)(~raw)) & TRACK_SENSOR_VALID_MASK);
#endif
}

uint8_t TrackSensor_ReadActive(void)
{
    return TrackSensor_RawToActive(TrackSensor_ReadRaw());
}

uint8_t TrackSensor_CommunicationOK(void)
{
    return track_sensor_communication_ok;
}

uint8_t TrackSensor_IsActive(uint8_t active_data, uint8_t sensor_index)
{
    if (sensor_index >= TRACK_SENSOR_COUNT)
    {
        return 0U;
    }
    if ((((uint8_t)(1U << sensor_index)) & TRACK_SENSOR_VALID_MASK) == 0U)
    {
        return 0U;
    }
    return (uint8_t)((active_data >> sensor_index) & 1U);
}

uint8_t TrackSensor_ActiveCount(uint8_t active_data)
{
    uint8_t count = 0U;

    active_data &= TRACK_SENSOR_VALID_MASK;

    while (active_data != 0U)
    {
        count += (uint8_t)(active_data & 1U);
        active_data >>= 1;
    }
    return count;
}

float TrackSensor_GetError(uint8_t active_data)
{
    int16_t weighted_sum = 0;
    uint8_t count = 0U;
    uint8_t i;

    active_data &= TRACK_SENSOR_VALID_MASK;

    for (i = 0U; i < TRACK_SENSOR_COUNT; ++i)
    {
        if ((active_data & (uint8_t)(1U << i)) != 0U)
        {
            weighted_sum += track_weights_x10[i];
            ++count;
        }
    }

    if (count == 0U)
    {
        return 0.0f;
    }
    return (float)weighted_sum / ((float)count * 10.0f);
}

TrackSensorScenario TrackSensor_GetScenario(uint8_t active_data)
{
    uint8_t count;

    active_data &= TRACK_SENSOR_VALID_MASK;
    count = TrackSensor_ActiveCount(active_data);

    if (active_data == 0U)
    {
        return TRACK_SCENARIO_LOST;
    }
    if (count >= 5U)
    {
        return TRACK_SCENARIO_CROSS;
    }
    if ((active_data & 0x07U) != 0U && (active_data & 0x38U) == 0U)
    {
        return TRACK_SCENARIO_LEFT;
    }
    if ((active_data & 0x38U) != 0U && (active_data & 0x07U) == 0U)
    {
        return TRACK_SCENARIO_RIGHT;
    }
    return TRACK_SCENARIO_STRAIGHT;
}

void Trace_Init(void)
{
    TrackSensor_Init();
}

uint8_t Trace_Get(void)
{
    return TrackSensor_ReadActive();
}

float Trace_GetError(uint8_t sensor_data)
{
    return TrackSensor_GetError(sensor_data);
}

TraceScenario Trace_GetScenario(uint8_t sensor_data)
{
    return TrackSensor_GetScenario(sensor_data);
}
