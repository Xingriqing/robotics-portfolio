#include "oled.h"
#include "delay.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"

#define OLED_SCL_LOW()     (GPIOB->BRR  = GPIO_Pin_8)
#define OLED_SCL_HIGH()    (GPIOB->BSRR = GPIO_Pin_8)
#define OLED_SDA_LOW()     (GPIOB->BRR  = GPIO_Pin_9)
#define OLED_SDA_HIGH()    (GPIOB->BSRR = GPIO_Pin_9)
#define OLED_SDA_READ()    ((GPIOB->IDR & GPIO_Pin_9) != 0U)

static uint8_t oled_write_address = 0x78U;

static const uint8_t oled_font_number[10][5] =
{
    {0x3EU, 0x51U, 0x49U, 0x45U, 0x3EU},
    {0x00U, 0x42U, 0x7FU, 0x40U, 0x00U},
    {0x42U, 0x61U, 0x51U, 0x49U, 0x46U},
    {0x21U, 0x41U, 0x45U, 0x4BU, 0x31U},
    {0x18U, 0x14U, 0x12U, 0x7FU, 0x10U},
    {0x27U, 0x45U, 0x45U, 0x45U, 0x39U},
    {0x3CU, 0x4AU, 0x49U, 0x49U, 0x30U},
    {0x01U, 0x71U, 0x09U, 0x05U, 0x03U},
    {0x36U, 0x49U, 0x49U, 0x49U, 0x36U},
    {0x06U, 0x49U, 0x49U, 0x29U, 0x1EU}
};

static const uint8_t oled_font_upper[26][5] =
{
    {0x7EU, 0x11U, 0x11U, 0x11U, 0x7EU}, /* A */
    {0x7FU, 0x49U, 0x49U, 0x49U, 0x36U}, /* B */
    {0x3EU, 0x41U, 0x41U, 0x41U, 0x22U}, /* C */
    {0x7FU, 0x41U, 0x41U, 0x22U, 0x1CU}, /* D */
    {0x7FU, 0x49U, 0x49U, 0x49U, 0x41U}, /* E */
    {0x7FU, 0x09U, 0x09U, 0x09U, 0x01U}, /* F */
    {0x3EU, 0x41U, 0x49U, 0x49U, 0x7AU}, /* G */
    {0x7FU, 0x08U, 0x08U, 0x08U, 0x7FU}, /* H */
    {0x00U, 0x41U, 0x7FU, 0x41U, 0x00U}, /* I */
    {0x20U, 0x40U, 0x41U, 0x3FU, 0x01U}, /* J */
    {0x7FU, 0x08U, 0x14U, 0x22U, 0x41U}, /* K */
    {0x7FU, 0x40U, 0x40U, 0x40U, 0x40U}, /* L */
    {0x7FU, 0x02U, 0x0CU, 0x02U, 0x7FU}, /* M */
    {0x7FU, 0x04U, 0x08U, 0x10U, 0x7FU}, /* N */
    {0x3EU, 0x41U, 0x41U, 0x41U, 0x3EU}, /* O */
    {0x7FU, 0x09U, 0x09U, 0x09U, 0x06U}, /* P */
    {0x3EU, 0x41U, 0x51U, 0x21U, 0x5EU}, /* Q */
    {0x7FU, 0x09U, 0x19U, 0x29U, 0x46U}, /* R */
    {0x46U, 0x49U, 0x49U, 0x49U, 0x31U}, /* S */
    {0x01U, 0x01U, 0x7FU, 0x01U, 0x01U}, /* T */
    {0x3FU, 0x40U, 0x40U, 0x40U, 0x3FU}, /* U */
    {0x1FU, 0x20U, 0x40U, 0x20U, 0x1FU}, /* V */
    {0x3FU, 0x40U, 0x38U, 0x40U, 0x3FU}, /* W */
    {0x63U, 0x14U, 0x08U, 0x14U, 0x63U}, /* X */
    {0x07U, 0x08U, 0x70U, 0x08U, 0x07U}, /* Y */
    {0x61U, 0x51U, 0x49U, 0x45U, 0x43U}  /* Z */
};

static const uint8_t oled_font_space[5] =
{
    0x00U, 0x00U, 0x00U, 0x00U, 0x00U
};

static const uint8_t oled_font_dash[5] =
{
    0x08U, 0x08U, 0x08U, 0x08U, 0x08U
};

static const uint8_t oled_font_colon[5] =
{
    0x00U, 0x36U, 0x36U, 0x00U, 0x00U
};

static const uint8_t oled_font_dot[5] =
{
    0x00U, 0x60U, 0x60U, 0x00U, 0x00U
};

static const uint8_t oled_font_slash[5] =
{
    0x20U, 0x10U, 0x08U, 0x04U, 0x02U
};

static const uint8_t oled_font_plus[5] =
{
    0x08U, 0x08U, 0x3EU, 0x08U, 0x08U
};

static const uint8_t oled_font_percent[5] =
{
    0x63U, 0x13U, 0x08U, 0x64U, 0x63U
};

static const uint8_t oled_font_question[5] =
{
    0x02U, 0x01U, 0x51U, 0x09U, 0x06U
};

static void OLED_I2C_Delay(void)
{
    volatile uint8_t count;

    for (count = 0U; count < 40U; ++count)
    {
        __NOP();
    }
}

static void OLED_I2C_Start(void)
{
    OLED_SDA_HIGH();
    OLED_SCL_HIGH();
    OLED_I2C_Delay();
    OLED_SDA_LOW();
    OLED_I2C_Delay();
    OLED_SCL_LOW();
}

static void OLED_I2C_Stop(void)
{
    OLED_SDA_LOW();
    OLED_I2C_Delay();
    OLED_SCL_HIGH();
    OLED_I2C_Delay();
    OLED_SDA_HIGH();
    OLED_I2C_Delay();
}

static uint8_t OLED_I2C_WriteByte(uint8_t data)
{
    uint8_t bit;
    uint8_t acknowledged;

    for (bit = 0U; bit < 8U; ++bit)
    {
        OLED_SCL_LOW();

        if ((data & 0x80U) != 0U)
        {
            OLED_SDA_HIGH();
        }
        else
        {
            OLED_SDA_LOW();
        }

        OLED_I2C_Delay();
        OLED_SCL_HIGH();
        OLED_I2C_Delay();
        data <<= 1;
    }

    OLED_SCL_LOW();
    OLED_SDA_HIGH();
    OLED_I2C_Delay();
    OLED_SCL_HIGH();
    OLED_I2C_Delay();

    acknowledged = OLED_SDA_READ() ? 0U : 1U;

    OLED_SCL_LOW();
    OLED_I2C_Delay();
    return acknowledged;
}

static uint8_t OLED_ProbeAddress(uint8_t write_address)
{
    uint8_t acknowledged;

    OLED_I2C_Start();
    acknowledged = OLED_I2C_WriteByte(write_address);
    OLED_I2C_Stop();
    return acknowledged;
}

static void OLED_WriteCommand(uint8_t command)
{
    OLED_I2C_Start();
    OLED_I2C_WriteByte(oled_write_address);
    OLED_I2C_WriteByte(0x00U);
    OLED_I2C_WriteByte(command);
    OLED_I2C_Stop();
}

static void OLED_DataBegin(void)
{
    OLED_I2C_Start();
    OLED_I2C_WriteByte(oled_write_address);
    OLED_I2C_WriteByte(0x40U);
}

static void OLED_DataEnd(void)
{
    OLED_I2C_Stop();
}

static const uint8_t *OLED_GetGlyph(char character)
{
    if ((character >= 'a') && (character <= 'z'))
    {
        character = (char)(character - 'a' + 'A');
    }

    if ((character >= '0') && (character <= '9'))
    {
        return oled_font_number[(uint8_t)(character - '0')];
    }

    if ((character >= 'A') && (character <= 'Z'))
    {
        return oled_font_upper[(uint8_t)(character - 'A')];
    }

    if (character == ' ')
    {
        return oled_font_space;
    }

    if (character == '-')
    {
        return oled_font_dash;
    }

    if (character == ':')
    {
        return oled_font_colon;
    }

    if (character == '.')
    {
        return oled_font_dot;
    }

    if (character == '/')
    {
        return oled_font_slash;
    }

    if (character == '+')
    {
        return oled_font_plus;
    }

    if (character == '%')
    {
        return oled_font_percent;
    }

    return oled_font_question;
}

static void OLED_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin = GPIO_Pin_8 | GPIO_Pin_9;
    gpio.GPIO_Mode = GPIO_Mode_Out_OD;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);

    OLED_SCL_HIGH();
    OLED_SDA_HIGH();
}

uint8_t OLED_Init(void)
{
    uint8_t connected;

    OLED_GPIO_Init();
    delay_ms(100U);

    if (OLED_ProbeAddress(0x78U) != 0U)
    {
        oled_write_address = 0x78U;
        connected = 1U;
    }
    else if (OLED_ProbeAddress(0x7AU) != 0U)
    {
        oled_write_address = 0x7AU;
        connected = 1U;
    }
    else
    {
        oled_write_address = 0x78U;
        connected = 0U;
    }

    OLED_WriteCommand(0xAEU); /* Display off */
    OLED_WriteCommand(0xD5U);
    OLED_WriteCommand(0x80U);
    OLED_WriteCommand(0xA8U);
    OLED_WriteCommand(0x3FU);
    OLED_WriteCommand(0xD3U);
    OLED_WriteCommand(0x00U);
    OLED_WriteCommand(0x40U);
    OLED_WriteCommand(0x8DU);
    OLED_WriteCommand(0x14U); /* Internal charge pump */
    OLED_WriteCommand(0x20U);
    OLED_WriteCommand(0x02U); /* Page addressing mode */
    OLED_WriteCommand(0xA1U);
    OLED_WriteCommand(0xC8U);
    OLED_WriteCommand(0xDAU);
    OLED_WriteCommand(0x12U);
    OLED_WriteCommand(0x81U);
    OLED_WriteCommand(0xCFU);
    OLED_WriteCommand(0xD9U);
    OLED_WriteCommand(0xF1U);
    OLED_WriteCommand(0xDBU);
    OLED_WriteCommand(0x40U);
    OLED_WriteCommand(0xA4U);
    OLED_WriteCommand(0xA6U);
    OLED_WriteCommand(0x2EU);
    OLED_WriteCommand(0xAFU); /* Display on */

    OLED_Clear();
    return connected;
}

void OLED_SetCursor(uint8_t x, uint8_t page)
{
    uint8_t column;

    if ((x >= OLED_WIDTH) || (page >= OLED_PAGE_COUNT))
    {
        return;
    }

    column = (uint8_t)(x + OLED_COLUMN_OFFSET);
    OLED_WriteCommand((uint8_t)(0xB0U | page));
    OLED_WriteCommand((uint8_t)(0x00U | (column & 0x0FU)));
    OLED_WriteCommand((uint8_t)(0x10U | (column >> 4)));
}

void OLED_Fill(uint8_t pattern)
{
    uint8_t page;
    uint8_t column;

    for (page = 0U; page < OLED_PAGE_COUNT; ++page)
    {
        OLED_SetCursor(0U, page);
        OLED_DataBegin();

        for (column = 0U; column < OLED_WIDTH; ++column)
        {
            OLED_I2C_WriteByte(pattern);
        }

        OLED_DataEnd();
    }
}

void OLED_Clear(void)
{
    OLED_Fill(0x00U);
}

void OLED_ShowChar(uint8_t x, uint8_t page, char character)
{
    const uint8_t *glyph;
    uint8_t index;

    if ((x > (OLED_WIDTH - 6U)) || (page >= OLED_PAGE_COUNT))
    {
        return;
    }

    glyph = OLED_GetGlyph(character);
    OLED_SetCursor(x, page);
    OLED_DataBegin();

    for (index = 0U; index < 5U; ++index)
    {
        OLED_I2C_WriteByte(glyph[index]);
    }
    OLED_I2C_WriteByte(0x00U);

    OLED_DataEnd();
}

void OLED_ShowString(uint8_t x, uint8_t page, const char *text)
{
    const uint8_t *glyph;
    uint8_t index;

    if (text == 0)
    {
        return;
    }

    while ((*text != '\0') && (page < OLED_PAGE_COUNT))
    {
        if (x > (OLED_WIDTH - 6U))
        {
            x = 0U;
            ++page;
            if (page >= OLED_PAGE_COUNT)
            {
                break;
            }
        }

        /*
         * Keep one I2C data transaction open for the whole remainder of
         * this display line. The previous implementation called
         * OLED_ShowChar() here, which repositioned the cursor and opened
         * four I2C transactions for every single character.
         */
        OLED_SetCursor(x, page);
        OLED_DataBegin();

        while ((*text != '\0') && (x <= (OLED_WIDTH - 6U)))
        {
            glyph = OLED_GetGlyph(*text);
            for (index = 0U; index < 5U; ++index)
            {
                OLED_I2C_WriteByte(glyph[index]);
            }
            OLED_I2C_WriteByte(0x00U);

            x = (uint8_t)(x + 6U);
            ++text;
        }

        OLED_DataEnd();
    }
}
