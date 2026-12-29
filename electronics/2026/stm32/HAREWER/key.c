#include "key.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"

#define KEY_GPIO_PORT       GPIOC
#define KEY_GPIO_PINS       (GPIO_Pin_6 | GPIO_Pin_7 | \
                             GPIO_Pin_8 | GPIO_Pin_9)
#define KEY_GPIO_FIRST_PIN  6U
#define KEY_SCAN_HZ          1000UL
#define KEY_DEBOUNCE_TICKS      3U

static volatile uint8_t key_stable_state = KEY_NONE_PRESSED;
static volatile uint8_t key_candidate_state = KEY_NONE_PRESSED;
static volatile uint8_t key_candidate_ticks = 0U;
static volatile uint8_t key_pressed_events = KEY_NONE_PRESSED;

void Key_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin = KEY_GPIO_PINS;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(KEY_GPIO_PORT, &gpio);

    key_stable_state = Key_ReadRaw();
    key_candidate_state = key_stable_state;
    key_candidate_ticks = 0U;
    key_pressed_events = KEY_NONE_PRESSED;

    /*
     * Sample independently of the main loop. OLED software-I2C writes can
     * occupy the foreground for several milliseconds; the interrupt sampler
     * keeps a short, valid press from disappearing during that interval.
     */
    (void)SysTick_Config(SystemCoreClock / KEY_SCAN_HZ);
}

uint8_t Key_ReadRaw(void)
{
    uint16_t pin_levels;

    pin_levels = GPIO_ReadInputData(KEY_GPIO_PORT);

    /*
     * PC6..PC9 are contiguous. Invert them because a pressed key is low,
     * then move the four key bits to bit 0..bit 3.
     */
    return (uint8_t)((((uint16_t)(~pin_levels)) >> KEY_GPIO_FIRST_PIN) &
                     KEY_ALL_PRESSED);
}

uint8_t Key_Scan(void)
{
    return key_stable_state;
}

uint8_t Key_TakePressedEvents(void)
{
    uint8_t pressed_events;

    __disable_irq();
    pressed_events = key_pressed_events;
    key_pressed_events = KEY_NONE_PRESSED;
    __enable_irq();

    return pressed_events;
}

void Key_Tick1ms(void)
{
    uint8_t raw_state = Key_ReadRaw();
    uint8_t pressed;

    if (raw_state == key_stable_state)
    {
        key_candidate_state = raw_state;
        key_candidate_ticks = 0U;
        return;
    }

    if (raw_state != key_candidate_state)
    {
        key_candidate_state = raw_state;
        key_candidate_ticks = 1U;
        return;
    }

    if (key_candidate_ticks < KEY_DEBOUNCE_TICKS)
    {
        ++key_candidate_ticks;
    }
    if (key_candidate_ticks >= KEY_DEBOUNCE_TICKS)
    {
        pressed = (uint8_t)(key_candidate_state &
                            (uint8_t)(~key_stable_state));
        key_stable_state = key_candidate_state;
        key_pressed_events = (uint8_t)(key_pressed_events | pressed);
        key_candidate_ticks = 0U;
    }
}
