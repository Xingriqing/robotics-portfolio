#ifndef __OLED_H
#define __OLED_H

#include "stm32f10x.h"

/*
 * 4-pin 128 x 64 I2C OLED (SSD1306 compatible)
 *
 *   OLED GND -> STM32 GND
 *   OLED VCC -> STM32 3.3V
 *   OLED SCL -> PB8
 *   OLED SDA -> PB9
 *
 * The driver uses software I2C. The common 7-bit addresses 0x3C and
 * 0x3D are both detected automatically.
 */
#define OLED_WIDTH          128U
#define OLED_PAGE_COUNT       8U
#define OLED_COLUMN_OFFSET    0U

uint8_t OLED_Init(void);
void OLED_Clear(void);
void OLED_Fill(uint8_t pattern);
void OLED_SetCursor(uint8_t x, uint8_t page);
void OLED_ShowChar(uint8_t x, uint8_t page, char character);
void OLED_ShowString(uint8_t x, uint8_t page, const char *text);

#endif
