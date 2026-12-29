#include "delay.h"
#include <stdint.h>

#define DWT_CYCCNT   *(volatile uint32_t *)0xE0001004
#define DWT_CONTROL  *(volatile uint32_t *)0xE0001000
#define DEMCR        *(volatile uint32_t *)0xE000EDFC

// 初始化 DWT 计数器
void DWT_Init(void) {
    DEMCR |= (1 << 24);    // 启用 DWT
    DWT_CYCCNT = 0;        // 重置计数器
    DWT_CONTROL |= (1 << 0); // 启用 CYCCNT
}

// 纳秒级延时（基于 DWT）
void delay_ns(uint32_t ns) {
    uint32_t start = DWT_CYCCNT;
    uint32_t cycles = (ns * 72) / 1000; // 72MHz → 1ns ≈ 0.072 cycles
    while ((DWT_CYCCNT - start) < cycles);
}

// 毫秒级延时（基于 DWT）
void delay_ms(uint32_t ms) {
    uint32_t start = DWT_CYCCNT;
    uint32_t cycles = ms * (72000000 / 1000); // 72MHz → 1ms = 72000 cycles
    while ((DWT_CYCCNT - start) < cycles);
}

// 微秒级延时（精度 ±1us）
void delay_us(uint32_t us) {
    uint32_t start = DWT_CYCCNT;
    uint32_t cycles = us * 72; // 72MHz → 1us = 72 cycles
    while ((DWT_CYCCNT - start) < cycles);
}
