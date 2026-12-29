#pragma once
#include "zf_common_headfile.h"

namespace Servo {

    typedef struct {
        uint16_t l_max;     // 左打满
        uint16_t r_max;     // 右打满
        uint16_t mid;       // 中值
        uint16_t cur;       // 当前值
        int16_t cal;       // 计算值
    }PWM;
    extern PWM duty;
    // 初始化舵机控制（需指定设备树路径）
    void Init();
    
    // 设置脉冲宽度（单位：微秒）
    void SetPulse(uint16_t pulse_us);

    void Cornering();

    void servo_test();
}