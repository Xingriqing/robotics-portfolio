#pragma once
#include "zf_common_headfile.h"

namespace SmartPD{
    //分段配置
    enum SegmentConfig {
        DEV_P1 = 5,
        DEV_P2 = 15,
        DEV_P3 = 25,
        DEV_P4 = 35, 
        DEV_P5 = 45,
        DEV_P6 = 50,
    };
    typedef struct {
        float kp;
        float kd;
    } Set_Pid;
    extern Set_Pid SegmentPD[12];

    void SegmentPDController(int16_t err, float& kp, float& kd);
}