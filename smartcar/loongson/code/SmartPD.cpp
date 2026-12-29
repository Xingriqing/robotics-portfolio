#include "SmartPD.h"

namespace SmartPD {
    Set_Pid SegmentPD[12] = {
        {0, 0},  //
        {0, 0},  //
        {0, 0},  //
        {0, 0},  //
        {0, 0},  //
        {0, 0},  //
        {0, 0},  //
        {0, 0},  //
        {0, 0},  //
        {0, 0},  //
        {0, 0},  //
        {0, 0},  //
    };
    /**
     * @brief 分段PID控制器
     * 
     * @param err 
     * @param pd 
     */
    void SegmentPDController(int16_t err, float& kp, float& kd) {
        // 确定绝对误差范围
        uint8_t abs_err = abs(err);
        
        if (err <= 0) {
            // 负误差区域
            if (abs_err <= DEV_P1) {
                kp = SegmentPD[5].kp;
                kd = SegmentPD[5].kd;
            } else if (abs_err <= DEV_P2) {
                kp = SegmentPD[4].kp;
                kd = SegmentPD[4].kd;
            } else if (abs_err <= DEV_P3) {
                kp = SegmentPD[3].kp;
                kd = SegmentPD[3].kd;
            } else if (abs_err <= DEV_P4) {
                kp = SegmentPD[2].kp;
                kd = SegmentPD[2].kd;
            } else if (abs_err <= DEV_P5) {
                kp = SegmentPD[1].kp;
                kd = SegmentPD[1].kd;
            } else {
                kp = SegmentPD[0].kp;
                kd = SegmentPD[0].kd;
            }   
        } else {
            if (abs_err <= DEV_P1) {
                kp = SegmentPD[5].kp;
                kd = SegmentPD[5].kd;
            } else if (abs_err <= DEV_P2) {
                kp = SegmentPD[4].kp;
                kd = SegmentPD[4].kd;
            } else if (abs_err <= DEV_P3) {
                kp = SegmentPD[3].kp;
                kd = SegmentPD[3].kd;
            } else if (abs_err <= DEV_P4) {
                kp = SegmentPD[2].kp;
                kd = SegmentPD[2].kd;
            } else if (abs_err <= DEV_P5) {
                kp = SegmentPD[1].kp;
                kd = SegmentPD[1].kd;
            } else {
                kp = SegmentPD[0].kp;
                kd = SegmentPD[0].kd;
            }   
        }
    }
}