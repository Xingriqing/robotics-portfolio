#include "Control.h"

namespace Control{
    //目标速度
    Current_Speed aim_speed = {
        .cur_L = 0,
        .cur_R = 0
    };
    //电机PWM
    Motor_PWM pwm = {
        .L = 0,
        .R = 0
    };
    //BLDC电机PWM
    Motor_PWM BLDC = {
        .L = 0,
        .R = 0
    };
    //长直道速度
    Set_Speed LongStrSpeed = {
        .set_speed = 200,
        .dif = 0.0,
        .BLDC_duty = 0,
        .err_row = 35
    };
    //短直道速度
    Set_Speed ShortStrSpeed = {
        .set_speed = 200,
        .dif = 0.0,
        .BLDC_duty = 0,
        .err_row = 35
    };
    //弯道速度
    Set_Speed CurveSpeed = {
        .set_speed = 200,
        .dif = 0.0,
        .BLDC_duty = 0,
        .err_row = 35
    };
    //环岛速度
    Set_Speed IslandSpeed = {
        .set_speed = 200,
        .dif = 0.0,
        .BLDC_duty = 0,
        .err_row = 35
    };
    //坡道速度
    Set_Speed RampSpeed = {
        .set_speed = 200,
        .dif = 0.0,
        .BLDC_duty = 0,
        .err_row = 35
    };
    //长直道PID参数
    Set_Pid LongStrPid = {
        .kp = 0.0,
        .kd = 0.0
    };
    //短直道PID参数
    Set_Pid ShortStrPid = {
        .kp = 0.0,
        .kd = 0.0
    };
    //弯道PID参数
    Set_Pid CurvePid = {
        .kp = 0.0,
        .kd = 0.0
    };
    //环岛PID参数
    Set_Pid IslandPid = {
        .kp = 0.0,
        .kd = 0.0
    };
    //坡道PID参数
    Set_Pid RampPid = {
        .kp = 0.0,
        .kd = 0.0
    };
    uint8_t RoadSegment_t = SHORT; 
    uint16_t stop_count = 0; // 停车计帧
    float dif_rep = 0.1; // 差速补偿
    //-------------------------------------------------------------------------------------------------------------------
    // 函数简介: 控制输出
    // 参数说明:
    // 返回参数:
    // 使用示例: Control::speed_decision();
    // 备注信息:
    //-------------------------------------------------------------------------------------------------------------------
    void ControlOutput(uint8_t RoadSegment)
    {
        const int16_t MAX_DELTA = 100;
        //RoadSegment = CURVE;
        if (MenuSystem::Car_flag.stop == 0){
            switch (RoadSegment)
            {
            case LOOG: 
                if (Error::Err.current > 0){
                    aim_speed.cur_L = LongStrSpeed.set_speed - my_min(LongStrSpeed.dif * Error::Err.current * (1 - dif_rep), MAX_DELTA);
                    aim_speed.cur_R = LongStrSpeed.set_speed + my_min(LongStrSpeed.dif * Error::Err.current * (1 + dif_rep), MAX_DELTA);
                }else{
                    aim_speed.cur_L = LongStrSpeed.set_speed - my_min(LongStrSpeed.dif * Error::Err.current * (1 + dif_rep), MAX_DELTA);
                    aim_speed.cur_R = LongStrSpeed.set_speed + my_min(LongStrSpeed.dif * Error::Err.current * (1 - dif_rep), MAX_DELTA);
                }
                // PID::turn_pid.kp = LongStrPid.kp;
                // PID::turn_pid.kd = LongStrPid.kd;
                //Error::Err.row = LongStrSpeed.err_row; // 设置长直道误差行数
                if (MenuSystem::Car_flag.test == 1 && MenuSystem::Car_flag.bldc == 0){
                    //BLDC::duty = LongStrSpeed.BLDC_duty;
                }else{
                    BLDC.L = LongStrSpeed.BLDC_duty; 
                    BLDC.R = LongStrSpeed.BLDC_duty;
                }
                break;
            case SHORT:
                if (Error::Err.current > 0){
                    aim_speed.cur_L = ShortStrSpeed.set_speed - my_min(ShortStrSpeed.dif * Error::Err.current * (1 - dif_rep), MAX_DELTA);
                    aim_speed.cur_R = ShortStrSpeed.set_speed + my_min(ShortStrSpeed.dif * Error::Err.current * (1 + dif_rep), MAX_DELTA);
                }else{
                    aim_speed.cur_L = ShortStrSpeed.set_speed - my_min(ShortStrSpeed.dif * Error::Err.current * (1 + dif_rep), MAX_DELTA);
                    aim_speed.cur_R = ShortStrSpeed.set_speed + my_min(ShortStrSpeed.dif * Error::Err.current * (1 - dif_rep), MAX_DELTA);
                }
                
                // PID::turn_pid.kp = ShortStrPid.kp;
                // PID::turn_pid.kd = ShortStrPid.kd;
                // Error::Err.row = ShortStrSpeed.err_row; // 设置短直道误差行数
                if (MenuSystem::Car_flag.test == 1 && MenuSystem::Car_flag.bldc == 0){
                    //BLDC::duty = ShortStrSpeed.BLDC_duty;
                }else{
                    BLDC.L = ShortStrSpeed.BLDC_duty; 
                    BLDC.R = ShortStrSpeed.BLDC_duty;
                }

                MenuSystem::beep_off();
                break;
            case CURVE:
                //分段PD控制器
                //SmartPD::SegmentPDController(Error::Err.current, CurvePid.kp, CurvePid.kd);
                if (Error::Err.current > 0){
                    aim_speed.cur_L = CurveSpeed.set_speed - my_min(CurveSpeed.dif * Error::Err.current * (1 - dif_rep), MAX_DELTA);
                    aim_speed.cur_R = CurveSpeed.set_speed + my_min(CurveSpeed.dif * Error::Err.current * (1 + dif_rep), MAX_DELTA);
                }else{
                    aim_speed.cur_L = CurveSpeed.set_speed - my_min(CurveSpeed.dif * Error::Err.current * (1 + dif_rep), MAX_DELTA);
                    aim_speed.cur_R = CurveSpeed.set_speed + my_min(CurveSpeed.dif * Error::Err.current * (1 - dif_rep), MAX_DELTA);
                }
                // PID::turn_pid.kp = CurvePid.kp;
                // PID::turn_pid.kd = CurvePid.kd;
                //Error::Err.row = CurveSpeed.err_row; // 设置弯道误差行数
                if (MenuSystem::Car_flag.test == 1 && MenuSystem::Car_flag.bldc == 0){
                    //BLDC::duty = CurveSpeed.BLDC_duty;
                }else{
                    BLDC.L = CurveSpeed.BLDC_duty;
                    BLDC.R = CurveSpeed.BLDC_duty ; 
                }
                MenuSystem::beep_on();
                break;
            case ISLAND:
                
                if (Error::Err.current > 0){
                    aim_speed.cur_L = IslandSpeed.set_speed - my_min(IslandSpeed.dif * Error::Err.current * (1 - dif_rep), MAX_DELTA);
                    aim_speed.cur_R = IslandSpeed.set_speed + my_min(IslandSpeed.dif * Error::Err.current * (1 + dif_rep), MAX_DELTA);
                }else{
                    aim_speed.cur_L = IslandSpeed.set_speed - my_min(IslandSpeed.dif * Error::Err.current * (1 + dif_rep), MAX_DELTA);
                    aim_speed.cur_R = IslandSpeed.set_speed + my_min(IslandSpeed.dif * Error::Err.current * (1 - dif_rep), MAX_DELTA);
                }
                // PID::turn_pid.kp = IslandPid.kp;
                // PID::turn_pid.kd = IslandPid.kd;
                // Error::Err.row = IslandSpeed.err_row; // 设置环岛误差行数
                if (MenuSystem::Car_flag.test == 1 && MenuSystem::Car_flag.bldc == 0){
                    //BLDC::duty = IslandSpeed.BLDC_duty;
                }else{
                    BLDC::duty = IslandSpeed.BLDC_duty;
                }
                MenuSystem::beep_on();
                break;
            case RAMP:
                if (Error::Err.current > 0){
                    aim_speed.cur_L = RampSpeed.set_speed - my_min(RampSpeed.dif * Error::Err.current * (1 - dif_rep), MAX_DELTA);
                    aim_speed.cur_R = RampSpeed.set_speed + my_min(RampSpeed.dif * Error::Err.current * (1 + dif_rep), MAX_DELTA);
                }else{
                    aim_speed.cur_L = RampSpeed.set_speed - my_min(RampSpeed.dif * Error::Err.current * (1 + dif_rep), MAX_DELTA);
                    aim_speed.cur_R = RampSpeed.set_speed + my_min(RampSpeed.dif * Error::Err.current * (1 - dif_rep), MAX_DELTA);
                }
                // PID::turn_pid.kp = RampPid.kp;
                // PID::turn_pid.kd = RampPid.kd;
                // Error::Err.row = RampSpeed.err_row; // 设置坡道误差行数
                if (MenuSystem::Car_flag.test == 1 && MenuSystem::Car_flag.bldc == 0){
                    //BLDC::duty = RampSpeed.BLDC_duty;
                }else{
                    BLDC.L = RampSpeed.BLDC_duty; 
                    BLDC.R = RampSpeed.BLDC_duty;
                }
                MenuSystem::beep_on();
                break;
            default:
                break;
            }
        }else{
            PID::turn_pid.kp = ShortStrPid.kp;
            PID::turn_pid.kd = ShortStrPid.kd;
            aim_speed.cur_L = -5; // 停车速度
            aim_speed.cur_R = -5; // 停车速度
        }
        PID::turn_pid.kp = Fuzzy_P(Error::Err.current, Error::Err.current - Error::Err.last);
        // printf("Turn PID Kp: %f\n", PID::turn_pid.kp);
        PID::turn_pid.kd = 4.5;
        //PID::turn_pid.kd = Fuzzy_D(Error::Err.current, Error::Err.current - Error::Err.previous);
        Servo::duty.cal=PID::TurnPID(0, Error::Err.current, &PID::turn_pid);

        if(MenuSystem::Car_flag.test == 1 && MenuSystem::Car_flag.turn == 0){
            Servo::SetPulse(0);
        }else{
            Servo::Cornering();
        }
    }
    //-------------------------------------------------------------------------------------------------------------------
    // 函数简介: 停车检测
    // 参数说明: mode停车0为自动模式1为手动模式
    // 返回参数: 电机停止
    // 使用示例: Control::stop(1);
    // 备注信息: 自动模式(检测出界保护)手动模式(运行立刻停车)
    //-------------------------------------------------------------------------------------------------------------------
    void stop(uint8_t mode){
        if(mode == 1){
                MenuSystem::Car_flag.stop = 1;
        }
        else if(mode == 0){
            if(Camera::outlier_count >= (WIDTH * 3) - 30 && MenuSystem::Car_flag.init == 1 ){
                if(MenuSystem::Car_flag.test == 1 && MenuSystem::Car_flag.protect == 0){
                    MenuSystem::Car_flag.stop = MenuSystem::Car_flag.stop;
                }else{
                    MenuSystem::Car_flag.stop = 1;
                    BLDC::deinit(); // 停止电机
                    Servo::SetPulse(0); // 停止舵机
                }

                //MenuSystem::sh_down();
            }

            if(Elem::Zebra.count >= 4 && MenuSystem::Car_flag.init == 1 && MenuSystem::Car_flag.stop ==0){
                stop_count ++;
                if (stop_count > 2){ // 停止计数
                    MenuSystem::Car_flag.stop = 1;
                    stop_count = 0; // 重置停止计数
                }
                //MenuSystem::sh_down();
            }
        }

        if(MenuSystem::Car_flag.stop == 1){
            if(Encoder::count.L < 3 &&  Encoder::count.R < 3){
                stop_count ++;
                if (stop_count > 30){ // 停止计数
                    MenuSystem::sh_down();
                }
            }
        }
    }


    /**
     * @brief 长直道判断函数
     * 
     * @return true 
     * @return false 
     */
    bool isLongStraightCondition() {
        return ImageProc::state.cutoff > 60 &&
               ImageProc::Mid_BF.LostParam.sum < 2 &&
               ImageProc::Right_BF.LostParam.sum < 2 &&
               ImageProc::Left_BF.LostParam.sum < 2 &&
               ImageProc::Left_BF.Var < 10 && ImageProc::Right_BF.Var < 10 &&
               ImageProc::Mid_BF.Var < 10 &&
               abs(ImageProc::Mid_BF.Slope) < 0.2 ;
    }

    /**
     * @brief 进弯道短直道判断函数
     * 
     * @return true 
     * @return false 
     */
    bool isShortStraightCondition1() {
        return  ImageProc::state.cutoff > 60 &&
                ((ImageProc::Mid_BF.LostParam.sum < 10 && ImageProc::Mid_BF.LostParam.start > 67) || 
                 ImageProc::Mid_BF.LostParam.sum < 5) &&
                ((ImageProc::Right_BF.LostParam.sum < 30 && ImageProc::Right_BF.LostParam.start > 60) || 
                 ImageProc::Right_BF.LostParam.sum < 5) &&
                ((ImageProc::Left_BF.LostParam.sum < 30 && ImageProc::Left_BF.LostParam.start > 60) || 
                 ImageProc::Left_BF.LostParam.sum < 5) &&
                (ImageProc::Left_BF.Var < 5 || ImageProc::Right_BF.Var < 5) &&
                (abs(ImageProc::Mid_BF.Slope) < 0.1 && ImageProc::Mid_BF.Var < 60);
    }
    /**
     * @brief 出弯道短直道判断函数
     * 
     * @return true 
     * @return false
     */
    bool isShortStraightCondition2() {
        return ImageProc::state.cutoff > 55 &&
               ((ImageProc::Mid_BF.LostParam.sum < 10 && ImageProc::Mid_BF.LostParam.start > 67) || 
                ImageProc::Mid_BF.LostParam.sum < 2) &&
               ((ImageProc::Right_BF.LostParam.sum < 30 && ImageProc::Right_BF.LostParam.start > 60) || 
                ImageProc::Right_BF.LostParam.sum < 6) &&
               ((ImageProc::Left_BF.LostParam.sum < 30 && ImageProc::Left_BF.LostParam.start > 60) || 
                ImageProc::Left_BF.LostParam.sum < 6) &&
               (ImageProc::Left_BF.Var < 50 || ImageProc::Right_BF.Var < 50) &&
               (abs(ImageProc::Mid_BF.Slope) < 1.4 && ImageProc::Mid_BF.Var < 40);
    }
    /**
     * @brief 缓弯道判断函数
     * 
     * @return true 
     * @return false 
     */

    bool isCurveCondition() {
        const bool left_condition = 
            ((ImageProc::Left_BF.LostParam.sum > 2 && 
            ImageProc::Left_BF.LostParam.start < 40) || 
            (ImageProc::sec_loss_left.LostParam.count > 3 && 
            ImageProc::sec_loss_left.LostParam.start < 40))
             &&
            (ImageProc::Right_BF.LostParam.sum < 2 || 
            (ImageProc::Right_BF.LostParam.sum < 10 && 
            ImageProc::Right_BF.LostParam.start > 67));

        const bool right_condition = 
            ((ImageProc::Right_BF.LostParam.sum > 2 && 
            ImageProc::Right_BF.LostParam.start < 40) || 
            (ImageProc::sec_loss_right.LostParam.count > 3 && 
            ImageProc::sec_loss_right.LostParam.start < 40))
             &&
            (ImageProc::Left_BF.LostParam.sum < 2 || 
            (ImageProc::Left_BF.LostParam.sum < 10 && 
            ImageProc::Left_BF.LostParam.start > 67));

        return 
            (ImageProc::state.cutoff < 60) &&  
            (left_condition || right_condition) && 
            (ImageProc::Mid_BF.Var > 60);
    }
    /**
     * @brief 急弯道判断函数
     * 
     * @return true 
     * @return false 
     */
    bool isCurveCondition2() {

        const bool left_condition = 
            ((ImageProc::Left_BF.LostParam.sum > 8 && 
            ImageProc::Left_BF.LostParam.start < 50) ||
            ImageProc::Left_BF.LostParam.sum > 28)
            &&
            ((ImageProc::Right_BF.LostParam.sum < 15 && 
            ImageProc::Right_BF.LostParam.start > 67) ||
            ImageProc::Right_BF.LostParam.sum < 2) ;


        const bool right_condition = 
            ((ImageProc::Right_BF.LostParam.sum > 8 && 
            ImageProc::Right_BF.LostParam.start < 50) ||
            ImageProc::Right_BF.LostParam.sum > 28) 
             &&
            ((ImageProc::Left_BF.LostParam.sum < 15 &&
            ImageProc::Left_BF.LostParam.start > 67) ||
            ImageProc::Left_BF.LostParam.sum < 2) ;

        return 
            (ImageProc::state.cutoff < 55) && 
            ((left_condition && Error::Err.current > 25)|| (right_condition && Error::Err.current < -25)) &&
            (ImageProc::Mid_BF.Var < 60);
    }
    /**
     * @brief 路段分类
     * 
     * @return uint8_t 当前赛道类型
     * 
     * @note 1.合并元素检测条件 2.修正弯道判断逻辑 3.简化状态返回逻辑
     */
    uint8_t classifyRoadSegment(void)
    {
        static uint8_t lastType = SHORT;

        const int start = HEIGHT - 1;
        const int end = HEIGHT - ImageProc::state.cutoff + 2;


        // 计算中线特征参数
        ImageProc::Mid_BF.Slope = two_segment_fitting_int(start, end, 0, 0, 
                                Error::center_line, Error::fit_center_line);
        ImageProc::Mid_BF.Var = fangcha(start, end, 
                                Error::center_line, Error::fit_center_line);
        
        //return SHORT;
        //return CURVE;
        /*---------- 优先级从高到低判断 ----------*/
        // 特殊元素（立即更新lastType）
        if (Elem::Left_Island.State == 1 || Elem::Right_Island.State == 1 || Elem::Zebra.State != 0) {
            lastType = SHORT;
            return SHORT;
        }
        
        if (((Elem::Left_Island.State == 8 || Elem::Right_Island.State == 8) && abs(ImageProc::Mid_BF.Slope) < 1.5) ||
              Elem::Left_Island.State == 1 || Elem::Right_Island.State == 1 || Elem::Left_Island.State == 2 || Elem::Right_Island.State == 2){
            lastType = SHORT;
            return SHORT;
        }

        if ((Elem::Left_Island.State >= 3 && Elem::Left_Island.State <= 8) ||
            (Elem::Right_Island.State >= 3 && Elem::Right_Island.State <= 8)) {
            lastType = ISLAND;
            return ISLAND;
        }

        if (Elem::Ramp.State >= 3 && Elem::Ramp.State < 5) {
            lastType = RAMP;
            return RAMP;
        }
        if (Elem::Ramp.State == 1 || Elem::Ramp.State == 2 || Elem::Ramp.State == 5) {
            lastType = SHORT;
            return SHORT;
        }

        if (Elem::Zebra.State == 1 || Elem::Zebra.State == 2) {
            lastType = SHORT;
            return SHORT;
        }
        
        if (Elem::Right_Roadblock.State != 0 || Elem::Left_Roadblock.State != 0) {
            lastType = SHORT;
            return SHORT;
        }

        if(Elem::Cross.State != 0 && ImageProc::state.cutoff > 50 &&
            (abs(ImageProc::Mid_BF.Slope) < 1.3 && ImageProc::Mid_BF.Var < 60)){
            lastType = SHORT;
            return SHORT;
        }
        // 普通赛道类型（仅更新有效类型）

        if (isLongStraightCondition()) { // 长直道判断函数
            lastType = LOOG;
            return LOOG;
        }
        if (isCurveCondition()) {     // 缓弯道判断函数
            lastType = CURVE;
            return CURVE;
        }
        if (isCurveCondition2()) {    // 急弯道判断函数
            lastType = CURVE;
            return CURVE;
        }
        if (isShortStraightCondition1()) { // 短直道判断函数
            lastType = SHORT;
            return SHORT;
        }
        if (isShortStraightCondition2()) { // 短直道判断函数
            lastType = SHORT;
            return SHORT;
        }


        return lastType;

    }

}