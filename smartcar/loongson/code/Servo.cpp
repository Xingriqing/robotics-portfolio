#include "Servo.h"

namespace Servo {
    static constexpr const char* Servo_DIR = "/dev/zf_device_pwm_servo";

    PWM duty = {
            .l_max = 1572,   // 左打满1688
            .r_max = 1292,   // 右打满1388
            .mid = 1432,     // 中值1528
            .cur = 1432,     // 初始位置设为中值
            .cal = 0
    };

    static struct {
        const char *path;           // 设备树路径
        uint32_t period_us;         // PWM周期（微秒）
        uint16_t duty_max;          // 最大占空比值
    } config;
    //-------------------------------------------------------------------------------------------------------------------
    // 函数简介: 舵机初始化
    // 参数说明: 无
    // 返回参数: 无
    // 使用示例: Servo::Init();    // 舵机初始化
    // 备注信息: 
    //-------------------------------------------------------------------------------------------------------------------
    void Init() {
        pwm_info info;
        pwm_get_dev_info(Servo_DIR, &info);  // 获取设备参数
        
        config.path = Servo_DIR;
        config.period_us = 1000000 / info.freq;  // 计算周期
        config.duty_max = info.duty_max;
    }
    //-------------------------------------------------------------------------------------------------------------------
    // 函数简介: 设定占空比
    // 参数说明: 占空比
    // 返回参数: 舵机打角
    // 使用示例: SetPulse(duty.cur);
    // 备注信息: 
    //-------------------------------------------------------------------------------------------------------------------
    void SetPulse(uint16_t pulse_us) {
        // 计算占空比：duty = (pulse_us * duty_max) / period_us
        uint32_t duty = (pulse_us * config.duty_max) / config.period_us;
        pwm_set_duty(config.path, (uint16_t)duty);
    }

    //-------------------------------------------------------------------------------------------------------------------
    // 函数简介: 打角
    // 参数说明: 无
    // 返回参数: 无
    // 使用示例: Servo::Cornering();
    // 备注信息: 
    //-------------------------------------------------------------------------------------------------------------------
    void Cornering(){
        duty.cur = duty.mid - duty.cal;
        
        if (duty.cur >= duty.l_max)duty.cur = duty.l_max;
        if (duty.cur <= duty.r_max)duty.cur = duty.r_max;

        //printf("turn:%d\n",duty.cur);
        //Servo::SetPulse(1585);//L1710  M1585  R1460
        SetPulse(duty.cur);
    }
    //-------------------------------------------------------------------------------------------------------------------
    // 函数简介: 舵机测试
    // 参数说明: 
    // 返回参数: 
    // 使用示例: 
    // 备注信息: 
    //-------------------------------------------------------------------------------------------------------------------
    void servo_test(){
        uint16_t test_servo_pwm = duty.mid;
        while(1){
            //SetPulse(1490);
            if(!Key::GetDebouncedState(Key::SWITCH_1)){
                while(!Key::GetDebouncedState(Key::SWITCH_1));
                system_delay_ms(150);
                test_servo_pwm = test_servo_pwm + 10;
                SetPulse(test_servo_pwm);
            }
            else if(!Key::GetDebouncedState(Key::KEY_1)){
                while(!Key::GetDebouncedState(Key::KEY_1));
                system_delay_ms(150);
                test_servo_pwm = test_servo_pwm - 10;
                SetPulse(test_servo_pwm);
            }
            // else if(!Key::GetDebouncedState(Key::KEY_3)){
            //     while(!Key::GetDebouncedState(Key::KEY_3));
            //     test_servo_pwm = test_servo_pwm - 10;
            //     SetPulse(test_servo_pwm);
            // }
            else if(!Key::GetDebouncedState(Key::KEY_3)){
                while(!Key::GetDebouncedState(Key::KEY_3));
                system_delay_ms(150);
                test_servo_pwm = test_servo_pwm + 1;
                SetPulse(test_servo_pwm);
            }
            else if(!Key::GetDebouncedState(Key::SWITCH_0)){
                while(!Key::GetDebouncedState(Key::SWITCH_0));
                system_delay_ms(150);
                test_servo_pwm = test_servo_pwm - 1;
                SetPulse(test_servo_pwm);
            }
            ips200_show_uint( 80, 16*10,  test_servo_pwm, 6);

            MenuSystem::key_shutdown();
        }
    }
}