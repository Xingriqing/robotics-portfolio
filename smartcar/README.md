# 智能车调试记录

## 电磁三轮和 STC32

电磁车调方向时，我会先看各路电感的采样值，再看程序算出的偏差和左右轮输出。把这几个量放在一起，比较容易判断车跑偏时该先查传感器还是控制参数。

- 电磁三轮的[采集程序](electromagnetic/src/ADC.c)和[控制程序](electromagnetic/src/fuse.c)分开写。循迹、调速和电机输出分别在 `Trailing_control`、`Speed_control` 和 `Motor_output_control` 里。
- STC32G12K128 这版在[主程序](stc32/USER/src/main.c)里初始化 5 ms 定时器。调试时可以对照[定时器中断](stc32/USER/src/isr.c)和[电机驱动](stc32/MDK/motor.c)，看控制量怎么给到电机。

## 龙芯 2K0300

龙芯车我参与了部分开发和调试。团队用 C++ 把相机、图像处理和运动控制分成几个模块。[main.cpp](loongson/main.cpp) 里有设备初始化和退出时的清理流程，[Image.cpp](loongson/code/Image.cpp) 和 [Control.cpp](loongson/code/Control.cpp) 分别处理图像和车辆控制。工程依赖逐飞 Linux 板级库，调试服务器地址需要按本机环境修改。

## TC264 双轮车

我用 TC264 学习了双轮车的串级控制，读过原型车的程序，也参与了直立和循迹调试。起步时主要看车身俯仰和角速度，加速时看速度环给出的目标倾角，转弯时再看两轮差速对直立的影响。后来换到 RT1021，这几个环放在了[两个定时器回调](../nxp/filter/user_main.py#L33)里。
