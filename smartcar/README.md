# 智能车平台与原型调试

这组工程按参与程度列出。代码沿用团队和开发板库的原始作者声明。

| 平台 | 参与范围 | 代码阅读顺序 |
| --- | --- | --- |
| 电磁三轮 | 参与电磁车调试 | [ADC 采集](electromagnetic/src/ADC.c) → [循迹、速度与输出](electromagnetic/src/fuse.c) → [停车](electromagnetic/src/park.c) |
| STC32G12K128 | 电磁方案的阶段性工程 | [5 ms 定时器初始化](stc32/USER/src/main.c) → [中断](stc32/USER/src/isr.c) → [电机控制](stc32/MDK/motor.c) |
| 龙芯 2K0300 | 参与部分开发与调试，所列模块为团队上下文 | [设备初始化](loongson/main.cpp) → [图像](loongson/code/Image.cpp) → [控制](loongson/code/Control.cpp) |
| TC264 | 使用现有原型、阅读代码并参与直立与循迹调试 | 见下方调试记录。原工程保留其他作者署名，仅在本地存档 |

## TC264 原型到 RT1021

原型调试时先观察起步时的俯仰和角速度，再在加速阶段检查速度环给出的目标倾角，最后检查转弯时左右差速是否影响直立。团队在 TC264 原型上记录到 2.2 m/s 的稳定行驶速度。迁移后可在 [RT1021 回调](../nxp/filter/user_main.py#L33) 中对照各控制环如何分周期执行。

电磁和 STC32 本地 Keil 工程均生成了固件，分别有 2 条和 0 条警告。龙芯部分只保留应用源码，依赖逐飞 Linux 板级库及配套工具链，调试服务器地址已替换为回环地址。
