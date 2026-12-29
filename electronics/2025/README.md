# 循迹小车与视觉云台

团队工程分成三块，各板程序可单独阅读。当前存档保留了调试版本，无法确认三块板最终同时烧录的组合。

- [MSPM0G3507 主循环](mspm0/user/src/main.c)初始化 TSL1401、舵机和电机，循环执行图像处理、转向 PID 与任务调度。对照 [CCD 处理](mspm0/code/ccd.c)和 [PID](mspm0/code/PID.c)可以跟踪误差来源。
- [K230 视觉程序](vision/Final.py)在 CanMV 环境中检测白色矩形，依据中心偏差计算云台动作，经 UART2 发送 MOVE、SPEED 和 ANGLE 等文本命令。
- [STM32 串口解析](stm32/HAREWER/usart.c)接收并回显命令。现存 [main.c](stm32/USER/main.c) 在解析成功处预留动作处理，未将所有命令接到执行器。适合用来核对协议，不能直接复现云台闭环。

本地两类单片机工程均经过 Keil 编译。公开目录省略逐飞、TI 和 ST 的完整库与启动文件。
