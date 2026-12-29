# 视觉云台与循迹小车

小车和云台分别有自己的控制程序。小车根据地面引导线调整方向，云台根据画面里目标的位置调整角度。

## 小车循迹

[MSPM0G3507 主程序](mspm0/user/src/main.c)初始化 TSL1401、舵机和电机。主循环先调用 `Image_process` 算出引导线偏差 `ccd_error`，再把这个偏差送给转向 PID。

[CCD 采集](mspm0/code/ccd.c) · [PID 调节](mspm0/code/PID.c) · [任务调度](mspm0/code/demo.c)

## 云台跟踪

[K230 程序](vision/Final.py)在 CanMV 上运行，检测白色矩形，计算矩形中心和画面中心的偏差。云台的步数、速度和角度指令通过 UART2 发送，命令分别是 `MOVE`、`SPEED` 和 `ANGLE`。

这里的 STM32 程序是调串口时用的版本。[接收函数](stm32/HAREWER/usart.c)会把解析出的命令和值回传，方便两端核对。[主循环](stm32/USER/main.c)里还留着执行动作的位置，单独烧录这个版本只能验证收发。
