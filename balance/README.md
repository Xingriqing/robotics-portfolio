# ROS 2 双轮自平衡机器人

中国高校智能机器人创意大赛，基于 ROS 技术应用的机器人挑战赛全国二等奖。

这台车用 RDK X5 跑 ROS 2，STM32 负责让车站稳、前进和转向。我主要写下位机程序，也和队友一起做了 AprilTag 标定、测距验证和目标搜索调试。

## 停车时，直立环还在工作

两轮车停在原地时，电机也得随时纠正车身倾角。所以串口断了以后，我把前进和转向目标清零，直立环照常运行。

STM32 用 MPU6050 的倾角和角速度做直立 PD。速度环用两轮编码器反馈做 PI 调节，滤波时保留上次结果的 84%，加入这次读数的 16%，积分另做限幅。直立环和速度环的输出相加，再给左右轮分别加、减转向量，最后限制 PWM 幅度。

[command.c](firmware/command.c) 把原来分散在串口接收和控制中断里的指令处理逻辑拆了出来，可以单独测试。底盘用的是轮趣 MiniBalance，原工程基于 STM32 HAL。

- 线速度目标限制在 ±750 mm/s。正向加速每个控制周期最多增加 5 mm/s，从倒车切到前进时先回到零。减速和倒车直接跟随目标。
- 每收到一帧有效指令，计数器就清零。连续 40 个控制周期没收到有效帧，底盘把速度和转向目标清零。如果上位机一直重发旧指令，这个计数器就不会超时。

## 相机看不到标签时怎么办

[检测节点](ros2_ws/src/car_driver/car_driver/apriltag_detect.py)用相机内参和标签尺寸估计位姿，[定位节点](ros2_ws/src/car_driver/car_driver/global_localizer.py)结合标签地图算出车的位置和航向。靠近目标时，[任务管理器](ros2_ws/src/car_driver/car_driver/tag_task_manager.py#L625)根据标签的横向偏移修正方向，根据距离控制车速。

快到目标时，标签有时会先离开视野。程序会记住最后一次看到它时的距离、偏移和车速，前 0.2 秒按指数衰减降速。接下来分两种情况。

- 上一次测得的前向距离小于 0.65 m，横向偏移绝对值小于 0.6 m，就估算还差多远。如果还要往前走，按 0.15 m/s 算出需要的时间，并用上一次的横向偏移修正方向。
- 其他情况下继续减速，丢失时间达到 1.5 秒就发零速指令，重新搜索。

## 串口帧

[send_velocity](ros2_ws/src/car_driver/car_driver/tag_task_manager.py#L219) 直接写串口，波特率 115200。线速度和角速度先乘 1000 再取整，按有符号 16 位大端数发送。角速度绝对值小于 0.05 rad/s 时按零处理。

| 字节索引 | 0 | 1–2 | 3–4 | 5–6 | 7–8 | 9 | 10 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 内容 | 0x7B | 0 | 线速度 | 0 | 角速度 | 前 9 字节异或 | 0x7D |

## ROS 2 工作空间

Ubuntu 上需要 ROS 2、colcon、usb_cam、cv_bridge、tf2_ros、标准消息包和可视化消息包。Python 端用到 OpenCV、NumPy、SciPy、pyapriltags、pyserial 和 Flask。

```bash
cd balance/ros2_ws
colcon build --symlink-install --packages-up-to interfaces controller car_driver web_monitor
source install/setup.bash
ros2 interface show interfaces/msg/Vel
```

换车时先改串口设备名，核对[相机内参](ros2_ws/src/controller/config/ost.yaml)、安装位置和[标签地图](ros2_ws/src/car_driver/car_driver/tag_map_config.py)。架空车轮，确认手动启动开关后，在两个加载过工作空间的终端分别运行 `ros2 launch car_driver localization_launch.py` 和 `ros2 launch car_driver control_launch.py`。

任务管理器已经占用底盘串口，不要同时启动 driver 节点。网页监视器只在隔离的调试网络里使用。
