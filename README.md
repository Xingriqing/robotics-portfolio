# 刘旭的智能车和机器人项目

大学这几年，我花在双轮车上的时间最多。最早用 TC264 调直立，后来和学长一起用 RT1021 跑极速光电。再后来做 ROS 2 机器人，车还是两个轮子，循迹用的 CCD 换成了识别 AprilTag 的相机。

### [极速光电双轮车](nxp/)　全国一等奖（全国第三名）

我和学长一起写了 RT1021 上的 MicroPython 程序，调直立、转向和特殊路段的动作。我们把角速度环放在 5 ms 的定时器里，速度环每 100 ms 更新一次。整车调好后，稳定行驶速度达到 2.75 m/s。

[控制主循环](nxp/filter/user_main.py#L33)　[赛道元素识别](nxp/filter/Image.py)

### [ROS 2 双轮自平衡机器人](balance/)　全国二等奖

我负责 STM32 下位机，也参与了相机标定和找标签的实车调试。这里有两个容易混淆的情况。相机暂时看不到标签，ROS 2 节点会根据上一次看到的位置决定怎么走。串口一直收不到有效指令，STM32 就把速度和转向目标清零，继续维持直立。

[标签跟踪](balance/ros2_ws/src/car_driver/car_driver/tag_task_manager.py#L625)　[底盘指令处理](balance/firmware/command.c)

### [室外 ROS 无人车](outdoor/)　全国一等奖

我负责处理激光雷达数据，从两侧锥桶算出赛道中线。调直角弯时，同一段路跑几次，车开始转弯的位置总有偏差。后来我改用位置判断什么时候入弯，再根据航向变化判断什么时候切回循迹。

### [车载平衡滚球系统](electronics/2026/)　浙江省三等奖

我负责底盘接线、传感器采集和循迹停车，也参与了 Orange Pi 和 STM32 的串口联调。赛题要求停车偏差不超过 2 cm，我们测了三次，最大偏差是 1.3 cm。

[六路红外采集](electronics/2026/stm32/HAREWER/track_sensor.c)　[停车制动](electronics/2026/stm32/HAREWER/line_follow.c#L772)

---

其他项目有 [三子棋机械臂](electronics/2024/)、[视觉云台与循迹小车](electronics/2025/) 和 [电磁车、龙芯等平台的调试记录](smartcar/)。
