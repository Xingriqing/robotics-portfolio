# ROS 2 双轮自平衡机器人

中国高校智能机器人创意大赛 · 基于 ROS 技术应用的机器人挑战赛 · 全国二等奖

我负责 STM32 下位机开发，参与 RDK X5 端的标签标定、测距验证和搜索策略调试。上位机以团队工作空间为单位保留，底盘基于 WHEELTEC MiniBalance 和 STM32 HAL。

## 标签短暂消失时，车如何响应？

[检测节点](ros2_ws/src/car_driver/car_driver/apriltag_detect.py)利用相机内参与标签尺寸估计位姿。[定位节点](ros2_ws/src/car_driver/car_driver/global_localizer.py)结合地图拟合平面位置和航向。[任务管理器](ros2_ws/src/car_driver/car_driver/tag_task_manager.py#L625)根据标签横向偏移和前向距离控制接近过程。

标签刚离开视野时，程序锁存上次速度，按 `exp(-t / 0.45)` 衰减，避免单帧漏检引起急停。经过 0.2 秒后，如果上次距离小于 0.65 且横向偏差绝对值小于 0.6，程序根据剩余距离估算接近动作。其他情况继续衰减，达到 1.5 秒后进入重新搜索流程。阈值见[启动配置](ros2_ws/src/car_driver/launch/control_launch.py)和任务管理器。

## 从速度指令到 PWM

1. [send_velocity](ros2_ws/src/car_driver/car_driver/tag_task_manager.py#L219) 直接写 115200 波特率串口。角速度绝对值小于 0.05 时归零，线速度和角速度乘 1000 后截断为整数。
2. STM32 USART1 检查首尾和异或值，将线速度限制在 ±750 mm/s。转向分量经轮距和编码器系数换算后再限幅。正向提速每次最多增加 5 mm/s，负向切到正向先归零。减速和负向指令直接跟随目标。
3. MPU6050 的角度和角速度进入直立 PD。速度环对左右轮编码器反馈取负和，保留上次滤波值的 84%，加入本次采样的 16%。积分项叠加目标脉冲量后限幅。左右轮共用直立与速度输出，分别加减转向量，再限制 PWM。
4. ROS 模式连续 40 个控制计数未收到有效帧，线速度和转向目标归零，直立控制继续工作。若上位机仍在重复发送旧指令，该计数器无法检测上游停更。

| 字节索引 | 0 | 1–2 | 3–4 | 5–6 | 7–8 | 9 | 10 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 内容 | 0x7B | 0 | 线速度 | 0 | 角速度 | 前 9 字节异或 | 0x7D |

两个速度字段均为有符号 16 位大端数。[command.c](firmware/command.c)保留原工程的斜坡函数，将限幅、计数器和归零逻辑整理成可独立测试的 C 接口。状态结构体和调用接口为本次整理新增，未包含轮趣整套固件。

## 工作空间

在已配置 ROS 2 的 Ubuntu 环境中准备 colcon、usb_cam、cv_bridge、tf2_ros、标准消息包和可视化消息包，以及 OpenCV、NumPy、SciPy、pyapriltags、pyserial 和 Flask。原包清单没有列全运行依赖。

```bash
cd balance/ros2_ws
colcon build --symlink-install --packages-up-to interfaces controller car_driver web_monitor
source install/setup.bash
ros2 interface show interfaces/msg/Vel
```

先核对 [相机标定](ros2_ws/src/controller/config/ost.yaml)、[标签地图](ros2_ws/src/car_driver/car_driver/tag_map_config.py)和相机安装位置。串口设备名已替换为占位符。架空车轮后分别在已加载工作空间的终端运行 `ros2 launch car_driver localization_launch.py` 和 `ros2 launch car_driver control_launch.py`。启动前检查手动触发开关。任务管理器独占底盘串口，避免同时启动另一个串口节点 driver。网页监视器仅适合隔离的调试网络。

本地原版 STM32 工程经 Keil 重编译，0 错误、5 条未使用变量警告。ROS 2 构建和实车联调未复测。
