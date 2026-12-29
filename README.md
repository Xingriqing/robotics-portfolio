# 刘旭 · 机器人软件与嵌入式开发

我做过双轮平衡车、视觉循迹和车载控球系统。这里按实车任务整理团队工程，重点记录传感器数据怎样变成电机指令，以及信号丢失时底盘怎样响应。

| 项目与团队成绩 | 我的工作 | 从这里看代码 |
| --- | --- | --- |
| [ROS 2 双轮机器人](balance/) · 全国二等奖 | STM32 下位机开发，参与标签标定、测距与搜索联调 | [丢标后的速度控制](balance/ros2_ws/src/car_driver/car_driver/tag_task_manager.py#L785) · [指令超时保护](balance/firmware/command.c) |
| [极速光电 NXP 组](nxp/) · 全国一等奖，第三名 | 与学长共同开发，参与直立、循迹、色块联调和整车调参 | [双定时器控制](nxp/filter/user_main.py#L33) · [赛道识别](nxp/filter/Image.py) |
| [车载平衡滚球系统](electronics/2026/) · 浙江省三等奖 | STM32 硬件接线、传感器接口、循迹停车，参与控球联调 | [循迹与制动](electronics/2026/stm32/HAREWER/line_follow.c#L875) · [串口收帧](electronics/2026/stm32/HAREWER/ball_control.c) |
| [室外 ROS 无人车](outdoor/) · 全国一等奖 | 激光雷达锥桶筛选、中线拟合、转向调试 | [方案与实车取舍](outdoor/) · 团队上位机未公开 |

### 其他工程

- [三届电子设计竞赛](electronics/) · 2024 三子棋机械臂、2025 视觉云台与小车、2026 循迹控球。
- [智能车平台](smartcar/) · 电磁三轮、STC32、龙芯 2K0300，以及 TC264 原型调试记录。

### 无需实车的验证

在仓库根目录运行 `python -m unittest discover -s tests -v`，使用 Python 3.9 及以上版本即可。[测试](tests/test_examples.py)从工程中读取原函数，用模拟串口和编码器检查字节顺序、校验、滤波和博弈搜索。C 语言的[速度斜坡与超时用例](tests/command_test.c)可用 `cc -std=c99 tests/command_test.c -o /tmp/command_test && /tmp/command_test` 在 Linux 上运行，返回 0 表示通过。

### 代码范围

竞赛成绩属于团队。项目页区分了个人负责、共同开发、参考学习和为展示单独整理的代码。单片机目录以应用层源码为主，原工程依赖的厂商 SDK、烧录文件和板级配置未全部收录。原作者声明和子目录许可证保留，各自适用于相应代码。实测数字来自比赛期间记录，本次整理只做离线检查与部分工程编译。
