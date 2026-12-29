# 离线测试

在仓库根目录运行下面的命令。Python 测试只用标准库，适用于 Python 3.9 及以上版本。

```bash
python -m unittest discover -s tests -v
```

[test_examples.py](test_examples.py) 从原程序里提取要测的函数，跳过相机、串口和电机的初始化。

| 用例 | 检查内容 |
| --- | --- |
| ROS 2 速度帧 | 正负速度的字节顺序、角速度死区和异或校验 |
| 滚球电机帧 | 停止状态、负转速、序号回绕和 CRC-8 |
| 双轮车编码器 | 两套决赛程序对相同输入的滤波结果 |
| 三子棋 | 同一残局换先手后的胜负和棋盘恢复 |

[command_test.c](command_test.c) 单独检查底盘指令限幅、正向提速、换向和超时归零。Linux 下可用 C99 编译器运行，返回 0 表示通过。

```bash
cc -std=c99 tests/command_test.c -o /tmp/command_test
/tmp/command_test
```
