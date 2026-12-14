# 机器人本机 Motion Matching

将 [real 目录的部署文件](../../README.zh-CN.md) 传到机器人，保留 `scripts/mm_joystick/`
的完整目录结构。这里包含在线发布器、控制器、正运动学函数、`mm_db_v5.npz`
和 `Khan_mini_contact.xml`。运行时从脚本目录读取资源，不依赖 `sim/`、
外部动作数据、网格文件或上位机。编译 C++ 时仍需在完整仓库内构建。

## 环境与检查

以下命令在安装了 ROS 2 Humble 的机器人上执行。使用系统 Python。
ONNX 推理由 C++ 完成。仅使用 YAML 格式的自定义上肢姿态时才需要 `python3-yaml`。

```bash
sudo apt update
sudo apt install -y python3-numpy python3-zmq ros-humble-rclpy \
    ros-humble-sensor-msgs ros-humble-rmw-cyclonedds-cpp

cd ~/sdk_demo
source /opt/ros/humble/setup.bash
/usr/bin/python3 -c 'import numpy, zmq, rclpy; from sensor_msgs.msg import Joy'
```

先确认上传的是支持 `--mm` 的新版启动脚本。旧版会直接启动硬件控制程序。
在控制器未运行时，先检查本地动作库，再检查手柄。以下两项检查均不发送 ZMQ 动作。

```bash
cd ~/sdk_demo
grep -q -- '--mm' startup.sh && ./startup.sh --mm --offline \
    --script '0,0,0,2;0.3,0,0,3;0,0,0,2'
grep -q -- '--mm' startup.sh && ./startup.sh --mm --check-joy
```

检查手柄时，依次拨动每个摇杆，核对终端里的 `vx, vy, wz`。松杆应全部归零。
用 Ctrl+C 结束检查。看到 `waiting for Joy` 时，请确认机器人已有
`sensor_msgs/msg/Joy` 发布者，话题名、ROS 域和 DDS 网卡配置一致。
看到 `stale Joy` 时，请检查驱动是否会持续重发保持中的轴值。
已有遥控器驱动时，请勿重复启动另一个 `/joy` 发布者。

## 分别启动

保持摇杆回中。两个进程使用相同的 ROS 域和 CycloneDDS 配置。
`--mm` 只启动 Python 发布器，其他 MM 参数原样传给 Python。

```bash
# 终端 1，保持运行，等待 Joy online 和 publishing on tcp://127.0.0.1:28701 at 50 Hz
cd ~/sdk_demo
./startup.sh --mm

# 终端 2，按实机部署流程启动 C++ 控制器
cd ~/sdk_demo
./startup.sh
```

`jakaminimimic_superzmq` 使用 320k nocompiled，按原有流程在 IDLE 下通过
LB+B 进入 SuperMimic。MM 只读取摇杆轴，按键和控制权仍由 C++ 管理。
MM 输入为速度指令，输出为 27 个关节和基座位姿。指令速度与实际速度可能不同。

| 摇杆 | 默认轴 | 正向 / 负向指令 |
|---|---|---|
| 左摇杆上下 | 1 | 前进 0.30 / 后退 −0.50 m/s |
| 右摇杆左右 | 3 | 左移 0.30 / 右移 −0.30 m/s |
| 左摇杆左右 | 0 | 左转 0.60 / 右转 −0.60 rad/s |

每轴独立判断，绝对值大于 0.4 时才给速度。可用
`./startup.sh --mm --ros-topic /joy --axes 1 3 0 --deadzone 0.4 --vx-levels -0.5 0 0.3`
覆盖默认值。若方向需要翻转，按 `vx vy wz` 顺序设置 `--axis-signs`。
改参数后请先在同一条命令中加上 `--check-joy` 核对方向。

**停机与断流** 先回中，确认停止后按原有流程退出 SuperMimic，再结束 MM。
发布器运行期间，连续 0.5 秒未收到 Joy 时速度指令清零。若 MM 本身退出或卡住，
`legacy_arrival` 接收器会保留最后一帧，`vla_stale_timeout_s` 对它无效。
不能将关闭 MM 当作急停。实机测试前需核验独立急停和断流处置。

## 维护

在线版本随 `real/` 独立部署。修改仿真中的算法或更新动作库时，在仓库根目录
运行 `/usr/bin/python3 real/tests/test_mm_joystick.py` 检查同一组指令下的输出一致性。
