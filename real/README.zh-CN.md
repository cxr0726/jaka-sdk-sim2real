# KPI 真机部署

[English](README.md)

SuperMimic 默认使用与仿真相同的 `ckpt_0320000_bones_official_ema_drv4_clean_delay20_nocompiled.onnx`。
打包时请将模型放在 `config/policy_mimic/` 下。目标角为 `q0 + action_scale * output`，
无需叠加参考角。实机增益和限位仍由实机 YAML 提供。
旧模型的验证记录见 [Residual 160k 部署](docs/residual_160k_deployment.zh-CN.md)。

机器人本机运行 Motion Matching 时，直接用 Python 启动
[`scripts/mm_joystick/`](scripts/mm_joystick/README.md) 中的发布器。MM 订阅已有的 `/joy`，
以 50 Hz 向本机 `tcp://127.0.0.1:28701` 发布动作。若改用外部 Pico 等发布端，
请停止本机 MM，将 `jakaminimimic_superzmq.zmq_connect` 改为外部发布端地址。

`kpi_deploy_real` 用于在腿腰式机器人上运行运动策略和有限状态机（FSM）。
硬件通信由随附的 `legged_waist_robot_intf` 库所提供的
`legged_waist_controller::RobotIntf` 负责。

有关接口架构、生命周期、数据流、API 调用映射和运行时要求，请参阅
[RobotIntf 集成说明](docs/robot_intf_integration.zh-CN.md)。

Khan SuperMimic 的 YAML 参数来源、LB+B 进入/退出、时间缓冲及离线验证见
[SuperMimic 实机迁移说明](docs/supermimic_deployment.zh-CN.md)。

## 部署与运行

以下命令中的 `<控制器用户名>` 和 `<控制器 IP>` 需要替换为实际值。

### 第一步：编译工程

在完整仓库的 `real` 目录下编译。构建需要 ROS 2 Humble、机器人 SDK 依赖和
仓库中的 `../common/vla` 源码。编译完成后，机器人只需下列部署文件。

```bash
source /opt/ros/humble/setup.bash
cmake -S . -B build
cmake --build build -j
```

生成的可执行文件为 `build/KpiDeployReal`。构建过程使用：

- `ext_libs/legged_waist_controller/include` 中的 API 头文件；
- `runtime_lib` 中的 `liblegged_waist_robot_intf.so` 和 ROS 消息类型支持库；
- `ext_libs/onnxruntime-linux-x64-1.24.4` 中的 ONNX Runtime。

### 第二步：整理并上传部署文件

使用干净的检出目录和空的 `deploy/sdk_demo` 目录。

```bash
mkdir -p deploy/sdk_demo/scripts
cp build/KpiDeployReal startup.sh deploy/sdk_demo/
cp -a config runtime_lib deploy/sdk_demo/
cp -a scripts/mm_joystick deploy/sdk_demo/scripts/
chmod +x deploy/sdk_demo/KpiDeployReal deploy/sdk_demo/startup.sh
```

整理后的目录结构如下：

```text
deploy/sdk_demo/
├── KpiDeployReal
├── config/
├── runtime_lib/
├── scripts/mm_joystick/
└── startup.sh
```

使用 `scp` 将整个文件夹上传到控制器的主目录：
无线网:jakauser@10.42.0.1,密码：jaka007
有线网：jakauser@10.5.5.100,密码：jaka007

```bash
scp -r deploy/sdk_demo jakauser@10.42.0.1:~/
```

### 第三步：登录控制器并停止本地 jkpi 服务

远程登录控制器：

```bash
ssh jakauser@10.42.0.1
```

停止控制器上正在运行的本地 `jkpi` 服务，避免它与 `sdk_demo` 同时控制机器人：
另外，重启控制器话题服务

```bash
sudo systemctl stop jkpi-kpideploy.service
sudo systemctl status jkpi-kpideploy.service
sudo systemctl restart jkkhan-ros2.service
```

当状态显示为 `inactive (dead)` 时，再继续下一步。

### 第四步：启动 sdk_demo

首次运行请先按 [MM 说明](scripts/mm_joystick/README.md) 安装依赖。
在机器人上打开两个终端。首次检查时，在下面的 Python 命令末尾加上
`--check-joy`，核对方向后按 Ctrl+C 退出。将摇杆回中，再按以下命令正式运行。

```bash
# 终端 1，使用能收到 /joy 的 ROS 2 环境，等待 Joy online 和 50 Hz 发布提示
cd ~/sdk_demo/scripts/mm_joystick
source /opt/ros/humble/setup.bash
OPENBLAS_NUM_THREADS=1 python3 mm_joystick_pub.py \
    --db mm_db_v5.npz --input ros2 --ros-topic /joy \
    --axes 1 3 0 --deadzone 0.4
```

```bash
# 终端 2，启动实机 C++ 控制器
cd ~/sdk_demo
./startup.sh
```

`startup.sh` 仅启动 C++ 控制器，默认 `ROS_DOMAIN_ID=0`。它优先使用机器人系统的
`/opt/cyclonedds/cyclonedds_env.sh`，失败时回退到仅使用本机回环接口的
`config/cyclonedds.xml`。MM 使用终端 1 自己的 ROS 域和 DDS 设置，请与手柄节点匹配。
离开 SuperMimic 后再停止 MM，断流时旧缓冲会保持末帧。

在确认关节反馈、EtherCAT 运行状态、IMU 数据、关节顺序、限位和急停行为均正确之前，
请勿使能机器人。
