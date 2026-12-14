# 基于在线 Motion Matching 的摇杆行走控制（`mm_joystick`）

本模块在**不重新训练**的前提下，为现有 SuperMimic motion tracker 增加摇杆速度控制（前后、左右、转向）。思路与 PGMT 实机方案一致：在线 **motion matching（MM）** 从动作库中挑选帧，把离散速度指令转换成运动学参考动作，再通过原有的 SuperMimic ZMQ 通道发布。C++ FSM（`--mode jakaminimimic_superzmq`）无需任何修改。

```
摇杆 / 键盘 ──► 离散 (vx, vy, wz) ──► motion matching (50 Hz)
                                      │  轨迹弹簧预测 + 特征检索
                                      │  惯性化过渡 (inertialization)
                                      │  上肢固定姿态 + 防穿地保护
                                      ▼
            JSON {joint_pos[27], body_pos_w[0], body_quat_w[0]}  → tcp://*:28701
                                      ▼
            FSMMimicJakaMiniSuperZmq（不改动）──► ONNX tracker ──► PD
```

## 文件

| 文件 | 作用 |
|---|---|
| `mm_common.py` | 四元数与弹簧工具、MJCF 正运动学（`KhanFK`）、左右镜像、clip 加载、脚底接地修正、上肢姿态预设与解析（`parse_upper_pose`） |
| `mm_pack_clips.py` | 将大量 clip NPZ 打包成一个紧凑 NPZ（仅关节 + base 位姿） |
| `mm_build_db.py` | 从 NPZ clip 构建 MM 数据库：异常/风格过滤、接地修正、镜像、simulation bone、27 维特征、检索集合、覆盖率报告 |
| `mm_controller.py` | `MotionMatchingController`：轨迹预测、检索、惯性化、根节点积分、停止锁存、上肢、防穿地 |
| `mm_joystick_pub.py` | 在线发布器（键盘 / ROS 2 `/joy` / ROS 1 / ZMQ JSON 轴 / 脚本）及离线录制 |
| `mm_eval.py` | 离线指标：各指令段实际速度、步频、脚滑、关节速度/加速度，可出图 |
| `mm_closed_loop_check.py` | Python MuJoCo 闭环自检：MM → ONNX tracker → PD，观测构造与 C++ FSM 一致（`--timing`、`--video`） |
| `mm_cpp_log_report.py` | 分析真实 C++ `KpiMujocoSimDemo` 运行（仿真 CSV + 策略诊断 JSONL + 发布器录制）：各指令段速度、步频（参考 vs 机器人）、跟踪误差、摔倒、MM 耗时，输出曲线图和跟随相机 MP4 |

## 实现方法

### 1. 离线建库（`mm_build_db.py`）

1. **读取 clip**：普通 NPZ（`pub_motion_super_npz.py` 格式），或 `mm_pack_clips.py` 打包文件（`file.npz#pat1,pat2` 只取名字匹配的 clip，`--exclude` 剔除）。统一重采样到 50 Hz，关节顺序转为 wire 顺序（27 DoF）。
2. **逐帧过滤**：base 高度、躯干倾角、脚抬高、膝角超限的帧（蹲走、高抬腿等风格化动作），以及 VR 丢帧卡死 / 瞬移 / 关节速度毛刺（`--max-freeze-s`、`--max-base-speed`、`--max-leg-vel`）被剔除，前后各扩 0.5 s；剩余连续片段 ≥ 1.5 s 才保留。
3. **接地修正**（每个保留片段，`ground_fix`）：用碰撞网格的平底脚掌 4 个角点做 FK。先对慢速、贴地的支撑脚闭式求解踝 pitch/roll 使脚掌放平（修正量低通、限位），再把片段的脚底高度 25 分位对齐到 z = 0，最后对剩余穿地做平滑的 base 抬升。Pico 数据的穿地主要是支撑脚脚尖朝下，因此先放平再抬升。
4. **镜像**（`--mirror`）：左右关节置换 + 符号翻转、base 位姿关于矢状面镜像，覆盖翻倍，并自检 FK 误差。
5. **Simulation bone 与特征**：根节点 = 平滑后的 base 水平位置 + 双脚平均朝向（`--root-heading feet`，避免把骨盆扭转当成转身）。每帧 27 维特征：双脚位置（3+3）、双脚速度（3+3）、base 速度（3），以及未来 1/3、2/3、1 s 的根轨迹位置（6）和朝向（6），均在根坐标系下；按组归一化并加权（脚位置 0.75、速度 1、轨迹位置 1、轨迹方向 1.5）。
6. **检索集合**：片段末尾 1 s（未来轨迹不完整）不可检索，静止结尾的片段除外；原地无迈步的"假转身"不可检索；`--no-backward PATTERN`（可选）把匹配 clip 的后退帧移出检索集合。

### 2. 在线控制（`mm_controller.py`，每 20 ms 一步）

1. **期望轨迹**：把离散指令 (vx, vy, wz) 交给临界阻尼弹簧（半衰期 `--traj-halflife 0.27 s`），预测未来 1/3、2/3、1 s 的根位置与朝向，构成查询特征的轨迹部分；姿态部分取当前播放帧的特征。
2. **检索**：每 `--search-interval 0.1 s`、指令变化或片段结束时，在检索集合上做暴力最近邻（float32 矩阵向量乘，约 1 ms）。只有当最优帧代价比"继续播放"低 `--transition-cost 0.3` 以上，且不在当前 clip 邻域、不是最近 `--recent-exclude-s 3` 秒播放过的帧时才跳转，避免频繁切换和短周期回环。
3. **惯性化过渡**：跳转时记录源帧与目标帧在关节、base 位姿、根速度上的偏差，用衰减弹簧（`--inertialize-halflife 0.1 s`）把偏差平滑衰减到 0，输出无跳变。
4. **根节点积分**：根位置与朝向按数据库帧的根速度积分，朝向领先量限制在 0.8 rad 以内。
5. **停止锁存**（`--stop-mode hold`）：零指令且双脚着地、速度很小时冻结姿态。
6. **上肢**：默认 `--upper-body natural`，腰、双臂、颈（wire 12..26）固定为可配置的姿态，不跟随源 clip 摆臂（见下文"上肢姿态配置"）；`mm` 播放 clip 上肢，`stand` 使用数据库站立帧；`--upper-sub` 可用 VR 遥操作的上肢覆盖。
7. **防穿地**（默认开启）：惯性化混合可能使脚掌角点短暂低于地面，运行时对双脚做 FK（约 0.4 ms），立即抬高输出 base，再以 0.15 s 半衰期回落。
8. **启动过渡**：从 q0 平滑过渡 `--startup-blend 2.0` 秒。

### 3. 发布（`mm_joystick_pub.py`）

按 50 Hz 输出 SuperMimic wire 格式 JSON：27 维 `joint_pos`、base（body 0）世界位置与四元数，绑定 `tcp://*:28701`。C++ 侧 `FSMMimicJakaMiniSuperZmq` 不需修改。

## 快速开始

```bash
cd sim/demo/scripts/mm_joystick
conda activate teleop        # 需要 numpy、pyzmq（闭环自检还需 mujoco、onnx、onnxruntime；yaml 姿态文件需 pyyaml）

# 0) 本目录已附带预构建数据库 mm_db_v5.npz（Pico v4 + LAFAN1 walk3_subject4，--mirror，约 70 MB）。
#    只需构建一次即可反复使用：发布器仅在启动时加载（几秒），不会重新构建。
#    只有更换动作数据或修改 mm_build_db.py 的特征/过滤逻辑时才需要重建（下面命令的输出与附带文件完全一致）。
# 1) 构建数据库（推荐：Pico v4 + 仅 LAFAN1 walk3_subject4，文件在仓库根目录，约 1–5 分钟）
python mm_build_db.py ../../../../pico_walk_packed_v4.npz \
    "../../../../lafan1_walk_packed.npz#*walk3_subject4*" --mirror --out mm_db_v5.npz
#    "packed.npz#*a*,*b*" 只保留名字匹配的 clip，--exclude '*walk3_subject1*' 剔除 clip；同样键名的 .pkl 也可读取
#    大量短 clip 先打包（每帧仅 27 关节 + base 位置 + wxyz 四元数，约缩小 20 倍）：
python mm_pack_clips.py /data/pico_walk/*.npz --out pico_walk_packed.npz

# 2) 离线冒烟测试 + 指标
python mm_joystick_pub.py --db mm_db_v5.npz --offline --record mm_offline.npz \
    --script "0,0,0,2;0.5,0,0,8;0,0,0,3;0,0,0.6,6;0,0.3,0,4;-0.5,0,0,4;0,0,0,3"
python mm_eval.py mm_offline.npz --plot mm_offline.png

# 3) 在线运行，配合 C++ 仿真（两个终端；先启动发布器）
python mm_joystick_pub.py --db mm_db_v5.npz --input keyboard
./scripts/run_demo.sh --viewer --realtime --duration 0 --mode jakaminimimic_superzmq   # 在 sim/demo 目录下

# 4) （可选）Python MuJoCo 闭环自检
python mm_closed_loop_check.py --db mm_db_v5.npz

# 5) 脚本化 C++ 闭环测试 + 报告/视频（不改 C++；诊断 JSONL 是内置的环境变量开关）
python mm_joystick_pub.py --db mm_db_v5.npz --record run_ref.npz \
    --script "0,0,0,3;0.5,0,0,8;0,0,0,3;-0.5,0,0,5;0,0,0,2;0,0.3,0,4;0,-0.3,0,4;0,0,0,2;0,0,0.6,6;0,0,-0.6,6;0.5,0,0.6,5;0,0,0,4" &
sleep 3
JAKA_SUPER_POLICY_DIAG_JSONL=$PWD/run_diag.jsonl KPI_MUJOCO_LOG=$PWD/run_sim.csv \
    ../run_demo.sh --realtime --duration 55 --mode jakaminimimic_superzmq
kill -INT %1                                                           # 发布器收到 SIGINT 时保存 run_ref.npz
MUJOCO_GL=egl python mm_cpp_log_report.py --sim-csv run_sim.csv --diag run_diag.jsonl --pub run_ref.npz \
    --db mm_db_v5.npz --plot run.png --video run.mp4                  # 视频：跟随相机 + 参考动作虚影 + 当前 MM clip 名
```

键盘操作：`w`/`s` 提高/降低前进档位，`a`/`d` 向左/向右切一档，`q`/`e` 左转/右转，`space` 停止，`x` 退出。

默认档位为 vx ∈ {−0.5, 0, 0.5} m/s（前进、后退各一档）、vy ∈ {−0.3, 0, 0.3} m/s、wz ∈ {−0.6, 0, 0.6} rad/s，可通过 `--vx-levels`、`--vy-levels`、`--wz-levels` 修改。

### 上肢姿态配置

`--upper-body natural`（默认）时，上肢 15 个关节（腰 1、左臂 6、右臂 6、颈 2，wire 顺序 12..26）保持固定姿态：

```bash
# 预设：natural（默认：双臂自然下垂、肩 yaw = 0、肘微弯）| lafan（v5 姿态，肩 yaw 0.87）| default（策略默认角，前臂前伸 90°）
python mm_joystick_pub.py --db mm_db_v5.npz --upper-pose natural
# 单关节覆盖（可重复）。短名同时作用于左右臂（左右使用相同数值即为对称姿态）
python mm_joystick_pub.py --db mm_db_v5.npz --upper-joint shoulder_yaw=0 --upper-joint elbow=0.5
python mm_joystick_pub.py --db mm_db_v5.npz --upper-joint Left_elbow_joint=0.6 --upper-joint waist_yaw=0
# 15 个数值，或 json / yaml 文件（列表，或 {关节名: 值}，未写的关节取 natural 预设）
python mm_joystick_pub.py --db mm_db_v5.npz --upper-pose "0, 0,-1.5,0,0.4,0,0.3, 0,-1.5,0,0.4,0,0.3, 0,0"
python mm_joystick_pub.py --db mm_db_v5.npz --upper-pose my_arms.yaml   # 例：{shoulder_roll: -1.45, elbow: 0.5}
```

`natural` 预设：`shoulder_pitch 0, shoulder_roll −1.50, shoulder_yaw 0, elbow 0.40, wrist_roll 0, wrist_yaw 0.3`（左右相同），腰与颈为 0。超出关节限位的值会被裁剪并告警。启动时会打印最终使用的上肢姿态。

### 使用 FSMLOCO 的 ROS 2 遥控器

使用 ROS 2 Humble 的 `rclpy`。如果遥控器已经在发布 `/joy`，从终端 2 开始。USB 或蓝牙手柄可以用 `joy_linux` 发布，设置驱动死区为 0，让 MM 按归一化轴幅度统一判断 0.4 死区。驱动以 20 Hz 重发保持中的轴值。

在仅安装了 C++ ROS 2 依赖的机器上，先安装 `ros-humble-rclpy`、`ros-humble-joy-linux` 和 `ros-humble-ros2run`。

```bash
# 终端 1，启动手柄驱动
source /opt/ros/humble/setup.bash
ros2 run joy_linux joy_linux_node --ros-args -p dev:=/dev/input/js0 \
    -p deadzone:=0.0 -p autorepeat_rate:=20.0

# 终端 2，先启动 MM 发布器
source /opt/ros/humble/setup.bash
cd sim/demo/scripts/mm_joystick
OPENBLAS_NUM_THREADS=1 python3 mm_joystick_pub.py --db mm_db_v5.npz --input ros2

# 终端 3，启动 C++ 仿真控制端
cd sim/demo
./scripts/run_demo.sh --viewer --realtime --duration 0 --mode jakaminimimic_superzmq
```

默认沿用 FSMLOCO 的 `--axes 1 3 0`，依次对应 `vx, vy, wz`。三个轴各自独立量化。

| 轴 | 动作 | 超出死区后的默认档位 |
|---|---|---|
| 左摇杆上下（轴 1） | 前进 / 后退 | `±0.5 m/s` |
| 右摇杆左右（轴 3） | 左 / 右横移 | `±0.3 m/s` |
| 左摇杆左右（轴 0） | 左 / 右转向 | `±0.6 rad/s` |

轴的绝对值 **大于 0.4** 才给对应方向赋速度，**小于或等于 0.4** 时该方向指令清零。松杆后 MM 按原有过渡进入停止参考。连续 0.5 秒收不到新的 `/joy` 样本时，三个方向的指令一起清零。用 `--deadzone`、`--axes` 和 `--axis-signs` 调整门槛、轴编号和方向。也可以用 `--ros-topic` 订阅已有的手柄话题。

### 其他输入方式

- `--input ros`：ROS 1 `rospy` 输入，默认轴 `1 0 3`，死区 `0.25`。
- `--input zmq-joy`：在 `--zmq-joy tcp://127.0.0.1:28710` 上开 SUB，接收 JSON `{"axes": [...]}`，用于转发 PICO 摇杆。现有 `PicoControllerStateMessage` 只包含 A/B/X/Y 按键，因此需要在 Pico 链路中加一个小的转发程序来发送摇杆轴。
- `--upper-sub tcp://127.0.0.1:28702`：用另一路 SuperMimic 流（例如 `pico_pub_copy.py --bind tcp://*:28702`）覆盖腰、手臂、颈部（wire 关节 12..26）。腿来自 MM，上肢来自 VR 遥操作（PGMT 方式）。

## 重要注意事项

- **28701 端口只能由一个发布器绑定。** 不要同时在该端口运行 `pico_pub_copy.py` 或 `pub_motion_super_npz.py`。
- **先启动发布器，再进入 FSM。** C++ FSM 在收到第一帧参考时重新对齐 yaw，并立即开始跟踪，参考流没有 RB 门控。
- 参考动作到达策略时有 40–120 ms 延迟（接收端缓冲），另有轨迹弹簧（半衰期 0.27 s）。从拨动摇杆到步态明显变化，预计约 0.3–0.5 s。
- **推荐配置**（C++ `KpiMujocoSimDemo` 闭环，57 s 脚本：前进 / 后退 / 横移 / 原地转 / 边走边转，零摔倒）：上述 v5 数据库、上肢 natural（shoulder yaw 0）、vx 档位 −0.5/0/0.5、地面修正，策略 `..._compiled_party1024_optimized_no_seconddiff.onnx`。腿部 RMSE 0.078 rad（p95 0.141），站立 0.03–0.08 rad，基座最低 0.593 m（此前 v5 对比：`..._nocompiled.onnx` 0.088 rad，compiled 0.073 rad）。参考 → 机器人速度：vx 0.5 → 0.55 / 0.56，−0.5 → −0.51 / −0.44；vy ±0.3 → ±0.31 / +0.28、−0.27；wz ±0.6 → +0.54 / +0.56、−0.60 / −0.60；边走边转 vx 0.47 / 0.42、wz 0.56 / 0.59。参考脚底最大穿地 0.0 mm。耗时：MM 单步均值 3.7 ms（p99 14 ms），策略推理均值 3.1 ms。
- **后退（默认档位 −0.5）。** Pico 后退数据约 189 s（平均 −0.39 m/s），腿较直（膝角约 0.21 rad）、抬脚低（摆动脚踝中位抬高 3.3 cm），近地滑动帧约 28%，这是后退"拖地"的根源；LAFAN1 后退很少（9 个 clip 合计 31 s，walk3_subject4 仅 11 s）。C++ 闭环档位扫描（compiled_party1024 策略，每档 12–16 s，−0.4 与 −0.5 各跑两次）：指令 −0.3 / −0.4 / −0.45 / −0.5 时机器人实际 −0.32 / −0.39 / −0.39 / −0.43 m/s，摆动脚踝中位抬高 2.6 / 3.0–3.2 / 3.1 / **3.6–3.9 cm**，脚近地滑动时间 14 / 12–14 / 10 / **6 %**，滑移距离 20 / 23–24 / 16 / **11 cm/s**。−0.5 档会选中步幅更大、抬脚更高的 Pico 后退片段，拖地约减半，因此默认后退档位改为 −0.5（实际约 −0.43 m/s）。`--no-backward '*__mixed__*'` 可强制后退只从 LAFAN 起步，但可检索的后退仅 34 s、片段切换增多，C++ 闭环中机器人后退抬脚反而更低（1.8 cm），默认不启用。
- **地面接触。** 脚底检查使用 `Khan_mini_contact.xml` 碰撞网格的平底脚掌 4 个角点（`--no-ground-fix`、`--no-flatten-feet` 可关闭建库修正，`--no-ground-guard` 关闭运行时保护）。
- **LAFAN1 片段选择。** 不使用 walk3_subject1（步态怪异）、walk3_subject3/5 与 walk4_subject1（蹲姿、躯干前倾 > 25°）以及 walk2_subject1（高抬腿）。walk3_subject4 最直立（躯干前倾 4.8°、膝角 0.51 rad）。
- **VR 丢帧卡顿与原地转向保护。** 原始 Pico 录制中偶有短时丢帧卡死并伴随瞬移，建库时自动切除。原地转向使用双脚平均朝向作为根朝向、屏蔽无迈步伪转向，并用 `--ignore-backward-s 1` + `--recent-exclude-s 3` 打破短周期回环。
- 数据库 fps 必须等于发布频率（50 Hz）。

## 关键参数

| 参数 | 默认值 | 含义 |
|---|---|---|
| `--vx-levels / --vy-levels / --wz-levels` | −0.5 0 0.5 / −0.3 0 0.3 / −0.6 0 0.6 | 离散档位 |
| `--search-interval` | 0.1 s | 周期检索；指令变化或片段结束时也会触发检索 |
| `--inertialize-halflife` | 0.1 s | 过渡平滑（关节、base 位姿、根速度） |
| `--traj-halflife` | 0.27 s | 期望轨迹的响应速度 |
| `--transition-cost` | 0.3 | 跳转需额外胜出的代价（调大可减少跳转） |
| `--stop-mode` | hold | 零指令且姿态稳定后冻结姿态 |
| `--ignore-backward-s` | 1.0 s | 禁止跳回当前 clip 最近 N 秒内的帧 |
| `--recent-exclude-s` | 3.0 s | 禁止跳到最近 N 秒播放过的任意帧（±10 帧），打破 MM 循环 |
| `--upper-body` | natural | `natural` 固定姿态，`stand` 数据库站立帧，`mm` clip 上肢 |
| `--upper-pose` | natural | 上肢预设（natural / lafan / default）、15 个数值或 json/yaml 文件 |
| `--upper-joint NAME=VALUE` | – | 单关节覆盖（可重复），如 `shoulder_yaw=0` |
| `--no-ground-guard` | 开启 | 关闭运行时防穿地 base 抬升 |
| `mm_build_db.py --exclude PATTERN` | – | 按名字剔除 clip（可重复，fnmatch） |
| `mm_build_db.py --no-backward PATTERN` | – | 匹配 clip 的后退帧移出检索集合（`--backward-vx -0.15`） |
| `mm_build_db.py --no-ground-fix / --no-flatten-feet` | 开启 | 关闭支撑脚放平 / 防穿地修正 |
| `mm_build_db.py --root-heading` | feet | 根朝向来源：`feet`、`pelvis` 或 `blend` |
| `mm_build_db.py --pivot-wz / --pivot-lift` | 0.3 rad/s / 0.015 m | 无迈步转向过滤（`--keep-stepless-turns` 关闭） |
| `mm_build_db.py --no-floor-align` | 关 | 关闭逐 clip 地面高度对齐 |
| `mm_build_db.py --min-segment-s` | 1.5 s | 保留的最短片段 |
| `mm_build_db.py --max-freeze-s / --max-base-speed / --max-leg-vel` | 0.10 s / 1.8 m/s / 10 rad/s | 自动剔除 VR 丢帧卡顿与瞬移/速度毛刺 |
| 特征权重 | 脚位置 0.75、脚速度 1、base 速度 1、轨迹位置 1、轨迹方向 1.5 | 在 `mm_build_db.py` 中设置 |

## 局限与后续工作

- 未做脚部锁定 IK，脚滑与源 clip 相当，tracker 可以吸收小幅脚滑。
- 速度为离散档位且受数据限制。后退步态质量受 Pico 数据（直腿、低抬脚）限制；补录屈膝、抬脚更明显的后退数据是最直接的改进。
- `mm_closed_loop_check.py` 使用训练 MJCF（串联踝关节）和理想的 PD 与 IMU，仅作自检。上实机前请先在 C++ 仿真（`run_demo.sh`）中验证。
