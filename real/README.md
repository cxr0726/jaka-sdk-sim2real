# KPI real-robot deployment

[简体中文](README.zh-CN.md)

SuperMimic defaults to the same `ckpt_0320000_bones_official_ema_drv4_clean_delay20_nocompiled.onnx`
as the simulator. Package the model under `config/policy_mimic/`. Targets use
`q0 + action_scale * output` without a reference skip. Hardware gains and limits
remain in the real YAML. The [residual 160k deployment notes](docs/residual_160k_deployment.zh-CN.md)
describe the earlier model.

For onboard motion matching, run the Python publisher directly from
[`scripts/mm_joystick/`](scripts/mm_joystick/README.md). MM reads the existing
`/joy` topic and publishes at 50 Hz on `tcp://127.0.0.1:28701`. To use an external
publisher such as Pico, stop onboard MM and change
`jakaminimimic_superzmq.zmq_connect` to the external publisher's address.

Khan SuperMimic real deployment uses YAML-owned joint parameters and hardware
gains. See the [migration and validation notes](docs/supermimic_deployment.zh-CN.md)
for the LB+B entry/exit gesture, legacy receiver-arrival buffer and offline checks.

`kpi_deploy_real` runs the locomotion policy and finite-state machine (FSM) for
the legged-waist robot. Hardware communication is delegated to
`legged_waist_controller::RobotIntf`, supplied by the bundled
`legged_waist_robot_intf` library.

For the interface architecture, lifecycle, data flow, API call map, and runtime
requirements, see [RobotIntf integration](docs/robot_intf_integration.md).

## Deployment and operation

Replace any placeholders such as `<domain>` with the actual value for your
environment.

### Step 1: Build the project

Build in the `real` directory of the full checkout with ROS 2 Humble and the
robot SDK dependencies. The build uses `../common/vla` sources. Only the files
listed in step 2 are needed on the robot at runtime.

```bash
source /opt/ros/humble/setup.bash
cmake -S . -B build
cmake --build build -j
```

The executable is `build/KpiDeployReal`. The build consumes:

- API headers from `ext_libs/legged_waist_controller/include`;
- `liblegged_waist_robot_intf.so` and ROS message type-support libraries from
  `runtime_lib`;
- ONNX Runtime from `ext_libs/onnxruntime-linux-x64-1.24.4`.

### Step 2: Prepare and upload the deployment files

Use a clean checkout and an empty `deploy/sdk_demo` directory.

```bash
mkdir -p deploy/sdk_demo/scripts
cp build/KpiDeployReal startup.sh deploy/sdk_demo/
cp -a config runtime_lib deploy/sdk_demo/
cp -a scripts/mm_joystick deploy/sdk_demo/scripts/
chmod +x deploy/sdk_demo/KpiDeployReal deploy/sdk_demo/startup.sh
```

The resulting directory layout should be:

```text
deploy/sdk_demo/
├── KpiDeployReal
├── config/
├── runtime_lib/
├── scripts/mm_joystick/
└── startup.sh
```

Upload the entire directory to the controller's home directory with `scp`.
The controller connection details are:

- Wi-Fi: `jakauser@10.42.0.1`
- Wired network: `jakauser@10.5.5.100`
- Password: `jaka007`

The following example uses the Wi-Fi address:

```bash
scp -r deploy/sdk_demo jakauser@10.42.0.1:~/
```

### Step 3: Log in to the controller and stop the local jkpi service

Log in to the controller:

```bash
ssh jakauser@10.42.0.1
```

Stop the controller's local `jkpi` service to prevent it from controlling the
robot at the same time as `sdk_demo`. Then restart the controller's ROS 2 topic
service:

```bash
sudo systemctl stop jkpi-kpideploy.service
sudo systemctl status jkpi-kpideploy.service
sudo systemctl restart jkkhan-ros2.service
```

Continue only after `jkpi-kpideploy.service` is shown as `inactive (dead)`.

### Step 4: Start sdk_demo

Install the dependencies in the [onboard MM guide](scripts/mm_joystick/README.md).
Use two terminals on the robot. For the first check, append `--check-joy` to
the Python command below, verify the directions and exit with Ctrl+C.
Center the sticks and run the commands as shown.

```bash
# Terminal 1, use the ROS 2 environment that receives /joy
cd ~/sdk_demo/scripts/mm_joystick
source /opt/ros/humble/setup.bash
OPENBLAS_NUM_THREADS=1 python3 mm_joystick_pub.py \
    --db mm_db_v5.npz --input ros2 --ros-topic /joy \
    --axes 1 3 0 --deadzone 0.4
```

```bash
# Terminal 2, start the hardware controller after Joy online and the 50 Hz message
cd ~/sdk_demo
./startup.sh
```

`startup.sh` starts only the C++ controller. It defaults to `ROS_DOMAIN_ID=0` and uses
`/opt/cyclonedds/cyclonedds_env.sh` when available, falling back to the local
loopback configuration in `config/cyclonedds.xml`. MM inherits the ROS domain and
DDS settings of terminal 1. Match these to the joystick node. Leave SuperMimic
before stopping MM. The legacy buffer retains the last frame on stream loss.

Do not enable the robot until joint feedback, EtherCAT operational state, IMU
data, joint ordering, limits, and emergency-stop behavior have been verified.
