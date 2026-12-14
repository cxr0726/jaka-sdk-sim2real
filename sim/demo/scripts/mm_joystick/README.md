# Joystick locomotion via online motion matching (`mm_joystick`)

This module adds joystick velocity control (forward/back, lateral, yaw) to the existing
SuperMimic motion tracker **without retraining**. The idea is the same as the PGMT
real-robot setup: an online **motion matching (MM)** module picks frames from a motion
library and turns discrete velocity commands into a kinematic reference, which it then
publishes on the normal SuperMimic ZMQ channel. The C++ FSM
(`--mode jakaminimimic_superzmq`) is unchanged.

```
joystick / keyboard ──► discrete (vx, vy, wz) ──► motion matching (50 Hz)
                                                   │  trajectory spring + feature search
                                                   │  inertialized transitions
                                                   │  fixed upper-body pose + ground guard
                                                   ▼
                     JSON {joint_pos[27], body_pos_w[0], body_quat_w[0]} on tcp://*:28701
                                                   ▼
                     FSMMimicJakaMiniSuperZmq (unchanged) ──► ONNX tracker ──► PD
```

## Files

| File | Purpose |
|---|---|
| `mm_common.py` | Quaternion and spring helpers, MJCF forward kinematics (`KhanFK`), L/R mirroring, clip loader, sole ground fix, upper-body pose presets and parser (`parse_upper_pose`) |
| `mm_pack_clips.py` | Packs many clip NPZs into one compact NPZ (joints + base pose only) |
| `mm_build_db.py` | Builds the MM database from NPZ clips: glitch/style filters, ground fix, mirroring, simulation bone, 27-D features, search set, coverage report |
| `mm_controller.py` | `MotionMatchingController`: trajectory prediction, search, inertialization, root integration, stop latch, upper body, ground guard |
| `mm_joystick_pub.py` | Live publisher (keyboard / ROS 2 `/joy` / ROS 1 / ZMQ JSON axes / script) and offline recorder |
| `mm_eval.py` | Offline metrics: achieved velocity per command, steps/s, foot skating, joint velocity and acceleration, plot |
| `mm_closed_loop_check.py` | Python MuJoCo sanity check: MM → ONNX tracker → PD, using the same observation layout as the C++ FSM (`--timing`, `--video`) |
| `mm_cpp_log_report.py` | Analyses a real C++ `KpiMujocoSimDemo` run (sim CSV + policy diagnostics JSONL + publisher recording): velocity and steps/s per command (reference vs robot), tracking error, falls, MM timing; writes a plot and a follow-camera MP4 |

## How it works

### 1. Offline database build (`mm_build_db.py`)

1. **Load clips**: plain NPZ (`pub_motion_super_npz.py` format) or `mm_pack_clips.py` packed files (`file.npz#pat1,pat2` keeps matching clips, `--exclude` drops clips). Everything is resampled to 50 Hz and reordered to the wire joint order (27 DoF).
2. **Per-frame filters**: frames with out-of-range base height, trunk tilt, foot height or knee flexion (crouch walks, high steps) and VR freezes / teleports / joint-velocity spikes (`--max-freeze-s`, `--max-base-speed`, `--max-leg-vel`) are dropped with 0.5 s padding. Only contiguous segments of at least 1.5 s are kept.
3. **Ground fix** (per kept segment, `ground_fix`): FK of the 4 corners of the flat sole from the collision mesh. Slow, low stance feet first get a closed-form ankle pitch/roll that makes the sole flat (correction low-passed and limit-clipped). The segment's 25th-percentile sole height is then levelled to z = 0, and any remaining penetration is removed by a smooth base lift. Pico penetration is mostly a toe-down stance foot, so flattening comes before lifting.
4. **Mirroring** (`--mirror`): L/R joint permutation + sign flips and a sagittal mirror of the base pose double the coverage. An FK self-check is run.
5. **Simulation bone and features**: root = smoothed horizontal base position + mean foot heading (`--root-heading feet`, so a pelvis twist is not mistaken for a turn). There are 27 features per frame: both foot positions (3+3), both foot velocities (3+3) and the base velocity (3), plus future root trajectory positions (6) and directions (6) at 1/3, 2/3 and 1 s, all in the root frame. Features are normalized per group and weighted (foot position 0.75, velocities 1, trajectory position 1, trajectory direction 1.5).
6. **Search set**:
   - The last 1 s of a segment is not searchable, because its future trajectory is incomplete. Segments that end at rest are the exception.
   - Stepless "fake turns" are not searchable.
   - The optional `--no-backward PATTERN` removes the backward-walking frames of matching clips from search.

### 2. Online control (`mm_controller.py`, one step every 20 ms)

1. **Desired trajectory**: the discrete command (vx, vy, wz) drives critically damped springs (half-life `--traj-halflife 0.27 s`). These predict the root position and heading at 1/3, 2/3 and 1 s, which form the trajectory part of the query. The pose part comes from the currently playing frame.
2. **Search**:
   - When: every `--search-interval 0.1 s`, on a command change, or at the end of a segment.
   - How: brute-force nearest neighbour over the search set (a float32 mat-vec, about 1 ms).
   - A jump happens only when the best frame beats "keep playing" by `--transition-cost 0.3`. It must also not be in the current clip's neighbourhood, and not be a frame played in the last `--recent-exclude-s 3` s. This avoids clip hopping and short loops.
3. **Inertialization**: on a jump, the offsets between source and destination (joints, base pose, root velocity) decay to zero with a spring (`--inertialize-halflife 0.1 s`), so the output never jumps.
4. **Root integration**: the root integrates the database root velocity. The heading lead is clamped to 0.8 rad.
5. **Stop latch** (`--stop-mode hold`): with a zero command, both feet down and low speed, the pose freezes.
6. **Upper body**:
   - The default `--upper-body natural` holds waist, arms and neck (wire 12..26) at a configurable fixed pose instead of the clip's arm swing (see "Upper-body pose" below).
   - `mm` plays the clip's upper body; `stand` uses the DB stand frame.
   - `--upper-sub` lets VR teleop drive the upper body.
7. **Ground guard** (default on): inertialization blending can briefly push a sole corner below the floor. A feet-only FK check (about 0.4 ms) lifts the output base instantly; the lift then decays with a 0.15 s half-life.
8. **Startup blend**: from q0 over `--startup-blend 2.0` s.

### 3. Publishing (`mm_joystick_pub.py`)

The publisher sends SuperMimic wire JSON at 50 Hz: 27 `joint_pos` plus the base (body 0) world position and quaternion, bound to `tcp://*:28701`. `FSMMimicJakaMiniSuperZmq` on the C++ side is unchanged.

## Quick start

```bash
cd sim/demo/scripts/mm_joystick
conda activate teleop        # needs numpy, pyzmq (closed-loop check also needs mujoco, onnx, onnxruntime; yaml pose files need pyyaml)

# 0) A prebuilt database ships in this directory: mm_db_v5.npz (Pico v4 + LAFAN1 walk3_subject4, --mirror, ~70 MB).
#    Build once, reuse for every run: the publisher only loads it at startup (a few seconds) and never rebuilds it.
#    Rebuild only when the clips or the mm_build_db.py features/filters change (the output of the command below is identical to the shipped file).
# 1) Build the database (recommended: Pico v4 + LAFAN1 walk3_subject4 only; files in the repo root; ~1-5 min)
python mm_build_db.py ../../../../pico_walk_packed_v4.npz \
    "../../../../lafan1_walk_packed.npz#*walk3_subject4*" --mirror --out mm_db_v5.npz
#    "packed.npz#*a*,*b*" keeps only matching clips, --exclude '*walk3_subject1*' drops clips; a .pkl with the same keys also works
#    Many short clips: pack first (only 27 joints + base position + wxyz quaternion per frame, ~20x smaller):
python mm_pack_clips.py /data/pico_walk/*.npz --out pico_walk_packed.npz

# 2) Offline smoke test + metrics
python mm_joystick_pub.py --db mm_db_v5.npz --offline --record mm_offline.npz \
    --script "0,0,0,2;0.5,0,0,8;0,0,0,3;0,0,0.6,6;0,0.3,0,4;-0.5,0,0,4;0,0,0,3"
python mm_eval.py mm_offline.npz --plot mm_offline.png

# 3) Live with the C++ simulator (two terminals; start the publisher first)
python mm_joystick_pub.py --db mm_db_v5.npz --input keyboard
./scripts/run_demo.sh --viewer --realtime --duration 0 --mode jakaminimimic_superzmq   # from sim/demo

# 4) (optional) Python MuJoCo closed-loop sanity check
python mm_closed_loop_check.py --db mm_db_v5.npz

# 5) Scripted C++ closed-loop test + report/video (no C++ change; the diagnostics JSONL is a built-in env switch)
python mm_joystick_pub.py --db mm_db_v5.npz --record run_ref.npz \
    --script "0,0,0,3;0.5,0,0,8;0,0,0,3;-0.5,0,0,5;0,0,0,2;0,0.3,0,4;0,-0.3,0,4;0,0,0,2;0,0,0.6,6;0,0,-0.6,6;0.5,0,0.6,5;0,0,0,4" &
sleep 3
JAKA_SUPER_POLICY_DIAG_JSONL=$PWD/run_diag.jsonl KPI_MUJOCO_LOG=$PWD/run_sim.csv \
    ../run_demo.sh --realtime --duration 55 --mode jakaminimimic_superzmq
kill -INT %1                                                           # the publisher saves run_ref.npz on SIGINT
MUJOCO_GL=egl python mm_cpp_log_report.py --sim-csv run_sim.csv --diag run_diag.jsonl --pub run_ref.npz \
    --db mm_db_v5.npz --plot run.png --video run.mp4                  # video: follow camera + reference ghost + current MM clip
```

Keyboard: `w`/`s` raise/lower the forward level, `a`/`d` step one level left/right, `q`/`e` turn left/right, `space` stops, `x` quits.

Default levels are vx ∈ {−0.5, 0, 0.5} m/s (one forward and one backward level), vy ∈ {−0.3, 0, 0.3} m/s and wz ∈ {−0.6, 0, 0.6} rad/s. Change them with `--vx-levels`, `--vy-levels`, `--wz-levels`.

### Upper-body pose

With `--upper-body natural` (default), the 15 upper-body joints (waist 1, left arm 6, right arm 6, neck 2; wire order 12..26) hold a fixed pose:

```bash
# Presets: natural (default: arms hanging, shoulder yaw 0, elbows slightly bent) | lafan (v5 pose, shoulder yaw 0.87) | default (policy default angles, forearms forward 90 deg)
python mm_joystick_pub.py --db mm_db_v5.npz --upper-pose natural
# Single-joint overrides (repeatable). Short names apply to both arms (equal L/R values give a symmetric pose)
python mm_joystick_pub.py --db mm_db_v5.npz --upper-joint shoulder_yaw=0 --upper-joint elbow=0.5
python mm_joystick_pub.py --db mm_db_v5.npz --upper-joint Left_elbow_joint=0.6 --upper-joint waist_yaw=0
# 15 values, or a json / yaml file (a list, or {joint name: value}; unlisted joints keep the natural preset)
python mm_joystick_pub.py --db mm_db_v5.npz --upper-pose "0, 0,-1.5,0,0.4,0,0.3, 0,-1.5,0,0.4,0,0.3, 0,0"
python mm_joystick_pub.py --db mm_db_v5.npz --upper-pose my_arms.yaml   # e.g. {shoulder_roll: -1.45, elbow: 0.5}
```

The `natural` preset is `shoulder_pitch 0, shoulder_roll −1.50, shoulder_yaw 0, elbow 0.40, wrist_roll 0, wrist_yaw 0.3` (same for left and right), with waist and neck at 0. Values outside the joint limits are clipped with a warning. The final pose is printed at startup.

### ROS 2 gamepad with the FSMLOCO layout

Use ROS 2 Humble with `rclpy`. If your gamepad already publishes `/joy`, start at terminal 2. For a local gamepad, `joy_linux` can publish the normalized axes. Set the driver deadzone to zero so the MM publisher applies the 0.4 cutoff. Autorepeat keeps a held command fresh.

For an installation with only the C++ ROS 2 dependencies, install `ros-humble-rclpy`, `ros-humble-joy-linux`, and `ros-humble-ros2run`.

```bash
# Terminal 1, start the gamepad driver
source /opt/ros/humble/setup.bash
ros2 run joy_linux joy_linux_node --ros-args -p dev:=/dev/input/js0 \
    -p deadzone:=0.0 -p autorepeat_rate:=20.0

# Terminal 2, start the MM publisher first
source /opt/ros/humble/setup.bash
cd sim/demo/scripts/mm_joystick
OPENBLAS_NUM_THREADS=1 python3 mm_joystick_pub.py --db mm_db_v5.npz --input ros2

# Terminal 3, start the C++ simulation controller
cd sim/demo
./scripts/run_demo.sh --viewer --realtime --duration 0 --mode jakaminimimic_superzmq
```

The default mapping `--axes 1 3 0` follows FSMLOCO for `vx, vy, wz`. Each axis is quantized independently.

| Axis | Command | Default levels outside the deadzone |
|---|---|---|
| Left stick vertical (1) | Forward/backward | `±0.5 m/s` |
| Right stick horizontal (3) | Strafe left/right | `±0.3 m/s` |
| Left stick horizontal (0) | Turn left/right | `±0.6 rad/s` |

An axis commands zero at or below 0.4 of full travel in either direction. It selects the corresponding discrete speed above that threshold. A centered stick requests the usual MM stop transition. After 0.5 s without a new `/joy` sample, all three commands go to zero. Use `--deadzone`, `--axes`, and `--axis-signs` to adjust the threshold, indices, and signs. Use `--ros-topic` to select an existing gamepad topic.

### Other inputs

- `--input ros`: ROS 1 through `rospy`, with axis defaults `1 0 3` and deadzone `0.25`.
- `--input zmq-joy`: SUB on `--zmq-joy tcp://127.0.0.1:28710`, expecting JSON `{"axes": [...]}`. Use it to forward the PICO thumbsticks. The existing `PicoControllerStateMessage` only carries the A/B/X/Y buttons, so a small forwarder in the Pico pipeline has to send the stick axes.
- `--upper-sub tcp://127.0.0.1:28702`: overrides waist, arms and neck (wire joints 12..26) from a second SuperMimic stream, e.g. `pico_pub_copy.py --bind tcp://*:28702`. Legs come from MM and the upper body from VR teleop (PGMT style).

## Important notes

- **Only one publisher can bind port 28701.** Do not run `pico_pub_copy.py` or `pub_motion_super_npz.py` on that port at the same time.
- **Start the publisher before the FSM.** The C++ FSM realigns yaw on the first reference packet and starts tracking immediately; the reference stream has no RB gating.
- The reference reaches the policy with 40–120 ms latency (receiver buffer), on top of the trajectory spring (half-life 0.27 s). Expect about 0.3–0.5 s from a stick change to a visible gait change.
- **Recommended setup.** C++ `KpiMujocoSimDemo` closed loop, 57 s script (forward / backward / lateral / turn in place / walk + turn), no falls:
  - Setup: the v5 database above, upper body `natural` (shoulder yaw 0), levels vx −0.5/0/0.5, ground fix on, policy `..._compiled_party1024_optimized_no_seconddiff.onnx`.
  - Tracking: leg RMSE 0.078 rad (p95 0.141), standing 0.03–0.08 rad, minimum base height 0.593 m. (Earlier v5 run: `..._nocompiled.onnx` 0.088 rad vs compiled 0.073 rad.)
  - Reference → robot velocities: vx 0.5 → 0.55 / 0.56; −0.5 → −0.51 / −0.44; vy ±0.3 → ±0.31 / +0.28, −0.27; wz ±0.6 → +0.54 / +0.56, −0.60 / −0.60; walk + turn vx 0.47 / 0.42, wz 0.56 / 0.59.
  - Reference sole penetration: 0.0 mm. Timing: MM step mean 3.7 ms (p99 14 ms), policy inference mean 3.1 ms.
- **Backward (default level −0.5).**
  - **Data.** The Pico backward data (about 189 s, mean −0.39 m/s) is straight-legged (knee about 0.21 rad) with low steps (median swing-ankle lift 3.3 cm). The foot slides near the ground in about 28 % of frames, and this is where the backward "scuffing" comes from. LAFAN1 has little backward walking: 31 s over 9 clips, only 11 s in walk3_subject4.
  - **C++ closed-loop sweep.** compiled_party1024 policy, 12–16 s per level; −0.4 and −0.5 were run twice.

    | Command (m/s) | Robot speed (m/s) | Median swing-ankle lift | Foot sliding near ground (time) | Slide distance |
    |---|---|---|---|---|
    | −0.3 | −0.32 | 2.6 cm | 14 % | 20 cm/s |
    | −0.4 | −0.39 | 3.0–3.2 cm | 12–14 % | 23–24 cm/s |
    | −0.45 | −0.39 | 3.1 cm | 10 % | 16 cm/s |
    | −0.5 | −0.43 | **3.6–3.9 cm** | **6 %** | **11 cm/s** |

  - **Why −0.5.** The −0.5 level selects Pico backward segments with longer, higher steps and roughly halves the scuffing. The default backward level is therefore −0.5 (actual speed about −0.43 m/s).
  - **`--no-backward`.** `--no-backward '*__mixed__*'` makes backward walking start only from LAFAN. However, only 34 s of backward walking remains searchable, clip switches increase, and in the C++ closed loop the robot lifts its feet even less when walking backward (1.8 cm). It is off by default.
- **Ground contact.** The sole check uses the 4 corners of the flat sole of the `Khan_mini_contact.xml` collision mesh. `--no-ground-fix` and `--no-flatten-feet` disable the build-time fix; `--no-ground-guard` disables the runtime guard.
- **LAFAN1 clip choice.** Not used:
  - walk3_subject1: odd gait.
  - walk3_subject3/5 and walk4_subject1: crouched, trunk pitch > 25°.
  - walk2_subject1: high steps.

  walk3_subject4 is the most upright clip (trunk pitch 4.8°, knee 0.51 rad).
- **VR freezes and turn-in-place protection.**
  - Raw Pico recordings occasionally freeze briefly and then teleport; these sections are cut automatically at build time.
  - Turning in place uses the mean foot heading as the root heading and drops stepless fake turns.
  - `--ignore-backward-s 1` + `--recent-exclude-s 3` break short loops.
- The database fps must equal the publish rate (50 Hz).

## Key parameters

| Parameter | Default | Meaning |
|---|---|---|
| `--vx-levels / --vy-levels / --wz-levels` | −0.5 0 0.5 / −0.3 0 0.3 / −0.6 0 0.6 | Discrete levels |
| `--search-interval` | 0.1 s | Periodic search; a command change or the end of a segment also triggers a search |
| `--inertialize-halflife` | 0.1 s | Transition smoothing (joints, base pose, root velocity) |
| `--traj-halflife` | 0.27 s | Responsiveness of the desired trajectory |
| `--transition-cost` | 0.3 | Extra cost a jump must beat (larger = fewer jumps) |
| `--stop-mode` | hold | Freeze the pose once settled with a zero command |
| `--ignore-backward-s` | 1.0 s | Never jump back into the last N s of the current clip |
| `--recent-exclude-s` | 3.0 s | Never jump to any frame (±10) played in the last N s; breaks MM loops |
| `--upper-body` | natural | `natural` fixed pose, `stand` DB stand frame, `mm` clip upper body |
| `--upper-pose` | natural | Upper-body preset (natural / lafan / default), 15 values, or a json/yaml file |
| `--upper-joint NAME=VALUE` | – | Single-joint override (repeatable), e.g. `shoulder_yaw=0` |
| `--no-ground-guard` | on | Disable the runtime anti-penetration base lift |
| `mm_build_db.py --exclude PATTERN` | – | Drop clips by name (repeatable, fnmatch) |
| `mm_build_db.py --no-backward PATTERN` | – | Remove backward frames of matching clips from search (`--backward-vx -0.15`) |
| `mm_build_db.py --no-ground-fix / --no-flatten-feet` | on | Disable stance-foot flattening / the anti-penetration fix |
| `mm_build_db.py --root-heading` | feet | Root heading source: `feet`, `pelvis` or `blend` |
| `mm_build_db.py --pivot-wz / --pivot-lift` | 0.3 rad/s / 0.015 m | Stepless-turn filter (`--keep-stepless-turns` disables it) |
| `mm_build_db.py --no-floor-align` | off | Disable the per-clip floor height alignment |
| `mm_build_db.py --min-segment-s` | 1.5 s | Shortest kept segment |
| `mm_build_db.py --max-freeze-s / --max-base-speed / --max-leg-vel` | 0.10 s / 1.8 m/s / 10 rad/s | Automatic removal of VR freezes and teleport/velocity spikes |
| Feature weights | foot position 0.75, foot velocity 1, base velocity 1, trajectory position 1, trajectory direction 1.5 | Set in `mm_build_db.py` |

## Limitations and future work

- There is no foot-locking IK, so foot skating matches the source clips. The tracker absorbs small amounts of skating.
- Velocities are discrete levels and limited by the data. Backward gait quality is limited by the Pico data (straight legs, low steps). Recording more backward walking with bent knees and higher steps is the most direct improvement.
- `mm_closed_loop_check.py` uses the training MJCF (serial ankle) with ideal PD and IMU, so it is only a sanity check. Validate in the C++ simulator (`run_demo.sh`) before running on the real robot.
