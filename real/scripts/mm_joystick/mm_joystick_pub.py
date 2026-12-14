#!/usr/bin/env python3
"""Publish 50 Hz SuperMimic references from the robot's ROS 2 /joy topic.

Run from this directory in a ROS 2 shell that receives the robot's Joy messages:

    OPENBLAS_NUM_THREADS=1 python3 mm_joystick_pub.py --db mm_db_v5.npz --input ros2 --ros-topic /joy --axes 1 3 0 --deadzone 0.4

The default database and kinematic model live next to this script.
Add --check-joy to inspect commands without publishing any motion.
To exercise the motion matcher without opening any sockets, run

    python3 mm_joystick_pub.py --offline --script "0,0,0,2;0.3,0,0,3;0,0,0,2"
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import threading
import time
import uuid
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

import numpy as np

from mm_common import JAKA_JOINT_NAMES, UPPER_JOINT_NAMES, parse_upper_pose
from mm_controller import MMConfig, MotionDatabase, MotionMatchingController

WIRE_BODIES = 28  # SuperMimic wire format: 28 body slots, only slot 0 (base_link) is used.


# ----------------------------------------------------------------------------
# Command sources
# ----------------------------------------------------------------------------

def quantize_axis(a: float, levels: Sequence[float], deadzone: float) -> float:
    """Map an analog axis in [-1, 1] to one of the discrete levels (0 must be a level)."""
    if not math.isfinite(a):
        return 0.0
    mag = min(abs(a), 1.0)
    if mag <= deadzone:
        return 0.0
    pos = sorted(v for v in levels if v > 0)
    neg = sorted((v for v in levels if v < 0), reverse=True)  # -0.3, -0.6, ...
    bins = pos if a > 0 else neg
    if not bins:
        return 0.0
    k = min(len(bins) - 1, int((mag - deadzone) / (1.0 - deadzone) * len(bins)))
    return float(bins[k])


class LevelState:
    """Latched discrete levels per axis, stepped by key presses."""

    def __init__(self, levels: List[List[float]]):
        self.levels = [sorted(set(l) | {0.0}) for l in levels]
        self.idx = [l.index(0.0) for l in self.levels]
        self.lock = threading.Lock()

    def step(self, axis: int, delta: int) -> None:
        with self.lock:
            self.idx[axis] = int(np.clip(self.idx[axis] + delta, 0, len(self.levels[axis]) - 1))

    def zero(self) -> None:
        with self.lock:
            self.idx = [l.index(0.0) for l in self.levels]

    def command(self) -> np.ndarray:
        with self.lock:
            return np.array([self.levels[a][self.idx[a]] for a in range(3)])


class KeyboardSource:
    HELP = "[keys] w/s forward level +/-, a/d left/right, q/e turn left/right, space stop, x quit"

    def __init__(self, levels: List[List[float]]):
        self.state = LevelState(levels)
        self.quit = False
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        print(self.HELP, flush=True)

    def _run(self) -> None:
        import termios
        import tty
        fd = sys.stdin.fileno()
        old = termios.tcgetattr(fd)
        try:
            tty.setcbreak(fd)
            while not self.quit:
                ch = sys.stdin.read(1)
                keymap = {"w": (0, +1), "s": (0, -1), "a": (1, +1), "d": (1, -1), "q": (2, +1), "e": (2, -1)}
                if ch in keymap:
                    self.state.step(*keymap[ch])
                elif ch in (" ", "0"):
                    self.state.zero()
                elif ch in ("x", "\x03"):
                    self.quit = True
                vx, vy, wz = self.state.command()
                print(f"\r[cmd] vx={vx:+.2f} vy={vy:+.2f} wz={wz:+.2f}    ", end="", flush=True)
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)

    def command(self) -> np.ndarray:
        return self.state.command()


class AxesSource:
    """Analog axes (ROS /joy or a JSON ZMQ stream) quantized to discrete levels."""

    TIMEOUT_S = 0.5

    def __init__(self, levels: List[List[float]], axes: Sequence[int], signs: Sequence[float], deadzone: float):
        self.levels, self.axes, self.signs, self.deadzone = levels, list(axes), list(signs), deadzone
        self._sample: Tuple[float, Tuple[float, ...]] = (0.0, ())
        self.quit = False

    def _update(self, values: Sequence[float]) -> None:
        try:
            axes = tuple(float(value) for value in values)
        except (TypeError, ValueError, OverflowError):
            axes = ()
        self._sample = time.monotonic(), axes

    def command(self) -> np.ndarray:
        stamp, axes = self._sample
        if time.monotonic() - stamp >= self.TIMEOUT_S:
            return np.zeros(3)
        out = np.zeros(3)
        for k in range(3):
            i = self.axes[k]
            a = axes[i] * self.signs[k] if 0 <= i < len(axes) else 0.0
            out[k] = quantize_axis(a, self.levels[k], self.deadzone)
        return out


class RosJoySource(AxesSource):
    def __init__(self, topic: str, *a, **kw):
        super().__init__(*a, **kw)
        import rospy
        from sensor_msgs.msg import Joy
        if not rospy.core.is_initialized():
            rospy.init_node("mm_joystick_pub", anonymous=True, disable_signals=True)
        rospy.Subscriber(topic, Joy, lambda m: self._update(m.axes), queue_size=1)


class Ros2JoySource(AxesSource):
    """Share the robot's ROS 2 Joy stream with the controller."""

    def __init__(self, topic: str, levels: List[List[float]], axes: Sequence[int],
                 signs: Sequence[float], deadzone: float):
        try:
            import rclpy
            from rclpy.context import Context
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.qos import QoSProfile, ReliabilityPolicy
            from sensor_msgs.msg import Joy
        except ImportError as exc:
            raise SystemExit("--input ros2 requires rclpy and sensor_msgs. Source ROS 2 Humble "
                             "and run with its Python interpreter.") from exc

        # Match the float32 Joy.axes representation at the exact deadzone boundary.
        super().__init__(levels, axes, signs, float(np.float32(deadzone)))
        self._context = Context()
        rclpy.init(args=[], context=self._context)
        self._node = rclpy.create_node("mm_joystick_pub", context=self._context)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._node.create_subscription(Joy, topic, self._on_joy, qos)
        self._executor = SingleThreadedExecutor(context=self._context)
        self._executor.add_node(self._node)
        print(f"[mm] ROS_DOMAIN_ID={self._context.get_domain_id()} "
              f"RMW_IMPLEMENTATION={rclpy.get_rmw_implementation_identifier()}", flush=True)
        print(f"[mm] ROS 2 Joy {topic}: axes vx/vy/wz={list(axes)}, deadzone={deadzone:g}", flush=True)

    def _on_joy(self, msg) -> None:
        self._update(msg.axes)

    def command(self) -> np.ndarray:
        self._executor.spin_once(timeout_sec=0.0)
        return super().command()

    def status(self) -> str:
        stamp, values = self._sample
        if not stamp:
            return "waiting for Joy"
        if time.monotonic() - stamp >= self.TIMEOUT_S:
            return "stale Joy"
        if any(i < 0 or i >= len(values) for i in self.axes):
            return f"check --axes (received {len(values)} axes)"
        return "Joy online"

    def close(self) -> None:
        self._executor.shutdown()
        self._node.destroy_node()
        self._context.try_shutdown()


def check_joy(src: Ros2JoySource) -> None:
    """Inspect the real command path without constructing a ZMQ publisher."""
    print("[mm] checking joystick only, ZMQ disabled. Ctrl+C to exit.", flush=True)
    previous = None
    try:
        while True:
            vx, vy, wz = src.command()
            status = src.status()
            current = (status, vx, vy, wz)
            if current != previous:
                print(f"[mm] {status}   vx={vx:+.2f} vy={vy:+.2f} wz={wz:+.2f}", flush=True)
                previous = current
            time.sleep(0.02)
    except KeyboardInterrupt:
        pass
    finally:
        src.close()


class ZmqJoySource(AxesSource):
    """SUB socket receiving JSON {"axes": [...]} (e.g. Pico thumbsticks forwarded by pico_pub)."""

    def __init__(self, endpoint: str, *a, **kw):
        super().__init__(*a, **kw)
        import zmq
        self._sock = zmq.Context.instance().socket(zmq.SUB)
        self._sock.setsockopt(zmq.CONFLATE, 1)
        self._sock.setsockopt_string(zmq.SUBSCRIBE, "")
        self._sock.connect(endpoint)
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self) -> None:
        while not self.quit:
            try:
                msg = json.loads(self._sock.recv_string())
                self._update(msg.get("axes", []))
            except Exception as exc:  # keep running on malformed input
                print(f"[zmq-joy] {exc}", file=sys.stderr)


class ScriptSource:
    """Timed command script: "vx,vy,wz,duration; ..." (simulated time)."""

    def __init__(self, text: str):
        self.segments: List[Tuple[np.ndarray, float]] = []
        for part in text.split(";"):
            if part.strip():
                vals = [float(v) for v in part.split(",")]
                self.segments.append((np.array(vals[:3]), vals[3]))
        self.total = sum(d for _, d in self.segments)
        self.t = 0.0
        self.quit = False

    def advance(self, dt: float) -> None:
        self.t += dt
        if self.t >= self.total:
            self.quit = True

    def command(self) -> np.ndarray:
        t = self.t
        for cmd, dur in self.segments:
            if t < dur:
                return cmd
            t -= dur
        return np.zeros(3)


# ----------------------------------------------------------------------------
# Output
# ----------------------------------------------------------------------------

def make_payload(out: dict, seq: int, stream_id: str, source_clock_id: str) -> dict:
    pos = np.zeros((WIRE_BODIES, 3))
    quat = np.zeros((WIRE_BODIES, 4))
    quat[:, 0] = 1.0
    pos[0] = out["base_pos"]
    quat[0] = out["base_quat"]
    now = time.monotonic_ns()
    return {"source_time_field": "motion_t_ns", "source_clock_id": source_clock_id, "stream_id": stream_id,
            "seq": seq, "motion_t_ns": now, "joint_pos": out["joint_pos"].tolist(),
            "body_pos_w": pos.tolist(), "body_quat_w": quat.tolist(), "publish_t_ns": time.time_ns()}


class UpperBodySubscriber:
    """Optional: take waist/arms/neck from another SuperMimic stream (e.g. Pico on another port)."""

    def __init__(self, endpoint: str):
        import zmq
        self._sock = zmq.Context.instance().socket(zmq.SUB)
        self._sock.setsockopt(zmq.CONFLATE, 1)
        self._sock.setsockopt_string(zmq.SUBSCRIBE, "")
        self._sock.connect(endpoint)
        self.latest: Optional[np.ndarray] = None
        self.stamp = 0.0
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self) -> None:
        while True:
            try:
                msg = json.loads(self._sock.recv_string())
                q = np.asarray(msg["joint_pos"], dtype=np.float64)
                if q.shape == (27,) and np.isfinite(q).all():
                    self.latest, self.stamp = q[12:27], time.monotonic()
            except Exception as exc:
                print(f"[upper-sub] {exc}", file=sys.stderr)


def build_argparser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--db", type=Path, default=Path(__file__).resolve().with_name("mm_db_v5.npz"),
                    help="Motion database (default: bundled mm_db_v5.npz)")
    ap.add_argument("--input", choices=("keyboard", "ros2", "ros", "zmq-joy", "script"), default="ros2",
                    help="input source ('ros' is ROS 1)")
    ap.add_argument("--script", default="", help="vx,vy,wz,duration; ... (implies --input script)")
    ap.add_argument("--ros-topic", default="/joy")
    ap.add_argument("--check-joy", action="store_true",
                    help="Show ROS 2 stick commands without publishing any motion")
    ap.add_argument("--zmq-joy", default="tcp://127.0.0.1:28710", help="JSON {'axes': [...]} endpoint")
    ap.add_argument("--axes", type=int, nargs=3, help="axis index for vx vy wz (ROS 2: 1 3 0; ROS 1/ZMQ: 1 0 3)")
    ap.add_argument("--axis-signs", type=float, nargs=3, default=(1.0, 1.0, 1.0))
    ap.add_argument("--deadzone", type=float, help="absolute axis cutoff (ROS 2: 0.4; ROS 1/ZMQ: 0.25)")
    ap.add_argument("--vx-levels", type=float, nargs="+", default=(-0.5, 0.0, 0.3))
    ap.add_argument("--vy-levels", type=float, nargs="+", default=(-0.3, 0.0, 0.3))
    ap.add_argument("--wz-levels", type=float, nargs="+", default=(-0.6, 0.0, 0.6))
    ap.add_argument("--bind", default="tcp://127.0.0.1:28701")
    ap.add_argument("--hz", type=float, default=None, help="Publish rate; defaults to (and must equal) DB fps")
    ap.add_argument("--offline", action="store_true", help="No ZMQ, run as fast as possible (needs --script)")
    ap.add_argument("--record", type=Path, default=None, help="Save the generated reference to NPZ")
    ap.add_argument("--upper-body", choices=("natural", "stand", "mm"), default="natural",
                    help="natural: fixed pose from --upper-pose/--upper-joint (default); stand: db stand frame; "
                         "mm: clip upper body")
    ap.add_argument("--upper-pose", default="natural",
                    help="Fixed upper-body pose for --upper-body natural: preset natural|lafan|default, 15 comma "
                         "values (waist, L arm x6, R arm x6, neck x2), or a .json/.yaml file ({joint: value} or list)")
    ap.add_argument("--upper-joint", action="append", default=[], metavar="NAME=VALUE",
                    help="Override one upper-body joint (repeatable), e.g. shoulder_yaw=0 (both arms), "
                         "Left_elbow_joint=0.5, waist_yaw=0")
    ap.add_argument("--no-ground-guard", dest="ground_guard", action="store_false",
                    help="Do not lift the output base when a sole corner would be below the floor")
    ap.add_argument("--upper-sub", default="", help="Override waist/arms/neck from this SuperMimic endpoint")
    ap.add_argument("--stop-mode", choices=("hold", "none"), default="hold")
    ap.add_argument("--startup-blend", type=float, default=2.0)
    ap.add_argument("--search-interval", type=float, default=0.1)
    ap.add_argument("--inertialize-halflife", type=float, default=0.1)
    ap.add_argument("--traj-halflife", type=float, default=0.27)
    ap.add_argument("--transition-cost", type=float, default=0.3)
    ap.add_argument("--ignore-backward-s", type=float, default=1.0,
                    help="Forbid jumping back into the last N seconds of the playing clip (prevents short loops)")
    ap.add_argument("--recent-exclude-s", type=float, default=3.0,
                    help="Never jump to a frame (+-10) played within the last N seconds (breaks MM loops; 0 = off)")
    return ap


def main(argv=None) -> int:
    parser = build_argparser()
    args = parser.parse_args(argv)
    if args.script:
        args.input = "script"
    if args.offline and args.input != "script":
        raise SystemExit("--offline requires --script")
    ros2_input = args.input == "ros2"
    axes = args.axes if args.axes is not None else ((1, 3, 0) if ros2_input else (1, 0, 3))
    deadzone = args.deadzone if args.deadzone is not None else (0.4 if ros2_input else 0.25)
    if not 0.0 <= deadzone <= 1.0:
        parser.error("--deadzone must be between 0 and 1")
    levels = [list(args.vx_levels), list(args.vy_levels), list(args.wz_levels)]
    if args.check_joy:
        if not ros2_input:
            parser.error("--check-joy requires --input ros2")
        check_joy(Ros2JoySource(args.ros_topic, levels, axes, args.axis_signs, deadzone))
        return 0
    db = MotionDatabase(args.db)
    hz = args.hz or db.fps
    if abs(hz - db.fps) > 1e-6:
        raise SystemExit(f"--hz {hz} must equal database fps {db.fps} (rebuild the DB with --fps)")
    cfg = MMConfig(search_interval=args.search_interval, inertialize_halflife=args.inertialize_halflife,
                   vel_halflife=args.traj_halflife, rot_halflife=args.traj_halflife,
                   transition_cost=args.transition_cost, stop_mode=args.stop_mode,
                   ignore_backward=int(round(args.ignore_backward_s * db.fps)),
                   recent_exclude_s=args.recent_exclude_s,
                   startup_blend_s=args.startup_blend, upper_body=args.upper_body,
                   upper_pose=parse_upper_pose(args.upper_pose, args.upper_joint),
                   ground_guard=args.ground_guard)
    ctrl = MotionMatchingController(db, cfg)
    print(f"[mm] db={args.db} frames={len(db)} fps={db.fps:g} stand_frame={ctrl.stand_idx} "
          f"levels vx={levels[0]} vy={levels[1]} wz={levels[2]}", flush=True)
    if args.upper_body == "natural":
        print("[mm] upper pose " + " ".join(f"{n.replace('_joint', '')}={v:+.3f}"
                                            for n, v in zip(UPPER_JOINT_NAMES, cfg.upper_pose)), flush=True)

    if args.input == "keyboard":
        src = KeyboardSource(levels)
    elif args.input == "ros2":
        src = Ros2JoySource(args.ros_topic, levels, axes, args.axis_signs, deadzone)
    elif args.input == "ros":
        src = RosJoySource(args.ros_topic, levels, axes, args.axis_signs, deadzone)
    elif args.input == "zmq-joy":
        src = ZmqJoySource(args.zmq_joy, levels, axes, args.axis_signs, deadzone)
    else:
        src = ScriptSource(args.script)

    sock = None
    rec = {k: [] for k in ("joint_pos", "base_pos", "base_quat", "cmd", "frame", "root_pos", "root_yaw",
                           "stopped", "step_ms", "wall_ns", "mono_ns")}
    stream_id = uuid.uuid4().hex
    clock_id = "mm-monotonic:" + stream_id
    period_ns = int(round(1e9 / hz))
    seq = 0
    last_joy_status = None
    try:
        upper = UpperBodySubscriber(args.upper_sub) if args.upper_sub else None
        if not args.offline:
            import zmq
            sock = zmq.Context.instance().socket(zmq.PUB)
            sock.setsockopt(zmq.LINGER, 0)
            sock.setsockopt(zmq.SNDHWM, 1)
            sock.setsockopt(zmq.CONFLATE, 1)
            sock.bind(args.bind)
            print(f"[mm] publishing on {args.bind} at {hz:g} Hz", flush=True)
            time.sleep(0.25)
        next_ns = time.monotonic_ns()
        while not src.quit:
            if not args.offline:
                rem = next_ns - time.monotonic_ns()
                if rem > 0:
                    time.sleep(rem / 1e9)
            cmd = src.command()
            if isinstance(src, Ros2JoySource):
                status = src.status()
                if status != last_joy_status:
                    print(f"[mm] {status}", flush=True)
                    last_joy_status = status
            if upper is not None:
                fresh = upper.latest is not None and time.monotonic() - upper.stamp < 0.3
                ctrl.set_upper_body(upper.latest if fresh else None, 1.0)
            t0 = time.perf_counter()
            out = ctrl.step(cmd)
            step_ms = (time.perf_counter() - t0) * 1e3
            if sock is not None:
                import zmq
                try:
                    sock.send_string(json.dumps(make_payload(out, seq, stream_id, clock_id),
                                                separators=(",", ":"), allow_nan=False), flags=zmq.NOBLOCK)
                except zmq.Again:
                    pass
            if args.record is not None:
                for k in ("joint_pos", "base_pos", "base_quat", "frame", "root_pos", "root_yaw", "stopped"):
                    rec[k].append(np.asarray(out[k]))
                rec["cmd"].append(cmd)
                rec["step_ms"].append(step_ms)
                rec["wall_ns"].append(time.time_ns())
                rec["mono_ns"].append(time.monotonic_ns())
            if isinstance(src, ScriptSource):
                src.advance(1.0 / hz)
            seq += 1
            next_ns += period_ns
            now = time.monotonic_ns()
            if next_ns < now:
                next_ns = now + period_ns
    except KeyboardInterrupt:
        pass
    finally:
        if hasattr(src, "quit"):
            src.quit = True
        if sock is not None:
            sock.close(0)
        if isinstance(src, Ros2JoySource):
            src.close()

    if args.record is not None and rec["joint_pos"]:
        T = len(rec["joint_pos"])
        np.savez_compressed(
            args.record,
            fps=np.array([hz], dtype=np.float32),
            joint_pos=np.stack(rec["joint_pos"]).astype(np.float32),
            body_pos_w=np.stack(rec["base_pos"])[:, None].astype(np.float32),
            body_quat_w=np.stack(rec["base_quat"])[:, None].astype(np.float32),
            joint_names=np.array(JAKA_JOINT_NAMES), body_names=np.array(["base_link"]),
            cmd=np.stack(rec["cmd"]).astype(np.float32), mm_frame=np.array(rec["frame"]),
            root_pos=np.stack(rec["root_pos"]).astype(np.float32), root_yaw=np.array(rec["root_yaw"]),
            stopped=np.array(rec["stopped"]), step_ms=np.array(rec["step_ms"], dtype=np.float32),
            wall_ns=np.array(rec["wall_ns"], dtype=np.int64), mono_ns=np.array(rec["mono_ns"], dtype=np.int64))
        print(f"\n[mm] recorded {T} frames ({T / hz:.1f}s) to {args.record}; transitions={ctrl.n_transitions}; "
              f"step time mean {np.mean(rec['step_ms']):.2f} ms / max {np.max(rec['step_ms']):.2f} ms")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
