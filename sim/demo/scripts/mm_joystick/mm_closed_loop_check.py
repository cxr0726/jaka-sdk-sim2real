#!/usr/bin/env python3
"""Python MuJoCo closed-loop sanity check: MM reference -> SuperMimic ONNX tracker -> PD.

This reproduces the observation contract of ``FSMMimicJakaMiniSuperZmq.cpp`` so the
motion-matching reference can be checked against the real tracker without the C++
stack. It is a *sanity check*, not a replacement for ``run_demo.sh``: it uses the
training MJCF (serial ankles), manual joint-space PD with effort clamping and an ideal
IMU, so contact/actuator details differ from the C++ simulator and from hardware.

Observation (620 = 155 command + 30 anchor ori + 435 history):
  command: root displacement of frames 0..4 w.r.t. frame 0 (in frame-0 ref quat) [15]
           + world z of frames 0..4 [5] + joints of frames 0..4 [135]
  anchor : rot6d(R_robot^T * Q_align * R_ref_i), i = 0..4 [30]
  history (5 frames, packed per term, oldest -> newest):
           projected gravity [3], omega_body*0.5 [3], q-q0 [27], qd*0.2 [27], last raw action [27]
Reference frames are sampled at now-120ms ... now-40ms (20 ms spacing) like the
LegacyRealtimeMotionBuffer, i.e. the policy sees a delayed reference.

Examples:
  python mm_closed_loop_check.py --db /tmp/mm_db_walk.npz \
      --script "0,0,0,3;0.3,0,0,6;0.6,0,0,6;0,0,0,4;0,0,0.6,6;0,0.25,0,5;-0.3,0,0,5;0,0,0,4"
  python mm_closed_loop_check.py --replay ../walk2_subject1.npz@10:30     # raw clip baseline
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import Dict, List

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from mm_common import (JAKA_JOINT_NAMES, parse_upper_pose, heading_yaw, load_clip, quat_conj, quat_from_yaw,  # noqa: E402
                       quat_mul, quat_normalize, quat_rotate, quat_to_matrix, wrap_angle)

HERE = Path(__file__).resolve().parent
DEFAULT_POLICY = HERE.parents[1] / "config" / "policy_mimic" / \
    "ckpt_0320000_bones_official_ema_drv4_clean_delay20_nocompiled.onnx"  # = jakaminimimic_superzmq policy_path
DEFAULT_XML_CANDIDATES = [
    HERE.parents[4] / "sim2real-jaka" / "jaka_data" / "Khan_mini_simplified" / "Khan_mini_simplified_new_bigfeet.xml",
    Path.home() / "cxr0726" / "sim2real-jaka" / "jaka_data" / "Khan_mini_simplified"
    / "Khan_mini_simplified_new_bigfeet.xml",
]
CONTROL_DT = 0.02
DELAY_FRAMES = (6, 5, 4, 3, 2)  # 120 .. 40 ms at 50 Hz


def _floats(meta: Dict[str, str], key: str) -> np.ndarray:
    return np.array([float(v) for v in meta[key].split(",")], dtype=np.float64)


def rot6d(q: np.ndarray) -> np.ndarray:
    R = quat_to_matrix(q)
    return np.array([R[0, 0], R[0, 1], R[1, 0], R[1, 1], R[2, 0], R[2, 1]])


def yaw_quat(q: np.ndarray) -> np.ndarray:
    return quat_from_yaw(float(heading_yaw(q)))


class Reference:
    """50 Hz reference stream (MM or raw clip) with the delayed 5-frame window."""

    def __init__(self, args):
        self.mm = None
        if args.replay:
            spec = args.replay
            path, rng = (spec.split("@", 1) + [""])[:2]
            a, b = 0.0, None
            if rng:
                s, e = rng.split(":")
                a, b = float(s or 0.0), (float(e) if e else None)
            self.clip = load_clip(Path(path), start_s=a, end_s=b)
            self.n = self.clip["joint_pos"].shape[0]
            self.cmd_fn = lambda t: np.zeros(3)
        else:
            from mm_controller import MMConfig, MotionDatabase, MotionMatchingController
            db = MotionDatabase(args.db)
            cfg = MMConfig(upper_body=args.upper_body, startup_blend_s=args.startup_blend,
                           upper_pose=parse_upper_pose(args.upper_pose, args.upper_joint))
            self.mm = MotionMatchingController(db, cfg)
            segs = []
            for part in args.script.split(";"):
                if part.strip():
                    v = [float(x) for x in part.split(",")]
                    segs.append((np.array(v[:3]), v[3]))
            self.segs = segs
            self.n = int(round(sum(d for _, d in segs) / CONTROL_DT))
            self.cmd_fn = self._script_cmd
        self.hist: List[Dict[str, np.ndarray]] = []
        self.cmds: List[np.ndarray] = []

    def _script_cmd(self, t: float) -> np.ndarray:
        for c, d in self.segs:
            if t < d:
                return c
            t -= d
        return np.zeros(3)

    def advance(self, k: int) -> None:
        t = k * CONTROL_DT
        cmd = self.cmd_fn(t)
        if self.mm is not None:
            out = self.mm.step(cmd)
            fr = dict(q=out["joint_pos"].copy(), p=out["base_pos"].copy(), r=out["base_quat"].copy())
        else:
            i = min(k, self.n - 1)
            fr = dict(q=self.clip["joint_pos"][i], p=self.clip["base_pos"][i], r=self.clip["base_quat"][i])
        self.hist.append(fr)
        self.cmds.append(cmd)

    def window(self) -> List[Dict[str, np.ndarray]]:
        k = len(self.hist) - 1
        return [self.hist[max(0, k - d)] for d in DELAY_FRAMES]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--db", type=Path, default=Path("/tmp/mm_db_walk.npz"))
    ap.add_argument("--script", default="0,0,0,3;0.3,0,0,6;0.6,0,0,6;0,0,0,4;0,0,0.6,6;0,0,-0.6,6;"
                                        "0,0.25,0,5;0,-0.25,0,5;-0.3,0,0,5;0.3,0,0.6,6;0,0,0,4")
    ap.add_argument("--replay", default="", help="clip.npz[@start:end] raw-clip baseline instead of MM")
    ap.add_argument("--policy", type=Path, default=DEFAULT_POLICY)
    ap.add_argument("--xml", type=Path, default=None)
    ap.add_argument("--sim-dt", type=float, default=0.002)
    ap.add_argument("--upper-body", choices=("natural", "mm", "stand"), default="natural")
    ap.add_argument("--upper-pose", default="natural", help="see mm_joystick_pub.py --upper-pose")
    ap.add_argument("--upper-joint", action="append", default=[], metavar="NAME=VALUE")
    ap.add_argument("--startup-blend", type=float, default=2.0)
    ap.add_argument("--settle", type=float, default=0.5, help="s of PD-hold at q0 before the policy starts")
    ap.add_argument("--record", type=Path, default=None)
    ap.add_argument("--viewer", action="store_true")
    ap.add_argument("--video", type=Path, default=None, help="Render an MP4 (offscreen, needs ffmpeg + MUJOCO_GL=egl/osmesa)")
    ap.add_argument("--video-size", type=int, nargs=2, default=(960, 540))
    ap.add_argument("--video-fps", type=int, default=25)
    ap.add_argument("--timing", action="store_true", help="Print per-step MM / policy wall-clock statistics")
    args = ap.parse_args(argv)

    import mujoco
    import onnx
    import onnxruntime as ort

    meta = {p.key: p.value for p in onnx.load(str(args.policy)).metadata_props}
    names = meta["joint_names"].split(",")
    assert names == list(JAKA_JOINT_NAMES), "policy joint order != JAKA wire order"
    kp, kd = _floats(meta, "joint_stiffness"), _floats(meta, "joint_damping")
    q0, scale = _floats(meta, "default_joint_pos"), _floats(meta, "action_scale")
    effort, armature = _floats(meta, "effort_limit"), _floats(meta, "armature")
    sess = ort.InferenceSession(str(args.policy), providers=["CPUExecutionProvider"])
    in_name, out_name = sess.get_inputs()[0].name, sess.get_outputs()[0].name

    xml = args.xml or next((p for p in DEFAULT_XML_CANDIDATES if p.exists()), None)
    if xml is None:
        raise SystemExit("training MJCF not found, pass --xml")
    model = mujoco.MjModel.from_xml_path(str(xml))
    model.opt.timestep = args.sim_dt
    jadr = np.array([model.jnt_qposadr[model.joint(n).id] for n in names])
    dadr = np.array([model.jnt_dofadr[model.joint(n).id] for n in names])
    model.dof_armature[dadr] = armature
    data = mujoco.MjData(model)
    decim = int(round(CONTROL_DT / args.sim_dt))

    ref = Reference(args)

    # Initial state: q0 with the feet on the floor.
    data.qpos[:] = model.qpos0
    data.qpos[0:3] = [0.0, 0.0, 1.0]
    data.qpos[3:7] = [1, 0, 0, 0]
    data.qpos[jadr] = q0
    mujoco.mj_forward(model, data)
    while data.ncon == 0 and data.qpos[2] > 0.3:  # lower until the first floor contact
        data.qpos[2] -= 0.001
        mujoco.mj_forward(model, data)
    data.qpos[2] += 0.002

    def pd(target):
        q, qd = data.qpos[jadr], data.qvel[dadr]
        tau = np.clip(kp * (target - q) - kd * qd, -effort, effort)
        data.qfrc_applied[:] = 0.0
        data.qfrc_applied[dadr] = tau

    data.ctrl[:] = 0.0
    for _ in range(int(args.settle / args.sim_dt)):
        pd(q0)
        mujoco.mj_step(model, data)

    viewer = None
    if args.viewer:
        import mujoco.viewer
        viewer = mujoco.viewer.launch_passive(model, data)

    hist: List[np.ndarray] = []
    last_action = np.zeros(27)
    align = np.array([1.0, 0, 0, 0])
    log = {k: [] for k in ("t", "base_pos", "base_quat", "ref_pos", "ref_quat", "q", "q_ref", "cmd", "tau_sat")}
    fell_at = None
    target = q0.copy()
    t_mm, t_obs, t_pol = [], [], []
    video = VideoWriter(model, args) if args.video else None
    import time as _time

    for k in range(ref.n):
        _t0 = _time.perf_counter()
        ref.advance(k)
        _t1 = _time.perf_counter()
        frames = ref.window()
        quat = quat_normalize(data.qpos[3:7].copy())
        omega = data.qvel[3:6].copy()
        q, qd = data.qpos[jadr].copy(), data.qvel[dadr].copy()
        grav = quat_rotate(quat_conj(quat), np.array([0.0, 0.0, -1.0]))
        single = np.concatenate([grav, omega * 0.5, q - q0, qd * 0.2, last_action])
        if k == 0:
            align = quat_normalize(quat_mul(yaw_quat(quat), quat_conj(yaw_quat(frames[0]["r"]))))
            hist = [single.copy() for _ in range(5)]
        else:
            hist = hist[1:] + [single]
        p0, r0 = frames[0]["p"], frames[0]["r"]
        cmd_disp = np.concatenate([quat_rotate(quat_conj(r0), f["p"] - p0) for f in frames])
        cmd_z = np.array([f["p"][2] for f in frames])
        cmd_q = np.concatenate([f["q"] for f in frames])
        ori = np.concatenate([rot6d(quat_mul(quat_conj(quat), quat_mul(align, f["r"]))) for f in frames])
        blocks = [(0, 3), (3, 6), (6, 33), (33, 60), (60, 87)]
        hist_packed = np.concatenate([np.concatenate([h[a:b] for h in hist]) for a, b in blocks])
        obs = np.concatenate([cmd_disp, cmd_z, cmd_q, ori, hist_packed]).astype(np.float32)[None]
        assert obs.shape[1] == 620
        _t2 = _time.perf_counter()
        action = sess.run([out_name], {in_name: obs})[0][0].astype(np.float64)
        _t3 = _time.perf_counter()
        t_mm.append(_t1 - _t0), t_obs.append(_t2 - _t1), t_pol.append(_t3 - _t2)
        last_action = action
        target = q0 + scale * action

        sat = 0
        for _ in range(decim):
            pd(target)
            sat = max(sat, int(np.sum(np.abs(data.qfrc_applied[dadr]) >= effort - 1e-6)))
            mujoco.mj_step(model, data)
        if viewer is not None:
            viewer.sync()
        if video is not None:
            video.maybe_write(k, data, ref, align, jadr, log)

        cur = ref.hist[-1]
        log["t"].append(k * CONTROL_DT)
        log["base_pos"].append(data.qpos[0:3].copy())
        log["base_quat"].append(data.qpos[3:7].copy())
        log["ref_pos"].append(cur["p"])
        log["ref_quat"].append(cur["r"])
        log["q"].append(data.qpos[jadr].copy())
        log["q_ref"].append(cur["q"])
        log["cmd"].append(ref.cmds[-1])
        log["tau_sat"].append(sat)
        tilt = np.degrees(np.arccos(np.clip(-grav[2], -1, 1)))
        if fell_at is None and (data.qpos[2] < 0.35 or tilt > 60):
            fell_at = k * CONTROL_DT
            print(f"[closed-loop] FALL at t={fell_at:.2f}s (z={data.qpos[2]:.2f}, tilt={tilt:.0f} deg)")
            break

    L = {k: np.asarray(v) for k, v in log.items()}
    report(L, align, fell_at, ref.mm is not None)
    if args.timing:
        for name, arr in (("motion matching step", t_mm), ("obs build", t_obs), ("ONNX policy", t_pol)):
            a = np.asarray(arr) * 1e3
            print(f"[timing] {name:22s} mean {a.mean():6.3f} ms  p50 {np.median(a):6.3f}  p99 "
                  f"{np.percentile(a, 99):6.3f}  max {a.max():6.3f}  (budget 20 ms)")
        if ref.mm is not None:
            print(f"[timing] MM transitions: {ref.mm.n_transitions} in {len(t_mm) * CONTROL_DT:.1f}s, "
                  f"DB {len(ref.mm.db)} frames")
    if args.record:
        np.savez(args.record, **L, fell_at=-1.0 if fell_at is None else fell_at,
                 t_mm=np.asarray(t_mm), t_obs=np.asarray(t_obs), t_pol=np.asarray(t_pol))
        print(f"[closed-loop] wrote {args.record}")
    if video is not None:
        video.close()
    if viewer is not None:
        viewer.close()
    return 0 if fell_at is None else 1


class VideoWriter:
    """Offscreen MP4: tracked robot (grey) + reference ghost (green, shown 0.8 m to the side) + HUD."""

    def __init__(self, model, args):
        import shutil
        import subprocess

        import mujoco
        self.mj = mujoco
        self.model = model
        self.w, self.h = args.video_size
        model.vis.global_.offwidth = max(model.vis.global_.offwidth, self.w)
        model.vis.global_.offheight = max(model.vis.global_.offheight, self.h)
        self.renderer = mujoco.Renderer(model, self.h, self.w)
        self.ghost = mujoco.MjData(model)
        self.cam = mujoco.MjvCamera()
        self.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        self.cam.distance, self.cam.azimuth, self.cam.elevation = 3.2, 150.0, -15.0
        self.opt, self.pert = mujoco.MjvOption(), mujoco.MjvPerturb()
        self.every = max(1, int(round(1.0 / (args.video_fps * CONTROL_DT))))
        ffmpeg = shutil.which("ffmpeg")
        if ffmpeg is None:
            raise SystemExit("ffmpeg not found (needed for --video)")
        args.video.parent.mkdir(parents=True, exist_ok=True)
        self.proc = subprocess.Popen(
            [ffmpeg, "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{self.w}x{self.h}",
             "-r", str(1.0 / (self.every * CONTROL_DT)), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p",
             "-crf", "23", "-preset", "veryfast", str(args.video)], stdin=subprocess.PIPE)
        self.path = args.video
        self.lookat = None
        try:
            from PIL import Image, ImageDraw, ImageFont
            self.Image, self.ImageDraw = Image, ImageDraw
            try:
                self.font = ImageFont.truetype("DejaVuSansMono.ttf", 18)
            except OSError:
                self.font = ImageFont.load_default()
        except ImportError:
            self.Image = None

    def maybe_write(self, k, data, ref, align, jadr, log) -> None:
        if k % self.every:
            return
        mj = self.mj
        base = data.qpos[0:3].copy()
        self.lookat = base if self.lookat is None else 0.9 * self.lookat + 0.1 * base
        self.cam.lookat[:] = [self.lookat[0], self.lookat[1], 0.55]
        self.renderer.update_scene(data, self.cam)
        # Software GL (no GPU): shadows/reflections double the cost of the ~320k-vertex meshes.
        self.renderer.scene.flags[mj.mjtRndFlag.mjRND_SHADOW] = 0
        self.renderer.scene.flags[mj.mjtRndFlag.mjRND_REFLECTION] = 0
        # Reference ghost: aligned reference orientation + joints, placed beside the robot.
        cur = ref.hist[-1]
        g = self.ghost
        g.qpos[:] = data.qpos
        yaw = float(heading_yaw(data.qpos[3:7]))
        side = np.array([-np.sin(yaw), np.cos(yaw)]) * 0.8
        g.qpos[0:3] = [base[0] + side[0], base[1] + side[1], cur["p"][2]]
        g.qpos[3:7] = quat_normalize(quat_mul(align, cur["r"]))
        g.qpos[jadr] = cur["q"]
        mj.mj_kinematics(self.model, g)
        scn = self.renderer.scene
        n0 = scn.ngeom
        mj.mjv_addGeoms(self.model, g, self.opt, self.pert, mj.mjtCatBit.mjCAT_DYNAMIC, scn)
        for i in range(n0, scn.ngeom):
            scn.geoms[i].rgba[:] = [0.2, 0.85, 0.3, 0.45]
        img = self.renderer.render()
        if self.Image is not None:
            im = self.Image.fromarray(img)
            d = self.ImageDraw.Draw(im)
            cmd = ref.cmds[-1]
            lines = [f"t = {k * CONTROL_DT:6.2f} s",
                     f"joystick cmd  vx {cmd[0]:+.2f}  vy {cmd[1]:+.2f}  wz {cmd[2]:+.2f}"]
            P, Q = log["base_pos"], log["base_quat"]
            if len(P) > 26:
                dp = (P[-1][:2] - P[-26][:2]) / (25 * CONTROL_DT)
                y1 = float(heading_yaw(Q[-1]))
                y0 = float(heading_yaw(Q[-26]))
                v = np.array([np.cos(y1) * dp[0] + np.sin(y1) * dp[1], -np.sin(y1) * dp[0] + np.cos(y1) * dp[1]])
                lines.append(f"robot (0.5s)  vx {v[0]:+.2f}  vy {v[1]:+.2f}  wz "
                             f"{float(wrap_angle(y1 - y0)) / (25 * CONTROL_DT):+.2f}")
            if ref.mm is not None:
                db = ref.mm.db
                lines.append(f"MM clip: {db.ranges[db.range_of[ref.mm.frame]]['name'][:48]}")
            lines.append("grey = simulated robot   green = MM reference (beside)")
            d.rectangle([0, 0, self.w, 22 * len(lines) + 8], fill=(0, 0, 0))
            for i, s in enumerate(lines):
                d.text((10, 4 + 22 * i), s, fill=(255, 255, 255), font=self.font)
            img = np.asarray(im)
        self.proc.stdin.write(np.ascontiguousarray(img).tobytes())

    def close(self) -> None:
        self.proc.stdin.close()
        self.proc.wait()
        print(f"[closed-loop] wrote video {self.path}")


def report(L: Dict[str, np.ndarray], align: np.ndarray, fell_at, is_mm: bool) -> None:
    t, n = L["t"], len(L["t"])
    if n < 10:
        print("[closed-loop] too short to report")
        return
    yaw = np.array([float(heading_yaw(q)) for q in L["base_quat"]])
    ryaw = np.array([float(heading_yaw(quat_mul(align, q))) for q in L["ref_quat"]])
    vel_w = np.gradient(L["base_pos"][:, :2], CONTROL_DT, axis=0)
    c, s = np.cos(yaw), np.sin(yaw)
    v_loc = np.stack([c * vel_w[:, 0] + s * vel_w[:, 1], -s * vel_w[:, 0] + c * vel_w[:, 1]], 1)
    wz = np.gradient(np.unwrap(yaw), CONTROL_DT)
    leg_err = np.sqrt(np.mean((L["q"][:, :12] - L["q_ref"][:, :12]) ** 2, axis=1))
    yaw_err = np.abs(wrap_angle(yaw - ryaw))
    print(f"[closed-loop] steps={n}  duration={t[-1]:.1f}s  fell={'no' if fell_at is None else f'at {fell_at:.2f}s'}")
    print(f"[closed-loop] leg joint RMSE (vs current ref, includes 40-120ms buffer lag): "
          f"mean {leg_err.mean():.3f} rad, p95 {np.percentile(leg_err, 95):.3f}")
    print(f"[closed-loop] |yaw - aligned ref yaw|: mean {np.degrees(yaw_err.mean()):.1f} deg, "
          f"max {np.degrees(yaw_err.max()):.1f} deg;  base z min {L['base_pos'][:, 2].min():.3f}")
    print(f"[closed-loop] effort-saturated joints per tick: mean {L['tau_sat'].mean():.2f}, max {L['tau_sat'].max()}")
    if not is_mm:
        return
    print(f"{'command (vx,vy,wz)':>24} | {'robot vx':>8} {'robot vy':>8} {'robot wz':>8} | {'leg RMSE':>8}")
    cmd = L["cmd"]
    starts = [0] + [i for i in range(1, n) if np.any(cmd[i] != cmd[i - 1])] + [n]
    for a, b in zip(starts[:-1], starts[1:]):
        a2 = a + min(int(1.5 / CONTROL_DT), (b - a) // 2)  # skip the transient
        if b - a2 < 5:
            continue
        cv = cmd[a]
        print(f"{'(%.2f, %.2f, %.2f)' % tuple(cv):>24} | {v_loc[a2:b, 0].mean():8.2f} {v_loc[a2:b, 1].mean():8.2f} "
              f"{wz[a2:b].mean():8.2f} | {leg_err[a2:b].mean():8.3f}")


if __name__ == "__main__":
    raise SystemExit(main())
