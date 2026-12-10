#!/usr/bin/env python3
"""Analyse / render a C++ SuperZmq closed-loop run driven by mm_joystick_pub.py.

Inputs (all produced by an unmodified C++ run):
  --sim-csv   KpiMujocoSimDemo --log <csv>             (base pose + joints at 50 Hz)
  --diag      JAKA_SUPER_POLICY_DIAG_JSONL=<jsonl>     (reference window the policy saw, align quat, q)
  --pub       mm_joystick_pub.py --record <npz>        (joystick command + MM timing, monotonic stamps)
Outputs: per-command velocity table, tracking error, falls, MM/policy timing, optional MP4 with a
tracking camera, the reference ghost beside the robot and a HUD.

  python mm_cpp_log_report.py --sim-csv main_sim.csv --diag main_diag.jsonl --pub main_ref.npz \
      --video main_cpp.mp4 --plot main_cpp.png
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from mm_common import (JAKA_JOINT_NAMES, LEFT_FOOT_BODY, RIGHT_FOOT_BODY, KhanFK, default_mjcf_path,  # noqa: E402
                       foot_lift_events, heading_yaw, quat_mul, quat_normalize, wrap_angle)

DT = 0.02
# Copy of kMujocoToIsaacIndex in sim/demo/src/LegacyRealtimeMotionBuffer.cpp (JAKA/wire -> Isaac Lab order).
MUJOCO_TO_ISAAC = np.array([0, 6, 12, 1, 7, 13, 25, 19, 2, 8, 14, 26, 20,
                            3, 9, 15, 21, 4, 10, 16, 22, 5, 11, 17, 23, 18, 24])


def load(args):
    raw = np.genfromtxt(args.sim_csv, delimiter=",", names=True)
    names = raw.dtype.names
    rows = raw[raw["fsm_state"] == 13]
    diag = [json.loads(line) for line in open(args.diag) if line.strip()]
    csv_joints = [c[:-len("_q_raw")] for c in names if c.endswith("_q_raw")]
    lut = {j.casefold(): i for i, j in enumerate(csv_joints)}
    deploy_to_jaka = [lut[j.casefold()] for j in JAKA_JOINT_NAMES]  # CSV/deploy order -> JAKA order
    q_csv_all = np.stack([rows[c + "_q_raw"] for c in csv_joints], 1)[:, deploy_to_jaka]
    q_diag_all = np.array([d["q_deploy"] for d in diag])[:, deploy_to_jaka]
    # The CSV row and the diag record of the same control tick may be off by one; pick the diag offset that
    # best matches the non-ankle joints (ankles in the CSV are motor-space, in the diag pitch/roll).
    keep = [i for i in range(len(JAKA_JOINT_NAMES)) if "ankle" not in JAKA_JOINT_NAMES[i].lower()]
    m = min(len(rows), len(diag)) - 3
    shift = int(np.argmin([np.abs(q_diag_all[s:s + m, keep] - q_csv_all[:m, keep]).mean() for s in range(3)]))
    diag = diag[shift:]
    n = min(len(rows), len(diag))
    rows, diag = rows[:n], diag[:n]
    print(f"[cpp] diag offset vs CSV rows: {shift} step(s)")
    q = q_diag_all[shift:shift + n]  # pitch/roll semantics for the ankles
    q_csv = q_csv_all[:n]
    # The C++ buffer stores dof_pos in Isaac Lab order (LegacyRealtimeMotionBuffer kMujocoToIsaacIndex):
    # isaac[m] = jaka[MUJOCO_TO_ISAAC[m]]  ->  jaka[MUJOCO_TO_ISAAC[m]] = isaac[m].
    ref_isaac = np.array([d["frames"][-1]["joint_pos_buffer"] for d in diag])
    ref_q = np.empty_like(ref_isaac)
    ref_q[:, MUJOCO_TO_ISAAC] = ref_isaac
    out = dict(
        t=np.arange(n) * DT,
        base_pos=np.stack([rows["base_x"], rows["base_y"], rows["base_z"]], 1),
        base_quat=np.stack([rows["base_qw"], rows["base_qx"], rows["base_qy"], rows["base_qz"]], 1),
        q=q, q_csv=q_csv,
        ref_q=ref_q,
        ref_pos=np.array([d["frames"][-1]["root_pos"] for d in diag]),
        ref_quat=np.array([d["frames"][-1]["root_quat"] for d in diag]),
        align=np.array([d["align_quat"] for d in diag]),
        steady_ns=np.array([d["query_steady_ns"] for d in diag], dtype=np.int64),
        ready=np.array([d["reference_ready"] for d in diag], dtype=bool),
    )
    pub = np.load(args.pub)
    idx = np.clip(np.searchsorted(pub["mono_ns"], out["steady_ns"]) - 1, 0, len(pub["mono_ns"]) - 1)
    out["cmd"] = pub["cmd"][idx]
    out["pub"] = pub
    out["pub_idx"] = idx
    return out


def velocities(pos, quat, win=1):
    yaw = np.unwrap(np.array([float(heading_yaw(x)) for x in quat]))
    vw = np.gradient(pos[:, :2], DT, axis=0)
    c, s = np.cos(yaw), np.sin(yaw)
    return np.stack([c * vw[:, 0] + s * vw[:, 1], -s * vw[:, 0] + c * vw[:, 1], np.gradient(yaw, DT)], 1)


def report(L, settle_s: float = 1.5, step_lift: float = 0.02):
    n = len(L["t"])
    v = velocities(L["base_pos"], L["base_quat"])
    pub = L["pub"]
    pv = velocities(pub["body_pos_w"][:, 0].astype(float), pub["body_quat_w"][:, 0].astype(float))[L["pub_idx"]]
    leg = np.sqrt(np.mean((L["q"][:, :12] - L["ref_q"][:, :12]) ** 2, 1))
    fell = np.flatnonzero(L["base_pos"][:, 2] < 0.35)
    # Feet of the robot (C++ base pose + deploy joints, FK on the serial MJCF) and of the MM reference.
    fk = KhanFK(default_mjcf_path())
    feet = (LEFT_FOOT_BODY, RIGHT_FOOT_BODY)
    rob_f = fk.forward(L["base_pos"], L["base_quat"], L["q"], feet)
    pi = L["pub_idx"]
    ref_f = fk.forward(pub["body_pos_w"][pi, 0].astype(float), pub["body_quat_w"][pi, 0].astype(float),
                       pub["joint_pos"][pi].astype(float), feet)
    print(f"[cpp] policy steps {n} ({n * DT:.1f}s), fell: {'no' if fell.size == 0 else f'at {fell[0] * DT:.2f}s'}, "
          f"base z min {L['base_pos'][:, 2].min():.3f}")
    print(f"[cpp] leg RMSE vs newest sampled ref frame (t-40ms): mean {leg.mean():.3f}, p95 {np.percentile(leg, 95):.3f}")
    cmd = L["cmd"]
    starts = [0] + [i for i in range(1, n) if np.any(cmd[i] != cmd[i - 1])] + [n]
    print(f"{'command (vx,vy,wz)':>22} | {'MM ref vx':>9} {'vy':>6} {'wz':>6} | {'robot vx':>8} {'vy':>6} {'wz':>6} | "
          f"leg RMSE | steps/s ref robot")
    rows = []
    for a, b in zip(starts[:-1], starts[1:]):
        a2 = a + min(int(settle_s / DT), (b - a) // 2)
        if b - a2 < 10:
            continue
        dur = (b - a2) * DT
        st_ref = sum(foot_lift_events(ref_f[k][a2:b, 2], lift=step_lift).sum() for k in feet) / dur
        st_rob = sum(foot_lift_events(rob_f[k][a2:b, 2], lift=step_lift).sum() for k in feet) / dur
        r = (cmd[a], pv[a2:b].mean(0), v[a2:b].mean(0), leg[a2:b].mean(), st_ref, st_rob)
        rows.append(r)
        print(f"{'(%.2f, %.2f, %.2f)' % tuple(r[0]):>22} | {r[1][0]:9.2f} {r[1][1]:6.2f} {r[1][2]:6.2f} | "
              f"{r[2][0]:8.2f} {r[2][1]:6.2f} {r[2][2]:6.2f} | {r[3]:8.3f} | {st_ref:5.2f} {st_rob:5.2f}")
    ms = pub["step_ms"]
    print(f"[cpp] MM step (publisher, live): mean {ms.mean():.2f} ms, p50 {np.median(ms):.2f}, "
          f"p99 {np.percentile(ms, 99):.2f}, max {ms.max():.2f}")
    return v, leg


def plot(L, v, leg, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    t, cmd = L["t"], L["cmd"]
    k = np.ones(25) / 25
    fig, ax = plt.subplots(5, 1, figsize=(11, 11), sharex=True)
    for i, n in enumerate(("vx [m/s]", "vy [m/s]", "wz [rad/s]")):
        ax[i].plot(t, cmd[:, i], "k--", label="joystick cmd")
        ax[i].plot(t, np.convolve(v[:, i], k, mode="same"), label="robot (C++ sim, 0.5 s avg)")
        ax[i].set_ylabel(n)
        ax[i].grid(alpha=.3)
    ax[0].legend(loc="upper right")
    ax[3].plot(t, L["base_pos"][:, 2])
    ax[3].set_ylabel("base z [m]")
    ax[3].grid(alpha=.3)
    ax[4].plot(t, leg)
    ax[4].set_ylabel("leg RMSE [rad]")
    ax[4].set_xlabel("t since FSM entry [s]")
    ax[4].grid(alpha=.3)
    fig.suptitle("MM joystick -> C++ FSMMimicJakaMiniSuperZmq (KpiMujocoSimDemo, Khan_mini_contact.xml)")
    fig.tight_layout()
    fig.savefig(out, dpi=90)
    print(f"[cpp] wrote {out}")


def render(L, v, args):
    import shutil
    import subprocess

    import mujoco
    from PIL import Image, ImageDraw, ImageFont
    model = mujoco.MjModel.from_xml_path(str(args.xml))
    w, h = args.video_size
    model.vis.global_.offwidth, model.vis.global_.offheight = max(w, 640), max(h, 480)
    r = mujoco.Renderer(model, h, w)
    data, ghost = mujoco.MjData(model), mujoco.MjData(model)
    jadr = np.array([model.jnt_qposadr[model.joint(n).id] for n in JAKA_JOINT_NAMES])
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.distance, cam.azimuth, cam.elevation = 3.2, 150.0, -15.0
    opt, pert = mujoco.MjvOption(), mujoco.MjvPerturb()
    every = max(1, int(round(1.0 / (args.video_fps * DT))))
    proc = subprocess.Popen([shutil.which("ffmpeg"), "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
                             "-s", f"{w}x{h}", "-r", str(1.0 / (every * DT)), "-i", "-", "-c:v", "libx264",
                             "-pix_fmt", "yuv420p", "-crf", "23", "-preset", "veryfast", str(args.video)],
                            stdin=subprocess.PIPE)
    try:
        font = ImageFont.truetype("DejaVuSansMono.ttf", 18)
    except OSError:
        font = ImageFont.load_default()
    k = np.ones(25) / 25
    vs = np.stack([np.convolve(v[:, i], k, mode="same") for i in range(3)], 1)
    clip_name = None
    if args.db is not None:  # show which database clip MM is playing
        dbz = np.load(args.db)
        ranges = json.loads(str(dbz["ranges_json"]))
        rstarts = np.asarray(dbz["range_starts"])
        mmf = L["pub"]["mm_frame"].astype(np.int64)[L["pub_idx"]]
        rid = np.searchsorted(rstarts, mmf, side="right") - 1
        clip_name = [f"{ranges[r]['name'][:48]} +{(f - rstarts[r]) * DT:4.1f}s" for r, f in zip(rid, mmf)]
    look = None
    i0 = int(args.video_start / DT)
    i1 = len(L["t"]) if args.video_end is None else min(len(L["t"]), int(args.video_end / DT))
    for i in range(i0, i1, every):
        data.qpos[0:3], data.qpos[3:7] = L["base_pos"][i], L["base_quat"][i]
        data.qpos[jadr] = L["q"][i]
        mujoco.mj_kinematics(model, data)
        base = L["base_pos"][i]
        look = base.copy() if look is None else 0.9 * look + 0.1 * base
        cam.lookat[:] = [look[0], look[1], 0.55]
        r.update_scene(data, cam)
        r.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 0
        r.scene.flags[mujoco.mjtRndFlag.mjRND_REFLECTION] = 0
        yaw = float(heading_yaw(L["base_quat"][i]))
        side = np.array([-np.sin(yaw), np.cos(yaw)]) * 0.8
        ghost.qpos[:] = data.qpos
        ghost.qpos[0:3] = [base[0] + side[0], base[1] + side[1], L["ref_pos"][i][2]]
        ghost.qpos[3:7] = quat_normalize(quat_mul(np.asarray(L["align"][i]), np.asarray(L["ref_quat"][i])))
        ghost.qpos[jadr] = L["ref_q"][i]
        mujoco.mj_kinematics(model, ghost)
        n0 = r.scene.ngeom
        mujoco.mjv_addGeoms(model, ghost, opt, pert, mujoco.mjtCatBit.mjCAT_DYNAMIC, r.scene)
        for g in range(n0, r.scene.ngeom):
            r.scene.geoms[g].rgba[:] = [0.2, 0.85, 0.3, 0.45]
        im = Image.fromarray(r.render())
        d = ImageDraw.Draw(im)
        c = L["cmd"][i]
        lines = [f"C++ KpiMujocoSimDemo (superzmq FSM)   t = {L['t'][i]:6.2f} s",
                 f"joystick cmd  vx {c[0]:+.2f}  vy {c[1]:+.2f}  wz {c[2]:+.2f}",
                 f"robot (0.5s)  vx {vs[i, 0]:+.2f}  vy {vs[i, 1]:+.2f}  wz {vs[i, 2]:+.2f}",
                 "grey = simulated robot (C++ log)   green = reference the policy saw (beside)"]
        if clip_name is not None:
            lines.insert(3, f"MM clip      {clip_name[i]}")
        d.rectangle([0, 0, w, 22 * len(lines) + 8], fill=(0, 0, 0))
        for j, s in enumerate(lines):
            d.text((10, 4 + 22 * j), s, fill=(255, 255, 255), font=font)
        proc.stdin.write(np.asarray(im).tobytes())
    proc.stdin.close()
    proc.wait()
    print(f"[cpp] wrote {args.video}")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sim-csv", type=Path, required=True)
    ap.add_argument("--diag", type=Path, required=True)
    ap.add_argument("--pub", type=Path, required=True)
    ap.add_argument("--plot", type=Path, default=None)
    ap.add_argument("--video", type=Path, default=None)
    ap.add_argument("--video-size", type=int, nargs=2, default=(960, 540))
    ap.add_argument("--video-fps", type=int, default=20)
    ap.add_argument("--step-lift", type=float, default=0.02, help="Foot lift [m] counted as a step")
    ap.add_argument("--db", type=Path, default=None, help="MM database (adds the playing clip name to the HUD)")
    ap.add_argument("--video-start", type=float, default=0.0, help="Render from this time [s]")
    ap.add_argument("--video-end", type=float, default=None, help="Render until this time [s]")
    ap.add_argument("--xml", type=Path, default=Path.home() / "cxr0726/sim2real-jaka/jaka_data/Khan_mini_simplified/"
                    "Khan_mini_simplified_new_bigfeet.xml", help="Render model (serial ankles; visual only)")
    args = ap.parse_args(argv)
    L = load(args)
    mism = np.abs(L["q"] - L["q_csv"]).max(0)
    print(f"[cpp] CSV q_raw vs diag q_deploy max diff per joint (ankles differ if CSV is motor-space): "
          f"{np.round(mism, 3).tolist()}")
    v, leg = report(L, step_lift=args.step_lift)
    if args.plot:
        plot(L, v, leg, args.plot)
    if args.video:
        render(L, v, args)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
