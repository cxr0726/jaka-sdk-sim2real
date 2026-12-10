#!/usr/bin/env python3
"""Evaluate a recorded motion-matching reference (from mm_joystick_pub.py --record).

Reports per command segment: achieved base velocity in the heading frame vs
command, foot skating (horizontal foot speed while in ground contact), joint
velocity / acceleration peaks (transition artefacts) and base height.
Optionally writes a PNG plot (requires matplotlib).
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np

from mm_common import (FLOOR_HEIGHT, LEFT_FOOT_BODY, RIGHT_FOOT_BODY, KhanFK, default_mjcf_path, foot_lift_events,
                       heading_yaw, rotate2)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("record", type=Path)
    ap.add_argument("--mjcf", type=Path, default=None)
    ap.add_argument("--plot", type=Path, default=None)
    ap.add_argument("--settle-s", type=float, default=1.5, help="Ignore this long after each command change")
    args = ap.parse_args(argv)

    d = np.load(args.record)
    fps = float(d["fps"][0])
    dt = 1.0 / fps
    q = d["joint_pos"].astype(np.float64)
    bp = d["body_pos_w"][:, 0].astype(np.float64)
    bq = d["body_quat_w"][:, 0].astype(np.float64)
    cmd = d["cmd"].astype(np.float64)
    fk = KhanFK(args.mjcf or default_mjcf_path())
    feet = fk.forward(bp, bq, q, [LEFT_FOOT_BODY, RIGHT_FOOT_BODY])

    # Achieved velocity of the smoothed root, in the heading frame (1 s window).
    yaw = np.unwrap(d["root_yaw"].astype(np.float64)) if "root_yaw" in d else np.unwrap(heading_yaw(bq))
    rp = d["root_pos"].astype(np.float64) if "root_pos" in d else bp[:, :2]
    w = int(fps * 0.5)
    v_world = np.zeros((len(rp), 2))
    v_world[w:-w] = (rp[2 * w:] - rp[:-2 * w]) / (2 * w * dt)
    v_local = rotate2(-yaw, v_world)
    wz = np.zeros(len(yaw))
    wz[w:-w] = (yaw[2 * w:] - yaw[:-2 * w]) / (2 * w * dt)

    # Foot skating: horizontal speed when the foot is low.
    skate = []
    for name in (LEFT_FOOT_BODY, RIGHT_FOOT_BODY):
        p = feet[name]
        v = np.linalg.norm(np.gradient(p[:, :2], dt, axis=0), axis=1)
        low = p[:, 2] < FLOOR_HEIGHT + 0.01
        skate.append((v, low))
    # Stepping: foot lift events (>2 cm) per second; a turn in place without steps is a pivot.
    # The floor is taken per segment (5th percentile) so clips with a height offset are still counted.
    pelvis_yaw = np.unwrap(heading_yaw(bq))
    pelvis_wz = np.zeros(len(yaw))
    pelvis_wz[w:-w] = (pelvis_yaw[2 * w:] - pelvis_yaw[:-2 * w]) / (2 * w * dt)

    qd = np.gradient(q, dt, axis=0)
    qdd = np.gradient(qd, dt, axis=0)

    change = np.r_[True, np.any(np.abs(np.diff(cmd, axis=0)) > 1e-6, axis=1)]
    starts = np.flatnonzero(change)
    ends = np.r_[starts[1:], len(cmd)]
    print(f"{'command (vx,vy,wz)':>22s} | {'achieved vx':>11s} {'vy':>6s} {'wz':>6s} {'pel.wz':>6s} | "
          f"{'steps/s':>7s} | {'skate L/R m/s':>13s} | {'max|qd|':>7s} {'max|qdd|':>8s} | base z")
    for s, e in zip(starts, ends):
        a = min(e, s + int(args.settle_s * fps))
        sl = slice(a, max(a + 1, e - w))
        sk = []
        for v, low in skate:
            m = low[sl]
            sk.append(np.median(v[sl][m]) if m.any() else float("nan"))
        steps = sum(foot_lift_events(feet[n][sl, 2]).sum() for n in (LEFT_FOOT_BODY, RIGHT_FOOT_BODY)) \
            / max(dt, (sl.stop - sl.start) * dt)
        c = cmd[s]
        print(f"({c[0]:+.2f},{c[1]:+.2f},{c[2]:+.2f})".rjust(22)
              + f" | {v_local[sl, 0].mean():+11.2f} {v_local[sl, 1].mean():+6.2f} {wz[sl].mean():+6.2f} "
              f"{pelvis_wz[sl].mean():+6.2f} | {steps:7.2f} | "
              f"{sk[0]:6.3f}/{sk[1]:6.3f} | {np.abs(qd[s:e, :12]).max():7.2f} {np.abs(qdd[s:e, :12]).max():8.1f} | "
              f"{bp[s:e, 2].min():.3f}-{bp[s:e, 2].max():.3f}")
    print(f"global: leg max|qd| {np.abs(qd[:, :12]).max():.2f} rad/s, leg p99|qdd| "
          f"{np.percentile(np.abs(qdd[:, :12]), 99):.1f} rad/s^2, step_ms mean "
          f"{d['step_ms'].mean() if 'step_ms' in d else float('nan'):.2f}")

    if args.plot is not None:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        t = np.arange(len(cmd)) * dt
        fig, ax = plt.subplots(4, 1, figsize=(11, 10), sharex=True)
        for k, (lab, ach) in enumerate((("vx [m/s]", v_local[:, 0]), ("vy [m/s]", v_local[:, 1]),
                                        ("wz [rad/s]", wz))):
            ax[k].plot(t, cmd[:, k], "k--", label="command")
            ax[k].plot(t, ach, label="MM reference (root, 1 s window)")
            ax[k].set_ylabel(lab)
            ax[k].grid(alpha=0.3)
        ax[0].legend(loc="upper right")
        ax[3].plot(t, q[:, 0], label="L hip pitch")
        ax[3].plot(t, q[:, 3], label="L knee")
        ax[3].plot(t, q[:, 6], label="R hip pitch")
        ax[3].plot(t, q[:, 9], label="R knee")
        ax[3].set_ylabel("joint [rad]")
        ax[3].set_xlabel("time [s]")
        ax[3].legend(loc="upper right", ncol=4)
        ax[3].grid(alpha=0.3)
        fig.tight_layout()
        fig.savefig(args.plot, dpi=110)
        print(f"plot -> {args.plot}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
