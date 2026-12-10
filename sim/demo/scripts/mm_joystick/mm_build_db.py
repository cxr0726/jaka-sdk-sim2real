#!/usr/bin/env python3
"""Build a motion-matching database from retargeted JAKA/Khan NPZ clips.

Example
-------
    python mm_build_db.py \
        ../walk2_subject1.npz ../newsmallstep.npz \
        --mirror --out mm_db_walk.npz

A clip argument may restrict the time range in seconds: ``clip.npz@12.5:80``.
A packed multi-clip file from ``mm_pack_clips.py`` (or a .pkl with the same schema) is
expanded into its clips; ``packed.npz#*side*`` keeps only clips whose name matches (several
comma-separated patterns = any of them); ``--exclude PATTERN`` (repeatable) drops clips by name.

Per frame we store (Holden-style "simulation bone" decomposition):
  * a ground-projected, smoothed root ("simulation bone": xy + yaw),
  * base_link pose relative to that root, 27 joint angles (wire order),
  * root-motion velocities (vx, vy, wz) in the root frame,
  * the 27-D matching feature (PHP / Learned-Motion-Matching layout):
      L/R foot position (3+3), L/R foot velocity (3+3), base velocity (3),
      future root positions at +1/3, +2/3, +1 s (2x3), future facing dirs (2x3).

Data clean-up before the features are computed:
  * per-clip floor alignment: Pico retargets float at different heights (5th-percentile foot
    z 0.01-0.08 m); each clip is shifted so its low foot sits at ``FLOOR_HEIGHT``
    (``--no-floor-align`` disables it). Contacts are floor-relative.
  * root heading = mean heading of the two feet (``--root-heading feet``), not the pelvis, so
    a pelvis twist with planted feet is not mistaken for a turn.
  * "stepless turns" (smoothed |wz| > ``--pivot-wz`` without a foot lift > ``--pivot-lift``
    within +-0.6 s) are not searchable, so a yaw command has to pick real stepping turns.
  * raw-data glitch filter: drops packet-drop freeze runs (>= ``--max-freeze-s``) and
    teleport/velocity spikes (> ``--max-base-speed`` or > ``--max-leg-vel``), padded by
    ``--reject-pad-s``, so MM never jumps into VR tracking dropouts.
  * ranges that end at rest stay searchable to the end (good stop poses).
  * ground fix (per kept range, ``--no-ground-fix`` disables it): stance feet (ankle near the floor and
    slow) are rotated flat with ankle pitch/roll only (Pico retargets keep the stance toe 5-15 deg down,
    i.e. 1-3 cm into the floor), the range is re-levelled so a typical stance sole touches z = 0, and a
    smooth per-frame base lift removes any remaining sole-corner penetration (checked on the 4 sole
    corners of the Khan_mini collision mesh).

Recommended v5 example (from this folder): Pico v4 + LAFAN1 walk3_subject4 only (the upright,
natural LAFAN gait; walk3_subject1 and the crouched/stylised subjects are left out. Several patterns can
be given, e.g. "lafan1_walk_packed.npz#*walk3_subject4*,*walk1_subject1*"):
    python mm_build_db.py ../../../../pico_walk_packed_v4.npz \
        "../../../../lafan1_walk_packed.npz#*walk3_subject4*" --mirror --out mm_db_v5.npz
"""

from __future__ import annotations

import argparse
import fnmatch
import json
from pathlib import Path
from typing import Dict, List, Sequence, Tuple

import numpy as np

from mm_common import (FLOOR_HEIGHT, JAKA_JOINT_NAMES, LEFT_FOOT_BODY, RIGHT_FOOT_BODY, KhanFK, default_mjcf_path,
                       ground_fix, heading_yaw, is_packed_file, load_clip, load_packed, mirror_joints, mirror_pos,
                       mirror_quat, quat_conj, quat_from_yaw, quat_mul, quat_rotate, quat_to_scaled_axis,
                       rotate2, savgol_filter, verify_mirror, wrap_angle)

FEATURE_GROUPS = (  # name, size, weight  (weights from orangeduck/PHP controller.cpp)
    ("left_foot_pos", 3, 0.75),
    ("right_foot_pos", 3, 0.75),
    ("left_foot_vel", 3, 1.0),
    ("right_foot_vel", 3, 1.0),
    ("hip_vel", 3, 1.0),
    ("traj_pos", 6, 1.0),
    ("traj_dir", 6, 1.5),
)
POSE_FEATURE_DIM = 15  # first five groups describe the current pose


def parse_clip_arg(text: str) -> Tuple[Path, float, float]:
    if "@" in text:
        path, rng = text.split("@", 1)
        a, b = rng.split(":")
        return Path(path), float(a or 0.0), (float(b) if b else None)
    return Path(text), 0.0, None


def contiguous_segments(mask: np.ndarray, min_len: int) -> List[Tuple[int, int]]:
    segs, start = [], None
    for i, m in enumerate(np.append(mask, False)):
        if m and start is None:
            start = i
        elif not m and start is not None:
            if i - start >= min_len:
                segs.append((start, i))
            start = None
    return segs


def process_segment(fk: KhanFK, q: np.ndarray, bpos: np.ndarray, bquat: np.ndarray, fps: float,
                    traj_offsets: List[int], pos_window: int, dir_window: int, heading: str = "feet",
                    floor_height: float = FLOOR_HEIGHT, pivot_wz: float = 0.3, pivot_lift: float = 0.015,
                    pivot_window_s: float = 0.6) -> Dict[str, np.ndarray]:
    T = q.shape[0]
    dt = 1.0 / fps
    feet = fk.forward_pose(bpos, bquat, q, [LEFT_FOOT_BODY, RIGHT_FOOT_BODY])
    (lf_w, lf_R), (rf_w, rf_R) = feet[LEFT_FOOT_BODY], feet[RIGHT_FOOT_BODY]
    # --- simulation bone: smoothed ground projection of base_link -----------------
    sim_pos = savgol_filter(bpos[:, :2], pos_window, 3)
    yaw_pelvis = heading_yaw(bquat)
    pelvis_dir = np.stack([np.cos(yaw_pelvis), np.sin(yaw_pelvis)], -1)
    # Heading from the feet: twisting the pelvis on planted feet ("looking around", pivots) is not a turn.
    feet_dir = lf_R[:, :2, 0] / np.linalg.norm(lf_R[:, :2, 0], axis=-1, keepdims=True) \
        + rf_R[:, :2, 0] / np.linalg.norm(rf_R[:, :2, 0], axis=-1, keepdims=True)
    feet_dir /= np.maximum(np.linalg.norm(feet_dir, axis=-1, keepdims=True), 1e-6)
    fwd = {"pelvis": pelvis_dir, "feet": feet_dir, "blend": feet_dir + 0.5 * pelvis_dir}[heading]
    fwd = savgol_filter(fwd, dir_window, 3)
    sim_yaw = np.arctan2(fwd[:, 1], fwd[:, 0])
    sim_yaw = np.unwrap(sim_yaw)

    sim_pos3 = np.concatenate([sim_pos, np.zeros((T, 1))], -1)
    q_sim = quat_from_yaw(sim_yaw)
    q_sim_inv = quat_conj(q_sim)

    def to_local3(v):  # world vectors -> simulation-bone frame
        return quat_rotate(q_sim_inv, v)

    base_lpos = to_local3(bpos - sim_pos3)
    base_lquat = quat_mul(q_sim_inv, bquat)
    for t in range(1, T):
        if np.dot(base_lquat[t], base_lquat[t - 1]) < 0:
            base_lquat[t] = -base_lquat[t]

    def central_diff(x):
        v = np.gradient(x, dt, axis=0)
        return v

    lf_vel_w, rf_vel_w, base_vel_w = central_diff(lf_w), central_diff(rf_w), central_diff(bpos)

    # --- root motion (forward difference so that frame f -> f+1 uses root_vel[f]) ---
    dpos = np.diff(sim_pos, axis=0)
    dyaw = np.diff(sim_yaw)
    v_local = rotate2(-sim_yaw[:-1], dpos) * fps
    root_vel = np.concatenate([v_local, (dyaw * fps)[:, None]], -1)
    root_vel = np.concatenate([root_vel, root_vel[-1:]], 0)
    root_acc = np.gradient(root_vel, dt, axis=0)

    # --- local pose derivatives (for inertialization) ---
    joint_vel = central_diff(q)
    base_lpos_vel = central_diff(base_lpos)
    rel = quat_mul(base_lquat[1:], quat_conj(base_lquat[:-1]))
    base_lang_vel = quat_to_scaled_axis(rel) * fps
    base_lang_vel = np.concatenate([base_lang_vel, base_lang_vel[-1:]], 0)

    # --- features ---
    feats = np.zeros((T, 27))
    feats[:, 0:3] = to_local3(lf_w - sim_pos3)
    feats[:, 3:6] = to_local3(rf_w - sim_pos3)
    feats[:, 6:9] = to_local3(lf_vel_w)
    feats[:, 9:12] = to_local3(rf_vel_w)
    feats[:, 12:15] = to_local3(base_vel_w)
    idx = np.arange(T)
    for k, off in enumerate(traj_offsets):
        fut = np.minimum(idx + off, T - 1)
        feats[:, 15 + 2 * k:17 + 2 * k] = rotate2(-sim_yaw, sim_pos[fut] - sim_pos)
        dyaw_f = sim_yaw[fut] - sim_yaw
        feats[:, 21 + 2 * k:23 + 2 * k] = np.stack([np.cos(dyaw_f), np.sin(dyaw_f)], -1)

    # Contacts relative to the (aligned) floor height of the foot body origin.
    contact = np.stack([
        (lf_w[:, 2] < floor_height + 0.016) & (np.linalg.norm(lf_vel_w[:, :2], axis=-1) < 0.25),
        (rf_w[:, 2] < floor_height + 0.016) & (np.linalg.norm(rf_vel_w[:, :2], axis=-1) < 0.25),
    ], -1)

    # Stepless turns: the root turns while neither foot is lifted within +-pivot_window_s (pivoting / sliding
    # on planted feet). Kept for playback continuity but excluded from search.
    lifted = (np.maximum(lf_w[:, 2], rf_w[:, 2]) > floor_height + pivot_lift)
    win = max(1, int(round(pivot_window_s * fps)))
    stepping = np.convolve(lifted.astype(float), np.ones(2 * win + 1), mode="same") > 0
    wz_s = np.convolve(root_vel[:, 2], np.ones(25) / 25, mode="same")
    stepless_turn = (np.abs(wz_s) > pivot_wz) & ~stepping
    return dict(joint_pos=q, joint_vel=joint_vel, base_lpos=base_lpos, base_lpos_vel=base_lpos_vel,
                base_lquat=base_lquat, base_lang_vel=base_lang_vel, root_vel=root_vel, root_acc=root_acc,
                features=feats, contact=contact, sim_pos=sim_pos, sim_yaw=sim_yaw, stepless_turn=stepless_turn)


def normalize_features(features: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    offset = np.zeros(features.shape[1])
    scale = np.ones(features.shape[1])
    o = 0
    for _, size, weight in FEATURE_GROUPS:
        sl = slice(o, o + size)
        mean = features[:, sl].mean(0)
        std = features[:, sl].std(0).mean()
        std = std if std > 1e-8 else 1.0
        offset[sl] = mean
        scale[sl] = std / weight
        o += size
    return (features - offset) / scale, offset, scale


def backward_search_filter(features_raw: np.ndarray, ranges: List[dict], range_starts: np.ndarray,
                           range_stops: np.ndarray, patterns: List[str], fps: float, traj_offsets: Sequence[int],
                           vx_thresh: float = -0.15) -> np.ndarray:
    """Frames of ranges named like ``patterns`` that walk backward now or within the next second (hip velocity or
    mean forward speed to any trajectory point < ``vx_thresh``). ``--no-backward`` removes them from search, so
    MM starts / re-enters backward walking only from the other clips (they stay playable for continuity)."""
    f = features_raw
    vx = f[:, 12].astype(np.float64)  # hip velocity, simulation-bone frame (x forward)
    for k, off in enumerate(traj_offsets):
        vx = np.minimum(vx, f[:, 15 + 2 * k] / (off / fps))
    drop = np.zeros(f.shape[0], dtype=bool)
    for r, s, e in zip(ranges, range_starts, range_stops):
        if any(fnmatch.fnmatch(r["name"], p) for p in patterns):
            drop[s:e] = vx[s:e] < vx_thresh
    return drop


def coverage_report(db: Dict[str, np.ndarray], fps: float, horizon: int) -> str:
    f = db["features_raw"]
    mask = db["search_mask"]
    # Command-like velocity: displacement to the +1 s trajectory point.
    v = f[mask, 19:21] / (horizon / fps)
    w = np.arctan2(f[mask, 26], f[mask, 25]) / (horizon / fps)
    vx, vy = v[:, 0], v[:, 1]
    cats = {
        "idle      |v|<.1 |w|<.2": (np.hypot(vx, vy) < 0.1) & (np.abs(w) < 0.2),
        "fwd  0.15-0.45": (vx > 0.15) & (vx < 0.45) & (np.abs(vy) < 0.15) & (np.abs(w) < 0.3),
        "fwd  0.45-0.80": (vx >= 0.45) & (vx < 0.8) & (np.abs(vy) < 0.15) & (np.abs(w) < 0.3),
        "back < -0.15": (vx < -0.15) & (np.abs(vy) < 0.15) & (np.abs(w) < 0.3),
        "left  vy>0.1": (vy > 0.1) & (np.abs(vx) < 0.15) & (np.abs(w) < 0.3),
        "right vy<-0.1": (vy < -0.1) & (np.abs(vx) < 0.15) & (np.abs(w) < 0.3),
        "turn L in place": (np.hypot(vx, vy) < 0.15) & (w > 0.3),
        "turn R in place": (np.hypot(vx, vy) < 0.15) & (w < -0.3),
        "walk + turn": (vx > 0.15) & (np.abs(w) >= 0.3),
    }
    lines = [f"  {k:26s} {m.sum() / fps:7.1f} s" for k, m in cats.items()]
    return "\n".join(lines)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("clips", nargs="+", help="NPZ clips, optionally clip.npz@start:end (seconds)")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--mjcf", type=Path, default=None)
    ap.add_argument("--layout", choices=("auto", "isaac", "jaka"), default="auto",
                    help="Layout for unnamed NPZ files (see pub_motion_super_npz.py)")
    ap.add_argument("--fps", type=float, default=50.0, help="Database rate; must equal the publish rate")
    ap.add_argument("--mirror", action="store_true", help="Add sagittal-plane mirrored copies")
    ap.add_argument("--min-root-z", type=float, default=0.55, help="Drop frames with lower base height (crouch/fall)")
    ap.add_argument("--max-root-z", type=float, default=0.75)
    ap.add_argument("--max-tilt-deg", type=float, default=25.0, help="Drop frames with larger base roll/pitch")
    ap.add_argument("--max-foot-height", type=float, default=0.20,
                    help="Drop frames whose ankle-roll origin rises above this (high-knee/stylized steps)")
    ap.add_argument("--max-knee", type=float, default=1.30, help="Drop frames with larger knee flexion [rad]")
    ap.add_argument("--reject-pad-s", type=float, default=0.5, help="Also drop this much around rejected frames")
    ap.add_argument("--min-segment-s", type=float, default=1.5)
    ap.add_argument("--traj-times", type=float, nargs=3, default=(1 / 3, 2 / 3, 1.0))
    ap.add_argument("--pos-smooth-s", type=float, default=0.5, help="Savitzky-Golay window for root xy")
    ap.add_argument("--dir-smooth-s", type=float, default=1.0, help="Savitzky-Golay window for root facing")
    ap.add_argument("--root-heading", choices=("feet", "pelvis", "blend"), default="feet",
                    help="Simulation-bone facing: mean foot direction (default; pelvis twist is not a turn), "
                         "pelvis heading (old behaviour) or a blend")
    ap.add_argument("--no-floor-align", dest="floor_align", action="store_false",
                    help="Keep the clip's base height (default: shift each clip so the stance foot is on the floor)")
    ap.add_argument("--pivot-wz", type=float, default=0.3,
                    help="Root yaw rate above which a turn must contain foot lifts to stay searchable")
    ap.add_argument("--pivot-lift", type=float, default=0.015, help="Foot lift [m] that counts as a step")
    ap.add_argument("--keep-stepless-turns", action="store_true", help="Do not drop stepless turns from search")
    ap.add_argument("--max-base-speed", type=float, default=1.8,
                    help="Drop frames around base speed spikes [m/s] (VR teleports / fast runs; 0 = off)")
    ap.add_argument("--max-leg-vel", type=float, default=10.0,
                    help="Drop frames around leg joint velocity spikes [rad/s] (0 = off)")
    ap.add_argument("--max-freeze-s", type=float, default=0.10,
                    help="Drop exact duplicate/frozen runs >= N s (VR packet drops; 0 = off)")
    ap.add_argument("--exclude", action="append", default=[], metavar="PATTERN",
                    help="Drop clips whose display name matches this fnmatch pattern (repeatable)")
    ap.add_argument("--no-ground-fix", dest="ground_fix", action="store_false",
                    help="Disable stance-foot flattening + re-levelling + anti-penetration base lift")
    ap.add_argument("--no-flatten-feet", dest="flatten_feet", action="store_false",
                    help="Ground fix without the stance-foot ankle flattening (height lift only)")
    ap.add_argument("--no-backward", action="append", default=[], metavar="PATTERN",
                    help="Clips matching this fnmatch pattern never start backward walking: frames whose +1 s "
                         "trajectory moves backward are removed from search (repeatable). E.g. '*newpico*' to "
                         "take backward steps from LAFAN only (Pico backward walking is straight-legged and scuffs)")
    ap.add_argument("--backward-vx", type=float, default=-0.15,
                    help="Forward velocity [m/s] (hip or mean to any trajectory point) below which a frame counts "
                         "as backward for --no-backward")
    args = ap.parse_args(argv)

    fps = args.fps
    fk = KhanFK(args.mjcf or default_mjcf_path())
    traj_offsets = [int(round(t * fps)) for t in args.traj_times]
    horizon = traj_offsets[-1]
    pos_w = int(round(args.pos_smooth_s * fps)) | 1
    dir_w = int(round(args.dir_smooth_s * fps)) | 1

    parts: List[Dict[str, np.ndarray]] = []
    ranges = []
    sources = []  # (display name, clip dict, start offset s)
    for text in args.clips:
        spec, _, pattern = text.partition("#")
        if "@" not in spec and is_packed_file(Path(spec)):
            packed = load_packed(Path(spec), target_fps=fps)
            pats = [p.strip() for p in pattern.split(",") if p.strip()]
            if pats:
                packed = [(n, c) for n, c in packed if any(fnmatch.fnmatch(n, p) for p in pats)]
            print(f"[mm_build_db] {Path(spec).name}: {len(packed)} packed clips"
                  + (f" matching '{pattern}'" if pattern else ""))
            sources += [(name, clip, 0.0) for name, clip in packed]
            continue
        path, a, b = parse_clip_arg(text)
        sources.append((path.name, load_clip(path, args.layout, a, b, target_fps=fps), a))
    if args.exclude:
        n0 = len(sources)
        dropped = [n for n, _, _ in sources if any(fnmatch.fnmatch(n, p) for p in args.exclude)]
        sources = [s for s in sources if s[0] not in set(dropped)]
        print(f"[mm_build_db] --exclude {args.exclude}: dropped {n0 - len(sources)} clips "
              f"({', '.join(dropped[:6])}{' ...' if len(dropped) > 6 else ''})")
    gstats = []
    for src_name, clip, a in sources:
        err = verify_mirror(fk, clip)
        variants = [("", clip)]
        if args.mirror:
            if err > 1e-6:
                raise RuntimeError(f"mirror self-check failed for {src_name}: {err:.3g} m")
            variants.append(("[mirror]", dict(joint_pos=mirror_joints(clip["joint_pos"]),
                                              base_pos=mirror_pos(clip["base_pos"]),
                                              base_quat=mirror_quat(clip["base_quat"]), fps=fps)))
        for tag, c in variants:
            feet = fk.forward(c["base_pos"], c["base_quat"], c["joint_pos"], [LEFT_FOOT_BODY, RIGHT_FOOT_BODY])
            shift = 0.0
            if args.floor_align:
                # Per-clip constant height shift so the stance foot sits at the robot's flat-foot height
                # (retargeted clips float or sink by a few cm; the tracker follows base height literally).
                low = np.minimum(feet[LEFT_FOOT_BODY][:, 2], feet[RIGHT_FOOT_BODY][:, 2])
                shift = FLOOR_HEIGHT - float(np.percentile(low, 5))
                c = dict(c, base_pos=c["base_pos"] + np.array([0.0, 0.0, shift]))
                for k in feet:
                    feet[k] = feet[k] + np.array([0.0, 0.0, shift])
            z = c["base_pos"][:, 2]
            up = quat_rotate(c["base_quat"], np.broadcast_to([0.0, 0.0, 1.0], c["base_pos"].shape))
            tilt = np.degrees(np.arccos(np.clip(up[:, 2], -1, 1)))
            foot_h = np.maximum(feet[LEFT_FOOT_BODY][:, 2], feet[RIGHT_FOOT_BODY][:, 2])
            knee = np.maximum(c["joint_pos"][:, 3], c["joint_pos"][:, 9])
            bad = ((z < args.min_root_z) | (z > args.max_root_z) | (tilt > args.max_tilt_deg)
                   | (foot_h > args.max_foot_height) | (knee > args.max_knee))
            glitch = np.zeros(len(z), dtype=bool)
            if len(z) > 1:
                dp_s = np.linalg.norm(np.diff(c["base_pos"], axis=0), axis=1) * fps
                dq_all = np.abs(np.diff(c["joint_pos"], axis=0)).max(axis=1)
                dq_leg_s = np.abs(np.diff(c["joint_pos"][:, :12], axis=0)).max(axis=1) * fps
                if args.max_base_speed > 0:
                    sp = dp_s > args.max_base_speed
                    glitch[:-1] |= sp
                    glitch[1:] |= sp
                if args.max_leg_vel > 0:
                    sp = dq_leg_s > args.max_leg_vel
                    glitch[:-1] |= sp
                    glitch[1:] |= sp
                if args.max_freeze_s > 0:
                    min_frz = max(2, int(round(args.max_freeze_s * fps)))
                    frz = (dq_all < 1e-4) & (dp_s < 1e-3)
                    for fs, fe in contiguous_segments(frz, min_frz):
                        glitch[fs:min(fe + 1, len(z))] = True
            bad |= glitch
            pad = int(round(args.reject_pad_s * fps))
            if pad > 0 and bad.any():
                bad = np.convolve(bad.astype(float), np.ones(2 * pad + 1), mode="same") > 0
            ok = ~bad
            n_pivot = 0
            pen_b, pen_a, lift_m = 0.0, 0.0, 0.0
            for s, e in contiguous_segments(ok, int(args.min_segment_s * fps)):
                seg_q, seg_bp = c["joint_pos"][s:e], c["base_pos"][s:e]
                if args.ground_fix:
                    seg_bp, seg_q, st = ground_fix(fk, seg_bp, c["base_quat"][s:e], seg_q, fps,
                                                   flatten=args.flatten_feet)
                    st.update(name=f"{src_name}{tag}", frames=e - s)
                    gstats.append(st)
                    pen_b, pen_a = max(pen_b, st["pen_before"]), max(pen_a, st["pen_after"])
                    lift_m = max(lift_m, st["lift_max"])
                seg = process_segment(fk, seg_q, seg_bp, c["base_quat"][s:e], fps,
                                      traj_offsets, pos_w, dir_w, heading=args.root_heading,
                                      pivot_wz=args.pivot_wz, pivot_lift=args.pivot_lift)
                if not args.keep_stepless_turns:
                    n_pivot += int(seg["stepless_turn"].sum())
                else:
                    seg["stepless_turn"][:] = False
                ranges.append(dict(name=f"{src_name}{tag}", start_s=a + s / fps, end_s=a + e / fps,
                                   frames=e - s, z_shift=round(shift, 4)))
                parts.append(seg)
            g_str = f", glitch {glitch.sum() / fps:.1f}s" if glitch.any() else ""
            if args.ground_fix:
                g_str += f", sole pen {pen_b * 100:.1f}cm -> {pen_a * 1000:.1f}mm (lift<= {lift_m * 100:.1f}cm)"
            print(f"[mm_build_db] {src_name}{tag}: {c['joint_pos'].shape[0] / fps:.1f}s, "
                  f"kept {ok.mean() * 100:.0f}%, z shift {shift * 100:+.1f} cm{g_str}, stepless-turn {n_pivot / fps:.1f}s "
                  f"(mirror self-check err {err:.1e} m)")

    if not parts:
        raise SystemExit("no usable frames")
    if gstats:
        w = np.array([g["frames"] for g in gstats], dtype=float)
        pb = np.array([g["pen_before"] for g in gstats])
        fb = np.array([g["frac5_before"] for g in gstats])
        print(f"[mm_build_db] ground fix over {len(gstats)} ranges: worst sole penetration before "
              f"{pb.max() * 100:.1f} cm (frames < -5 mm: {np.average(fb, weights=w) * 100:.1f}%), after "
              f"{max(g['pen_after'] for g in gstats) * 1000:.2f} mm; mean base lift "
              f"{np.average([g['lift_mean'] for g in gstats], weights=w) * 1000:.1f} mm, max "
              f"{max(g['lift_max'] for g in gstats) * 100:.1f} cm; median stance sole height "
              f"{np.average([g['float_p50'] for g in gstats], weights=w) * 1000:.1f} mm")
    db = {k: np.concatenate([p[k] for p in parts], 0) for k in parts[0]}
    lens = np.array([p["joint_pos"].shape[0] for p in parts])
    range_stops = np.cumsum(lens)
    range_starts = range_stops - lens
    N = int(range_stops[-1])
    search_mask = np.zeros(N, dtype=bool)
    tail = int(round(0.3 * fps))
    n_static_end = 0
    for s, e in zip(range_starts, range_stops):
        stop = e - horizon - 1
        # Clamped future features are exact when the clip ends at rest (e.g. a 90 deg turn then stand),
        # so such ranges stay searchable almost to the end. This matters for short turn clips.
        rv = db["root_vel"][max(s, e - tail):e]
        if np.all(np.linalg.norm(rv[:, :2], axis=1) < 0.1) and np.all(np.abs(rv[:, 2]) < 0.2):
            stop = e - 10
            n_static_end += 1
        search_mask[s:max(s, stop)] = True
    n_before = int(search_mask.sum())
    search_mask &= ~db["stepless_turn"]
    print(f"[mm_build_db] {n_static_end} ranges end at rest (searchable to the end); "
          f"stepless turns removed from search: {(n_before - search_mask.sum()) / fps:.1f}s")
    if args.no_backward:
        drop = backward_search_filter(db["features"], ranges, range_starts, range_stops, args.no_backward,
                                      fps, traj_offsets, args.backward_vx)
        n_drop = int((search_mask & drop).sum())
        search_mask &= ~drop
        print(f"[mm_build_db] --no-backward {args.no_backward}: {n_drop / fps:.1f}s of backward walking removed "
              f"from search (still playable)")
    feats_norm, offset, scale = normalize_features(db["features"])

    out = dict(db)
    out["features_raw"] = db["features"]
    out["features"] = feats_norm
    out.update(features_offset=offset, features_scale=scale, range_starts=range_starts, range_stops=range_stops,
               search_mask=search_mask, fps=np.array([fps]), traj_offsets=np.array(traj_offsets),
               joint_names=np.array(JAKA_JOINT_NAMES), ranges_json=np.array(json.dumps(ranges)),
               feature_groups_json=np.array(json.dumps(FEATURE_GROUPS)))
    args.out.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(args.out, **{k: (v.astype(np.float32) if isinstance(v, np.ndarray) and v.dtype == np.float64
                                         else v) for k, v in out.items()})
    print(f"[mm_build_db] wrote {args.out}: {N} frames ({N / fps:.1f}s), {len(parts)} ranges, "
          f"{search_mask.sum() / fps:.1f}s searchable")
    print("[mm_build_db] command coverage of searchable frames (from +1 s trajectory):")
    print(coverage_report(out, fps, horizon))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
