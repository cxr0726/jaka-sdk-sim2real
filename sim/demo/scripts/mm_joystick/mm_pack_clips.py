#!/usr/bin/env python3
"""Pack many retargeted clips into one compact NPZ for motion matching.

Only what motion matching needs is kept, per frame:
  * joint_pos  (27)  JAKA wire order (resolved by ``joint_names`` when present)
  * root_pos   (3)   base_link world position [m]  (z = real height above the floor)
  * root_quat  (4)   base_link world orientation, **wxyz**
Feet/bodies are recomputed from the MJCF by ``mm_build_db.py`` (FK error ~1e-7 m), and
velocities are re-derived, so nothing else is needed. ~136 B/frame (float32) instead of
~2.3 kB/frame for a full 45-body NPZ.

Output arrays (``format = "mm_packed_v1"``):
  joint_pos (N,27) f32, root_pos (N,3) f32, root_quat (N,4) f32 wxyz,
  clip_names (C,) str, clip_lengths (C,) int64, joint_names (27,) str, fps (1,) f32,
  source_files (C,) str
Clip c occupies rows [sum(clip_lengths[:c]), sum(clip_lengths[:c+1])).

Example::

    python mm_pack_clips.py /data/pico_walk/*.npz --out pico_walk_packed.npz
    python mm_pack_clips.py --list pico_walk_packed.npz       # inspect
"""

from __future__ import annotations

import argparse
import glob
import sys
from pathlib import Path
from typing import List

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pub_motion_super_npz import JAKA_JOINT_NAMES, load_motion  # noqa: E402

PACKED_FORMAT = "mm_packed_v1"


def resample(x: np.ndarray, fps: float, target: float) -> np.ndarray:
    t_src = np.arange(x.shape[0]) / fps
    t_dst = np.arange(0.0, t_src[-1] + 1e-9, 1.0 / target)
    idx = np.clip(np.searchsorted(t_src, t_dst, side="right") - 1, 0, max(len(t_src) - 2, 0))
    frac = ((t_dst - t_src[idx]) * fps)[:, None]
    nxt = np.minimum(idx + 1, len(t_src) - 1)
    return (1 - frac) * x[idx] + frac * x[nxt]


def pack(files: List[Path], out: Path, layout: str, target_fps: float) -> None:
    qs, ps, rs, names, lens, srcs = [], [], [], [], [], []
    seen = {}
    for f in files:
        m = load_motion(f, layout)
        q, p, r = m.joint_pos, m.body_pos_w[:, 0], m.body_quat_w[:, 0]
        for t in range(1, r.shape[0]):  # continuous quaternion sign
            if np.dot(r[t], r[t - 1]) < 0:
                r[t] = -r[t]
        if abs(m.fps - target_fps) > 1e-6:
            q, p, r = resample(q, m.fps, target_fps), resample(p, m.fps, target_fps), resample(r, m.fps, target_fps)
            r = r / np.linalg.norm(r, axis=-1, keepdims=True)
        name = f.stem
        if name in seen:  # keep names unique
            seen[name] += 1
            name = f"{name}_{seen[name]}"
        else:
            seen[name] = 0
        qs.append(q), ps.append(p), rs.append(r), names.append(name), lens.append(q.shape[0]), srcs.append(str(f))
        print(f"  {name:40s} {m.layout:5s} {q.shape[0] / target_fps:6.1f}s  "
              f"z {p[:, 2].min():.2f}-{p[:, 2].max():.2f} m  path {np.linalg.norm(np.diff(p[:, :2], axis=0), axis=1).sum():.1f} m")
    out.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(
        out, format=np.array(PACKED_FORMAT),
        joint_pos=np.concatenate(qs).astype(np.float32), root_pos=np.concatenate(ps).astype(np.float32),
        root_quat=np.concatenate(rs).astype(np.float32), clip_names=np.array(names),
        clip_lengths=np.array(lens, dtype=np.int64), joint_names=np.array(JAKA_JOINT_NAMES),
        fps=np.array([target_fps], dtype=np.float32), source_files=np.array(srcs))
    total = sum(lens)
    print(f"[mm_pack_clips] wrote {out}: {len(names)} clips, {total} frames ({total / target_fps:.1f}s), "
          f"{out.stat().st_size / 1e6:.2f} MB")


def list_packed(path: Path) -> None:
    from mm_common import load_packed
    clips = load_packed(path)
    total = 0
    for name, c in clips:
        n = c["joint_pos"].shape[0]
        total += n
        print(f"  {name:40s} {n / c['fps']:6.1f}s  z {c['base_pos'][:, 2].min():.2f}-{c['base_pos'][:, 2].max():.2f}")
    print(f"{len(clips)} clips, {total / clips[0][1]['fps']:.1f}s total" if clips else "empty")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("inputs", nargs="+", help="NPZ files or glob patterns (or one packed file with --list)")
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--layout", choices=("auto", "isaac", "jaka"), default="auto",
                    help="Layout for unnamed NPZ files (see pub_motion_super_npz.py)")
    ap.add_argument("--fps", type=float, default=50.0, help="Resample everything to this rate")
    ap.add_argument("--list", action="store_true", help="Print the contents of a packed file")
    args = ap.parse_args(argv)

    if args.list:
        for p in args.inputs:
            list_packed(Path(p))
        return 0
    if args.out is None:
        ap.error("--out is required")
    files: List[Path] = []
    for pat in args.inputs:
        hits = sorted(glob.glob(pat)) or [pat]
        files += [Path(h) for h in hits]
    files = [f for f in files if f.resolve() != args.out.resolve()]
    print(f"[mm_pack_clips] packing {len(files)} files")
    pack(files, args.out, args.layout, args.fps)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
