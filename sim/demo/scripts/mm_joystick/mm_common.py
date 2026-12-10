#!/usr/bin/env python3
"""Shared helpers for joystick-driven motion matching on JAKA Khan mini.

Everything here is NumPy-only so the database builder and the online
publisher run in the existing ``teleop`` environment without extra deps.

Conventions
-----------
* World frame is Z-up, robot forward is +X of ``base_link``, left is +Y.
* Quaternions are ``wxyz`` (same as the SuperMimic ZMQ wire format).
* Joint vectors are always in the canonical JAKA wire order
  (``JAKA_JOINT_NAMES``), 27 DoF.
"""

from __future__ import annotations

import json
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

SCRIPTS_DIR = Path(__file__).resolve().parents[1]
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

# Re-use the canonical wire order + NPZ normalization of the existing publisher.
from pub_motion_super_npz import JAKA_JOINT_NAMES, load_motion  # noqa: E402

NUM_JOINTS = len(JAKA_JOINT_NAMES)
J = {name: i for i, name in enumerate(JAKA_JOINT_NAMES)}

LEFT_FOOT_BODY = "Left_ankle_roll_Link"
RIGHT_FOOT_BODY = "Right_ankle_roll_Link"

# Upper body = waist + arms + neck (indices 12..26 in wire order).
UPPER_BODY_SLICE = slice(12, 27)
UPPER_JOINT_NAMES = list(JAKA_JOINT_NAMES[12:27])
# Fixed upper-body poses (15 values, wire order 12..26). Left/right use the same numbers for a symmetric pose
# (the MJCF mirrors the right-arm axes). Select with --upper-pose; override single joints with --upper-joint.
UPPER_POSE_PRESETS = {
    # default: arms hanging beside the body, shoulder yaw / wrist roll at 0, elbows slightly bent (~23 deg)
    "natural": np.array([0.0,
                         0.0, -1.50, 0.0, 0.40, 0.0, 0.3,
                         0.0, -1.50, 0.0, 0.40, 0.0, 0.3,
                         0.0, 0.0]),
    # v5 pose: symmetrised median of LAFAN1 walk3_subject4 while walking (hands closer to the hips,
    # but shoulder yaw 0.87 rad)
    "lafan": np.array([0.0,
                       -0.032, -1.347, 0.867, 0.556, 0.152, 0.3,
                       -0.032, -1.347, 0.867, 0.556, 0.152, 0.3,
                       0.0, 0.0]),
    # policy default_angles (forearms pointing forward, elbows 90 deg)
    "default": np.array([0.0,
                         0.0, -1.57, 0.0, 1.57, 0.0, 0.3,
                         0.0, -1.57, 0.0, 1.57, 0.0, 0.3,
                         0.0, 0.0]),
}
NATURAL_UPPER_POSE = UPPER_POSE_PRESETS["natural"]
# Joint limits (Khan_mini_contact.xml), same order as UPPER_JOINT_NAMES.
_ARM_LIMITS = [[-1.5707, 1.5707], [-1.9189, 1.9189], [-1.5707, 1.5707], [-0.8726, 2.2689],
               [-1.5707, 1.5707], [0.0, 1.5707]]   # shoulder pitch/roll/yaw, elbow, wrist roll/yaw
UPPER_JOINT_LIMITS = np.array([[-2.0071, 3.5779]] + _ARM_LIMITS + _ARM_LIMITS
                              + [[-1.5707, 1.5707], [-0.6108, 0.6108]])


def _upper_joint_targets(name: str) -> List[int]:
    """Indices (into the 15 upper joints) addressed by ``name``: a full joint name
    (``Left_shoulder_yaw_joint``), or a short name without side prefix / ``_joint`` suffix
    (``shoulder_yaw`` -> both arms, ``waist_yaw``, ``Neck_pitch``). Case-insensitive."""
    key = name.strip().casefold()
    if key.endswith("_joint"):
        key = key[:-6]
    full = [n.casefold()[:-6] for n in UPPER_JOINT_NAMES]
    if key in full:
        return [full.index(key)]
    hits = [i for i, n in enumerate(full) if n.startswith(("left_", "right_")) and n.split("_", 1)[1] == key]
    if not hits:
        raise ValueError(f"unknown upper-body joint '{name}'; valid: "
                         + ", ".join(UPPER_JOINT_NAMES) + " (or short names like shoulder_yaw)")
    return hits


def parse_upper_pose(spec: Optional[str] = None, overrides: Sequence[str] = ()) -> np.ndarray:
    """Build the fixed 15-value upper-body pose.

    ``spec``: a preset name (``natural`` | ``lafan`` | ``default``), 15 comma-separated values (wire order
    12..26), or a ``.json`` / ``.yaml`` file holding either a 15-list or a ``{joint_name: value}`` mapping
    (names as accepted by ``overrides``; unspecified joints keep the ``natural`` preset).
    ``overrides``: ``NAME=VALUE`` strings applied last, e.g. ``shoulder_yaw=0`` (both arms) or
    ``Left_elbow_joint=0.5``. Values are clipped to the joint limits (with a warning).
    """
    pose = UPPER_POSE_PRESETS["natural"].copy()
    mapping: Dict[str, float] = {}
    if spec:
        s = str(spec).strip()
        if s.casefold() in UPPER_POSE_PRESETS:
            pose = UPPER_POSE_PRESETS[s.casefold()].copy()
        elif s.lower().endswith((".json", ".yaml", ".yml")):
            text = Path(s).read_text()
            if s.lower().endswith(".json"):
                data = json.loads(text)
            else:
                import yaml  # optional dependency, only needed for yaml files
                data = yaml.safe_load(text)
            if isinstance(data, dict) and "upper_pose" in data:
                data = data["upper_pose"]
            if isinstance(data, dict):
                mapping = {str(k): float(v) for k, v in data.items()}
            else:
                pose = np.asarray(data, dtype=np.float64).reshape(-1)
        else:
            pose = np.array([float(x) for x in s.replace(";", ",").split(",") if x.strip()])
        if pose.shape != (15,):
            raise ValueError(f"upper pose needs 15 values (wire order 12..26), got {pose.size}")
    for item in overrides or ():
        if "=" not in item:
            raise ValueError(f"--upper-joint expects NAME=VALUE, got '{item}'")
        k, v = item.split("=", 1)
        mapping[k] = float(v)
    for k, v in mapping.items():
        for i in _upper_joint_targets(k):
            pose[i] = v
    clipped = np.clip(pose, UPPER_JOINT_LIMITS[:, 0], UPPER_JOINT_LIMITS[:, 1])
    if np.any(clipped != pose):
        bad = [UPPER_JOINT_NAMES[i] for i in np.flatnonzero(clipped != pose)]
        print(f"[mm] upper pose clipped to joint limits: {', '.join(bad)}", file=sys.stderr)
    return clipped
LEG_SLICE = slice(0, 12)


def default_mjcf_path() -> Path:
    """Locate a Khan mini MJCF with the serial 27-DoF kinematic tree."""
    candidates = [
        SCRIPTS_DIR.parents[1] / "sdk" / "assets" / "khan_mini" / "Khan_mini_contact.xml",
        SCRIPTS_DIR.parents[3] / "sim2real-jaka" / "jaka_data" / "Khan_mini_simplified"
        / "Khan_mini_simplified_new_bigfeet.xml",
    ]
    for path in candidates:
        if path.exists():
            return path
    raise FileNotFoundError("Cannot find Khan mini MJCF; pass --mjcf explicitly. Tried: "
                            + ", ".join(str(p) for p in candidates))


# ----------------------------------------------------------------------------
# Mirroring
# ----------------------------------------------------------------------------
# In the Khan mini MJCF every right-side hinge axis is already the mirror image
# (axial vector) of the left one, e.g. hip roll (1,0,0) vs (-1,0,0), shoulder
# pitch (0,.985,.174) vs (0,.985,-.174).  Mirroring about the sagittal (XZ)
# plane therefore swaps L/R joint values *without* sign changes; only the
# central yaw joints (waist yaw, neck yaw) flip sign.  ``verify_mirror`` checks
# this numerically with FK.

def _build_mirror_tables() -> Tuple[np.ndarray, np.ndarray]:
    perm = np.arange(NUM_JOINTS)
    sign = np.ones(NUM_JOINTS)
    for i, name in enumerate(JAKA_JOINT_NAMES):
        if name.startswith("Left_"):
            perm[i] = J["Right_" + name[len("Left_"):]]
        elif name.startswith("Right_"):
            perm[i] = J["Left_" + name[len("Right_"):]]
    sign[J["waist_yaw_joint"]] = -1.0
    sign[J["Neck_yaw_joint"]] = -1.0
    return perm, sign


MIRROR_PERM, MIRROR_SIGN = _build_mirror_tables()


def mirror_joints(q: np.ndarray) -> np.ndarray:
    return q[..., MIRROR_PERM] * MIRROR_SIGN


def mirror_pos(p: np.ndarray) -> np.ndarray:
    out = np.array(p, dtype=np.float64, copy=True)
    out[..., 1] *= -1.0
    return out


def mirror_quat(q: np.ndarray) -> np.ndarray:
    """Reflect a rotation about the XZ plane: (w,x,y,z) -> (w,-x,y,-z)."""
    out = np.array(q, dtype=np.float64, copy=True)
    out[..., 1] *= -1.0
    out[..., 3] *= -1.0
    return out


# ----------------------------------------------------------------------------
# Quaternion / yaw helpers (wxyz, vectorized over leading dims)
# ----------------------------------------------------------------------------

def quat_normalize(q: np.ndarray) -> np.ndarray:
    return q / np.linalg.norm(q, axis=-1, keepdims=True)


def quat_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    aw, ax, ay, az = np.moveaxis(a, -1, 0)
    bw, bx, by, bz = np.moveaxis(b, -1, 0)
    return np.stack([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ], axis=-1)


def quat_conj(q: np.ndarray) -> np.ndarray:
    out = np.array(q, dtype=np.float64, copy=True)
    out[..., 1:] *= -1.0
    return out


def quat_rotate(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    qv = q[..., 1:]
    w = q[..., :1]
    t = 2.0 * np.cross(qv, v)
    return v + w * t + np.cross(qv, t)


def quat_to_matrix(q: np.ndarray) -> np.ndarray:
    w, x, y, z = np.moveaxis(q, -1, 0)
    return np.stack([
        np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], -1),
        np.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], -1),
        np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1),
    ], -2)


def quat_from_yaw(yaw: np.ndarray) -> np.ndarray:
    yaw = np.asarray(yaw, dtype=np.float64)
    h = 0.5 * yaw
    return np.stack([np.cos(h), np.zeros_like(h), np.zeros_like(h), np.sin(h)], axis=-1)


def quat_to_scaled_axis(q: np.ndarray) -> np.ndarray:
    """Log map (rotation vector) with shortest-arc handling."""
    q = np.where(q[..., :1] < 0.0, -q, q)
    v = q[..., 1:]
    s = np.linalg.norm(v, axis=-1, keepdims=True)
    angle = 2.0 * np.arctan2(s, q[..., :1])
    scale = np.where(s > 1e-9, angle / np.maximum(s, 1e-12), 2.0)
    return v * scale


def quat_from_scaled_axis(r: np.ndarray) -> np.ndarray:
    angle = np.linalg.norm(r, axis=-1, keepdims=True)
    half = 0.5 * angle
    k = np.where(angle > 1e-9, np.sin(half) / np.maximum(angle, 1e-12), 0.5)
    return np.concatenate([np.cos(half), r * k], axis=-1)


def heading_yaw(q: np.ndarray) -> np.ndarray:
    """Yaw of the body +X axis projected on the ground plane."""
    fwd = quat_rotate(q, np.broadcast_to(np.array([1.0, 0.0, 0.0]), q.shape[:-1] + (3,)))
    return np.arctan2(fwd[..., 1], fwd[..., 0])


def wrap_angle(a):
    return (np.asarray(a) + np.pi) % (2.0 * np.pi) - np.pi


def rot2(yaw) -> np.ndarray:
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s], [s, c]])


def rotate2(yaw, v: np.ndarray) -> np.ndarray:
    """Rotate 2D vector(s) by yaw (vectorized over yaw and v leading dims)."""
    c, s = np.cos(yaw), np.sin(yaw)
    return np.stack([c * v[..., 0] - s * v[..., 1], s * v[..., 0] + c * v[..., 1]], axis=-1)


# ----------------------------------------------------------------------------
# Smoothing
# ----------------------------------------------------------------------------

def savgol_coeffs(window: int, order: int) -> np.ndarray:
    if window % 2 == 0:
        window += 1
    half = window // 2
    x = np.arange(-half, half + 1, dtype=np.float64)
    A = np.vander(x, order + 1, increasing=True)
    return np.linalg.pinv(A)[0]


def savgol_filter(x: np.ndarray, window: int, order: int = 3) -> np.ndarray:
    """Savitzky-Golay smoothing along axis 0 with edge-replicated padding."""
    x = np.asarray(x, dtype=np.float64)
    if window % 2 == 0:
        window += 1
    if x.shape[0] < window:
        return x.copy()
    c = savgol_coeffs(window, order)
    half = window // 2
    pad = np.concatenate([np.repeat(x[:1], half, 0), x, np.repeat(x[-1:], half, 0)], 0)
    out = np.zeros_like(x)
    for k in range(window):
        out += c[k] * pad[k:k + x.shape[0]]
    return out


# ----------------------------------------------------------------------------
# Spring dampers (Holden, "Spring-It-On"; same maths as PHP / orangeduck MM)
# ----------------------------------------------------------------------------

def halflife_to_damping(halflife: float, eps: float = 1e-5) -> float:
    return (4.0 * 0.69314718056) / (halflife + eps)


def decay_spring(x: np.ndarray, v: np.ndarray, halflife: float, dt: float) -> Tuple[np.ndarray, np.ndarray]:
    """Critically damped decay of an offset (x, v) towards zero."""
    y = halflife_to_damping(halflife) / 2.0
    j1 = v + x * y
    e = math.exp(-y * dt)
    return e * (x + j1 * dt), e * (v - j1 * y * dt)


def spring_character_update(x, v, a, v_goal, halflife: float, dt: float):
    """Velocity spring integrated to position (simulation bone prediction)."""
    y = halflife_to_damping(halflife) / 2.0
    j0 = v - v_goal
    j1 = a + j0 * y
    e = math.exp(-y * dt)
    x_new = e * (((-j1) / (y * y)) + ((-j0 - j1 * dt) / y)) + (j1 / (y * y)) + j0 / y + v_goal * dt + x
    v_new = e * (j0 + j1 * dt) + v_goal
    a_new = e * (a - j1 * y * dt)
    return x_new, v_new, a_new


def spring_angle_update(x: float, v: float, x_goal: float, halflife: float, dt: float):
    """Critically damped spring on a scalar angle towards x_goal."""
    y = halflife_to_damping(halflife) / 2.0
    j0 = float(wrap_angle(x - x_goal))
    j1 = v + j0 * y
    e = math.exp(-y * dt)
    return x_goal + e * (j0 + j1 * dt), e * (v - j1 * y * dt)


# ----------------------------------------------------------------------------
# Minimal MJCF forward kinematics (serial hinge tree, NumPy, batched)
# ----------------------------------------------------------------------------

def _floats(text: Optional[str], default: Sequence[float]) -> np.ndarray:
    if text is None:
        return np.asarray(default, dtype=np.float64)
    return np.asarray([float(t) for t in text.split()], dtype=np.float64)


def _axis_angle_matrix(axis: np.ndarray, angle: np.ndarray) -> np.ndarray:
    axis = axis / np.linalg.norm(axis)
    x, y, z = axis
    if np.ndim(angle) == 1 and len(angle) == 1:  # single frame (online use): avoid the np.stack overhead
        c, s = math.cos(float(angle[0])), math.sin(float(angle[0]))
        C = 1.0 - c
        return np.array([[[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
                          [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
                          [z * x * C - y * s, z * y * C + x * s, c + z * z * C]]])
    c, s = np.cos(angle), np.sin(angle)
    C = 1.0 - c
    return np.stack([
        np.stack([c + x * x * C, x * y * C - z * s, x * z * C + y * s], -1),
        np.stack([y * x * C + z * s, c + y * y * C, y * z * C - x * s], -1),
        np.stack([z * x * C - y * s, z * y * C + x * s, c + z * z * C], -1),
    ], -2)


class KhanFK:
    """Forward kinematics for the bodies on the 27-DoF serial tree."""

    def __init__(self, mjcf_path: Path):
        root = ET.parse(str(mjcf_path)).getroot()
        world = root.find("worldbody")
        base = None
        for body in world.iter("body"):
            if body.get("name") == "base_link":
                base = body
                break
        if base is None:
            raise ValueError(f"{mjcf_path}: no base_link body")
        self.names: List[str] = []
        self.parent: List[int] = []
        self.offset_pos: List[np.ndarray] = []
        self.offset_rot: List[np.ndarray] = []
        self.joint_index: List[int] = []
        self.joint_axis: List[np.ndarray] = []

        def visit(elem, parent_idx):
            idx = len(self.names)
            self.names.append(elem.get("name"))
            self.parent.append(parent_idx)
            self.offset_pos.append(_floats(elem.get("pos"), (0, 0, 0)) if parent_idx >= 0 else np.zeros(3))
            q = _floats(elem.get("quat"), (1, 0, 0, 0)) if parent_idx >= 0 else np.array([1.0, 0, 0, 0])
            self.offset_rot.append(quat_to_matrix(q / np.linalg.norm(q)))
            jidx, axis = -1, np.array([0.0, 0.0, 1.0])
            for joint in elem.findall("joint"):
                name = joint.get("name")
                if name in J and joint.get("type", "hinge") == "hinge":
                    jidx = J[name]
                    axis = _floats(joint.get("axis"), (0, 0, 1))
            self.joint_index.append(jidx)
            self.joint_axis.append(axis)
            for child in elem.findall("body"):
                # Only follow the serial tree driven by wire joints (skip linkages).
                if self._subtree_has_wire_joint(child):
                    visit(child, idx)

        visit(base, -1)
        self.index = {n: i for i, n in enumerate(self.names)}
        missing = set(JAKA_JOINT_NAMES) - {JAKA_JOINT_NAMES[j] for j in self.joint_index if j >= 0}
        if missing:
            raise ValueError(f"MJCF misses wire joints: {sorted(missing)}")

    @staticmethod
    def _subtree_has_wire_joint(elem) -> bool:
        for joint in elem.iter("joint"):
            if joint.get("name") in J:
                return True
        return False

    def forward(self, base_pos: np.ndarray, base_quat: np.ndarray, q: np.ndarray,
                bodies: Optional[Sequence[str]] = None) -> Dict[str, np.ndarray]:
        """Return world positions {body: (T,3)} for the requested bodies."""
        return {name: p for name, (p, _) in self.forward_pose(base_pos, base_quat, q, bodies).items()}

    def forward_pose(self, base_pos: np.ndarray, base_quat: np.ndarray, q: np.ndarray,
                     bodies: Optional[Sequence[str]] = None) -> Dict[str, Tuple[np.ndarray, np.ndarray]]:
        """Return world {body: (positions (T,3), rotation matrices (T,3,3))} for the requested bodies."""
        base_pos = np.atleast_2d(base_pos)
        q = np.atleast_2d(q)
        wanted = self.names if bodies is None else bodies
        key = tuple(wanted)
        order = self._chain_cache.get(key) if hasattr(self, "_chain_cache") else None
        if order is None:
            # Only the ancestors of the requested bodies (parents always precede children in self.names).
            need = set()
            for name in wanted:
                i = self.index[name]
                while i >= 0 and i not in need:
                    need.add(i)
                    i = self.parent[i]
            order = sorted(need - {0})
            if not hasattr(self, "_chain_cache"):
                self._chain_cache = {}
            self._chain_cache[key] = order
        R = [None] * len(self.names)
        P = [None] * len(self.names)
        R[0] = quat_to_matrix(np.atleast_2d(base_quat))
        P[0] = base_pos
        for i in order:
            p = self.parent[i]
            Ri = R[p] @ self.offset_rot[i]
            P[i] = P[p] + R[p] @ self.offset_pos[i]
            if self.joint_index[i] >= 0:
                Ri = Ri @ _axis_angle_matrix(self.joint_axis[i], q[:, self.joint_index[i]])
            R[i] = Ri
        return {name: (P[self.index[name]], R[self.index[name]]) for name in wanted}


# ----------------------------------------------------------------------------
# Clip loading
# ----------------------------------------------------------------------------

def load_clip(path: Path, layout: str = "auto", start_s: float = 0.0, end_s: Optional[float] = None,
              target_fps: float = 50.0) -> Dict[str, np.ndarray]:
    """Load an NPZ (named Khan or legacy Isaac layout) in wire order, resampled to target_fps."""
    motion = load_motion(path, layout)
    q = motion.joint_pos
    pos = motion.body_pos_w[:, 0]
    quat = quat_normalize(motion.body_quat_w[:, 0])
    fps = motion.fps
    if abs(fps - target_fps) > 1e-6:
        t_src = np.arange(q.shape[0]) / fps
        t_dst = np.arange(0.0, t_src[-1] + 1e-9, 1.0 / target_fps)
        idx = np.clip(np.searchsorted(t_src, t_dst, side="right") - 1, 0, len(t_src) - 2)
        frac = ((t_dst - t_src[idx]) * fps)[:, None]
        q = (1 - frac) * q[idx] + frac * q[idx + 1]
        pos = (1 - frac) * pos[idx] + frac * pos[idx + 1]
        qa, qb = quat[idx], quat[idx + 1]
        qb = np.where(np.sum(qa * qb, -1, keepdims=True) < 0, -qb, qb)
        quat = quat_normalize((1 - frac) * qa + frac * qb)  # nlerp is fine at 50 Hz
        fps = target_fps
    a = int(round(start_s * fps))
    b = q.shape[0] if end_s is None else min(q.shape[0], int(round(end_s * fps)))
    # Make quaternion sign continuous.
    quat = quat[a:b].copy()
    for t in range(1, quat.shape[0]):
        if np.dot(quat[t], quat[t - 1]) < 0:
            quat[t] = -quat[t]
    return {"joint_pos": q[a:b].copy(), "base_pos": pos[a:b].copy(), "base_quat": quat, "fps": fps}


def is_packed_file(path: Path) -> bool:
    path = Path(path)
    if path.suffix in (".pkl", ".pickle"):
        return True
    if path.suffix != ".npz":
        return False
    with np.load(path, allow_pickle=False) as d:
        return "format" in d.files and str(d["format"]).startswith("mm_packed")


def _reorder_joints(q: np.ndarray, names) -> np.ndarray:
    if names is None:
        return q
    names = [str(n) for n in names]
    if names == list(JAKA_JOINT_NAMES):
        return q
    lut = {n.casefold(): i for i, n in enumerate(names)}
    missing = [n for n in JAKA_JOINT_NAMES if n.casefold() not in lut]
    if missing:
        raise ValueError(f"packed joint_names missing {missing}")
    return q[:, [lut[n.casefold()] for n in JAKA_JOINT_NAMES]]


def _finish_clip(q, pos, quat, fps: float, target_fps: float) -> Dict[str, np.ndarray]:
    q, pos = np.asarray(q, np.float64), np.asarray(pos, np.float64)
    quat = quat_normalize(np.asarray(quat, np.float64))
    if q.ndim != 2 or q.shape[1] != NUM_JOINTS or pos.shape != (q.shape[0], 3) or quat.shape != (q.shape[0], 4):
        raise ValueError(f"bad packed clip shapes: joint_pos {q.shape}, root_pos {pos.shape}, root_quat {quat.shape}")
    for t in range(1, quat.shape[0]):
        if np.dot(quat[t], quat[t - 1]) < 0:
            quat[t] = -quat[t]
    if abs(fps - target_fps) > 1e-6:
        t_src = np.arange(q.shape[0]) / fps
        t_dst = np.arange(0.0, t_src[-1] + 1e-9, 1.0 / target_fps)
        idx = np.clip(np.searchsorted(t_src, t_dst, side="right") - 1, 0, len(t_src) - 2)
        frac = ((t_dst - t_src[idx]) * fps)[:, None]
        q = (1 - frac) * q[idx] + frac * q[idx + 1]
        pos = (1 - frac) * pos[idx] + frac * pos[idx + 1]
        quat = quat_normalize((1 - frac) * quat[idx] + frac * quat[idx + 1])
    return {"joint_pos": q, "base_pos": pos, "base_quat": quat, "fps": target_fps}


def load_packed(path: Path, target_fps: float = 50.0, pattern: Optional[str] = None
                ) -> List[Tuple[str, Dict[str, np.ndarray]]]:
    """Load a packed multi-clip file -> [(clip_name, clip_dict), ...] in wire order.

    Accepted inputs:
      * NPZ written by ``mm_pack_clips.py`` (format ``mm_packed_v1``): concatenated
        ``joint_pos (N,27)``, ``root_pos (N,3)``, ``root_quat (N,4) wxyz`` plus
        ``clip_names``/``clip_lengths``/``fps`` and optional ``joint_names``.
      * Pickle with the same keys, or a dict ``{clip_name: {"joint_pos", "root_pos",
        "root_quat"[, "fps"][, "joint_names"]}}`` (only load pickles you trust).
    ``pattern`` is an fnmatch filter on clip names (e.g. ``"*side*"``).
    """
    import fnmatch
    path = Path(path)
    if path.suffix in (".pkl", ".pickle"):
        import pickle
        with open(path, "rb") as fh:
            data = pickle.load(fh)
    else:
        with np.load(path, allow_pickle=False) as d:
            data = {k: d[k] for k in d.files}
    clips: List[Tuple[str, Dict[str, np.ndarray]]] = []
    if "clip_lengths" in data:
        fps = float(np.asarray(data.get("fps", 50.0)).reshape(-1)[0])
        names = [str(n) for n in data["clip_names"]]
        q_all = _reorder_joints(np.asarray(data["joint_pos"]), data.get("joint_names"))
        stops = np.cumsum(np.asarray(data["clip_lengths"], dtype=np.int64))
        if stops[-1] != q_all.shape[0]:
            raise ValueError("clip_lengths do not sum to the number of frames")
        for name, s, e in zip(names, stops - np.asarray(data["clip_lengths"]), stops):
            if pattern and not fnmatch.fnmatch(name, pattern):
                continue
            clips.append((name, _finish_clip(q_all[s:e], data["root_pos"][s:e], data["root_quat"][s:e],
                                             fps, target_fps)))
    else:
        for name, c in data.items():
            if pattern and not fnmatch.fnmatch(str(name), pattern):
                continue
            fps = float(np.asarray(c.get("fps", 50.0)).reshape(-1)[0])
            q = _reorder_joints(np.asarray(c["joint_pos"]), c.get("joint_names"))
            clips.append((str(name), _finish_clip(q, c["root_pos"], c["root_quat"], fps, target_fps)))
    return clips


def verify_mirror(fk: KhanFK, clip: Dict[str, np.ndarray], n: int = 200) -> float:
    """Max foot position error between FK(mirrored clip) and reflected FK(clip)."""
    sl = slice(0, min(n, clip["joint_pos"].shape[0]))
    orig = fk.forward(clip["base_pos"][sl], clip["base_quat"][sl], clip["joint_pos"][sl],
                      [LEFT_FOOT_BODY, RIGHT_FOOT_BODY])
    mir = fk.forward(mirror_pos(clip["base_pos"][sl]), mirror_quat(clip["base_quat"][sl]),
                     mirror_joints(clip["joint_pos"][sl]), [LEFT_FOOT_BODY, RIGHT_FOOT_BODY])
    e1 = np.abs(mir[LEFT_FOOT_BODY] - mirror_pos(orig[RIGHT_FOOT_BODY])).max()
    e2 = np.abs(mir[RIGHT_FOOT_BODY] - mirror_pos(orig[LEFT_FOOT_BODY])).max()
    return float(max(e1, e2))


# ----------------------------------------------------------------------------
# Stepping metrics
# ----------------------------------------------------------------------------

FLOOR_HEIGHT = 0.049  # ankle-roll body origin above ground with a flat foot (default pose)


def foot_lift_events(foot_z: np.ndarray, floor: Optional[float] = None, lift: float = 0.02,
                     hysteresis: float = 0.008) -> np.ndarray:
    """Boolean (T,) rising edges of 'foot lifted' (z above floor + lift, with hysteresis).

    ``floor`` defaults to the 5th percentile of the foot height (robust to a constant offset)."""
    z = np.asarray(foot_z, dtype=np.float64)
    floor = float(np.percentile(z, 5)) if floor is None else floor
    up, state = np.zeros(len(z), dtype=bool), False
    for t, v in enumerate(z):
        if not state and v > floor + lift:
            state, up[t] = True, True
        elif state and v < floor + lift - hysteresis:
            state = False
    return up


# ----------------------------------------------------------------------------
# Ground penetration
# ----------------------------------------------------------------------------

# Corners of the flat sole in the ankle-roll body frame (both feet; from the Left/Right_ankle_roll_Link
# collision mesh of Khan_mini_contact.xml: sole plane z = -0.048, x -0.074..0.124, y +-0.0465).
# The sole is flat, so its lowest point is always one of these corners.
SOLE_CORNERS = np.array([[-0.074, -0.0465, -0.048], [-0.074, 0.0465, -0.048],
                         [0.124, -0.0465, -0.048], [0.124, 0.0465, -0.048]])


def sole_min_z(fk: "KhanFK", base_pos: np.ndarray, base_quat: np.ndarray, q: np.ndarray) -> np.ndarray:
    """(T,) lowest sole-corner height over both feet (0 = touching a floor at z = 0)."""
    feet = fk.forward_pose(np.atleast_2d(base_pos), np.atleast_2d(base_quat), np.atleast_2d(q),
                           [LEFT_FOOT_BODY, RIGHT_FOOT_BODY])
    zmin = None
    for p, R in feet.values():
        z = p[:, None, 2] + np.einsum("tj,cj->tc", R[:, 2, :], SOLE_CORNERS)  # (T, 4)
        zmin = z.min(1) if zmin is None else np.minimum(zmin, z.min(1))
    return zmin


def penetration_lift(zmin: np.ndarray, fps: float, tol: float = 0.0, window_s: float = 0.12) -> np.ndarray:
    """Smooth, non-negative base-height offset (T,) with ``zmin + lift >= -tol`` on every frame.

    A running max over +-window_s followed by a moving average over +-window_s/2 never drops below the
    per-frame deficit (each averaged sample is a max over a window that contains the frame) and has no
    step discontinuities, so the tracker does not see height jitter."""
    deficit = np.maximum(0.0, -np.asarray(zmin, dtype=np.float64) - tol)
    if not deficit.any():
        return deficit
    w = max(1, int(round(window_s * fps)))
    h = max(1, w // 2)
    T = len(deficit)
    pad = np.pad(deficit, w, mode="edge")
    run_max = np.max(np.stack([pad[i:i + T] for i in range(2 * w + 1)]), axis=0)
    pad = np.pad(run_max, h, mode="edge")
    return np.convolve(pad, np.ones(2 * h + 1) / (2 * h + 1), mode="valid")


# Ankle joints in wire order and their limits (ankle pitch axis is -y, roll axis +x; both share one origin,
# so changing them rotates the sole about the ankle without moving the leg).
_ANKLE_PITCH = {LEFT_FOOT_BODY: J["Left_ankle_pitch_joint"], RIGHT_FOOT_BODY: J["Right_ankle_pitch_joint"]}
_ANKLE_ROLL = {LEFT_FOOT_BODY: J["Left_ankle_roll_joint"], RIGHT_FOOT_BODY: J["Right_ankle_roll_joint"]}
_KNEE_BODY = {LEFT_FOOT_BODY: "Left_knee_Link", RIGHT_FOOT_BODY: "Right_knee_Link"}
_ANKLE_PITCH_BODY = {LEFT_FOOT_BODY: "Left_ankle_pitch_Link", RIGHT_FOOT_BODY: "Right_ankle_pitch_Link"}
ANKLE_PITCH_RANGE = (-0.5236, 0.6108)
ANKLE_ROLL_RANGE = (-0.349, 0.349)


def _smoothstep(x: np.ndarray) -> np.ndarray:
    x = np.clip(x, 0.0, 1.0)
    return x * x * (3.0 - 2.0 * x)


def flatten_stance_feet(fk: "KhanFK", base_pos: np.ndarray, base_quat: np.ndarray, q: np.ndarray,
                        full_below: float = 0.012, free_above: float = 0.035, fps: float = 50.0,
                        slow: float = 0.15, fast: float = 0.40, smooth_half: int = 3) -> Tuple[np.ndarray, np.ndarray]:
    """Rotate each foot towards a flat sole (ankle pitch/roll only) when its ankle is near the floor.

    Retargeted Pico clips often keep the stance foot toe-down by 5-15 deg, which pushes the toe 1-3 cm
    into the ground although the ankle height is right. With the ankle origin less than ``full_below``
    above the flat-foot height the sole is made fully parallel to the floor; the correction fades out
    (smoothstep) until ``free_above``. The weight is also faded out with the horizontal foot speed
    (``slow`` .. ``fast`` m/s), so only true stance feet are flattened and swing, heel-strike and toe-off keep
    their original foot angle.
    Returns (new joint_pos, per-foot weight (T, 2))."""
    q = np.array(q, dtype=np.float64, copy=True)
    weights = []
    bodies = [_KNEE_BODY[b] for b in (LEFT_FOOT_BODY, RIGHT_FOOT_BODY)] + [LEFT_FOOT_BODY, RIGHT_FOOT_BODY]
    pose = fk.forward_pose(base_pos, base_quat, q, bodies)
    for foot in (LEFT_FOOT_BODY, RIGHT_FOOT_BODY):
        p_foot, _ = pose[foot]
        R_knee = pose[_KNEE_BODY[foot]][1] @ fk.offset_rot[fk.index[_ANKLE_PITCH_BODY[foot]]]
        u = np.einsum("tji,j->ti", R_knee, np.array([0.0, 0.0, 1.0]))  # world up in the ankle-pitch parent frame
        # foot_z = Ry(-pitch) Rx(roll) e_z = (-cos r sin p, -sin r, cos r cos p) == u
        roll_flat = -np.arcsin(np.clip(u[:, 1], -1.0, 1.0))
        pitch_flat = np.arctan2(-u[:, 0], u[:, 2])
        w = 1.0 - _smoothstep((p_foot[:, 2] - FLOOR_HEIGHT - full_below) / max(free_above - full_below, 1e-6))
        if len(p_foot) > 2:
            speed = np.linalg.norm(np.gradient(p_foot[:, :2], 1.0 / fps, axis=0), axis=-1)
            speed = np.convolve(np.pad(speed, 2, mode="edge"), np.ones(5) / 5, mode="valid")
            w = w * (1.0 - _smoothstep((speed - slow) / max(fast - slow, 1e-6)))
        ip, ir = _ANKLE_PITCH[foot], _ANKLE_ROLL[foot]
        # Low-pass the correction (two passes of a ~0.1 s box = triangular kernel) so the gate never makes the
        # ankle snap; stance plateaus stay flat, the residual is caught by the base lift.
        for j, target in ((ip, pitch_flat), (ir, roll_flat)):
            delta = w * (target - q[:, j])
            if len(delta) > 2 * smooth_half + 1:
                k = np.ones(2 * smooth_half + 1) / (2 * smooth_half + 1)
                for _ in range(2):
                    delta = np.convolve(np.pad(delta, smooth_half, mode="edge"), k, mode="valid")
            q[:, j] = q[:, j] + delta
        q[:, ip] = np.clip(q[:, ip], *ANKLE_PITCH_RANGE)
        q[:, ir] = np.clip(q[:, ir], *ANKLE_ROLL_RANGE)
        weights.append(w)
    return q, np.stack(weights, -1)


def ground_fix(fk: "KhanFK", base_pos: np.ndarray, base_quat: np.ndarray, q: np.ndarray, fps: float,
               flatten: bool = True, tol: float = 0.0, level_pct: float = 25.0) -> Tuple[np.ndarray, np.ndarray, Dict[str, float]]:
    """Stance-foot flattening + re-levelling + smooth per-frame base lift so no sole corner is below z=0.

    Returns (base_pos, joint_pos, stats) with stats in metres."""
    bp = np.array(base_pos, dtype=np.float64, copy=True)
    zmin0 = sole_min_z(fk, bp, base_quat, q)
    if flatten:
        q, _ = flatten_stance_feet(fk, bp, base_quat, q, fps=fps)
    zmin = sole_min_z(fk, bp, base_quat, q)
    # Re-level: the lowest sole corner of a typical stance frame (``level_pct`` percentile) touches the floor;
    # removes the remaining per-clip float/sink offset. Frames still below the floor are lifted next.
    level = -float(np.percentile(zmin, level_pct))
    bp[:, 2] += level
    zmin = zmin + level
    lift = penetration_lift(zmin, fps, tol=tol)
    bp[:, 2] += lift
    zmin_f = sole_min_z(fk, bp, base_quat, q)
    stats = dict(pen_before=float(max(0.0, -zmin0.min())), frac5_before=float((zmin0 < -0.005).mean()),
                 level=level, lift_max=float(lift.max()), lift_mean=float(lift.mean()),
                 pen_after=float(max(0.0, -zmin_f.min())), float_p50=float(np.percentile(zmin_f, 50)))
    return bp, q, stats
