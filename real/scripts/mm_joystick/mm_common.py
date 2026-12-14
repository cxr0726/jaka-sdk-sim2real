"""Onboard Khan MM kinematics and trajectory math, in JAKA wire order.

This runtime uses the local XML for forward kinematics. The offline database
builder and clip conversion tools stay under sim/demo/scripts/mm_joystick.
"""

from __future__ import annotations

import json
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np


# Same 27-column order as the database, SuperMimic policy and ZMQ reference.
JAKA_JOINT_NAMES = (
    "Left_hip_pitch_joint", "Left_hip_roll_joint", "Left_hip_yaw_joint", "Left_knee_joint",
    "Left_ankle_pitch_joint", "Left_ankle_roll_joint",
    "Right_hip_pitch_joint", "Right_hip_roll_joint", "Right_hip_yaw_joint", "Right_knee_joint",
    "Right_ankle_pitch_joint", "Right_ankle_roll_joint", "waist_yaw_joint",
    "Left_shoulder_pitch_joint", "Left_shoulder_roll_joint", "Left_shoulder_yaw_joint",
    "Left_elbow_joint", "Left_wrist_roll_joint", "Left_wrist_yaw_joint",
    "Right_shoulder_pitch_joint", "Right_shoulder_roll_joint", "Right_shoulder_yaw_joint",
    "Right_elbow_joint", "Right_wrist_roll_joint", "Right_wrist_yaw_joint",
    "Neck_yaw_joint", "Neck_pitch_joint",
)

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


def default_mjcf_path() -> Path:
    return Path(__file__).resolve().with_name("Khan_mini_contact.xml")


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


def wrap_angle(a):
    return (np.asarray(a) + np.pi) % (2.0 * np.pi) - np.pi


def rotate2(yaw, v: np.ndarray) -> np.ndarray:
    """Rotate 2D vector(s) by yaw (vectorized over yaw and v leading dims)."""
    c, s = np.cos(yaw), np.sin(yaw)
    return np.stack([c * v[..., 0] - s * v[..., 1], s * v[..., 0] + c * v[..., 1]], axis=-1)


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
