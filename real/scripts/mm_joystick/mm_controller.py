#!/usr/bin/env python3
"""Online motion matching controller: velocity command -> whole-body reference.

The controller follows the classic Clavet/Holden motion matching loop used by
PHP (Amazon FAR, 2026) and orangeduck/Motion-Matching:

1. Discrete joystick command (vx, vy, wz) -> desired velocity / heading.
2. Critically damped springs predict the future root trajectory
   (+1/3, +2/3, +1 s) from the current character root.
3. Query = [current pose features of the playing frame, predicted trajectory].
4. Every ``search_interval`` (or on command change / end of range) a brute-force
   nearest-neighbour search over the normalized database picks the best frame.
5. Transitions are hidden with inertialization (offset decay, halflife 0.1 s)
   on joints, base_link-relative pose and root-motion velocity.
6. Root motion is integrated from the database (animation-driven), so the
   reference stays physically consistent with the legs (no foot skating
   beyond what blending introduces).

The output is exactly what the SuperMimic ZMQ receiver needs: 27 joint angles
(wire order) plus the base_link world pose.
"""

from __future__ import annotations

import json
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, Optional, Sequence, Tuple

import numpy as np

from mm_common import (NATURAL_UPPER_POSE, NUM_JOINTS, UPPER_BODY_SLICE, KhanFK, default_mjcf_path, sole_min_z, decay_spring, quat_from_scaled_axis, quat_from_yaw,
                       quat_mul, quat_normalize, quat_rotate, quat_to_scaled_axis, rotate2,
                       spring_angle_update, spring_character_update, wrap_angle)

# Policy default pose q0 (sim2real/config/robots/jaka.py default_qpos[7:]).
JAKA_DEFAULT_JOINTS = np.array(
    [0.0] * 12 + [0.0]
    + [0.0, -1.57, 0.0, 1.57, 0.0, 0.3]
    + [0.0, -1.57, 0.0, 1.57, 0.0, 0.3]
    + [0.0, 0.0])


@dataclass
class MMConfig:
    search_interval: float = 0.10       # s, PHP/orangeduck default
    inertialize_halflife: float = 0.10  # s
    vel_halflife: float = 0.27          # s, trajectory spring (velocity)
    rot_halflife: float = 0.27          # s, trajectory spring (heading)
    transition_cost: float = 0.3        # extra cost a jump must beat (normalized units; avoids 0.1s clip hopping)
    ignore_surrounding: int = 20        # frames; don't jump within the current clip neighbourhood
    ignore_backward: int = 50           # frames; don't jump back into the last second of the same clip (no loops)
    recent_exclude_s: float = 3.0       # s; never jump to (±exclude_pad of) a frame played within this window
    exclude_pad: int = 10               # frames
    max_heading_lead: float = 0.8       # rad; desired heading may lead the character by this much
    stop_mode: str = "hold"             # "hold": freeze the pose once settled with zero command
    settle_foot_speed: float = 0.15     # m/s
    startup_blend_s: float = 2.0        # blend from q0 into the MM output after start
    upper_body: str = "natural"         # "natural": fixed pose `upper_pose` (default arms down) |
                                        # "stand": db stand frame | "mm": play the clips' upper body
    upper_pose: Optional[np.ndarray] = None  # 15 values (wire 12..26) for "natural"; None -> NATURAL_UPPER_POSE
    ground_guard: bool = True           # lift the output base so no sole corner is below the floor
    ground_release_halflife: float = 0.15  # s; the guard lift attacks instantly and decays with this halflife


@dataclass
class _Inertializer:
    q_x: np.ndarray = field(default_factory=lambda: np.zeros(NUM_JOINTS))
    q_v: np.ndarray = field(default_factory=lambda: np.zeros(NUM_JOINTS))
    p_x: np.ndarray = field(default_factory=lambda: np.zeros(3))
    p_v: np.ndarray = field(default_factory=lambda: np.zeros(3))
    r_x: np.ndarray = field(default_factory=lambda: np.zeros(3))   # rotation offset as rotation vector
    r_v: np.ndarray = field(default_factory=lambda: np.zeros(3))
    root_x: np.ndarray = field(default_factory=lambda: np.zeros(3))  # (vx, vy, wz) offset
    root_v: np.ndarray = field(default_factory=lambda: np.zeros(3))


class MotionDatabase:
    def __init__(self, path: Path):
        d = np.load(path, allow_pickle=False)
        f64 = lambda k: np.asarray(d[k], dtype=np.float64)  # noqa: E731
        self.fps = float(np.asarray(d["fps"]).reshape(-1)[0])
        self.joint_pos = f64("joint_pos")
        self.joint_vel = f64("joint_vel")
        self.base_lpos = f64("base_lpos")
        self.base_lpos_vel = f64("base_lpos_vel")
        self.base_lquat = quat_normalize(f64("base_lquat"))
        self.base_lang_vel = f64("base_lang_vel")
        self.root_vel = f64("root_vel")
        self.root_acc = f64("root_acc")
        self.features = f64("features")
        self.features_raw = f64("features_raw")
        self.offset = f64("features_offset")
        self.scale = f64("features_scale")
        self.contact = np.asarray(d["contact"], dtype=bool)
        self.range_starts = np.asarray(d["range_starts"], dtype=np.int64)
        self.range_stops = np.asarray(d["range_stops"], dtype=np.int64)
        self.search_mask = np.asarray(d["search_mask"], dtype=bool)
        self.traj_offsets = [int(x) for x in np.asarray(d["traj_offsets"]).reshape(-1)]
        self.ranges = json.loads(str(d["ranges_json"]))
        self.range_of = np.zeros(self.joint_pos.shape[0], dtype=np.int64)
        for i, (s, e) in enumerate(zip(self.range_starts, self.range_stops)):
            self.range_of[s:e] = i
        # Fast search: |f - q|^2 = |f|^2 - 2 f.q + |q|^2 over the searchable rows only (float32 matvec).
        self.search_idx = np.flatnonzero(self.search_mask)
        self.search_feat = np.ascontiguousarray(self.features[self.search_idx], dtype=np.float32)
        self.search_sq = np.einsum("ij,ij->i", self.search_feat, self.search_feat)

    def nearest(self, query: np.ndarray, exclude: Optional[np.ndarray] = None) -> Tuple[int, float]:
        """Best searchable frame; ``exclude`` = database frame indices that must not be returned."""
        q = np.asarray(query, dtype=np.float32)
        d = self.search_sq - 2.0 * (self.search_feat @ q)
        if exclude is not None and len(exclude):
            pos = np.minimum(np.searchsorted(self.search_idx, exclude), len(self.search_idx) - 1)
            d[pos[self.search_idx[pos] == exclude]] = np.inf
        j = int(np.argmin(d))
        return int(self.search_idx[j]), float(d[j] + q @ q)

    def __len__(self) -> int:
        return self.joint_pos.shape[0]

    def find_stand_frame(self) -> int:
        """Most static, feet-parallel frame: start pose and optional upper-body pose."""
        f = self.features_raw
        speed = (np.linalg.norm(f[:, 6:9], axis=1) + np.linalg.norm(f[:, 9:12], axis=1)
                 + np.linalg.norm(f[:, 12:15], axis=1))
        traj = np.linalg.norm(f[:, 15:21], axis=1) + np.linalg.norm(f[:, 21:27] - np.tile([1.0, 0.0], 3), axis=1)
        stance = np.abs(f[:, 0] - f[:, 3]) + np.abs(np.abs(f[:, 1] - f[:, 4]) - 0.25)
        cost = speed + traj + 2.0 * stance + 100.0 * (~self.search_mask) + 100.0 * (~self.contact.all(1))
        return int(np.argmin(cost))


class MotionMatchingController:
    def __init__(self, db: MotionDatabase, config: Optional[MMConfig] = None,
                 init_joints: Optional[np.ndarray] = None, init_yaw: float = 0.0):
        self.db = db
        self.cfg = config or MMConfig()
        self.dt = 1.0 / db.fps
        self.stand_idx = db.find_stand_frame()
        self.frame = self.stand_idx
        self.inert = _Inertializer()
        # Character root ("simulation bone") in world.
        self.root_pos = np.zeros(2)
        self.root_yaw = float(init_yaw)
        # Trajectory spring state (velocity/acceleration are kept, positions synced to the character).
        self.sim_vel = np.zeros(2)
        self.sim_acc = np.zeros(2)
        self.sim_angvel = 0.0
        self.desired_yaw = float(init_yaw)
        self.cmd = np.zeros(3)
        self.search_timer = 0.0
        self.stopped = True
        self.time = 0.0
        self.init_joints = JAKA_DEFAULT_JOINTS.copy() if init_joints is None else np.asarray(init_joints, float)
        self.n_transitions = 0
        self.last_cost = 0.0
        self.traj_world = np.zeros((len(db.traj_offsets), 2))
        self.upper_override: Optional[np.ndarray] = None
        self.upper_override_weight = 0.0
        self._recent = deque(maxlen=max(1, int(round(self.cfg.recent_exclude_s * db.fps))))
        # Inertialization blends two clean poses linearly in joint space, which can push a sole corner a few mm
        # into the floor right after a transition; the guard removes that on the output (FK of the two feet).
        self._fk = KhanFK(default_mjcf_path()) if self.cfg.ground_guard else None
        self.guard_lift = 0.0

    # ------------------------------------------------------------------ helpers
    def _raw(self, i: int) -> Dict[str, np.ndarray]:
        db = self.db
        return dict(q=db.joint_pos[i], qv=db.joint_vel[i], p=db.base_lpos[i], pv=db.base_lpos_vel[i],
                    r=db.base_lquat[i], rv=db.base_lang_vel[i], root=db.root_vel[i], roota=db.root_acc[i])

    def _transition(self, src: int, dst: int) -> None:
        a, b, s = self._raw(src), self._raw(dst), self.inert
        s.q_x = (a["q"] + s.q_x) - b["q"]
        s.q_v = (a["qv"] + s.q_v) - b["qv"]
        s.p_x = (a["p"] + s.p_x) - b["p"]
        s.p_v = (a["pv"] + s.p_v) - b["pv"]
        off_q = quat_from_scaled_axis(s.r_x)
        s.r_x = quat_to_scaled_axis(quat_mul(quat_mul(off_q, a["r"]), _quat_inv(b["r"])))
        s.r_v = (a["rv"] + s.r_v) - b["rv"]
        s.root_x = (a["root"] + s.root_x) - b["root"]
        s.root_v = (a["roota"] + s.root_v) - b["roota"]
        self.n_transitions += 1

    def _predict_trajectory(self, v_local: np.ndarray, wz: float) -> Tuple[np.ndarray, np.ndarray]:
        cfg, dt = self.cfg, self.dt
        offsets = self.db.traj_offsets
        horizon = offsets[-1]
        sub = 5  # frames per prediction sub-step
        pos, vel, acc = self.root_pos.copy(), self.sim_vel.copy(), self.sim_acc.copy()
        out_pos = np.zeros((len(offsets), 2))
        out_yaw = np.zeros(len(offsets))
        k = 0
        for n in range(sub, horizon + sub, sub):
            t = n * dt
            goal_yaw = self.desired_yaw + wz * t
            yaw_t, _ = spring_angle_update(self.root_yaw, self.sim_angvel, goal_yaw, cfg.rot_halflife, t)
            v_goal = rotate2(yaw_t, v_local)
            pos, vel, acc = spring_character_update(pos, vel, acc, v_goal, cfg.vel_halflife, sub * dt)
            while k < len(offsets) and offsets[k] <= n:
                out_pos[k] = pos
                out_yaw[k] = yaw_t
                k += 1
        return out_pos, out_yaw

    def _query(self, traj_pos: np.ndarray, traj_yaw: np.ndarray) -> np.ndarray:
        db = self.db
        q = db.features[self.frame].copy()
        local = rotate2(-self.root_yaw, traj_pos - self.root_pos)
        dyaw = traj_yaw - self.root_yaw
        raw = np.concatenate([local.reshape(-1), np.stack([np.cos(dyaw), np.sin(dyaw)], -1).reshape(-1)])
        q[15:27] = (raw - db.offset[15:27]) / db.scale[15:27]
        return q

    def _settled(self) -> bool:
        f = self.db.features_raw[self.frame]
        fast = max(np.linalg.norm(f[6:9]), np.linalg.norm(f[9:12]), np.linalg.norm(f[12:15]))
        return bool(fast < self.cfg.settle_foot_speed and self.db.contact[self.frame].all()
                    and np.abs(self.inert.q_x).max() < 0.05)

    def set_upper_body(self, q_upper: Optional[np.ndarray], weight: float = 1.0) -> None:
        """Optional external waist/arm/neck targets (15 values, wire order 12..26)."""
        self.upper_override = None if q_upper is None else np.asarray(q_upper, dtype=np.float64)
        self.upper_override_weight = float(np.clip(weight, 0.0, 1.0))

    def _exclusion(self) -> Optional[np.ndarray]:
        """Frames played recently (padded) -> forbidden jump targets (breaks short MM loops)."""
        if self.cfg.recent_exclude_s <= 0 or not self._recent:
            return None
        r = np.unique(np.fromiter(self._recent, dtype=np.int64))
        pad = np.arange(-self.cfg.exclude_pad, self.cfg.exclude_pad + 1, dtype=np.int64)
        return np.unique((r[:, None] + pad[None, :]).reshape(-1))

    # --------------------------------------------------------------------- step
    def step(self, cmd: Sequence[float]) -> Dict[str, np.ndarray]:
        cfg, db, dt = self.cfg, self.db, self.dt
        cmd = np.asarray(cmd, dtype=np.float64)
        changed = bool(np.any(np.abs(cmd - self.cmd) > 1e-6))
        self.cmd = cmd.copy()
        v_local, wz = cmd[:2], float(cmd[2])
        moving_cmd = bool(np.any(np.abs(cmd) > 1e-6))

        # 1) desired heading (integrated yaw rate, bounded lead over the character)
        self.desired_yaw += wz * dt
        lead = float(wrap_angle(self.desired_yaw - self.root_yaw))
        self.desired_yaw = self.root_yaw + float(np.clip(lead, -cfg.max_heading_lead, cfg.max_heading_lead))

        # 2) trajectory prediction + query
        traj_pos, traj_yaw = self._predict_trajectory(v_local, wz)
        self.traj_world = traj_pos
        query = self._query(traj_pos, traj_yaw)

        # 3) stop latch
        if moving_cmd and self.stopped:
            self.stopped = False
            changed = True
        elif not moving_cmd and not self.stopped and cfg.stop_mode == "hold" and self._settled():
            self.stopped = True

        # 4) search / advance
        if not self.stopped:
            nxt = self.frame + 1
            end_of_range = nxt >= db.range_stops[db.range_of[self.frame]]
            self.search_timer -= dt
            if changed or end_of_range or self.search_timer <= 0.0:
                self.search_timer = cfg.search_interval
                best, best_cost = db.nearest(query, self._exclusion())
                cur_cost = np.inf if end_of_range else float(np.sum((db.features[nxt] - query) ** 2))
                same_clip = (not end_of_range) and db.range_of[best] == db.range_of[nxt] \
                    and nxt - cfg.ignore_backward <= best < nxt + cfg.ignore_surrounding
                self.last_cost = best_cost
                if not same_clip and best_cost + cfg.transition_cost < cur_cost:
                    self._transition(nxt if not end_of_range else self.frame, best)
                    nxt = best
            self.frame = nxt
            self._recent.append(nxt)
        else:
            self._recent.clear()

        # 5) inertialization update
        s = self.inert
        s.q_x, s.q_v = decay_spring(s.q_x, s.q_v, cfg.inertialize_halflife, dt)
        s.p_x, s.p_v = decay_spring(s.p_x, s.p_v, cfg.inertialize_halflife, dt)
        s.r_x, s.r_v = decay_spring(s.r_x, s.r_v, cfg.inertialize_halflife, dt)
        s.root_x, s.root_v = decay_spring(s.root_x, s.root_v, cfg.inertialize_halflife, dt)
        raw = self._raw(self.frame)
        q = raw["q"] + s.q_x
        base_lpos = raw["p"] + s.p_x
        base_lquat = quat_normalize(quat_mul(quat_from_scaled_axis(s.r_x), raw["r"]))
        root_vel = np.zeros(3) if self.stopped else raw["root"] + s.root_x
        if self.stopped:
            s.root_x[:] = 0.0
            s.root_v[:] = 0.0

        # 6) integrate root motion (animation driven)
        yaw_mid = self.root_yaw + 0.5 * root_vel[2] * dt
        self.root_pos = self.root_pos + rotate2(yaw_mid, root_vel[:2]) * dt
        self.root_yaw = self.root_yaw + root_vel[2] * dt
        if self.stopped:
            # Hold the heading target where the character actually is.
            self.desired_yaw = self.root_yaw + float(np.clip(wrap_angle(self.desired_yaw - self.root_yaw),
                                                             -cfg.max_heading_lead, cfg.max_heading_lead))

        # 7) trajectory spring state (velocity/acc only, position synced to character)
        v_goal_world = rotate2(self.root_yaw, v_local)
        _, self.sim_vel, self.sim_acc = spring_character_update(np.zeros(2), self.sim_vel, self.sim_acc,
                                                                v_goal_world, cfg.vel_halflife, dt)
        _, self.sim_angvel = spring_angle_update(self.root_yaw, self.sim_angvel, self.desired_yaw,
                                                 cfg.rot_halflife, dt)

        # 8) upper body options and startup blend
        if cfg.upper_body == "natural":
            q[UPPER_BODY_SLICE] = NATURAL_UPPER_POSE if cfg.upper_pose is None else cfg.upper_pose
        elif cfg.upper_body == "stand":
            q[UPPER_BODY_SLICE] = db.joint_pos[self.stand_idx, UPPER_BODY_SLICE]
        if self.upper_override is not None and self.upper_override_weight > 0:
            w = self.upper_override_weight
            q[UPPER_BODY_SLICE] = (1 - w) * q[UPPER_BODY_SLICE] + w * self.upper_override
        self.time += dt
        if cfg.startup_blend_s > 0 and self.time < cfg.startup_blend_s:
            a = self.time / cfg.startup_blend_s
            a = a * a * (3 - 2 * a)
            q = (1 - a) * self.init_joints + a * q

        q_yaw = quat_from_yaw(self.root_yaw)
        base_pos = np.array([self.root_pos[0], self.root_pos[1], 0.0]) + quat_rotate(q_yaw, base_lpos)
        base_quat = quat_normalize(quat_mul(q_yaw, base_lquat))
        if self._fk is not None:
            zmin = float(sole_min_z(self._fk, base_pos[None], base_quat[None], q[None])[0])
            self.guard_lift *= 0.5 ** (dt / max(cfg.ground_release_halflife, 1e-3))
            self.guard_lift = max(self.guard_lift, -zmin)  # zmin is measured before the lift is applied
            base_pos[2] += self.guard_lift
        return dict(joint_pos=q, base_pos=base_pos, base_quat=base_quat, frame=self.frame,
                    root_pos=self.root_pos.copy(), root_yaw=self.root_yaw, stopped=self.stopped)


def _quat_inv(q: np.ndarray) -> np.ndarray:
    out = np.array(q, dtype=np.float64, copy=True)
    out[1:] *= -1.0
    return out
