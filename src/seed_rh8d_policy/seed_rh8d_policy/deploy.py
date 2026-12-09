"""Observation and action plumbing for a policy trained in Isaac Lab (numpy only).

A policy trained with seed_rh8d_isaaclab comes with a deploy.json written by
its export script (isaaclab/seed_rh8d_isaaclab/scripts/export_deploy.py):
the actor's observation layout (groups, terms, sizes, history, clipping) and
its action terms, read from the training environment itself. This module
rebuilds exactly that observation vector from real-world signals and turns
the policy output into commands - no Isaac Lab needed at runtime.

Signals (Signals.*), all in SI units except where the hardware reports others:

  object_pos, object_quat   object pose in the robot's root frame (xyzw)
  target_pose               commanded object pose, root frame: pos + quat (xyzw)
  arm_q, arm_qd             arm joint positions / velocities, deploy.json order
  hand_motor_pos            8 motors, bus order, aligned units (seed_hand_driver
                            motor_states: flexion closure 0..1, others rad)
  hand_motor_current_mA     8 motors, bus order, mA
  fingertip_force_mN        5 x 3, thumb..little, mN, each fingertip's frame

Every term's history is kept oldest first and flattened per term, then the
terms of a group are concatenated and the groups concatenated in the actor's
order - as Isaac Lab's ObservationManager does (tests/test_deploy.py, and the
export script checks this builder against the training environment).
"""
from __future__ import annotations

import json
from dataclasses import dataclass, field

import numpy as np


@dataclass
class Signals:
    object_pos: np.ndarray = field(default_factory=lambda: np.zeros(3))
    object_quat: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 0.0, 1.0]))
    target_pose: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]))
    arm_q: np.ndarray = field(default_factory=lambda: np.zeros(0))
    arm_qd: np.ndarray = field(default_factory=lambda: np.zeros(0))
    hand_motor_pos: np.ndarray = field(default_factory=lambda: np.zeros(8))
    hand_motor_current_mA: np.ndarray = field(default_factory=lambda: np.zeros(8))
    fingertip_force_mN: np.ndarray = field(default_factory=lambda: np.zeros((5, 3)))


class Deployment:
    """deploy.json: the policy's observation layout and action terms."""

    def __init__(self, path_or_dict):
        if isinstance(path_or_dict, dict):
            d = path_or_dict
        else:
            with open(path_or_dict) as f:
                d = json.load(f)
        self.raw = d
        self.policy_dt = float(d['policy_dt'])
        self.groups = d['actor_groups']
        self.actions = d['actions']
        self.hand = d['hand']
        self.obs_dim = sum(t['dim'] * max(1, t['history']) for g in self.groups for t in g['terms'])
        if 'obs_dim' in d and d['obs_dim'] != self.obs_dim:
            raise ValueError(f"deploy.json: terms add up to {self.obs_dim}, file says {d['obs_dim']}")
        self.action_dim = sum(a['dim'] for a in self.actions)
        axes = self.hand['motor_axes']
        rng = self.hand['passthrough']
        self._lo = np.array([rng[a][0] if a in rng else 0.0 for a in axes])
        self._span = np.array([rng[a][1] - rng[a][0] if a in rng else 1.0 for a in axes])

    def arm_joints(self):
        return next((a['joints'] for a in self.actions if a['kind'] == 'relative_joint_position'), [])

    # the hand's aligned units <-> fraction of range (the action term's u)
    def hand_fraction(self, aligned):
        return np.clip((np.asarray(aligned, dtype=float) - self._lo) / self._span, 0.0, 1.0)

    def hand_aligned(self, u):
        return self._lo + np.asarray(u, dtype=float) * self._span


class ObservationBuilder:
    """Assembles the actor observation, keeping each term's history."""

    def __init__(self, dep: Deployment):
        self.dep = dep
        self._hist = {}
        self.last_action = np.zeros(dep.action_dim)
        self.reset()

    def reset(self):
        self._hist = {}
        self.last_action = np.zeros(self.dep.action_dim)

    def _term(self, name, s: Signals):
        dep = self.dep
        if name == 'object_pos_b':
            return np.asarray(s.object_pos, dtype=float)
        if name == 'object_quat_b':
            return np.asarray(s.object_quat, dtype=float)
        if name == 'target_object_pose_b':
            return np.asarray(s.target_pose, dtype=float)
        if name == 'actions':
            return self.last_action
        if name == 'joint_pos':
            return np.asarray(s.arm_q, dtype=float)
        if name == 'joint_vel':
            return np.asarray(s.arm_qd, dtype=float)
        if name == 'hand_motor_pos':
            return 2.0 * dep.hand_fraction(s.hand_motor_pos) - 1.0
        if name == 'hand_motor_current':
            return np.abs(np.asarray(s.hand_motor_current_mA, dtype=float)) / 1000.0
        if name == 'fingertip_force':
            return np.asarray(s.fingertip_force_mN, dtype=float).reshape(-1) / 1000.0
        raise KeyError(f'observation term {name!r} has no real-world source in this runner')

    def build(self, s: Signals, update_history: bool = True) -> np.ndarray:
        parts = []
        for g in self.dep.groups:
            terms = []
            for t in g['terms']:
                v = self._term(t['name'], s).astype(float).reshape(-1)
                if v.size != t['dim']:
                    raise ValueError(f"term {g['name']}.{t['name']}: {v.size} values, the policy expects {t['dim']}")
                if t.get('clip') is not None:
                    v = np.clip(v, t['clip'][0], t['clip'][1])
                if t.get('scale') is not None:
                    v = v * np.asarray(t['scale'])
                h = max(1, t['history'])
                key = (g['name'], t['name'])
                buf = self._hist.get(key)
                if buf is None:          # Isaac Lab fills a fresh history with the first value
                    buf = self._hist[key] = [v.copy() for _ in range(h)]
                elif update_history:
                    buf.append(v.copy())
                    del buf[0]
                hist = list(reversed(buf)) if t.get('newest_first') else buf
                terms.append(np.stack(hist, axis=0))             # (h, dim)
            if g.get('time_major'):
                parts.append(np.concatenate(terms, axis=-1).reshape(-1))
            else:
                parts.append(np.concatenate([x.reshape(-1) for x in terms]))
        return np.concatenate(parts).astype(np.float32)


class ActionMapper:
    """Policy output -> arm joint targets and hand motor commands."""

    def __init__(self, dep: Deployment, arm_clip: float = 1.0):
        self.dep = dep
        self.arm_clip = arm_clip
        self.hand_u = np.zeros(len(dep.hand['motor_axes']))

    def reset(self, hand_aligned=None):
        """Start the hand command from its present motor positions, so it does not jump."""
        n = len(self.dep.hand['motor_axes'])
        self.hand_u = np.zeros(n) if hand_aligned is None else self.dep.hand_fraction(hand_aligned)

    def map(self, action, arm_q):
        """Returns (arm joint targets, hand motor commands in aligned units)."""
        action = np.asarray(action, dtype=float).reshape(-1)
        i, arm_target, hand_cmd = 0, None, None
        for term in self.dep.actions:
            a = action[i:i + term['dim']]
            i += term['dim']
            if term['kind'] == 'relative_joint_position':
                # hardware safety: the policy's raw output is unbounded; the
                # environment applies scale * action unclipped
                a = np.clip(a, -self.arm_clip, self.arm_clip)
                arm_target = np.asarray(arm_q, dtype=float) + term['scale'] * a
            elif term['kind'] == 'rh8d_hand':
                a = np.clip(a, -1.0, 1.0)
                u = self.hand_u + term['relative_scale'] * a if term['relative'] else 0.5 * (a + 1.0)
                u = np.clip(u, 0.0, 1.0)
                alpha = term.get('smoothing', 1.0)
                self.hand_u = u if alpha >= 1.0 else alpha * u + (1.0 - alpha) * self.hand_u
                hand_cmd = self.dep.hand_aligned(self.hand_u)
            else:
                raise KeyError(f"action term kind {term['kind']!r} is not supported by this runner")
        return arm_target, hand_cmd
