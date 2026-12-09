"""The hand's action: its 8 motors, as the real hand is commanded.

The RH8D has 8 motors on its bus (hand_model.MOTOR_AXES): four direct axes
(wrist rotation, adduction, flexion and thumb adduction, position servos) and
four tendon motors (thumb, index, middle, ring+little flexion). The action is
one value per motor in [-1, 1], in that bus order, mapped over the motor's
range: for a tendon motor its closure 0..1, for a direct axis its joint range.
That is the command a deployment sends the real hand (seed_hand_driver), so a
policy trained on this term runs on the hardware unchanged.

By default the action is relative (each step moves the command by up to
relative_scale of the range - smooth exploration, as Isaac Lab's dexterous
tasks use); absolute mode maps the action straight onto the range.
"""
from __future__ import annotations

from collections.abc import Sequence
from dataclasses import MISSING
from typing import TYPE_CHECKING

import torch

from isaaclab.managers.action_manager import ActionTerm, ActionTermCfg
from isaaclab.utils import configclass

from ..assets.rh8d import HAND
from .hand import is_implicit, rh8d_motors

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedEnv

MOTOR_AXES = tuple(HAND['motor_axes'])
"""The hand's 8 motors in bus order - the action and observation order."""


class RH8DHandAction(ActionTerm):
    """8 motor commands for one RH8D (see the module docstring)."""

    cfg: RH8DHandActionCfg

    def __init__(self, cfg: RH8DHandActionCfg, env: ManagerBasedEnv):
        super().__init__(cfg, env)
        p = cfg.prefix
        # the tendon motors: the explicit actuator group, or the implicit model's driver
        self._fingers = (self._asset.actuators[cfg.actuator_name] if cfg.actuator_name
                         else rh8d_motors(env, self._asset, p))
        self._implicit = is_implicit(self._fingers)
        motors = self._fingers.motor_names
        n = len(MOTOR_AXES)

        # direct axes: joint position targets over the joint range
        self._direct = [i for i, a in enumerate(MOTOR_AXES) if a in HAND['passthrough']]
        names = [p + MOTOR_AXES[i] for i in self._direct]
        ids, _ = self._asset.find_joints(names, preserve_order=True)
        self._direct_ids = list(ids)
        rng = torch.tensor([HAND['passthrough'][MOTOR_AXES[i]] for i in self._direct], device=self.device)
        self._lo, self._span = rng[:, 0], rng[:, 1] - rng[:, 0]

        # tendon motors: the actuator's motor targets (closure 0..1). With ring and
        # little uncoupled, the hand's ring_little command drives both motors.
        self._flex, self._flex_motor = [], []
        for i, a in enumerate(MOTOR_AXES):
            if a not in HAND['flexion_motors']:
                continue
            targets = [a] if a in motors else [f + '_flexion_joint' for f in HAND['flexion_motors'][a]]
            for t in targets:
                self._flex.append(i)
                self._flex_motor.append(motors.index(t))

        self._raw = torch.zeros(self.num_envs, n, device=self.device)
        self._u = torch.zeros(self.num_envs, n, device=self.device)     # command, fraction of range
        self.reset()

    @property
    def action_dim(self) -> int:
        return len(MOTOR_AXES)

    @property
    def raw_actions(self) -> torch.Tensor:
        return self._raw

    @property
    def processed_actions(self) -> torch.Tensor:
        """The motor commands as fractions of their range, 0..1, bus order."""
        return self._u

    def process_actions(self, actions: torch.Tensor):
        self._raw[:] = actions
        a = actions.clamp(-1.0, 1.0)
        if self.cfg.relative:
            u = self._u + self.cfg.relative_scale * a
        else:
            u = 0.5 * (a + 1.0)
        u = u.clamp(0.0, 1.0)
        alpha = self.cfg.smoothing
        self._u[:] = u if alpha >= 1.0 else alpha * u + (1.0 - alpha) * self._u

    def apply_actions(self):
        self._fingers.motor_target[:, self._flex_motor] = self._u[:, self._flex]
        if self._implicit:              # runs every physics step: motor model -> spool targets
            self._fingers.step(self._env.physics_dt)
        q = self._lo + self._u[:, self._direct] * self._span
        self._asset.set_joint_position_target_index(target=q, joint_ids=self._direct_ids)

    def reset(self, env_ids: Sequence[int] | None = None) -> None:
        sel = slice(None) if env_ids is None else env_ids
        self._raw[sel] = 0.0
        if self._implicit:              # the explicit actuator resets itself with the articulation
            self._fingers.reset(env_ids)
        # start from the reset pose: tendon motors open, direct axes where the reset put them
        u = torch.zeros_like(self._u[sel])
        q = self._asset.data.joint_pos.torch[sel][:, self._direct_ids]
        u[:, self._direct] = ((q - self._lo) / self._span).clamp(0.0, 1.0)
        self._u[sel] = u


@configclass
class RH8DHandActionCfg(ActionTermCfg):
    """The hand's 8 motors (bus order), one action each in [-1, 1]."""

    class_type: type = RH8DHandAction
    asset_name: str = 'robot'
    prefix: str = MISSING
    """The hand's joint prefix ('r_' or 'l_')."""
    actuator_name: str | None = None
    """The tendon actuator group; default rh8d_<prefix>fingers (as rh8d_actuators names it)."""
    relative: bool = True
    """True: the action moves the current command by up to relative_scale of the
    range per step. False: the action is the motor position over its range."""
    relative_scale: float = 0.1
    smoothing: float = 1.0
    """Exponential smoothing of the command, 1.0 = none."""
