"""Cartesian arm control: relative pose commands that accumulate into a target the IK chases.

Isaac Lab's DifferentialInverseKinematicsAction in relative mode applies each command to the
controlled frame's *current* pose. A position-controlled arm lags its targets (the Franka's PD
here: time constant ~0.2 s), so at a 50 Hz policy most of every command is lost - the hand
covers about a tenth of what is commanded, and the rest is discarded at the next step.

AccumulatedPoseIKAction keeps the target pose between policy steps: each command moves the
target, and the IK solves toward it every physics step. The target stays within a leash of the
current pose (leash_pos, leash_rot), so a hand blocked by the table or an object does not wind
up an ever larger force, and after a reset it starts at the hand's pose.
"""
from __future__ import annotations

from collections.abc import Sequence
from typing import TYPE_CHECKING

import torch

from isaaclab.envs.mdp.actions.actions_cfg import DifferentialInverseKinematicsActionCfg
from isaaclab.envs.mdp.actions.task_space_actions import DifferentialInverseKinematicsAction
from isaaclab.utils import configclass
from isaaclab.utils import math as math_utils

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedEnv


class AccumulatedPoseIKAction(DifferentialInverseKinematicsAction):
    """Relative pose commands (dx, dy, dz, rotation vector) accumulated into a leashed target pose."""

    cfg: AccumulatedPoseIKActionCfg

    def __init__(self, cfg: AccumulatedPoseIKActionCfg, env: ManagerBasedEnv):
        super().__init__(cfg, env)
        if not (cfg.controller.command_type == 'pose' and cfg.controller.use_relative_mode):
            raise ValueError('AccumulatedPoseIKAction needs a relative pose controller (command_type pose, '
                             'use_relative_mode True)')
        self._target_pos = torch.zeros(self.num_envs, 3, device=self.device)
        self._target_quat = torch.zeros(self.num_envs, 4, device=self.device)
        self._target_quat[:, 3] = 1.0
        self._fresh = torch.ones(self.num_envs, dtype=torch.bool, device=self.device)

    @property
    def target_pose(self) -> tuple[torch.Tensor, torch.Tensor]:
        """The target pose (position, quaternion x y z w) in the robot's root frame."""
        return self._target_pos, self._target_quat

    def process_actions(self, actions: torch.Tensor):
        self._raw_actions[:] = actions
        self._processed_actions[:] = self.raw_actions * self._scale + self._offset
        if self.cfg.clip is not None:
            self._processed_actions = torch.clamp(self._processed_actions, min=self._clip[:, :, 0],
                                                  max=self._clip[:, :, 1])
        ee_pos, ee_quat = self._compute_frame_pose()
        # after a reset the target starts at the frame's pose
        if self._fresh.any():
            f = self._fresh
            self._target_pos[f] = ee_pos[f]
            self._target_quat[f] = ee_quat[f]
            self._fresh[:] = False
        pos, quat = math_utils.apply_delta_pose(self._target_pos, self._target_quat, self._processed_actions)
        # leash: the target at most leash_pos / leash_rot from the frame's current pose
        d = pos - ee_pos
        n = torch.linalg.vector_norm(d, dim=-1, keepdim=True)
        d = d * torch.clamp(self.cfg.leash_pos / n.clamp(min=1e-9), max=1.0)
        rot = math_utils.axis_angle_from_quat(math_utils.quat_unique(
            math_utils.quat_mul(quat, math_utils.quat_inv(ee_quat))))       # target = rot * current
        a = torch.linalg.vector_norm(rot, dim=-1, keepdim=True)
        rot = rot * torch.clamp(self.cfg.leash_rot / a.clamp(min=1e-9), max=1.0)
        delta = torch.cat([d, rot], dim=-1)
        self._target_pos[:], self._target_quat[:] = math_utils.apply_delta_pose(ee_pos, ee_quat, delta)
        # the controller's relative mode: the target as a difference to the current pose
        self._ik_controller.set_command(delta, ee_pos, ee_quat)

    def reset(self, env_ids: Sequence[int] | None = None) -> None:
        super().reset(env_ids)
        if env_ids is None:
            self._fresh[:] = True
        else:
            self._fresh[env_ids] = True


@configclass
class AccumulatedPoseIKActionCfg(DifferentialInverseKinematicsActionCfg):
    """Relative pose commands accumulated into a target pose (see AccumulatedPoseIKAction)."""

    class_type: type = AccumulatedPoseIKAction
    leash_pos: float = 0.05
    """How far the target may lead the controlled frame, m."""
    leash_rot: float = 0.25
    """How far the target may lead the controlled frame's orientation, rad."""
