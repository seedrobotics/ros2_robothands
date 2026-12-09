"""Terminations."""
from __future__ import annotations

from typing import TYPE_CHECKING

import torch

from isaaclab.managers import SceneEntityCfg

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedRLEnv


def joint_vel_abnormal(env: ManagerBasedRLEnv, factor: float = 1.5,
                       asset_cfg: SceneEntityCfg = SceneEntityCfg('robot')) -> torch.Tensor:
    """A joint well past its velocity limit (factor x), or not finite: the simulation failed.

    The hand's servos and fingers legitimately run at their rated speed (PhysX
    caps them there), so a check at exactly the limit would end every episode
    in which a motor moves at full speed.
    """
    robot = env.scene[asset_cfg.name]
    qd = robot.data.joint_vel.torch
    lim = robot.data.soft_joint_vel_limits.torch
    return ((qd.abs() > factor * lim) | ~torch.isfinite(qd)).any(dim=-1)
