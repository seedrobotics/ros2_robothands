"""Domain randomization of the hand's actuation model.

The tendon/motor parameters are estimates (datasheets, a CAD-free mass model;
see the ROS package's rh8d_model): randomize them so a policy does not rely on
their exact values.
"""
from __future__ import annotations

from typing import TYPE_CHECKING

import torch

from isaaclab.managers import SceneEntityCfg

from ..params import MODEL
from .hand import is_implicit, rh8d_motors

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedEnv


def randomize_rh8d_actuator(env: ManagerBasedEnv, env_ids: torch.Tensor | None, prefix: str = 'r_',
                            asset_cfg: SceneEntityCfg = SceneEntityCfg('robot'),
                            stall_tension: tuple[float, float] = (0.8, 1.2),
                            max_speed: tuple[float, float] = (0.8, 1.2),
                            tendon_stiffness: tuple[float, float] = (0.8, 1.2),
                            springs: tuple[float, float] = (0.8, 1.2)):
    """Scale the tendon actuator's per-environment parameters, uniformly in the
    given (low, high) factor ranges, from their nominal values.

    Keep tendon_stiffness <= ~1.25 with TENDON_STIFFNESS at PHYSICS_HZ: the explicit
    tendon's stability margin (see actuators.tendon; 1.2 is checked).
    """
    robot = env.scene[asset_cfg.name]
    fingers = rh8d_motors(env, robot, prefix)
    if env_ids is None:
        env_ids = torch.arange(env.num_envs, device=env.device)
    n = len(env_ids)

    def draw(rng):
        return torch.empty(n, 1, device=env.device).uniform_(*rng)

    if not is_implicit(fingers):
        cfg = fingers.cfg
        fingers.stall_tension[env_ids] = cfg.stall_tension * draw(stall_tension)
        fingers.max_speed[env_ids] = cfg.max_speed * draw(max_speed)
        fingers.tendon_stiffness[env_ids] = cfg.tendon_stiffness * draw(tendon_stiffness)
        fingers.spring_scale[env_ids] = draw(springs)
        return

    # implicit model: the motor model's parameters and the PhysX gains that carry them (spool
    # drive stiffness = tendon stiffness, its effort limit = stall; the spring drives) - in the
    # simulation and in the actuator groups' own buffers (their torque telemetry: motor current)
    acts = robot.actuators
    spool_act, spring_act = acts[f'rh8d_{prefix}spools'], acts[f'rh8d_{prefix}springs']
    fm, td = MODEL['flexion_motor'], MODEL['tendon']
    stall = fm['stall_tension'] * draw(stall_tension)
    k = td['stiffness'] * draw(tendon_stiffness)
    fingers.stall[env_ids] = stall
    fingers.max_speed[env_ids] = fm['max_speed'] * draw(max_speed)
    fingers.k[env_ids] = k
    m = len(spool_act.joint_names)
    spool_act.stiffness[env_ids] = k.repeat(1, m)
    robot.write_joint_stiffness_to_sim_index(stiffness=k.repeat(1, m), joint_ids=spool_act.joint_indices,
                                             env_ids=env_ids)
    robot.write_joint_effort_limit_to_sim_index(limits=stall.repeat(1, m), joint_ids=spool_act.joint_indices,
                                                env_ids=env_ids)
    nominal = torch.tensor([_spring_stiffness(name) for name in spring_act.joint_names], device=env.device)
    ks = nominal.unsqueeze(0) * draw(springs)
    spring_act.stiffness[env_ids] = ks
    robot.write_joint_stiffness_to_sim_index(stiffness=ks, joint_ids=spring_act.joint_indices, env_ids=env_ids)


def _spring_stiffness(joint_name: str) -> float:
    """Nominal return-spring stiffness of '<prefix><finger>_<segment>_joint'."""
    finger, segment = joint_name.split('_')[1], joint_name.split('_')[2]
    sp = MODEL['springs']['thumb' if finger == 'thumb' else 'fingers']
    return float(sp['stiffness'][('proximal', 'medial', 'distal').index(segment)])
