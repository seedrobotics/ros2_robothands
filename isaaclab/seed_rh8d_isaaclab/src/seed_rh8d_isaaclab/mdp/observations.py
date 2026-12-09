"""What the real hand measures, as observations.

The RH8D's phalanges have no encoders: a deployable policy sees the hand only
through its bus - 8 motor positions, 8 motor currents - and its 5 fingertip
force sensors (seed_hand_driver: R_AllSensors / the aligned interface). These
terms give exactly those, in the units a deployment can reproduce from the real
topics (scripts/../ros: the policy runner applies the same scaling):

  hand_motor_positions   8, bus order, each motor over its range mapped to
                         [-1, 1] (as the action)
  hand_motor_currents    8, bus order, A (the driver reports mA)
  fingertip_forces       5 x 3, thumb..little, N in each fingertip pad's link
                         frame (the sensors report mN), net force of all
                         contacts - normal and friction - averaged over the
                         policy step

Privileged quantities (phalanx angles, fingertip poses, contact with the
object only) belong in the critic.
"""
from __future__ import annotations

from typing import TYPE_CHECKING

import torch

from isaaclab.managers import SceneEntityCfg
from isaaclab.utils.math import quat_apply, quat_apply_inverse, quat_mul, quat_inv, quat_unique

from ..assets.rh8d import HAND, MODEL
from .actions import MOTOR_AXES
from .hand import rh8d_motors

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedEnv

FINGERS = tuple(HAND['fingers'])


def _servo_current_per_effort():
    s = MODEL['servos']
    return {a: s[a]['stall_current'] / s[a]['max_effort'] for a in s}


def _hand(env, asset_cfg, prefix):
    robot = env.scene[asset_cfg.name]
    fingers = rh8d_motors(env, robot, prefix)
    cache = getattr(env, '_rh8d_obs_cache', None)
    if cache is None:
        cache = env._rh8d_obs_cache = {}
    key = (asset_cfg.name, prefix)
    if key not in cache:
        direct = [i for i, a in enumerate(MOTOR_AXES) if a in HAND['passthrough']]
        ids, _ = robot.find_joints([prefix + MOTOR_AXES[i] for i in direct], preserve_order=True)
        rng = torch.tensor([HAND['passthrough'][MOTOR_AXES[i]] for i in direct], device=env.device)
        flex = [i for i, a in enumerate(MOTOR_AXES) if a in HAND['flexion_motors']]
        # with ring and little uncoupled the bus's ring_little axis reports the ring motor
        motor = [fingers.motor_names.index(MOTOR_AXES[i]) if MOTOR_AXES[i] in fingers.motor_names
                 else fingers.motor_names.index(HAND['flexion_motors'][MOTOR_AXES[i]][0] + '_flexion_joint')
                 for i in flex]
        cpe = _servo_current_per_effort()
        cache[key] = dict(direct=direct, ids=list(ids), lo=rng[:, 0], span=rng[:, 1] - rng[:, 0], flex=flex,
                          motor=motor,
                          cpe=torch.tensor([cpe[MOTOR_AXES[i]] for i in direct], device=env.device))
    return robot, fingers, cache[key]


def hand_motor_positions(env: ManagerBasedEnv, prefix: str = 'r_',
                         asset_cfg: SceneEntityCfg = SceneEntityCfg('robot')) -> torch.Tensor:
    """The 8 motor positions, bus order, each over its range mapped to [-1, 1]."""
    robot, fingers, c = _hand(env, asset_cfg, prefix)
    out = torch.empty(env.num_envs, len(MOTOR_AXES), device=env.device)
    q = robot.data.joint_pos.torch[:, c['ids']]
    out[:, c['direct']] = 2.0 * (q - c['lo']) / c['span'] - 1.0
    out[:, c['flex']] = 2.0 * fingers.motor_position[:, c['motor']] - 1.0
    return out


def hand_motor_currents(env: ManagerBasedEnv, prefix: str = 'r_',
                        asset_cfg: SceneEntityCfg = SceneEntityCfg('robot')) -> torch.Tensor:
    """The 8 modelled motor currents, bus order, A.

    Tendon motors: tendon load over stall tension times the stall current.
    Servos: the drive torque times stall current over stall torque - the same
    current_per_effort calibration the ROS simulation and driver use."""
    robot, fingers, c = _hand(env, asset_cfg, prefix)
    out = torch.empty(env.num_envs, len(MOTOR_AXES), device=env.device)
    tau = robot.actuators.applied_effort.torch[:, c['ids']]
    out[:, c['direct']] = tau.abs() * c['cpe'] / 1000.0
    out[:, c['flex']] = fingers.motor_current[:, c['motor']] / 1000.0
    return out


def fingertip_forces(env: ManagerBasedEnv, sensor_names: list[str]) -> torch.Tensor:
    """Fingertip force sensors: (num_envs, 15), N, each in its pad's link frame.

    sensor_names: one ContactSensor per fingertip pad (thumb..little), with
    track_pose and history_length = the env's decimation, so the force is the
    mean over the policy step as the real sensor's filtered reading is.
    """
    out = []
    for name in sensor_names:
        data = env.scene.sensors[name].data
        hist = data.net_forces_w_history
        f_w = hist.torch[:, :, 0].mean(dim=1) if hist is not None else data.net_forces_w.torch[:, 0]
        out.append(quat_apply_inverse(data.quat_w.torch[:, 0], f_w))
    return torch.cat(out, dim=-1)


def object_pos_b(env: ManagerBasedEnv, robot_cfg: SceneEntityCfg = SceneEntityCfg('robot'),
                 object_cfg: SceneEntityCfg = SceneEntityCfg('object')) -> torch.Tensor:
    """Object position in the robot's root frame, m (a deployment: from its pose estimator)."""
    robot, obj = env.scene[robot_cfg.name], env.scene[object_cfg.name]
    return quat_apply_inverse(robot.data.root_quat_w.torch,
                              obj.data.root_pos_w.torch - robot.data.root_pos_w.torch)


def _body_point_b(env: ManagerBasedEnv, asset_cfg: SceneEntityCfg, offset) -> tuple[torch.Tensor, torch.Tensor]:
    """A point fixed on a robot body (offset in the body frame, m) and the body's orientation,
    in the robot's root frame."""
    robot = env.scene[asset_cfg.name]
    i = asset_cfg.body_ids[0]
    pos_w, quat_w = robot.data.body_pos_w.torch[:, i], robot.data.body_quat_w.torch[:, i]
    off = torch.as_tensor(offset, dtype=pos_w.dtype, device=pos_w.device).expand_as(pos_w)
    root_pos, root_quat = robot.data.root_pos_w.torch, robot.data.root_quat_w.torch
    pos_b = quat_apply_inverse(root_quat, pos_w + quat_apply(quat_w, off) - root_pos)
    quat_b = quat_unique(quat_mul(quat_inv(root_quat), quat_w))
    return pos_b, quat_b


def body_point_pose_b(env: ManagerBasedEnv, asset_cfg: SceneEntityCfg, offset=(0.0, 0.0, 0.0)) -> torch.Tensor:
    """Pose of a point on a robot body in the robot's root frame: position (3, m) and the body's
    orientation quaternion (4, x y z w, w >= 0). A deployment: the arm's and the wrist's forward
    kinematics (the hand's wrist servos report their positions)."""
    pos_b, quat_b = _body_point_b(env, asset_cfg, offset)
    return torch.cat([pos_b, quat_b], dim=-1)


def object_pos_from_body_point_b(env: ManagerBasedEnv, asset_cfg: SceneEntityCfg, offset=(0.0, 0.0, 0.0),
                                 object_cfg: SceneEntityCfg = SceneEntityCfg('object')) -> torch.Tensor:
    """Object position minus the body point's, in the robot's root frame, m: where the object is
    as seen from the hand. A deployment: pose estimate minus forward kinematics."""
    robot, obj = env.scene[asset_cfg.name], env.scene[object_cfg.name]
    obj_b = quat_apply_inverse(robot.data.root_quat_w.torch, obj.data.root_pos_w.torch - robot.data.root_pos_w.torch)
    return obj_b - _body_point_b(env, asset_cfg, offset)[0]


def hand_joint_pos(env: ManagerBasedEnv, prefix: str = 'r_',
                   asset_cfg: SceneEntityCfg = SceneEntityCfg('robot')) -> torch.Tensor:
    """Privileged: every hand joint angle (the real hand has no phalanx encoders)."""
    robot = env.scene[asset_cfg.name]
    # the hand's 19 joints; the implicit model's spool joints are motor states, not hand joints
    ids = [i for i, n in enumerate(robot.joint_names) if n.startswith(prefix) and not n.endswith('_spool_joint')]
    return robot.data.joint_pos.torch[:, ids]
