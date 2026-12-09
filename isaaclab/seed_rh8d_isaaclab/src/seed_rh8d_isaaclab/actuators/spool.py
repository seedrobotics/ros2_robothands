"""The RH8D's fingers with the implicit tendon model: PhysX fixed tendons and spool joints.

The alternative to actuators.tendon (the explicit model, a GPU port of the ROS sim's). Same
motors, same tendon law, solved by PhysX instead of applied as explicit torques, so it stays
stable at large physics steps (150 Hz in the tasks; experiments/implicit_tendon). It needs
the asset's soft tendon limit (stiffness 2) and 12/2 solver iterations (assets.rh8d
IMPLICIT_SOLVER_ITERATIONS): a near-rigid limit at 8/0 iterations throws the wrist servos
around (1.6 rad at 13 rad/s from finger motion alone).

  tendons   one PhysX fixed tendon per finger over its three joints and its motor's spool
            joint, one-sided through a lower length limit (scripts/build_implicit_assets.py)
  spools    a revolute joint per flexion motor (ring and little share one); its PD drive is
            the tendon's series spring and damper: T = k (r - s) + c (dr/dt - ds/dt), effort
            limit = the stall tension. r is the motor position from the same motor model as
            the explicit actuator (servo lag, speed cap, never winding past stall), which
            RH8DImplicitHand.step() runs every physics step and writes as the spool's target
  springs   PhysX drives on the phalanx joints aimed past the open stop (the preload), as
            the ROS sim does

Use rh8d_implicit_actuators() for the actuator groups and call RH8DImplicitHand.step() once
per physics step before scene.write_data_to_sim() (the hand's action term does that in a task).
"""
from __future__ import annotations

import re
from collections.abc import Sequence

import torch

from ..params import HAND, MODEL
from .tendon import FINGERS, tendon_geometry, motor_step

SPOOL_ARMATURE = 1.0e-6      # the explicit model's motor is massless; keep the spool near that
SPOOL_VELOCITY_LIMIT = 100.0  # rad/s: effectively uncapped (see rh8d_implicit_actuators)


def spool_joint_name(prefix: str, motor: str) -> str:
    """'ring_little_flexion_joint' -> 'r_ring_little_spool_joint'."""
    return prefix + motor.replace('_flexion_joint', '') + '_spool_joint'


class RH8DImplicitHand:
    """Drives one implicit-tendon RH8D (per environment): motor model -> spool and spring targets."""

    def __init__(self, robot, prefix: str = 'r_'):
        self.robot, self.prefix = robot, prefix
        names = robot.joint_names
        pattern = re.compile(re.escape(prefix) + r'(' + '|'.join(FINGERS) + r')_(proximal|medial|distal)_joint$')
        self.phalanx_ids = [i for i, n in enumerate(names) if pattern.match(n)]
        dev = robot.device
        self.geo = tendon_geometry([names[i] for i in self.phalanx_ids], prefix, MODEL['tendon']['gearing'],
                                   HAND['phalanx_upper'], HAND['limit_margin'], HAND['phalanx_lower'],
                                   True, MODEL['springs'], dev)
        self.motor_names = self.geo.motor_names
        self.spool_ids = [names.index(spool_joint_name(prefix, m)) for m in self.motor_names]
        fm, td = MODEL['flexion_motor'], MODEL['tendon']
        n = robot.num_instances
        self.c = float(td['damping'])
        self.stall_current = float(fm['stall_current'])
        self.response_time = float(fm.get('response_time', 0.0))

        def per_env(v):
            return torch.full((n, 1), float(v), device=dev)
        # per environment, as the explicit actuator (randomizable the same way)
        self.k = per_env(td['stiffness'])        # tendon stiffness = the spool drive's stiffness
        self.stall = per_env(fm['stall_tension'])
        self.max_speed = per_env(fm['max_speed'])
        z = torch.zeros(n, len(self.motor_names), device=dev)
        self.motor_target = z.clone()          # closure 0..1, the command
        self.motor_position = z.clone()        # what the encoder reports
        self.motor_velocity = z.clone()        # closure / s
        self._spring_targets = self.geo.q0.unsqueeze(0).repeat(n, 1)
        self._zeros = torch.zeros_like(self._spring_targets)

    def reset(self, env_ids: Sequence[int] | slice | None = None):
        sel = slice(None) if env_ids is None else env_ids
        for buf in (self.motor_target, self.motor_position, self.motor_velocity):
            buf[sel] = 0.0

    def takeup(self) -> torch.Tensor:
        """(num_envs, n_tendons) tendon the fingers take up, rad of tendon."""
        q = self.robot.data.joint_pos.torch[:, self.phalanx_ids] - HAND['phalanx_lower']
        return q @ self.geo.G.T

    def step(self, dt: float):
        """One physics step of the motors; writes the spool and spring targets."""
        new = motor_step(self.geo, self.motor_position, self.motor_target, self.takeup(), dt,
                         self.response_time, self.max_speed, self.stall, self.k)
        self.motor_velocity = (new - self.motor_position) / dt
        self.motor_position = new
        travel = self.geo.travel
        r = self.robot
        r.set_joint_position_target_index(target=self.motor_position * travel, joint_ids=self.spool_ids)
        r.set_joint_velocity_target_index(target=self.motor_velocity * travel, joint_ids=self.spool_ids)
        r.set_joint_position_target_index(target=self._spring_targets, joint_ids=self.phalanx_ids)
        r.set_joint_velocity_target_index(target=self._zeros, joint_ids=self.phalanx_ids)

    @property
    def motor_load(self) -> torch.Tensor:
        """Tendon tension on each spool, N m: the spool drive's torque (it holds the tendons)."""
        return self.robot.actuators.applied_effort.torch[:, self.spool_ids].clamp(min=0.0)

    @property
    def motor_current(self) -> torch.Tensor:
        """Modelled motor current, mA (as the explicit model: load * stall current / stall tension)."""
        return self.motor_load * (self.stall_current / self.stall)


def rh8d_implicit_actuators(prefix: str = 'r_') -> dict:
    """Actuator groups for an implicit-tendon RH8D asset (*_implicit.usd)."""
    from isaaclab.actuators import ImplicitActuatorCfg

    from ..assets.rh8d import NO_JOINT_FRICTION, phalanx_joints_expr, rh8d_servo_actuator_cfg

    stiff, damp = {}, {}
    for f in FINGERS:
        sp = MODEL['springs']['thumb' if f == 'thumb' else 'fingers']
        for i, s in enumerate(('proximal', 'medial', 'distal')):
            stiff[f'{prefix}{f}_{s}_joint'], damp[f'{prefix}{f}_{s}_joint'] = sp['stiffness'][i], sp['damping'][i]
    gear = MODEL['tendon']['gearing']

    def travel(f):
        return sum(g * (HAND['phalanx_upper'][f][i] - HAND['limit_margin'] - HAND['phalanx_lower'])
                   for i, g in enumerate(gear))
    motors = {'thumb': 'thumb', 'index': 'index', 'middle': 'middle', 'ring_little': 'ring'}
    fm, td = MODEL['flexion_motor'], MODEL['tendon']
    return {
        f'rh8d_{prefix}springs': ImplicitActuatorCfg(
            joint_names_expr=[phalanx_joints_expr(prefix)], stiffness=stiff, damping=damp,
            armature=MODEL['physics']['armature'], joint_effort_limit=30.0, **NO_JOINT_FRICTION),
        f'rh8d_{prefix}spools': ImplicitActuatorCfg(
            joint_names_expr=[f'{prefix}{m}_spool_joint' for m in motors],
            stiffness=float(td['stiffness']), damping=float(td['damping']), armature=SPOOL_ARMATURE,
            joint_effort_limit=float(fm['stall_tension']),
            # the motor speed cap lives in the motor model (on r, as the explicit model); capping
            # the spool joint would cap how fast the finger takes up tendon (the spool angle is
            # the take-up while taut) - a brake the explicit model does not have
            joint_velocity_limit=SPOOL_VELOCITY_LIMIT,
            **NO_JOINT_FRICTION),
        f'rh8d_{prefix}servos': rh8d_servo_actuator_cfg(prefix),
    }
