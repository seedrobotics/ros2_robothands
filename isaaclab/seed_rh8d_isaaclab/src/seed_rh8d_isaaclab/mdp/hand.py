"""The hand's flexion motors, whichever tendon model the robot uses.

Explicit model (actuators.tendon): the RH8DTendonActuator group 'rh8d_<prefix>fingers'.
Implicit model (actuators.spool): an RH8DImplicitHand driver, one per environment and hand,
created on first use. Both expose motor_names, motor_target, motor_position, motor_current,
so the MDP terms work with either; the implicit driver must also be stepped every physics
step (the hand's action term does it).
"""
from __future__ import annotations

from ..actuators.spool import RH8DImplicitHand


def rh8d_motors(env, robot, prefix: str):
    name = f'rh8d_{prefix}fingers'
    if name in list(robot.actuators.keys()):
        return robot.actuators[name]
    if f'rh8d_{prefix}spools' not in list(robot.actuators.keys()):
        raise KeyError(f'robot has neither {name} (explicit) nor rh8d_{prefix}spools (implicit tendon model)')
    cache = env.__dict__.setdefault('_rh8d_implicit_hands', {})
    if prefix not in cache:
        cache[prefix] = RH8DImplicitHand(robot, prefix)
    return cache[prefix]


def is_implicit(motors) -> bool:
    return isinstance(motors, RH8DImplicitHand)
