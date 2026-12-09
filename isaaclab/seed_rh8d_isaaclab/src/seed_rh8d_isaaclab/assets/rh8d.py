"""The RH8D hand (and the Franka example) as Isaac Lab articulation configs.

The USDs and the model parameters in data/ are generated from the ROS
description by scripts/build_assets.py - not edited by hand.

To mount the hand on your own arm, build one articulation from your arm's URDF
plus the hand's xacro macro (scripts/build_assets.py --arm-urdf ... --arm-flange
...), spawn it with rh8d_spawn_cfg and merge the hand's actuator groups into
your arm's:

    from seed_rh8d_isaaclab.assets import rh8d_actuators, rh8d_spawn_cfg
    MY_ROBOT_CFG = ArticulationCfg(spawn=rh8d_spawn_cfg('/path/my_arm_rh8d_right.usd'), ...,
                                   actuators={**my_arm_actuators, **rh8d_actuators('r_')})
"""
from __future__ import annotations

import os

from isaaclab_isaacsim.sim.schemas import PhysxArticulationCfg, PhysxRigidBodyCfg

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets.articulation import ArticulationCfg

from ..actuators.tendon import RH8DTendonActuatorCfg

from ..params import DATA_DIR, HAND, MODEL, PARAMS  # noqa: F401  (re-exported)
FINGERS = tuple(HAND['fingers'])
DIRECT_AXES = tuple(HAND['passthrough'])                  # wrist + thumb abduction, rad
FLEXION_AXES = tuple(HAND['flexion_motors'])              # tendon motors, closure 0..1


# The URDF's joints are frictionless and the model's return springs are only
# 0.008-0.02 N m. Left unset (None), Isaac Lab keeps whatever friction the USD
# joint holds; PhysX 5 treats it as an absolute effort, enough to stall slow
# finger motion (fingers then close distal-first and open several times slower
# than in the ROS simulation). Always set explicitly.
NO_JOINT_FRICTION = dict(friction=0.0, dynamic_friction=0.0, viscous_friction=0.0)


PHYSICS_HZ = 250.0
"""Physics rate of the provided configs; run the policy at a fraction of it (decimation).
With TENDON_STIFFNESS the explicit tendon model follows a trace of the 1 kHz ROS
simulation within ~0.05 rad here (scripts/check_hand_sim.py --reference), at 1.8x the
training throughput of 500 Hz - nearly all of a training step is PhysX."""

SOLVER_ITERATIONS = (8, 0)
"""(position, velocity) solver iterations. The ROS sim uses 32/4 on the CPU; on
the GPU each iteration is a fixed cost per step, and 8/0 (the Isaac Lab default
for dexterous hands) tracks the ROS sim just as closely."""

TENDON_STIFFNESS = 6.0
"""Tendon stiffness of the Isaac Lab model, N m per rad of tendon. The ROS simulation uses
MODEL['tendon']['stiffness'] (20) at 1 kHz; neither value is hardware-calibrated. The
explicit tendon's stability depends on sqrt(stiffness / armature) * dt: 20 needs 500 Hz
(at 250 Hz the motor current chatters); 6 is stable at 250 Hz, also at the +20 % of domain
randomization, with the same steady states, closing order and free-air currents. Softer,
it stretches more under load: at stall the motor winds ~0.05 rad of tendon (~1.7 % of its
travel) further than with 20."""

TENDON_ROS_SIM = dict(tendon_stiffness=MODEL['tendon']['stiffness'])
"""The ROS simulation's tendon (rh8d_actuators(prefix, **TENDON_ROS_SIM)); needs >= 500 Hz."""

TENDON_240HZ = dict(tendon_stiffness=8.0, tendon_damping=0.025, armature=3.0e-4)
"""Tendon overrides for physics below PHYSICS_HZ, e.g. 200-240 Hz
(rh8d_actuators(prefix, **TENDON_240HZ)): stable, same steady-state poses, closing order
and free-air currents, but a heavier finger inertia - opening lags (up to ~0.4 rad behind
the 1 kHz model for ~0.2 s). Prefer PHYSICS_HZ where the finger dynamics matter."""


def phalanx_joints_expr(prefix: str) -> str:
    return prefix + r'(thumb|index|middle|ring|little)_(proximal|medial|distal)_joint'


def rh8d_tendon_actuator_cfg(prefix: str, couple_ring_little: bool = True, **overrides) -> RH8DTendonActuatorCfg:
    """The 15 phalanx joints: flexion motors, tendons and return springs."""
    m = MODEL
    cfg = RH8DTendonActuatorCfg(
        joint_names_expr=[phalanx_joints_expr(prefix)],
        prefix=prefix,
        couple_ring_little=couple_ring_little,
        gearing=tuple(m['tendon']['gearing']),
        tendon_stiffness=TENDON_STIFFNESS,
        tendon_damping=m['tendon']['damping'],
        max_speed=m['flexion_motor']['max_speed'],
        response_time=m['flexion_motor'].get('response_time', 0.0),
        stall_tension=m['flexion_motor']['stall_tension'],
        stall_current=m['flexion_motor']['stall_current'],
        springs=m['springs'],
        phalanx_lower=HAND['phalanx_lower'],
        phalanx_upper={f: tuple(v) for f, v in HAND['phalanx_upper'].items()},
        limit_margin=HAND['limit_margin'],
        armature=m['physics']['armature'],
        **NO_JOINT_FRICTION,
    )
    for k, v in overrides.items():
        setattr(cfg, k, v)
    return cfg


def rh8d_servo_actuator_cfg(prefix: str) -> ImplicitActuatorCfg:
    """Wrist rotation / adduction / flexion and thumb abduction: position servos."""
    s = MODEL['servos']
    return ImplicitActuatorCfg(
        joint_names_expr=[prefix + a for a in DIRECT_AXES],
        stiffness={prefix + a: s[a]['stiffness'] for a in DIRECT_AXES},
        damping={prefix + a: s[a]['damping'] for a in DIRECT_AXES},
        joint_effort_limit={prefix + a: s[a]['max_effort'] for a in DIRECT_AXES},
        joint_velocity_limit={prefix + a: s[a]['max_speed'] for a in DIRECT_AXES},
        **NO_JOINT_FRICTION,
    )


def rh8d_actuators(prefix: str = 'r_', couple_ring_little: bool = True, **tendon_overrides) -> dict:
    """The hand's actuator groups, to merge into an articulation config's actuators."""
    return {
        f'rh8d_{prefix}fingers': rh8d_tendon_actuator_cfg(prefix, couple_ring_little, **tendon_overrides),
        f'rh8d_{prefix}servos': rh8d_servo_actuator_cfg(prefix),
    }


def rh8d_spawn_cfg(usd_path: str, self_collision: bool = True) -> sim_utils.UsdFileCfg:
    """Spawner for a USD from scripts/build_assets.py (the hand alone, or on an arm).

    The asset carries no world anchor (fix_root_link anchors each environment's
    copy) and its physics settings baked in; this adds the articulation's
    solver settings. A relative path is taken from this package's data dir.
    """
    if not os.path.isabs(usd_path):
        usd_path = os.path.join(DATA_DIR, usd_path)
    return sim_utils.UsdFileCfg(
        usd_path=usd_path,
        fix_root_link=True,                 # each clone anchored at its env origin
        activate_contact_sensors=True,
        # gravity as baked in the asset (off on a mounting arm's links: its controller compensates)
        rigid_props=PhysxRigidBodyCfg(max_depenetration_velocity=1.0),
        articulation_props=PhysxArticulationCfg(
            enabled_self_collisions=self_collision,
            solver_position_iteration_count=SOLVER_ITERATIONS[0],
            solver_velocity_iteration_count=SOLVER_ITERATIONS[1],
            # as the ROS sim: small, slow fingers must neither sleep nor be
            # damped by PhysX's low-energy stabilization
            sleep_threshold=0.0,
            stabilization_threshold=0.0,
        ),
    )


def _hand_cfg(side: str) -> ArticulationCfg:
    p = side[0] + '_'
    return ArticulationCfg(
        spawn=rh8d_spawn_cfg(f'rh8d_{side}.usd'),
        init_state=ArticulationCfg.InitialStateCfg(joint_pos={'.*': 0.0}),
        actuators=rh8d_actuators(p),
        soft_joint_pos_limit_factor=1.0,
    )


RH8D_RIGHT_CFG = _hand_cfg('right')
"""The right hand on its own, base fixed (forearm along +z, palm facing -y)."""
RH8D_LEFT_CFG = _hand_cfg('left')
"""The left hand on its own, base fixed."""

FRANKA_ARM_ACTUATORS = {
    'panda_arm': ImplicitActuatorCfg(
        joint_names_expr=['panda_joint[1-7]'],
        joint_effort_limit={'panda_joint[1-4]': 87.0, 'panda_joint[5-7]': 12.0},
        joint_velocity_limit={'panda_joint[1-4]': 2.175, 'panda_joint[5-7]': 2.61},
        stiffness=400.0,
        damping=80.0,
    ),
}

FRANKA_RH8D_RIGHT_CFG = ArticulationCfg(
    spawn=rh8d_spawn_cfg('franka_rh8d_right.usd'),
    init_state=ArticulationCfg.InitialStateCfg(joint_pos={
        'panda_joint1': 0.0, 'panda_joint2': -0.569, 'panda_joint3': 0.0, 'panda_joint4': -2.810,
        'panda_joint5': 0.0, 'panda_joint6': 3.037, 'panda_joint7': 0.741, 'r_.*': 0.0,
    }),
    actuators={**FRANKA_ARM_ACTUATORS, **rh8d_actuators('r_')},
    soft_joint_pos_limit_factor=1.0,
)
"""A Franka Panda with the right RH8D on its flange (panda_link8), one articulation."""


# ── the implicit tendon model (actuators.spool): PhysX fixed tendons + spool joints ──
# The same hand, motors and tendon law, solved by PhysX: stable at large physics steps.
# Built by scripts/build_implicit_assets.py; drive the motors with RH8DImplicitHand.

from ..actuators.spool import rh8d_implicit_actuators  # noqa: E402


IMPLICIT_SOLVER_ITERATIONS = (12, 2)
"""(position, velocity) solver iterations for the implicit tendon model: PhysX's tendon limits need
some velocity iterations, or they pump energy into the wrist (8/0 with the explicit model)."""


def _implicit(cfg: ArticulationCfg, usd: str, prefix: str, arm: dict | None = None) -> ArticulationCfg:
    spawn = rh8d_spawn_cfg(usd)
    spawn.articulation_props.solver_position_iteration_count = IMPLICIT_SOLVER_ITERATIONS[0]
    spawn.articulation_props.solver_velocity_iteration_count = IMPLICIT_SOLVER_ITERATIONS[1]
    return cfg.replace(spawn=spawn, actuators={**(arm or {}), **rh8d_implicit_actuators(prefix)})


RH8D_RIGHT_IMPLICIT_CFG = _implicit(RH8D_RIGHT_CFG, 'rh8d_right_implicit.usd', 'r_')
"""The right hand with the implicit tendon model."""
RH8D_LEFT_IMPLICIT_CFG = _implicit(RH8D_LEFT_CFG, 'rh8d_left_implicit.usd', 'l_')
"""The left hand with the implicit tendon model."""
FRANKA_RH8D_RIGHT_IMPLICIT_CFG = _implicit(FRANKA_RH8D_RIGHT_CFG, 'franka_rh8d_right_implicit.usd', 'r_',
                                           FRANKA_ARM_ACTUATORS)
"""The Franka + right RH8D with the implicit tendon model."""
