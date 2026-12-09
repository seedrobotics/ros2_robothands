"""The RH8D's motor axes and joint ranges - one copy for every node.

    from seed_rh8d_description import hand_model as hm

The joint limits mirror urdf/rh8d_finger.xacro and urdf/rh8d_macro.xacro;
test/test_hand_model.py checks them against the generated URDF, so the two
can't drift apart. Names here carry no side prefix (r_ / l_): add
joint_prefix(side) where a node needs full joint names.

The hand has 8 motors:

  direct axes   wrist rotation / adduction / flexion and thumb adduction -
                one servo per joint, commanded in radians (PASSTHROUGH).
  flexion axes  thumb / index / middle / ring+little - each winds the tendon
                of one finger (ring and little share a spool), commanded as
                a closure 0 (open) .. 1 (closed) (FLEXION_MOTORS).
"""

FINGERS = ('thumb', 'index', 'middle', 'ring', 'little')
SEGMENTS = ('proximal', 'medial', 'distal')

# direct axis -> (lower, upper) joint limit, rad
PASSTHROUGH = {
    'wrist_rotation_joint': (-1.5708, 1.5708),
    'wrist_adduction_joint': (-0.7854, 0.7854),
    'wrist_flexion_joint': (-0.7854, 0.7854),
    'thumb_adduction_joint': (-0.6, 0.7854),
}

# phalanx upper limits per finger: (proximal, medial, distal), rad
PHALANX_UPPER = {
    'thumb': (0.8, 1.57, 0.4),
    'index': (1.57, 1.57, 1.0),
    'middle': (1.57, 1.57, 1.0),
    'ring': (1.57, 1.57, 1.0),
    'little': (1.57, 1.57, 1.0),
}
# a finger can't bend back past straight (the Gazebo build alone adds slack
# below this for dartsim, see rh8d_finger.xacro)
PHALANX_LOWER = 0.0

# Commands stay this far inside the joint limits, and closure 1.0 stops this
# far short of each phalanx's upper limit (dartsim pins a joint parked
# exactly on a limit).
LIMIT_MARGIN = 0.03

# flexion motor axis -> the fingers whose tendons it winds
FLEXION_MOTORS = {
    'thumb_flexion_joint': ('thumb',),
    'index_flexion_joint': ('index',),
    'middle_flexion_joint': ('middle',),
    'ring_little_flexion_joint': ('ring', 'little'),
}
# finger -> its flexion motor axis
MOTOR_OF = {f: axis for axis, fingers in FLEXION_MOTORS.items() for f in fingers}

# the 8 motor axes in bus order (the driver YAMLs: main board first, then these)
MOTOR_AXES = list(PASSTHROUGH) + list(FLEXION_MOTORS)
BUS_ORDER = ['main_board'] + MOTOR_AXES
BASE_ID = {'right': 30, 'left': 40}        # bus ID of the main board
TICK_MAX = 4095                            # motor position range 0..TICK_MAX


def joint_prefix(side):
    """'right' -> 'r_' (joint names)."""
    return side[0] + '_'


def topic_prefix(side):
    """'right' -> 'R_' (the driver's topic names)."""
    return side[0].upper() + '_'


def phalanx_joints(finger):
    """The finger's three joint names, proximal to distal (no prefix)."""
    return [f'{finger}_{s}_joint' for s in SEGMENTS]


def chain(finger):
    """[(joint name, upper limit), ...] proximal to distal (no prefix)."""
    return list(zip(phalanx_joints(finger), PHALANX_UPPER[finger]))


def chains(axis):
    """The phalanx chains a flexion axis drives (two for ring_little)."""
    return [chain(f) for f in FLEXION_MOTORS[axis]]


def axis_range(axis):
    """A motor axis's range in its unit: rad for a direct axis, 0..1 closure."""
    return PASSTHROUGH.get(axis, (0.0, 1.0))


AXIS_RANGES = {axis: axis_range(axis) for axis in MOTOR_AXES}
