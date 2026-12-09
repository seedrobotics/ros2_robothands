"""The runner's observation/action plumbing (numpy only, no ROS, no Isaac Lab).

The layout itself is checked against the training environment by
seed_rh8d_isaaclab's scripts/export_deploy.py; these tests pin the history,
clipping and action conventions it relies on.
"""
import numpy as np
import pytest

from seed_rh8d_policy.deploy import ActionMapper, Deployment, ObservationBuilder, Signals

AXES = ['wrist_rotation_joint', 'wrist_adduction_joint', 'wrist_flexion_joint', 'thumb_adduction_joint',
        'thumb_flexion_joint', 'index_flexion_joint', 'middle_flexion_joint', 'ring_little_flexion_joint']
RANGES = {'wrist_rotation_joint': [-1.5708, 1.5708], 'wrist_adduction_joint': [-0.7854, 0.7854],
          'wrist_flexion_joint': [-0.7854, 0.7854], 'thumb_adduction_joint': [-0.6, 0.7854]}


def deployment(history=3):
    return Deployment({
        'policy_dt': 0.02,
        'actor_groups': [
            {'name': 'policy', 'terms': [{'name': 'object_pos_b', 'dim': 3, 'history': history},
                                         {'name': 'actions', 'dim': 9, 'history': history}]},
            {'name': 'proprio', 'terms': [{'name': 'joint_pos', 'dim': 1, 'history': history},
                                          {'name': 'hand_motor_pos', 'dim': 8, 'history': history},
                                          {'name': 'fingertip_force', 'dim': 15, 'history': history,
                                           'clip': [-20.0, 20.0]}]},
        ],
        'actions': [{'name': 'arm', 'kind': 'relative_joint_position', 'joints': ['j1'], 'scale': 0.1, 'dim': 1},
                    {'name': 'hand', 'kind': 'rh8d_hand', 'dim': 8, 'relative': True, 'relative_scale': 0.1}],
        'hand': {'side': 'right', 'motor_axes': AXES, 'passthrough': RANGES},
    })


def test_history_oldest_first_and_backfilled():
    dep = deployment()
    b = ObservationBuilder(dep)
    s = Signals(arm_q=np.zeros(1), arm_qd=np.zeros(1))
    s.object_pos = np.array([1.0, 2.0, 3.0])
    o1 = b.build(s)
    assert o1.shape == (dep.obs_dim,) == (3 * (3 + 9 + 1 + 8 + 15),)
    # a fresh history is filled with the first value (as Isaac Lab's CircularBuffer)
    np.testing.assert_allclose(o1[:9], [1, 2, 3] * 3)
    s.object_pos = np.array([4.0, 5.0, 6.0])
    o2 = b.build(s)
    np.testing.assert_allclose(o2[:9], [1, 2, 3, 1, 2, 3, 4, 5, 6])     # oldest first, per term


def test_units_and_clip():
    dep = deployment(history=1)
    b = ObservationBuilder(dep)
    s = Signals(arm_q=np.array([0.3]), arm_qd=np.zeros(1))
    s.hand_motor_pos = np.array([1.5708, 0.0, -0.7854, -0.6, 0.0, 0.5, 1.0, 0.25])
    s.fingertip_force_mN = np.full((5, 3), 30000.0)                    # 30 N: clipped to 20
    o = b.build(s)
    hand = o[3 + 9 + 1:3 + 9 + 1 + 8]
    np.testing.assert_allclose(hand, [1, 0, -1, -1, -1, 0, 1, -0.5], atol=1e-6)
    np.testing.assert_allclose(o[-15:], 20.0)


def test_actions():
    dep = deployment()
    m = ActionMapper(dep, arm_clip=1.0)
    m.reset(np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.5, 0.0, 1.0]))
    arm, hand = m.map(np.array([5.0] + [1.0] * 8), arm_q=np.array([0.2]))
    np.testing.assert_allclose(arm, [0.3])                             # clipped to 1 -> 0.1 rad
    assert hand[5] == pytest.approx(0.6)                               # index closure 0.5 + 0.1
    assert hand[7] == pytest.approx(1.0)                               # ring/little stays at its end
    assert hand[0] == pytest.approx(-1.5708 + 0.6 * 3.1416)            # wrist: middle + 10 % of range


def test_unknown_term_is_an_error():
    dep = deployment()
    dep.groups[0]['terms'].append({'name': 'object_point_cloud', 'dim': 3, 'history': 1})
    with pytest.raises(KeyError):
        ObservationBuilder(dep).build(Signals(arm_q=np.zeros(1), arm_qd=np.zeros(1)))
