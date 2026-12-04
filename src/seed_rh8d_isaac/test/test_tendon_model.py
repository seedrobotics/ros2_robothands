#!/usr/bin/env python3
"""rh8d_model on its own - no Isaac Sim, no ROS.

The tendon / motor model is plain python so its rules can be checked
exactly: pull-only tension, the shared ring+little spool, stall and
back-drive, the closure convention shared with the rest of the workspace,
and the trajectory semantics copied from aligned_interface.
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'isaac'))

import rh8d_model as m  # noqa: E402

FAILURES = []


def check(ok, message):
    print(('  PASS  ' if ok else '  FAIL  ') + message, flush=True)
    if not ok:
        FAILURES.append(message)


def close(a, b, tol=1e-9):
    return abs(a - b) <= tol


def pose(prefix, finger, angles):
    return dict(zip(m.phalanx_joints(prefix, finger), angles))


def test_tendon_geometry():
    print('\n--- tendon geometry ---')
    t = m.Tendon('r_', 'index')
    open_q = pose('r_', 'index', [m.PHALANX_LOWER] * 3)
    check(close(t.length(open_q), 0.0), 'length 0 with every joint on its open stop')
    # closure 1.0 = every joint limit_margin short of its upper limit, the
    # same convention as rh8d_coupling_node / driver_interface
    full = pose('r_', 'index', [u - m.LIMIT_MARGIN for u in m.UPPER['index']])
    check(close(t.length(full), t.travel), 'closure 1.0 reels in exactly the travel')
    expected = sum(u - m.LIMIT_MARGIN - m.PHALANX_LOWER for u in m.UPPER['index'])
    check(close(t.travel, expected), f'travel {t.travel:.4f} rad')
    geared = m.Tendon('r_', 'thumb', gearing=(2.0, 1.0, 0.5))
    q = pose('r_', 'thumb', [0.1, 0.2, 0.3])
    lo = m.PHALANX_LOWER
    check(close(geared.length(q), 2 * (0.1 - lo) + (0.2 - lo) + 0.5 * (0.3 - lo)),
          'gearing weights each joint (moment arm)')
    check(close(geared.rate({j: 1.0 for j in geared.joints}), 3.5), 'rate uses the gearing')


def make_motor(fingers=('index',), stiffness=20.0, stall=1.6, speed=2.0, damping=0.0):
    tendons = [m.Tendon('r_', f) for f in fingers]
    return m.TendonMotor('r_x', tendons, stiffness, speed, stall, damping)


def test_pull_only():
    print('\n--- pull-only tendon ---')
    motor = make_motor()
    t = motor.tendons[0]
    motor.reset(0.5)
    r = 0.5 * motor.travel
    q = pose('r_', 'index', [m.PHALANX_LOWER] * 3)      # finger open, motor at 0.5
    motor.set_target(0.5)
    motor.step(0.001, q)
    want = min(20.0 * (r - t.length(q)), 1.6)
    check(close(motor.tension, want), f'taut: T = k (r - L), capped at stall ({motor.tension:.3f})')
    torques = motor.joint_torques()
    check(all(close(v, motor.tension) for v in torques.values()) and len(torques) == 3,
          'every joint of the finger feels the same tension')
    # pushed closed past the motor: the tendon goes slack, no push
    q_closed = pose('r_', 'index', [1.5, 1.5, 0.9])
    motor.step(0.001, q_closed)
    check(motor.tension == 0.0, 'finger closed past the motor: slack, zero tension')
    check(all(v == 0.0 for v in motor.joint_torques().values()), 'a slack tendon pushes nothing')


def test_speed_and_stall():
    print('\n--- motor speed, stall, back-drive ---')
    motor = make_motor(speed=2.0)
    motor.reset(0.0)
    motor.set_target(1.0)
    free = pose('r_', 'index', [m.PHALANX_LOWER] * 3)
    # follow the motor exactly: no load, so only the speed limit applies
    for _ in range(100):
        follow = {j: m.PHALANX_LOWER for j in motor.tendons[0].joints}
        follow[motor.tendons[0].joints[0]] += motor.position * motor.travel
        motor.step(0.001, follow)
    check(close(motor.position, 0.2, 1e-9), f'speed-limited: 0.1 s at 2/s -> {motor.position:.4f}')
    check(close(motor.velocity, 2.0, 1e-9), f'velocity reported in closure/s ({motor.velocity:.3f})')

    # blocked finger: it never moves, the motor stalls where T = stall
    motor.reset(0.0)
    motor.set_target(1.0)
    for _ in range(2000):
        motor.step(0.001, free)
    stall_pos = (1.6 / 20.0) / motor.travel
    check(close(motor.position, stall_pos, 1e-9),
          f'blocked: stalls at T = stall ({motor.position:.4f} = {stall_pos:.4f})')
    check(close(motor.tension, 1.6, 1e-9), f'stall tension {motor.tension:.3f} N m')

    # something drags the finger open past the stall: the motor yields
    motor.reset(0.5)
    motor.set_target(0.5)
    motor.step(0.001, free)
    check(motor.position < 0.5 and close(motor.tension, 1.6, 1e-9),
          f'back-driven beyond stall: motor yields to {motor.position:.4f}')


def test_shared_spool():
    print('\n--- ring + little on one spool ---')
    motor = make_motor(fingers=('ring', 'little'), stall=1.6)
    motor.reset(0.0)
    motor.set_target(1.0)
    q = {}
    q.update(pose('r_', 'ring', [m.PHALANX_LOWER] * 3))
    q.update(pose('r_', 'little', [m.PHALANX_LOWER] * 3))
    for _ in range(3000):
        motor.step(0.001, q)
    check(close(motor.tension, 1.6, 1e-9) and close(motor.tensions[0], motor.tensions[1]),
          f'both blocked: the stall torque is shared ({motor.tensions[0]:.3f} each)')
    # ring free to close (follows the spool), little blocked
    motor.reset(0.0)
    motor.set_target(1.0)
    for _ in range(3000):
        q.update(pose('r_', 'ring', [m.PHALANX_LOWER + motor.position * motor.travel,
                                     m.PHALANX_LOWER, m.PHALANX_LOWER]))
        motor.step(0.001, q)
    check(motor.tensions[1] > motor.tensions[0],
          f'little blocked, ring free: the blocked tendon carries the load '
          f'({motor.tensions[1]:.3f} vs {motor.tensions[0]:.3f})')
    check(motor.tension <= 1.6 + 1e-9, 'never more than the stall torque in total')
    for lengths in ([0.0, 0.0], [0.0, 0.05], [0.3, 0.01, 0.02]):
        r = m.spool_limit(lengths, 20.0, 1.6)
        total = sum(20.0 * max(0.0, r - l) for l in lengths)
        check(close(total, 1.6, 1e-9), f'spool_limit {lengths} -> r={r:.4f}, total tension {total:.3f}')


def test_damping():
    print('\n--- tendon damping ---')
    motor = make_motor(damping=0.05, stall=100.0)
    motor.reset(0.3)
    motor.set_target(0.3)
    t = motor.tendons[0]
    q = pose('r_', 'index', [m.PHALANX_LOWER + 0.3 * t.travel - 0.01,
                             m.PHALANX_LOWER, m.PHALANX_LOWER])
    qd = {j: 0.0 for j in t.joints}
    motor.step(0.001, q, qd)
    static = motor.tension
    qd[t.joints[0]] = 2.0               # finger closing toward the motor
    motor.step(0.001, q, qd)
    check(close(motor.tension, static - 0.05 * 2.0, 1e-9),
          f'damping opposes the relative motion ({static:.3f} -> {motor.tension:.3f})')


def test_servo_and_springs():
    print('\n--- direct servos, return springs ---')
    s = m.DirectServo('r_wrist_flexion_joint', -0.7854, 0.7854, 6.0, 100.0, 4.0, 30.0)
    s.reset(0.0)
    s.set_target(2.0)
    check(close(s.target, 0.7854), 'targets clamp to the joint range')
    s.step(0.01)
    check(close(s.command, 0.06), f'drive target slews at max_speed ({s.command:.3f})')
    check(close(s.effort(0.0, 0.0), 6.0), 'effort = drive torque')
    check(close(s.effort(-1.0, 0.0), 30.0), 'effort saturates at max_effort')
    target = m.spring_target(0.15, 0.3)
    check(close(0.15 * (m.PHALANX_LOWER - target), 0.3),
          'spring target presses the open stop with the preload')


def test_trajectory_targets():
    print('\n--- hand_controller/joint_trajectory semantics (as aligned_interface) ---')
    t = m.trajectory_targets('r_', ['r_index_flexion_joint', 'r_wrist_flexion_joint'], [0.4, 0.2])
    check(t == {'r_index_flexion_joint': 0.4, 'r_wrist_flexion_joint': 0.2},
          'motor-axis names pass through')
    names = m.phalanx_joints('r_', 'middle')
    t = m.trajectory_targets('r_', names, [1.57, 0.785, 0.0])
    check(close(t['r_middle_flexion_joint'], (1.57 + 0.785) / (1.57 + 1.57 + 1.0)),
          'phalanx names fold into sum(pos) / sum(upper)')
    t = m.trajectory_targets('r_', ['r_middle_proximal_joint'], [0.785])
    check(close(t['r_middle_flexion_joint'], 0.5), 'mimic leader alone: pos / its upper')
    t = m.trajectory_targets('r_', ['r_little_proximal_joint', 'r_ring_proximal_joint'], [0.0, 1.57])
    check(close(t['r_ring_little_flexion_joint'], 0.5), 'ring and little feed the shared motor')
    t = m.trajectory_targets('r_', ['r_index_proximal_joint', 'r_index_flexion_joint'], [1.5, 0.1])
    check(t == {'r_index_flexion_joint': 0.1}, 'an explicit motor axis wins over the estimate')
    t = m.trajectory_targets('r_', ['l_index_proximal_joint', 'r_bogus_joint'], [1.0, 1.0])
    check(t == {}, 'other prefixes and unknown names are ignored')


def test_motor_panel():
    print('\n--- motor_description panel ---')
    urdf = m.motor_panel_urdf('r_', True)
    for axis in m.MOTOR_AXES:
        check(f'name="r_{axis}"' in urdf, f'slider for r_{axis}')
    split = m.motor_panel_urdf('r_', False)
    check('r_ring_flexion_joint' in split and 'r_little_flexion_joint' in split
          and 'r_ring_little_flexion_joint' not in split,
          'couple_ring_little:=false splits the ring+little slider')


def test_quaternions():
    print('\n--- frame rotation ---')
    q = (0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4))   # 90 deg about z
    v = m.quat_rotate(q, (1.0, 0.0, 0.0))
    check(all(close(a, b, 1e-12) for a, b in zip(v, (0.0, 1.0, 0.0))), 'rotate x by 90 deg about z -> y')
    w = m.quat_rotate_inverse(q, v)
    check(all(close(a, b, 1e-12) for a, b in zip(w, (1.0, 0.0, 0.0))), 'inverse rotation undoes it')
    q2 = (0.2, -0.4, 0.1, 0.8)
    n = math.sqrt(sum(c * c for c in q2))
    q2 = tuple(c / n for c in q2)
    v = (0.3, -1.2, 2.0)
    back = m.quat_rotate_inverse(q2, m.quat_rotate(q2, v))
    check(all(close(a, b, 1e-12) for a, b in zip(back, v)), 'round trip on an arbitrary rotation')


def run_loop(phys_cost, render_cost, pacer=None, seconds=20.0, chunk=0.01, rate=30.0):
    """The simulator's main loop on a simulated clock: step `chunk` of physics
    (costing phys_cost of wall time), maybe draw a frame (render_cost), sleep
    until real time. pacer=None replays the old "period since last frame" rule."""
    wall = sim = 0.0
    frames, last = 0, -1.0
    while sim < seconds:
        wall += phys_cost
        sim += chunk
        if pacer is None:
            since = wall - last
            draw = since >= 1.0 / rate and (sim >= wall or since >= 0.2)
        else:
            draw = pacer.due(wall, lag=wall - sim)
        if draw:
            wall += render_cost
            frames += 1
            last = wall - render_cost
        wall = max(wall, sim)             # pace to real time
    return frames / seconds, sim / wall


def test_render_pacing():
    print('\n--- viewport frame pacing ---')
    fps_old, _ = run_loop(0.0047, 0.006)
    check(fps_old < 27, f'old rule: 30 fps target rounds to 10 ms chunks -> {fps_old:.1f} fps (the bug)')
    fps, rt = run_loop(0.0047, 0.006, m.RenderPacer(30.0))
    check(abs(fps - 30.0) < 0.5 and rt > 0.99, f'frame grid: {fps:.1f} fps at x{rt:.2f} real time')
    fps, rt = run_loop(0.0047, 0.006, m.RenderPacer(60.0))
    check(abs(fps - 60.0) < 1.0 and rt > 0.99, f'60 fps target that fits: {fps:.1f} fps at x{rt:.2f}')
    fps, rt = run_loop(0.0047, 0.03, m.RenderPacer(30.0))
    check(rt > 0.95 and 5.0 <= fps < 30.0,
          f'overloaded (30 ms frames): real time kept (x{rt:.2f}), frames drop to {fps:.1f} fps')
    fps, rt = run_loop(0.012, 0.006, m.RenderPacer(30.0))
    check(fps >= 4.9, f'physics alone slower than real time: still >= 5 fps ({fps:.1f}, x{rt:.2f})')


def test_parameters():
    print('\n--- parameters: config file, motor currents ---')
    import yaml
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config',
                        'rh8d_isaac.yaml')
    with open(path) as f:
        shipped = yaml.safe_load(f)
    merged = m.deep_merge(m.DEFAULTS, shipped)
    for key in m.DEFAULTS:
        check(merged[key] == m.DEFAULTS[key],
              f'config/rh8d_isaac.yaml documents the defaults: {key}')
    check(m.deep_merge(m.DEFAULTS, {'servos': {'wrist_rotation_joint': {'max_effort': 1.0}}})
          ['servos']['wrist_rotation_joint']['stall_current'] == 1600.0
          and m.DEFAULTS['servos']['wrist_rotation_joint']['max_effort'] == 0.63,
          'deep_merge overrides one key, keeps its siblings and leaves DEFAULTS alone')

    cur = m.current_per_effort(m.DEFAULTS)
    check(sorted(cur) == sorted(m.MOTOR_AXES),
          f'a current factor for each of the 8 motor axes ({len(cur)})')
    check(close(cur['index_flexion_joint'], 1750 / 0.42, 1e-6)
          and close(cur['wrist_flexion_joint'], 1600 / 0.63, 1e-6),
          f'stall current / stall torque: fingers {cur["index_flexion_joint"]:.0f}, '
          f'wrist {cur["wrist_flexion_joint"]:.0f} mA per N m')

    # A closed finger in free air: every joint at its closure-1.0 angle, held
    # by the tendon against its spring - the motor's load is the largest of
    # those spring torques. The Seed user samples treat > 300 mA as a grasp.
    # Each joint needs tension = spring torque / its gearing.
    sp = m.DEFAULTS['springs']['fingers']
    g = m.DEFAULTS['tendon']['gearing']
    upper = m.UPPER['index']
    tension = [(sp['preload'][i] + sp['stiffness'][i] * (upper[i] - m.LIMIT_MARGIN - m.PHALANX_LOWER))
               / g[i] for i in range(3)]
    ma = max(tension) * cur['index_flexion_joint']
    check(ma < 250, f'a closed finger in free air loads its motor {max(tension):.3f} N m = '
                    f'{ma:.0f} mA, under the 300 mA grab threshold')
    start = [sp['preload'][i] / g[i] for i in range(3)]
    check(start[0] < start[1] < start[2] < m.DEFAULTS['flexion_motor']['stall_tension'],
          f'tension to leave the open stop rises proximal -> distal ({[round(s, 4) for s in start]}) '
          'and stays under the stall')


def main():
    print('=== rh8d_model (Isaac tendon / motor model) ===')
    for test in (test_tendon_geometry, test_pull_only, test_speed_and_stall,
                 test_shared_spool, test_damping, test_servo_and_springs,
                 test_trajectory_targets, test_motor_panel, test_quaternions,
                 test_render_pacing, test_parameters):
        test()
    print('=' * 70)
    if FAILURES:
        print(f'{len(FAILURES)} FAILURE(S):')
        for f in FAILURES:
            print('  - ' + f)
        return 1
    print('ALL CHECKS PASSED')
    return 0


if __name__ == '__main__':
    sys.exit(main())
