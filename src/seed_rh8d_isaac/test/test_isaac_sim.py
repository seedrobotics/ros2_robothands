#!/usr/bin/env python3
"""seed_rh8d_isaac end to end: Isaac Sim (headless) behind the ROS interface.

Starts isaac.launch.py the way a user does and judges it only by what comes
back over ROS - the same topics, names and units as the real hand. Opt-in
(needs Isaac Sim, minutes to run):

    python3 src/seed_rh8d_isaac/test/test_isaac_sim.py [right|left]

Free air: clock, names, rest state, proximal-first closing from motor
commands alone, full closure, TF, the trajectory topic, the tick interface.
With a ball in front of the palm: palm IR, a blocked finger stalling its
motor (current over user_sample_7's 300 mA), fingertip contact force.
"""
import math
import os
import signal
import subprocess
import sys
import tempfile
import time

SIDE = sys.argv[1] if len(sys.argv) > 1 else 'right'
DOMAIN_BASE = int(os.environ.get('RH8D_TEST_DOMAIN_BASE', '88'))
os.environ['ROS_DOMAIN_ID'] = str(DOMAIN_BASE + (10 if SIDE == 'right' else 11))

import yaml  # noqa: E402
import rclpy  # noqa: E402
import tf2_ros  # noqa: E402
from ament_index_python.packages import get_package_share_directory  # noqa: E402
from geometry_msgs.msg import WrenchStamped  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402
from sensor_msgs.msg import JointState, Range  # noqa: E402
from seed_hand_msgs.msg import (AllJoints, AllMainBoards,  # noqa: E402
                                JointListSetSpeedPos, JointSetSpeedPos)
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint  # noqa: E402

# the simulator's parameters (defaults + the shipped config), for the stall torque
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'isaac'))
import rh8d_model  # noqa: E402
with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config',
                       'rh8d_isaac.yaml')) as _f:
    _CFG = rh8d_model.deep_merge(rh8d_model.DEFAULTS, yaml.safe_load(_f))
STALL = _CFG['flexion_motor']['stall_tension']
GEARING = _CFG['tendon']['gearing']

P = SIDE[0] + '_'
TP = 'L_' if SIDE == 'left' else 'R_'
FINGERS = ('thumb', 'index', 'middle', 'ring', 'little')
MOTORS = ['wrist_rotation_joint', 'wrist_adduction_joint', 'wrist_flexion_joint',
          'thumb_adduction_joint', 'thumb_flexion_joint', 'index_flexion_joint',
          'middle_flexion_joint', 'ring_little_flexion_joint']
FAILURES = []


def check(ok, message):
    print(('  PASS  ' if ok else '  FAIL  ') + message, flush=True)
    if not ok:
        FAILURES.append(message)
    return bool(ok)


def isaac_dir():
    d = os.environ.get('ISAAC_SIM_DIR', os.path.expanduser('~/isaacsim'))
    return d if os.path.isfile(os.path.join(d, 'python.sh')) else None


class Sim:
    """isaac.launch.py headless, with guaranteed teardown of its process group."""

    def __init__(self, **args):
        self.args = dict(side=SIDE, headless='true', isaac_sim_dir=isaac_dir(), **args)

    def __enter__(self):
        fd, self.log = tempfile.mkstemp(prefix='rh8d_isaac_', suffix='.log')
        cmd = ['ros2', 'launch', 'seed_rh8d_isaac', 'isaac.launch.py'] + \
              [f'{k}:={v}' for k, v in self.args.items()]
        print(f'  starting: {" ".join(cmd[2:])}  (log {self.log})', flush=True)
        self.proc = subprocess.Popen(cmd, stdout=os.fdopen(fd, 'w'),
                                     stderr=subprocess.STDOUT, start_new_session=True)
        return self

    def __exit__(self, *exc):
        try:
            os.killpg(self.proc.pid, signal.SIGINT)
            self.proc.wait(timeout=40)
        except subprocess.TimeoutExpired:
            os.killpg(self.proc.pid, signal.SIGKILL)
            self.proc.wait()
        except ProcessLookupError:
            pass
        return False

    def tail(self, n=30):
        with open(self.log) as f:
            for line in f.read().splitlines()[-n:]:
                print('  | ' + line[:200])


class Probe(Node):

    def __init__(self):
        super().__init__('isaac_sim_test')
        self.motors, self.joints, self.drv, self.board, self.ir, self.clock = {}, {}, {}, None, None, None
        self.wrench = {}
        self.create_subscription(JointState, 'motor_states', self._motors, 10)
        self.create_subscription(JointState, 'joint_states', self._joints, 10)
        self.create_subscription(AllJoints, TP + 'Joints',
                                 lambda m: self.drv.update({j.name: j for j in m.joints}), 10)
        self.create_subscription(AllMainBoards, TP + 'Main_Boards',
                                 lambda m: setattr(self, 'board', m.boards[0] if m.boards else None), 10)
        self.create_subscription(Range, f'/rh8d/{SIDE}/palm_ir/range',
                                 lambda m: setattr(self, 'ir', m), 10)
        self.create_subscription(Clock, '/clock', lambda m: setattr(self, 'clock', m.clock), 10)
        for f in FINGERS:
            self.create_subscription(WrenchStamped, f'/rh8d/{SIDE}/fingertip/{f}/wrench',
                                     lambda m, f=f: self.wrench.__setitem__(f, m), 10)
        self.pub_cmd = self.create_publisher(JointState, 'motor_commands', 10)
        self.pub_traj = self.create_publisher(JointTrajectory, 'hand_controller/joint_trajectory', 10)
        self.pub_tick = self.create_publisher(JointListSetSpeedPos, TP + 'speed_position', 10)
        self.tf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf, self)

    def _motors(self, m):
        self.motors = {n: (p, v, e) for n, p, v, e in zip(m.name, m.position, m.velocity, m.effort)}
        self.motor_names = list(m.name)

    def _joints(self, m):
        self.joints = dict(zip(m.name, m.position))
        self.joint_names = list(m.name)

    def spin(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def wait(self, predicate, timeout):
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if predicate():
                return True
        return False

    def command(self, **targets):
        js = JointState()
        js.name = [P + k for k in targets]
        js.position = [float(v) for v in targets.values()]
        self.pub_cmd.publish(js)

    def hold(self, seconds, **targets):
        """Command and keep commanding (motor_commands is level, not edge)."""
        end = time.time() + seconds
        while time.time() < end:
            self.command(**targets)
            self.spin(0.1)

    def closure(self, finger):
        """Tendon taken up / travel, as the simulator's tendon model counts it."""
        lower = rh8d_model.PHALANX_LOWER
        uppers = {'thumb': (0.8, 1.57, 0.4)}.get(finger, (1.57, 1.57, 1.0))
        q = [self.joints[f'{P}{finger}_{s}_joint'] for s in ('proximal', 'medial', 'distal')]
        return (sum(g * (x - lower) for g, x in zip(GEARING, q))
                / sum(g * (u - 0.03 - lower) for g, u in zip(GEARING, uppers)))

    def phalanges(self, finger):
        return [self.joints[f'{P}{finger}_{s}_joint'] for s in ('proximal', 'medial', 'distal')]

    def tip_distance(self, finger):
        t = self.tf.lookup_transform(P + 'palm', f'{P}{finger}_fingertip', rclpy.time.Time())
        v = t.transform.translation
        return math.sqrt(v.x ** 2 + v.y ** 2 + v.z ** 2)


def wait_up(probe, sim):
    up = probe.wait(lambda: probe.motors and probe.joints and probe.drv
                    and probe.ir is not None and len(probe.wrench) == 5, 300)
    if not check(up, 'simulation up: motor_states, joint_states, driver topics, sensors'):
        sim.tail()
    return up


def free_air(probe, sim):
    print('\n--- free air ---', flush=True)
    if not wait_up(probe, sim):
        return
    probe.spin(2.0)
    t0, w0 = probe.clock.sec + probe.clock.nanosec * 1e-9, time.time()
    probe.spin(3.0)
    rate = (probe.clock.sec + probe.clock.nanosec * 1e-9 - t0) / (time.time() - w0)
    check(0.8 < rate < 1.2, f'/clock runs at real time (x{rate:.2f})')
    check(probe.motor_names == [P + m for m in MOTORS], f'motor_states: the 8 motor axes {probe.motor_names}')
    check(len(probe.joint_names) == 19 and all(f'{P}{f}_distal_joint' in probe.joints for f in FINGERS),
          f'joint_states: all 19 joints ({len(probe.joint_names)})')

    check(all(abs(probe.closure(f)) < 0.02 for f in FINGERS), 'at rest every finger is open')
    check(abs(probe.ir.range - 0.255) < 1e-6 and probe.board.palm_ir_sensor == 255,
          f'palm IR, nothing in range: {probe.ir.range:.3f} m / {probe.board.palm_ir_sensor} mm')
    check(all(w.header.frame_id == f'{P}{f}_fingertip' for f, w in probe.wrench.items()),
          'fingertip wrenches stamped in the fingertip frames')
    check(all(abs(w.wrench.force.x) + abs(w.wrench.force.y) + abs(w.wrench.force.z) < 1e-6
              for w in probe.wrench.values()), 'fingertip forces are exactly zero in free air')
    d_open = probe.tip_distance('index')

    # Only the motor is commanded; the closing order comes from the physics.
    probe.hold(2.0, index_flexion_joint=0.3)
    prox, med, dist = probe.phalanges('index')
    m = probe.motors[P + 'index_flexion_joint']
    check(prox > 0.8 and med < 0.3 and dist < 0.1,
          f'closure 0.3: proximal first [{prox:.2f} {med:.2f} {dist:.2f}]')
    check(abs(m[0] - 0.3) < 0.01, f'motor_states: motor at the commanded 0.3 ({m[0]:.3f})')
    check(abs(probe.closure('index') - 0.3) < 0.03,
          f'the finger follows the tendon (closure {probe.closure("index"):.3f})')

    # 0.6 keeps the fingertip off the palm (past ~0.72 it curls into it)
    probe.hold(2.0, index_flexion_joint=0.6)
    prox, med, dist = probe.phalanges('index')
    check(prox > 1.5 and 0.15 < med < 1.2 and dist < 0.1,
          f'closure 0.6: proximal at its stop, medial following [{prox:.2f} {med:.2f} {dist:.2f}]')
    drv = probe.drv[P + 'index_flexion_joint']
    check(abs(drv.present_position - 2457) <= 25, f'{TP}Joints present_position {drv.present_position} (2457)')
    check(0 < drv.current < 300, f'free-air closing stays under the 300 mA grab threshold ({drv.current} mA)')

    # Full closure: the model's joint ranges let the tip curl into the palm,
    # so a full fist ends either fully closed or with the tip on the palm.
    probe.hold(2.0, index_flexion_joint=1.0)
    closure = probe.closure('index')
    pos, _, eff = probe.motors[P + 'index_flexion_joint']
    check(closure > 0.98 or (closure > 0.7 and abs(eff - STALL) < 0.1 * STALL),
          f'closure 1.0: a fist - finger closure {closure:.3f}, motor {pos:.3f} at {eff:.2f} N m')
    probe.spin(0.5)
    try:
        d_closed = probe.tip_distance('index')
        check(d_closed < d_open - 0.03, f'TF follows: palm->index tip {d_open*1000:.0f} -> {d_closed*1000:.0f} mm')
    except tf2_ros.TransformException as e:
        check(False, f'TF palm -> index fingertip: {e}')

    traj = JointTrajectory()
    traj.joint_names = [P + 'middle_proximal_joint']
    traj.points = [JointTrajectoryPoint(positions=[0.785])]
    for _ in range(20):
        probe.pub_traj.publish(traj)
        probe.spin(0.1)
    probe.spin(1.0)
    m = probe.motors[P + 'middle_flexion_joint'][0]
    check(abs(m - 0.5) < 0.01, f'joint_trajectory with a mimic leader: middle motor -> {m:.3f} (0.5)')

    msg = JointListSetSpeedPos()
    msg.joints.append(JointSetSpeedPos(name=P + 'wrist_flexion_joint', target_pos=3071, target_speed=0))
    probe.pub_tick.publish(msg)
    probe.spin(2.0)
    q = probe.joints[P + 'wrist_flexion_joint']
    check(abs(q - 0.3927) < 0.01, f'{TP}speed_position tick 3071 -> wrist flexion {q:.4f} rad (0.3927)')


def with_ball(probe, sim):
    print('\n--- ball in front of the palm ---', flush=True)
    if not wait_up(probe, sim):
        return
    probe.spin(2.0)
    check(0.010 < probe.ir.range < 0.016 and 10 <= probe.board.palm_ir_sensor <= 16,
          f'palm IR sees the ball surface: {probe.ir.range * 1000:.1f} mm / '
          f'{probe.board.palm_ir_sensor} mm (13 mm)')

    probe.hold(3.0, index_flexion_joint=1.0, middle_flexion_joint=1.0,
               ring_little_flexion_joint=1.0, thumb_flexion_joint=1.0)
    for name in ('index_flexion_joint', 'middle_flexion_joint'):
        pos, vel, eff = probe.motors[P + name]
        drv = probe.drv[P + name]
        # short of the commanded 1.0, at the stall torque (how far a finger
        # wraps before it stalls depends on the spring / tendon parameters)
        check(pos < 0.97 and abs(eff - STALL) < 0.1 * STALL,
              f'{name}: blocked by the ball, the motor stalls ({pos:.3f}, {eff:.2f} N m)')
        check(drv.current > 300, f'{name}: {drv.current} mA - over the 300 mA grab threshold')
    forces = {f: w.wrench.force for f, w in probe.wrench.items()}
    # in mN, as the real sensors
    pressed = {f: v for f, v in forces.items() if math.sqrt(v.x ** 2 + v.y ** 2 + v.z ** 2) > 500}
    check(pressed, 'fingertip pads on the ball report force: ' + ', '.join(
        f'{f} ({v.x:.0f}, {v.y:.0f}, {v.z:.0f}) mN' for f, v in forces.items()))
    # firm contacts only: a pad edge grazing the ball reports mostly shear
    firm = {f: v for f, v in pressed.items() if math.sqrt(v.x ** 2 + v.y ** 2 + v.z ** 2) > 1500}
    check(firm and all(v.x < 0 and abs(v.x) >= max(abs(v.y), abs(v.z)) * 0.5 for v in firm.values()),
          f'firm contacts ({", ".join(firm)}) push their pad along -x '
          '(pad normal = x, force on the pad)')

    probe.hold(2.0, index_flexion_joint=0.0, middle_flexion_joint=0.0,
               ring_little_flexion_joint=0.0, thumb_flexion_joint=0.0)
    check(all(probe.closure(f) < 0.05 for f in FINGERS), 'and the hand opens again')


def main():
    if isaac_dir() is None:
        print('SKIP: Isaac Sim not found (set ISAAC_SIM_DIR)', flush=True)
        return 0
    get_package_share_directory('seed_rh8d_isaac')
    print(f'=== seed_rh8d_isaac end to end ({SIDE}) ===', flush=True)
    rclpy.init()
    try:
        with Sim() as sim:
            probe = Probe()
            free_air(probe, sim)
            probe.destroy_node()
        ball = os.path.join(get_package_share_directory('seed_rh8d_isaac'),
                            'config', 'objects_grab_ball.yaml')
        with Sim(objects=ball) as sim:
            probe = Probe()
            with_ball(probe, sim)
            probe.destroy_node()
    finally:
        rclpy.try_shutdown()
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
