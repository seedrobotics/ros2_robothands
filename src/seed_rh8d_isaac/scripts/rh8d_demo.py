#!/usr/bin/env python3
"""A tour of the simulated RH8D over ROS 2: control, sensing, touching.

Start the simulation with the demo scene, then this, in a second terminal:

    ros2 launch seed_rh8d_isaac demo.launch.py side:=right livestream:=true
    ros2 run seed_rh8d_isaac rh8d_demo.py --side right

  1. find the hand and the interface it exposes
  2. read it: motors (aligned units, driver ticks, current), sensors
  3. direct servos through motor_commands: wrist and thumb abduction
  4. a tendon finger in free air: only the motor is commanded, the
     proximal -> medial -> distal closing order comes from the physics
  5. the trajectory topic, as the Gazebo controller / MoveIt would send it
  6. reach: tilt the wrist until the palm IR sensor sees the ball
  7. touch: press one fingertip onto it - pad force, motor stall, current
  8. grasp: close the hand around it - wrap, stalled motors, pad forces
  9. (--ticks) command through the driver's native tick topics, as the
     hardware user samples do

Everything goes through the same topics as on the real hand, but this
script is written for the simulation (it tilts the wrist into an object)
and refuses to run without it.
"""
import argparse
import math
import sys
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from geometry_msgs.msg import WrenchStamped
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from seed_hand_msgs.msg import (AllJoints, AllMainBoards, JointListSetSpeedPos,
                                JointSetSpeedPos)

FINGERS = ('thumb', 'index', 'middle', 'ring', 'little')
SEGMENTS = ('proximal', 'medial', 'distal')
DIRECT = ('wrist_rotation_joint', 'wrist_adduction_joint', 'wrist_flexion_joint',
          'thumb_adduction_joint')
FLEXION = ('thumb_flexion_joint', 'index_flexion_joint', 'middle_flexion_joint',
           'ring_little_flexion_joint')
MOTOR_OF = {'thumb': 'thumb_flexion_joint', 'index': 'index_flexion_joint',
            'middle': 'middle_flexion_joint', 'ring': 'ring_little_flexion_joint',
            'little': 'ring_little_flexion_joint'}
LOWER, MARGIN = 0.0, 0.03                    # phalanx open stop, closure-1 margin
UPPER = {'thumb': (0.8, 1.57, 0.4)}          # others: (1.57, 1.57, 1.0)
GRAB_MA = 300                                # user_sample_7's "stressed" current
ME = 'rh8d_demo'                             # tags our own motor_commands


def deg(rad):
    return math.degrees(rad)


class Hand(Node):
    """Everything the hand publishes, kept current by a background executor."""

    def __init__(self, side):
        super().__init__(ME)
        self.side = side
        self.p = side[0] + '_'
        self.tp = 'L_' if side == 'left' else 'R_'
        self.motors, self.joints, self.ticks, self.pads = {}, {}, {}, {}
        self.board = None
        self.foreign_commands = 0
        self.cmd = {a: 0.0 for a in DIRECT + FLEXION}     # what we last commanded

        self.create_subscription(JointState, 'motor_states', self._motors, 10)
        self.create_subscription(JointState, 'joint_states', self._joints, 10)
        self.create_subscription(AllJoints, self.tp + 'Joints',
                                 lambda m: self.ticks.update({j.name: j for j in m.joints}), 10)
        self.create_subscription(AllMainBoards, self.tp + 'Main_Boards',
                                 lambda m: setattr(self, 'board', m.boards[0] if m.boards else None), 10)
        for f in FINGERS:
            self.create_subscription(
                WrenchStamped, f'/rh8d/{side}/fingertip/{f}/wrench',
                lambda m, f=f: self.pads.__setitem__(
                    f, (m.wrench.force.x, m.wrench.force.y, m.wrench.force.z)), 10)
        self.create_subscription(JointState, 'motor_commands', self._command_seen, 10)

        self.pub_cmd = self.create_publisher(JointState, 'motor_commands', 10)
        self.pub_traj = self.create_publisher(JointTrajectory, 'hand_controller/joint_trajectory', 10)
        self.pub_tick = self.create_publisher(JointListSetSpeedPos, self.tp + 'speed_position', 10)

    # ── incoming ─────────────────────────────────────────────────────────────

    def _motors(self, m):
        self.motors = {n: (p, e) for n, p, e in zip(m.name, m.position, m.effort)}

    def _joints(self, m):
        self.joints = dict(zip(m.name, m.position))

    def _command_seen(self, m):
        if m.header.frame_id != ME:
            self.foreign_commands += 1

    # ── reading ──────────────────────────────────────────────────────────────

    def ready(self):
        return (self.motors and self.joints and self.ticks and self.board is not None
                and len(self.pads) == len(FINGERS))

    def motor(self, axis):
        """(position in aligned units, load in N m)"""
        return self.motors[self.p + axis]

    def tick(self, axis):
        return self.ticks[self.p + axis]

    def phalanges(self, finger):
        return [self.joints[f'{self.p}{finger}_{s}_joint'] for s in SEGMENTS]

    def closure(self, finger):
        uppers = UPPER.get(finger, (1.57, 1.57, 1.0))
        return (sum(q - LOWER for q in self.phalanges(finger))
                / sum(u - MARGIN - LOWER for u in uppers))

    def pad(self, finger):
        fx, fy, fz = self.pads.get(finger, (0.0, 0.0, 0.0))
        return fx, fy, fz, math.sqrt(fx * fx + fy * fy + fz * fz)

    def ir_mm(self):
        return self.board.palm_ir_sensor        # 255 = nothing in range

    # ── commanding ───────────────────────────────────────────────────────────

    def command(self, **axes):
        """motor_commands: flexion axes 0..1 closure, the others radians."""
        self.cmd.update(axes)
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.header.frame_id = ME
        js.name = [self.p + a for a in axes]
        js.position = [float(v) for v in axes.values()]
        self.pub_cmd.publish(js)

    def ramp(self, seconds, **targets):
        """Move smoothly from the last command to `targets`."""
        start = {a: self.cmd[a] for a in targets}
        steps = max(1, int(seconds * 50))
        for i in range(1, steps + 1):
            s = i / steps
            s = s * s * (3 - 2 * s)                 # ease in and out
            self.command(**{a: start[a] + (v - start[a]) * s for a, v in targets.items()})
            time.sleep(seconds / steps)


# ── presentation ────────────────────────────────────────────────────────────

def section(n, title, text=''):
    print(f'\n{"━" * 76}\n {n}. {title}\n{"━" * 76}')
    for line in text.strip().splitlines():
        print('   ' + line.strip())
    if text:
        print()


def pause(seconds):
    time.sleep(seconds)


# ── the tour ────────────────────────────────────────────────────────────────

def connect(hand):
    section(1, 'Finding the hand')
    deadline = time.time() + 120
    while not hand.ready() and time.time() < deadline:
        time.sleep(0.2)
    if not hand.ready():
        print('   Nothing answering. Start the simulation first:\n'
              f'     ros2 launch seed_rh8d_isaac demo.launch.py side:={hand.side}')
        return False
    deadline = time.time() + 10           # node names can trail the data
    while 'rh8d_isaac_sim' not in hand.get_node_names() and time.time() < deadline:
        time.sleep(0.2)
    if 'rh8d_isaac_sim' not in hand.get_node_names():
        print('   These topics are not coming from the Isaac Sim simulation - this\n'
              '   demo tilts the wrist into an object and is not for the real hand.')
        return False
    time.sleep(0.5)
    if hand.foreign_commands:
        print('   Something else is already commanding the hand on motor_commands\n'
              '   (the motor slider GUI, or driver_interface, which holds every motor\n'
              '   after any tick command). Restart the simulation and try again.')
        return False
    print(f'   Isaac Sim hand found ({hand.side}). What it offers over ROS 2:')
    for topic, what in (
            ('motor_commands', 'in: the 8 motors - ' + ', '.join(a[:-6] for a in DIRECT + FLEXION)),
            ('motor_states', 'motor positions back, plus their load (N m)'),
            ('joint_states', f'all {len(hand.joints)} joints (TF via robot_state_publisher)'),
            ('hand_controller/joint_trajectory', 'trajectories, as for the Gazebo controller'),
            (f'{hand.tp}speed_position, {hand.tp}Joints', "the driver's native tick interface"),
            (f'{hand.tp}Main_Boards', 'palm IR distance (mm)'),
            (f'/rh8d/{hand.side}/fingertip/*/wrench', '3D contact force on each fingertip pad (mN)')):
        print(f'     {topic:34s} {what}')
    hand.ramp(1.0, **{a: 0.0 for a in DIRECT + FLEXION})     # start from home
    pause(1.0)
    return True


def read_everything(hand):
    section(2, 'Reading the hand', """
        Each motor in the aligned units (finger closure 0..1, radians for the
        wrist and thumb abduction), the same motor in driver ticks with its
        current, and every sensor.""")
    print(f'   {"motor":28s} {"position":>9s} {"load N m":>9s} {"ticks":>6s} {"current mA":>11s}')
    for a in DIRECT + FLEXION:
        pos, load = hand.motor(a)
        t = hand.tick(a)
        unit = 'rad' if a in DIRECT else '   '
        print(f'   {a:28s} {pos:+7.3f}{unit} {load:+9.2f} {t.present_position:6d} {t.current:11d}')
    ir = hand.ir_mm()
    print(f'\n   palm IR: {ir} mm' + ('  (255 = nothing in range)' if ir == 255 else ''))
    print('   fingertip forces: ' + ', '.join(f'{f} {hand.pad(f)[3]:.0f} mN' for f in FINGERS))
    pause(2.0)


def direct_servos(hand):
    section(3, 'Wrist and thumb abduction through motor_commands', """
        These four motors each drive one joint directly: the command is the
        joint angle.""")
    for axis, moves in (('wrist_rotation_joint', (0.5, -0.5, 0.0)),
                        ('wrist_flexion_joint', (-0.4, 0.0)),
                        ('thumb_adduction_joint', (0.78, -0.6, 0.0))):
        for target in moves:
            hand.ramp(1.0, **{axis: target})
            pause(0.4)
            measured = hand.motor(axis)[0]
            print(f'   {axis:24s} commanded {deg(target):+6.1f} deg   measured {deg(measured):+6.1f} deg')
    pause(1.0)


def free_finger(hand):
    section(4, 'A tendon-driven finger in free air', """
        One motor reels in the index tendon; nothing tells the three joints
        what to do. Preloaded return springs make the proximal joint give way
        first, then the medial, then the distal - like the real finger.""")
    print(f'   {"motor":>6s} {"proximal":>9s} {"medial":>8s} {"distal":>8s} {"load N m":>9s} {"current":>8s}')
    for target in (0.15, 0.3, 0.45, 0.6, 0.7):
        hand.ramp(0.6, index_flexion_joint=target)
        pause(0.3)
        pos, load = hand.motor('index_flexion_joint')
        q = hand.phalanges('index')
        print(f'   {pos:6.2f} {deg(q[0]):8.0f}° {deg(q[1]):7.0f}° {deg(q[2]):7.0f}° '
              f'{load:9.2f} {hand.tick("index_flexion_joint").current:6d} mA')
    print('\n   The current is the motor working against the return springs - well under\n'
          f'   the {GRAB_MA} mA that user_sample_7 treats as "blocked".')
    hand.ramp(1.0, index_flexion_joint=0.0)
    pause(1.0)


def trajectory_topic(hand):
    section(5, 'The trajectory topic', """
        hand_controller/joint_trajectory takes motor names or phalanx joint
        names (e.g. what a planner sends for a mimic-coupled model). Phalanx
        angles become a closure for the finger's motor.""")
    p = hand.p
    traj = JointTrajectory()
    traj.joint_names = [p + 'index_proximal_joint', p + 'middle_proximal_joint']
    traj.points = [JointTrajectoryPoint(positions=[0.8, 0.8])]
    hand.pub_traj.publish(traj)
    pause(1.5)
    for f in ('index', 'middle'):
        print(f'   {f}_proximal_joint -> 0.80 rad:  {f} motor at closure '
              f'{hand.motor(MOTOR_OF[f])[0]:.2f} (0.80 / 1.57 rad)')
    traj.joint_names = [p + 'index_flexion_joint', p + 'middle_flexion_joint']
    traj.points = [JointTrajectoryPoint(positions=[0.0, 0.0])]
    hand.pub_traj.publish(traj)
    hand.cmd.update(index_flexion_joint=0.0, middle_flexion_joint=0.0)
    pause(1.5)
    print('   ... and motor names work too: both open again.')


def reach(hand):
    section(6, 'Reach: the palm IR sensor guides the wrist', """
        The wrist tilts forward a little at a time until the palm IR sensor
        reports something closer than 25 mm.""")
    flex, last_print = 0.0, None
    while flex < 0.8:
        flex += 0.01
        hand.command(wrist_flexion_joint=flex)
        time.sleep(0.04)
        ir = hand.ir_mm()
        band = 'nothing' if ir == 255 else ir // 10
        if band != last_print:
            last_print = band
            print(f'   wrist flexion {deg(flex):5.1f} deg   palm IR '
                  + ('nothing in range' if ir == 255 else f'{ir} mm'))
        if ir < 25:
            break
    if hand.ir_mm() >= 25:
        print('\n   Nothing within reach - was the simulation started with the demo scene\n'
              '   (demo.launch.py, or objects:=.../objects_demo.yaml)? Skipping the rest.')
        return False
    pause(0.5)
    print(f'\n   Object {hand.ir_mm()} mm in front of the palm - stopping here.')
    pause(1.0)
    return True


def touch(hand):
    section(7, 'Touch: one fingertip pressed onto the ball', """
        The middle finger closes in small steps. Watch the fingertip pad's 3D
        force (x is the pad normal: pressing gives negative x) and what the
        motor does once the finger is stopped by the ball.""")
    print(f'   {"command":>7s} {"motor":>6s} {"load N m":>9s} {"current":>8s}   '
          f'{"pad force fx, fy, fz (mN)":>27s} {"|F|":>7s}')
    contact = stalled = False
    target = 0.3
    hand.ramp(0.8, middle_flexion_joint=target)
    while target < 1.0 - 1e-9:
        target = round(target + 0.05, 2)
        hand.ramp(0.25, middle_flexion_joint=target)
        pause(0.2)
        pos, load = hand.motor('middle_flexion_joint')
        current = hand.tick('middle_flexion_joint').current
        fx, fy, fz, f = hand.pad('middle')
        note = ''
        if not contact and f > 500:
            contact, note = True, '  <- contact'
        elif contact and not stalled and current > GRAB_MA:
            stalled, note = True, '  <- motor stalls'
        print(f'   {target:7.2f} {pos:6.2f} {load:9.2f} {current:5d} mA   '
              f'({fx:7.0f}, {fy:7.0f}, {fz:7.0f}) {f:7.0f}{note}')
    pos, _ = hand.motor('middle_flexion_joint')
    print(f'\n   Commanded 1.00, the motor stopped at {pos:.2f}: it cannot wind the tendon\n'
          '   any further against the ball and holds at its torque limit. The current\n'
          f'   is above {GRAB_MA} mA - what user_sample_7 watches for to stop squeezing.')
    hand.ramp(1.0, middle_flexion_joint=0.0)
    pause(1.0)


def grasp(hand):
    section(8, 'Grasp: the whole hand around the ball', """
        Thumb across, then all four finger motors to full closure. Each finger
        stops where the ball stops it, and a finger blocked at one phalanx keeps
        curling at the next - the tendon wraps it around the object.""")
    hand.ramp(1.0, thumb_adduction_joint=0.78)
    hand.ramp(1.5, **{a: 1.0 for a in FLEXION})
    pause(1.5)
    print(f'   {"finger":7s} {"motor":>6s} {"load N m":>9s} {"current":>8s} '
          f'{"proximal":>9s} {"medial":>7s} {"distal":>7s} {"pad |F|":>10s}')
    for f in FINGERS:
        pos, load = hand.motor(MOTOR_OF[f])
        current = hand.tick(MOTOR_OF[f]).current
        q = hand.phalanges(f)
        print(f'   {f:7s} {pos:6.2f} {load:9.2f} {current:5d} mA {deg(q[0]):8.0f}° '
              f'{deg(q[1]):6.0f}° {deg(q[2]):6.0f}° {hand.pad(f)[3]:7.0f} mN')
    wraps = [f for f in FINGERS if hand.phalanges(f)[2] > hand.phalanges(f)[1] + 0.2]
    if wraps:
        print(f'\n   {", ".join(wraps)}: distal joint further closed than the medial - the\n'
              '   medial phalanx rests on the ball and the tendon carried on past it.')
    stalled = [a for a in FLEXION if hand.tick(a).current > GRAB_MA]
    print(f'   {len(stalled)} of 4 finger motors are stalled on the ball (> {GRAB_MA} mA).')
    pause(3.0)
    print('\n   Letting go.')
    hand.ramp(1.5, **{a: 0.0 for a in FLEXION})
    hand.ramp(1.0, thumb_adduction_joint=0.0)
    hand.ramp(2.0, wrist_flexion_joint=0.0)
    pause(1.0)
    print(f'   Back home; palm IR {hand.ir_mm()} mm.')


def ticks(hand):
    section(9, 'The driver\'s native tick interface', """
        <prefix>speed_position takes positions in ticks (0..4095) with a speed
        (0 = fastest, 1..1023 slow to fast) - the hardware's own protocol, as the
        seed_hand_driver user samples use it.""")
    msg = JointListSetSpeedPos()
    msg.joints.append(JointSetSpeedPos(name=hand.p + 'index_flexion_joint',
                                       target_pos=2800, target_speed=60))
    hand.pub_tick.publish(msg)
    for _ in range(8):
        pause(0.4)
        t = hand.tick('index_flexion_joint')
        print(f'   index: target {t.target_position} ticks, present {t.present_position:4d}, '
              f'current {t.current:4d} mA, moving {t.moving}')
    msg.joints[0].target_pos, msg.joints[0].target_speed = 0, 0
    hand.pub_tick.publish(msg)
    pause(1.5)
    print('\n   Note: from the first tick command on, driver_interface holds every motor\n'
          '   at its tick target (like the servo bus does), overriding motor_commands.\n'
          '   Restart the simulation before running this demo again.')


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--side', default='right', choices=['left', 'right'])
    parser.add_argument('--ticks', action='store_true',
                        help='finish by commanding through the native tick topics '
                             '(restart the simulation before the next run)')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])

    rclpy.init()
    hand = Hand(args.side)
    executor = SingleThreadedExecutor()
    executor.add_node(hand)
    threading.Thread(target=executor.spin, daemon=True).start()
    try:
        if not connect(hand):
            return 1
        read_everything(hand)
        direct_servos(hand)
        free_finger(hand)
        trajectory_topic(hand)
        if reach(hand):
            touch(hand)
            grasp(hand)
        if args.ticks:
            ticks(hand)
        section('✓', 'Done', """
            Everything above went through the hand's ROS 2 topics - the same ones a
            controller, a planner or the hardware samples use.""")
        return 0
    except KeyboardInterrupt:
        print('\n   Interrupted - opening the hand.')
        hand.ramp(1.0, **{a: 0.0 for a in FLEXION + DIRECT})
        return 1
    finally:
        executor.shutdown()
        hand.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
