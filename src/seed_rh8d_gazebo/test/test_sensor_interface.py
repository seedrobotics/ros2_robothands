#!/usr/bin/env python3
"""sensor_interface: the sensor driver's AllSensors stream from the
simulation's fingertip wrenches.

Feeds the node fingertip wrenches the way a simulation publishes them and
checks the AllSensors it makes of them (ids, axes, integer mN, abs / pitch
/ yaw as the driver computes them), that the hand's own
sensor_wrench_adapter - with the axis_map the hand launch gives it - turns
that stream back into the same wrenches, and the sensor_user_command
answers.

Needs ros2_sensor_pkg (a git submodule); skips without it.
"""
import importlib.util
import math
import subprocess
import sys
import time

from rh8d_test_support import Checks, Probe, main, ros_run, terminate, use_test_domain

use_test_domain(13)

if importlib.util.find_spec('ros2_sensor_pkg') is None:
    print('SKIP: ros2_sensor_pkg is not built (git submodule update --init '
          'src/ros2_sensor_pkg) - sensor_interface needs its messages.', flush=True)
    sys.exit(0)

from geometry_msgs.msg import WrenchStamped  # noqa: E402
from rcl_interfaces.msg import Log  # noqa: E402
from ros2_sensor_pkg.msg import AllSensors, SensorUserCommand  # noqa: E402

FINGERS = ('thumb', 'index', 'middle', 'ring', 'little')
HAND_AXIS_MAP = ['z', '-y', 'x']        # seed_hand_bringup hand.launch.py


def force_of(i):
    """A distinct fingertip-frame force per finger (mN), pressing (-x)."""
    return (-1500.0 - 100 * i, 250.0 + 10 * i, -40.0 + 3 * i)


def package_available(name):
    return subprocess.run(['ros2', 'pkg', 'prefix', name], capture_output=True).returncode == 0


class Feeder(Probe):

    def __init__(self, side):
        super().__init__(f'sensor_probe_{side}')
        self.side = side
        self.tp = 'L_' if side == 'left' else 'R_'
        self.msgs = []
        self.logs = []
        self.roundtrip = {}
        self.pubs = [self.create_publisher(
            WrenchStamped, f'/rh8d/{side}/fingertip/{f}/wrench', 10) for f in FINGERS]
        self.create_subscription(AllSensors, self.tp + 'AllSensors',
                                 lambda m: self.msgs.append((time.time(), m)), 50)
        self.create_subscription(Log, '/rosout', lambda m: self.logs.append(m.msg), 50)
        for f in FINGERS:
            self.create_subscription(
                WrenchStamped, f'/roundtrip/{f}/wrench',
                lambda m, f=f: self.roundtrip.__setitem__(f, m), 10)
        self.cmd = self.create_publisher(SensorUserCommand, self.tp + 'sensor_user_command', 10)

    def feed(self):
        for i, pub in enumerate(self.pubs):
            w = WrenchStamped()
            w.header.frame_id = f'{self.side[0]}_{FINGERS[i]}_fingertip'
            w.wrench.force.x, w.wrench.force.y, w.wrench.force.z = force_of(i)
            pub.publish(w)

    def feed_for(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            self.feed()
            self.spin(0.05)

    def rate(self, seconds=3.0):
        self.msgs.clear()
        self.feed_for(seconds)
        return len(self.msgs) / seconds


def check_stream(check, p):
    last = p.msgs[-1][1]
    check(last.length == 5 and [s.id for s in last.data] == [0, 1, 2, 3, 4],
          f'{p.tp}AllSensors: 5 sensors, ids 0-4 ({last.length}, {[s.id for s in last.data]})')
    check(all(s.is_present and s.is_3d for s in last.data), 'every sensor present and 3D')
    for i, s in enumerate(last.data):
        fx, fy, fz = force_of(i)
        # fingertip x = sensor z, fingertip y = -sensor y, fingertip z = sensor x
        want = (round(fz), round(-fy), round(fx))
        check((s.fx, s.fy, s.fz) == want,
              f'sensor {i} ({FINGERS[i]}): sensor axes ({s.fx}, {s.fy}, {s.fz}) == {want}')
        hxy = math.hypot(s.fx, s.fy)
        check(abs(s.abs - math.hypot(hxy, s.fz)) < 1e-9
              and abs(s.pitch - (math.pi / 2 - math.atan2(hxy, s.fz))) < 1e-9
              and abs(s.yaw - math.atan2(s.fy, s.fx)) < 1e-9,
              f'sensor {i}: abs {s.abs:.0f}, pitch {math.degrees(s.pitch):.1f}°, '
              f'yaw {math.degrees(s.yaw):.1f}° as the driver computes them')


def run():
    check = Checks('sensor_interface')
    for side in ('right', 'left'):
        check.section(side)
        node = ros_run('seed_rh8d_gazebo', 'sensor_interface.py', params={'side': side})
        p = Feeder(side)
        try:
            p.spin(2.0)
            check(not p.msgs, 'nothing published before the simulation is')
            p.feed_for(1.0)
            if not check(p.wait_until(lambda: (p.feed(), len(p.msgs) > 3)[1], 20,
                                      f'{p.tp}AllSensors'), f'{p.tp}AllSensors published'):
                print(terminate(node)[-2000:])
                continue
            check_stream(check, p)
        finally:
            p.destroy_node()
            log = terminate(node)
        check('Traceback' not in log, 'no errors in the node log')

    check.section('round trip through the hand\'s sensor_wrench_adapter')
    node = ros_run('seed_rh8d_gazebo', 'sensor_interface.py', params={'side': 'right'})
    adapter = None
    p = Feeder('right')
    try:
        if package_available('seed_hand_bringup'):
            remaps = {}
            for f in FINGERS:
                for t in ('wrench', 'wrench_display'):
                    remaps[f'/rh8d/right/fingertip/{f}/{t}'] = f'/roundtrip/{f}/{t}'
            adapter = ros_run('seed_hand_bringup', 'sensor_wrench_adapter',
                              params={'side': 'right', 'axis_map': HAND_AXIS_MAP,
                                      'tare_samples': 0},
                              remaps=remaps)
            ok = p.wait_until(lambda: (p.feed(), len(p.roundtrip) == 5)[1], 30,
                              'the adapter\'s wrenches')
            if check(ok, 'sensor_wrench_adapter (axis_map [z, -y, x]) reads the stream'):
                p.feed_for(0.5)
                for i, f in enumerate(FINGERS):
                    got = p.roundtrip[f].wrench.force
                    want = force_of(i)
                    check(max(abs(a - b) for a, b in zip((got.x, got.y, got.z), want)) <= 0.5,
                          f'{f}: ({got.x:.0f}, {got.y:.0f}, {got.z:.0f}) comes back as fed '
                          f'({want[0]:.0f}, {want[1]:.0f}, {want[2]:.0f})')
        else:
            check.info('seed_hand_bringup not built - round trip skipped')

        check.section('sensor_user_command')
        p.feed_for(1.0)
        r = p.rate()
        check(45 <= r <= 55, f'publishes at the driver\'s 50 Hz ({r:.1f} Hz)')
        cmd = SensorUserCommand(set_frequency=True, frequency=10)
        p.cmd.publish(cmd)
        p.feed_for(0.5)
        r = p.rate()
        check(8.5 <= r <= 11.5, f'set_frequency 10 -> {r:.1f} Hz')
        p.cmd.publish(SensorUserCommand(set_frequency=True, frequency=100))
        p.feed_for(0.5)
        r = p.rate()
        check(8.5 <= r <= 11.5, f'set_frequency 100 is refused, as by the driver ({r:.1f} Hz)')
        p.logs.clear()
        p.cmd.publish(SensorUserCommand(calibrate=True, diagnosis_request=True))
        p.feed_for(1.0)
        check(any('calibrated' in m for m in p.logs), 'calibrate is acknowledged in the log')
        check(any(m.startswith('#OK') for m in p.logs),
              'diagnosis_request answers on /rosout, where user_sample_4 reads it')
    finally:
        p.destroy_node()
        terminate(adapter)
        terminate(node)
    return check.report()


if __name__ == '__main__':
    main(run)
