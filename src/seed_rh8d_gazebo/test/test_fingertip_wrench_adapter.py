#!/usr/bin/env python3
"""fingertip_wrench_adapter: Gazebo's N readings out in the real sensors' mN.

Feeds the node raw wrenches the way the gz bridge does and checks what it
republishes: scaled to mN, stamped in the fingertip frame, torque dropped,
on both .../wrench and .../wrench_display, for each finger and side.
"""
from geometry_msgs.msg import WrenchStamped

from rh8d_test_support import Checks, Probe, main, ros_run, terminate, use_test_domain

use_test_domain(12)

FINGERS = ('thumb', 'index', 'middle', 'ring', 'little')


def run():
    check = Checks('fingertip_wrench_adapter')
    for side in ('right', 'left'):
        check.section(side)
        node = ros_run('seed_rh8d_gazebo', 'fingertip_wrench_adapter.py',
                       params={'side': side})
        probe = Probe(f'wrench_probe_{side}')
        got = {}
        raw = {}
        try:
            for finger in FINGERS:
                base = f'/rh8d/{side}/fingertip/{finger}/'
                raw[finger] = probe.create_publisher(WrenchStamped, base + 'wrench_raw', 10)
                for topic in ('wrench', 'wrench_display'):
                    probe.create_subscription(
                        WrenchStamped, base + topic,
                        lambda m, k=(finger, topic): got.__setitem__(k, m), 10)

            def send():
                for i, finger in enumerate(FINGERS):
                    msg = WrenchStamped()
                    msg.header.stamp.sec = 7
                    msg.header.frame_id = 'rh8d::some_gz_sensor_frame'
                    msg.wrench.force.x = -1.5 - i
                    msg.wrench.force.y = 0.25
                    msg.wrench.force.z = 0.004
                    msg.wrench.torque.x = 0.1
                    raw[finger].publish(msg)
                return len(got) == 2 * len(FINGERS)

            if not check(probe.wait_until(send, 30, 'the adapter to answer'),
                         'every finger answers on wrench and wrench_display'):
                print(terminate(node)[-2000:])
                continue
            p = side[0] + '_'
            for i, finger in enumerate(FINGERS):
                for topic in ('wrench', 'wrench_display'):
                    m = got[(finger, topic)]
                    f, t = m.wrench.force, m.wrench.torque
                    check(abs(f.x - (-1500.0 - 1000.0 * i)) < 1e-6 and abs(f.y - 250.0) < 1e-6
                          and abs(f.z - 4.0) < 1e-6,
                          f'{finger}/{topic}: N -> mN ({f.x:.0f}, {f.y:.0f}, {f.z:.0f})')
                    check(m.header.frame_id == p + finger + '_fingertip'
                          and m.header.stamp.sec == 7,
                          f'{finger}/{topic}: in {m.header.frame_id}, stamp kept')
                    check(t.x == t.y == t.z == 0.0, f'{finger}/{topic}: torque 0')
        finally:
            probe.destroy_node()
            terminate(node)
    return check.report()


if __name__ == '__main__':
    main(run)
