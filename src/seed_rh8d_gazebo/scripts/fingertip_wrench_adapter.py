#!/usr/bin/env python3
"""Gazebo's fingertip force sensors on the real sensors' topics and units.

The gz force_torque sensors measure in N; the real fingertip sensors are
calibrated to mN (seed_hand_bringup's sensor_wrench_adapter publishes them
as they come), and the Isaac Sim hand publishes mN too. This node
republishes the bridged readings in mN, stamped in the fingertip frames,
on both topics the real adapter provides:

    gz force_torque --bridge--> /rh8d/<side>/fingertip/<finger>/wrench_raw  (N)
      --> fingertip_wrench_adapter --> .../wrench           (mN)
                                   --> .../wrench_display   (mN, what rh8d.rviz draws)

x is the pad normal, y/z shear, as before. Torque is 0, as on the real
3-axis sensors. The display stream carries the same values: the simulated
pad has none of the rubber hysteresis the real adapter clips from it.
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import WrenchStamped

FINGERS = ('thumb', 'index', 'middle', 'ring', 'little')


class FingertipWrenchAdapter(Node):

    def __init__(self):
        super().__init__('fingertip_wrench_adapter')
        side = self.declare_parameter('side', 'right').value
        if side not in ('left', 'right'):
            raise ValueError(f'side must be left or right, not {side!r}')
        self.scale = float(self.declare_parameter('scale', 1000.0).value)  # mN per N
        prefix = side[0] + '_'
        self.pubs = {}
        for finger in FINGERS:
            base = f'/rh8d/{side}/fingertip/{finger}/'
            self.pubs[finger] = (
                prefix + finger + '_fingertip',
                self.create_publisher(WrenchStamped, base + 'wrench', 10),
                self.create_publisher(WrenchStamped, base + 'wrench_display', 10))
            self.create_subscription(
                WrenchStamped, base + 'wrench_raw',
                lambda msg, f=finger: self.on_raw(f, msg), 10)

    def on_raw(self, finger, msg):
        frame, *pubs = self.pubs[finger]
        out = WrenchStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = frame
        f = msg.wrench.force
        out.wrench.force.x = self.scale * f.x
        out.wrench.force.y = self.scale * f.y
        out.wrench.force.z = self.scale * f.z
        for pub in pubs:
            pub.publish(out)


def main():
    rclpy.init()
    try:
        rclpy.spin(FingertipWrenchAdapter())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
