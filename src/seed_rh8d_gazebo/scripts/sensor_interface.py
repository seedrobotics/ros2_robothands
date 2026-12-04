#!/usr/bin/env python3
"""The fingertip sensor driver's topics on a simulation.

On the hand, the FTS fingertip sensors reach ROS through ros2_sensor_pkg's
read_publish_sensor_node:

    <L_|R_>AllSensors            ros2_sensor_pkg/AllSensors, 50 Hz: per sensor
                                 integer fx, fy, fz (calibrated to mN) on the
                                 sensor's own axes, plus abs / pitch / yaw
    <L_|R_>sensor_user_command   ros2_sensor_pkg/SensorUserCommand: calibrate,
                                 set frequency, diagnosis, ...

and seed_hand_bringup's sensor_wrench_adapter turns AllSensors into
/rh8d/<side>/fingertip/<finger>/wrench (mN, fingertip frame). The
simulations publish that processed form directly. This node is the
adapter's mirror, so code written against the sensor driver (the
ros2_sensor_pkg user samples, ...) runs against a simulation unchanged:

    /rh8d/<side>/fingertip/<finger>/wrench --> sensor_interface --> <L_|R_>AllSensors
    <L_|R_>sensor_user_command             --> sensor_interface (answered in the log)

axis_map and finger_order are the adapter's parameters with the same
meaning and defaults as the hand launch uses them (axis_map ['z', '-y', 'x']:
fingertip x - the pad normal - is the sensor's z, so pressing a pad gives
negative z), applied backwards.

The simulated sensors are perfect: no rest offset (calibrate has nothing
to remove), no noise, every sensor present and 3D. Don't also run
sensor_wrench_adapter on a simulation: it would publish the wrench topics
the simulation already publishes.
"""
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import WrenchStamped
from ros2_sensor_pkg.msg import AllSensors, LoneSensor, SensorUserCommand

FINGERS = ['thumb', 'index', 'middle', 'ring', 'little']
AXES = {'x': 0, 'y': 1, 'z': 2}
# the driver's publish timer, and the firmware's shortest period (20 ms)
MAX_RATE = 50.0


def parse_axis_map(axis_map):
    """As sensor_wrench_adapter: ['z', '-y', 'x'] -> [(sensor axis, sign), ...]
    for fingertip x, y, z."""
    if len(axis_map) != 3:
        raise ValueError('axis_map needs exactly 3 entries')
    remap = []
    for spec in axis_map:
        sign = -1.0 if spec.startswith('-') else 1.0
        remap.append((AXES[spec.lstrip('-')], sign))
    if sorted(src for src, _ in remap) != [0, 1, 2]:
        raise ValueError(f'axis_map {list(axis_map)} must use each sensor axis once')
    return remap


def to_sensor_axes(force, remap):
    """Fingertip-frame force -> sensor axes (the adapter's remap, inverted)."""
    raw = [0.0, 0.0, 0.0]
    for value, (src, sign) in zip(force, remap):
        raw[src] = sign * value
    return raw


def cart2sph(x, y, z):
    """As the sensor driver: (abs, pitch = elevation, yaw = azimuth)."""
    hxy = math.hypot(x, y)
    return math.hypot(hxy, z), math.pi / 2 - math.atan2(hxy, z), math.atan2(y, x)


class SensorInterface(Node):

    def __init__(self):
        super().__init__('sensor_interface')
        side = self.declare_parameter('side', 'right').value
        if side not in ('left', 'right'):
            raise ValueError(f'side must be left or right, not {side!r}')
        self.order = list(self.declare_parameter('finger_order', FINGERS).value)
        self.remap = parse_axis_map(
            self.declare_parameter('axis_map', ['z', '-y', 'x']).value)
        rate = float(self.declare_parameter('rate', MAX_RATE).value)
        prefix = 'L_' if side == 'left' else 'R_'

        self.forces = {}        # sensor id -> latest fingertip-frame force (mN)
        for sid, finger in enumerate(self.order):
            self.create_subscription(
                WrenchStamped, f'/rh8d/{side}/fingertip/{finger}/wrench',
                lambda m, sid=sid: self.forces.__setitem__(
                    sid, (m.wrench.force.x, m.wrench.force.y, m.wrench.force.z)),
                10)
        self.pub = self.create_publisher(AllSensors, prefix + 'AllSensors', 10)
        self.create_subscription(SensorUserCommand, prefix + 'sensor_user_command',
                                 self.on_command, 10)
        self.timer = None
        self.set_rate(rate)
        self.get_logger().info(
            f'publishing {prefix}AllSensors from /rh8d/{side}/fingertip/<finger>/wrench, '
            f'ids 0-{len(self.order) - 1} = {self.order}, axis_map '
            f'{list(self.get_parameter("axis_map").value)}, {self.rate:g} Hz')

    def set_rate(self, rate):
        if self.timer is not None:
            self.destroy_timer(self.timer)
        self.rate = rate
        self.timer = self.create_timer(1.0 / rate, self.publish)

    def publish(self):
        if not self.forces:
            return      # nothing from the simulation yet
        msg = AllSensors()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.length = len(self.order)
        for sid in range(len(self.order)):
            raw = to_sensor_axes(self.forces.get(sid, (0.0, 0.0, 0.0)), self.remap)
            s = LoneSensor()
            s.id = sid
            s.fx, s.fy, s.fz = (int(round(v)) for v in raw)
            s.abs, s.pitch, s.yaw = cart2sph(s.fx, s.fy, s.fz)
            s.is_present = True
            s.is_3d = True
            msg.data.append(s)
        self.pub.publish(msg)

    def on_command(self, msg):
        """Answer as the driver logs them; nothing in the sim needs changing."""
        log = self.get_logger()
        if msg.calibrate:
            log.info('Sensors calibrated (simulation: no rest offset to remove)')
        if msg.setepoch:
            log.info(f'Command sent to set epoch to {msg.epoch_sec},{msg.epoch_msec} '
                     '(simulation: stamps follow the ROS clock)')
        if msg.diagnosis_request:
            log.info(f'#OK simulated FTS sensors: {len(self.order)} x 3D, ids '
                     f'0-{len(self.order) - 1} = {", ".join(self.order)}, mN, '
                     f'{self.rate:g} Hz')
        if msg.set_frequency:
            if msg.frequency <= 0:
                log.warn('Frequency must be > 0')
            elif msg.frequency > MAX_RATE:
                log.info('Tried to change frequency above the limit. '
                         'Try again with a value between 1 and 50')
            else:
                self.set_rate(float(msg.frequency))
                log.info(f'Sensor frequency set to {msg.frequency}')
        if msg.raw_string:
            log.info(f'Command {msg.raw} sent (simulation: ignored)')


def main():
    rclpy.init()
    try:
        rclpy.spin(SensorInterface())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
