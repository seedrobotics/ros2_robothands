#!/usr/bin/env python3
"""Run an Isaac Lab-trained RH8D policy on a real (or simulated) arm + hand.

    ros2 launch seed_rh8d_policy policy_runner.launch.py deploy_dir:=<exported dir>

<deploy_dir> holds policy.pt (rsl_rl TorchScript export) and deploy.json
(written by seed_rh8d_isaaclab's scripts/export_deploy.py). The node starts
DISABLED: it builds observations and evaluates the policy at the policy rate
and logs, but sends nothing until enabled:

    ros2 service call /rh8d_policy_runner/enable std_srvs/srv/SetBool "{data: true}"

Inputs
  arm          <arm_joint_states>  sensor_msgs/JointState (the deploy.json arm joints)
  hand         motor_states        sensor_msgs/JointState, aligned units (seed_hand_driver's
                                   aligned interface, or either simulation)
               <tp>Joints          seed_hand_msgs/AllJoints - motor currents, mA
               /rh8d/<side>/fingertip/<finger>/wrench  geometry_msgs/WrenchStamped, mN
  object       <object_pose>       geometry_msgs/PoseStamped (your pose estimator); any
                                   frame tf2 can transform into <root_frame>
  target       <target_pose>       geometry_msgs/PoseStamped, optional - else the
                                   target_position parameter (root frame)
Outputs (only while enabled)
  arm          <arm_command>       std_msgs/Float64MultiArray (a ros2_control forward
                                   position controller) or trajectory_msgs/JointTrajectory
  hand         motor_commands      sensor_msgs/JointState, aligned units

Safety: commands stop when any input is older than stale_timeout; the arm
action is clipped to +-arm_clip (the policy's raw output is unbounded); the
hand command starts from the hand's present position when enabled.
"""
import os
import time

import numpy as np
import rclpy
import torch
from geometry_msgs.msg import PoseStamped, WrenchStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from seed_hand_msgs.msg import AllJoints
from seed_rh8d_description import hand_model as hm

from .deploy import ActionMapper, Deployment, ObservationBuilder, Signals

FINGERS = ('thumb', 'index', 'middle', 'ring', 'little')


class PolicyRunner(Node):

    def __init__(self):
        super().__init__('rh8d_policy_runner')
        p = self.declare_parameter
        deploy_dir = os.path.expanduser(p('deploy_dir', '').value)
        if not deploy_dir:
            raise SystemExit('set deploy_dir (the policy export with policy.pt and deploy.json)')
        self.dep = Deployment(os.path.join(deploy_dir, 'deploy.json'))
        self.policy = torch.jit.load(os.path.join(deploy_dir, 'policy.pt'), map_location='cpu').eval()
        self.side = p('side', self.dep.hand.get('side', 'right')).value
        self.jp = hm.joint_prefix(self.side)
        tp = hm.topic_prefix(self.side)
        self.root_frame = p('root_frame', self.dep.raw.get('root_frame', 'panda_link0')).value
        self.stale = p('stale_timeout', 0.2).value
        self.command_type = p('arm_command_type', 'array').value          # array | trajectory
        target = p('target_position', [0.5, 0.0, 0.45]).value
        self.builder = ObservationBuilder(self.dep)
        self.mapper = ActionMapper(self.dep, arm_clip=p('arm_clip', 1.0).value)
        self.enabled = False
        self.sig = Signals(target_pose=np.array(list(target) + [0.0, 0.0, 0.0, 1.0]))
        self.sig.arm_q = np.zeros(len(self.dep.arm_joints()))
        self.sig.arm_qd = np.zeros(len(self.dep.arm_joints()))
        self.seen = {}
        self.axes = [self.jp + a for a in self.dep.hand['motor_axes']]

        # tf2 for object poses not given in the root frame (optional dependency)
        try:
            import tf2_geometry_msgs  # noqa: F401
            from tf2_ros import Buffer, TransformListener
            self.tf = Buffer()
            self._tfl = TransformListener(self.tf, self)
        except ImportError:
            self.tf = None

        self.create_subscription(JointState, p('arm_joint_states', '/joint_states').value, self.on_arm, 10)
        self.create_subscription(JointState, 'motor_states', self.on_motors, 10)
        self.create_subscription(AllJoints, tp + 'Joints', self.on_currents, 10)
        for i, f in enumerate(FINGERS):
            self.create_subscription(WrenchStamped, f'/rh8d/{self.side}/fingertip/{f}/wrench',
                                     lambda m, i=i: self.on_wrench(i, m), 10)
        self.create_subscription(PoseStamped, p('object_pose', '/object_pose').value, self.on_object, 10)
        self.create_subscription(PoseStamped, p('target_pose', '/target_pose').value, self.on_target, 10)
        arm_topic = p('arm_command', '/arm_position_controller/commands').value
        self.pub_arm = self.create_publisher(
            JointTrajectory if self.command_type == 'trajectory' else Float64MultiArray, arm_topic, 10)
        self.pub_hand = self.create_publisher(JointState, 'motor_commands', 10)
        self.create_service(SetBool, '~/enable', self.on_enable)
        self.create_timer(self.dep.policy_dt, self.tick)
        self.get_logger().info(
            f'policy {deploy_dir}: {self.dep.obs_dim} observations, {self.dep.action_dim} actions at '
            f'{1.0 / self.dep.policy_dt:.0f} Hz; arm {self.dep.arm_joints()}; hand {self.side}. '
            'DISABLED - call ~/enable to send commands.')

    # ── inputs ───────────────────────────────────────────────────────────

    def _mark(self, key):
        self.seen[key] = time.monotonic()

    def on_arm(self, msg):
        idx = {n: i for i, n in enumerate(msg.name)}
        joints = self.dep.arm_joints()
        if not all(j in idx for j in joints):
            return
        self.sig.arm_q = np.array([msg.position[idx[j]] for j in joints])
        if len(msg.velocity) == len(msg.name):
            self.sig.arm_qd = np.array([msg.velocity[idx[j]] for j in joints])
        self._mark('arm')

    def on_motors(self, msg):
        idx = {n: i for i, n in enumerate(msg.name)}
        if all(a in idx for a in self.axes):
            self.sig.hand_motor_pos = np.array([msg.position[idx[a]] for a in self.axes])
            self._mark('hand')

    def on_currents(self, msg):
        cur = {j.name: j.current for j in msg.joints}
        if all(a in cur for a in self.axes):
            self.sig.hand_motor_current_mA = np.array([cur[a] for a in self.axes], dtype=float)
            self._mark('current')

    def on_wrench(self, i, msg):
        f = msg.wrench.force
        self.sig.fingertip_force_mN[i] = (f.x, f.y, f.z)
        self._mark(f'force{i}')

    def _in_root(self, msg):
        if msg.header.frame_id in ('', self.root_frame):
            return msg.pose
        if self.tf is None:
            raise RuntimeError(f'pose in {msg.header.frame_id}, root is {self.root_frame}, and tf2 is not available')
        return self.tf.transform(msg, self.root_frame).pose

    def on_object(self, msg):
        try:
            pose = self._in_root(msg)
        except Exception as e:  # noqa: BLE001 - tf lookups raise several types
            self.get_logger().warn(f'object pose: {e}', throttle_duration_sec=2.0)
            return
        self.sig.object_pos = np.array([pose.position.x, pose.position.y, pose.position.z])
        o = pose.orientation
        self.sig.object_quat = np.array([o.x, o.y, o.z, o.w])
        self._mark('object')

    def on_target(self, msg):
        try:
            pose = self._in_root(msg)
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'target pose: {e}', throttle_duration_sec=2.0)
            return
        o = pose.orientation
        self.sig.target_pose = np.array([pose.position.x, pose.position.y, pose.position.z, o.x, o.y, o.z, o.w])

    def on_enable(self, req, res):
        if req.data and not self.enabled:
            # a fresh episode: history refilled from the present state, hand command from where it is
            self.builder.reset()
            self.mapper.reset(self.sig.hand_motor_pos)
        self.enabled = req.data
        res.success, res.message = True, 'enabled' if self.enabled else 'disabled'
        self.get_logger().info(res.message)
        return res

    # ── the policy step ──────────────────────────────────────────────────

    def tick(self):
        need = ['arm', 'hand', 'current', 'object'] + [f'force{i}' for i in range(5)]
        now = time.monotonic()
        stale = [k for k in need if now - self.seen.get(k, -1e9) > self.stale]
        if stale:
            self.get_logger().warn(f'waiting for {stale}', throttle_duration_sec=2.0)
            return
        obs = self.builder.build(self.sig)
        with torch.no_grad():
            action = self.policy(torch.from_numpy(obs)[None])[0].numpy().astype(float)
        self.builder.last_action = action
        arm_target, hand_cmd = self.mapper.map(action, self.sig.arm_q)
        if not self.enabled:
            return
        if arm_target is not None:
            if self.command_type == 'trajectory':
                msg = JointTrajectory(joint_names=self.dep.arm_joints())
                dt = self.dep.policy_dt
                msg.points = [JointTrajectoryPoint(
                    positions=arm_target.tolist(),
                    time_from_start=rclpy.duration.Duration(seconds=dt).to_msg())]
            else:
                msg = Float64MultiArray(data=arm_target.tolist())
            self.pub_arm.publish(msg)
        if hand_cmd is not None:
            js = JointState(name=self.axes, position=hand_cmd.tolist())
            js.header.stamp = self.get_clock().now().to_msg()
            self.pub_hand.publish(js)


def main(args=None):
    rclpy.init(args=args)
    node = PolicyRunner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
