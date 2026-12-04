"""RH8D in Isaac Sim, behind the workspace's ROS 2 interface.

Runs under Isaac Sim's own python - isaac.launch.py starts it as

    $ISAAC_SIM_DIR/python.sh rh8d_isaac_sim.py --urdf <expanded urdf> --side right ...

It stands in for the hand AND seed_hand_driver's aligned_interface, i.e. it
speaks the same topics, names and units the real hand does through that
node (and that Gazebo does through rh8d_coupling_node):

  sub  motor_commands                    sensor_msgs/JointState   one entry per
                                         motor axis; flexion 0..1 closure, wrist /
                                         thumb adduction rad
  sub  hand_controller/joint_trajectory  trajectory_msgs/JointTrajectory
                                         motor-axis or phalanx names (closure
                                         estimate, as aligned_interface)
  pub  motor_states                      sensor_msgs/JointState   motor positions
                                         (flexion: shaft, i.e. encoder), velocity,
                                         effort = load (N m)
  pub  joint_states                      sensor_msgs/JointState   all 19 joints
  pub  /rh8d/<side>/fingertip/<finger>/wrench[_display]
                                         geometry_msgs/WrenchStamped, mN, in
                                         <p><finger>_fingertip; torque = 0
  pub  /rh8d/<side>/palm_ir/range        sensor_msgs/Range, 0.255 m = no echo
  pub  /clock                            simulation time
  pub  motor_description (latched)       slider-panel URDF for motor_gui

Only motor commands go in; how each finger's travel splits over its
phalanges is the physics' business (see rh8d_isaac_hand / rh8d_model).
The tick-level driver topics (R_Joints, R_speed_position, ...) come from
seed_rh8d_gazebo's driver_interface.py on top of this, as in Gazebo.
"""
import argparse
import ctypes
import os
import signal
import sys
import time

# Shutdown: SIGINT and SIGTERM both end the main loop cleanly - installed
# explicitly, since a process started in the background may inherit SIGINT
# as ignored. Later signals are ignored so they can't interrupt the close.
_stopping = False


def _request_stop(signum, frame):
    global _stopping
    if not _stopping:
        _stopping = True
        raise KeyboardInterrupt


signal.signal(signal.SIGINT, _request_stop)
signal.signal(signal.SIGTERM, _request_stop)
# If our parent (python.sh) dies, get a SIGTERM rather than live on as an
# orphan holding the GPU (PR_SET_PDEATHSIG).
try:
    ctypes.CDLL('libc.so.6', use_errno=True).prctl(1, signal.SIGTERM)
except (OSError, AttributeError):
    pass


def launcher_alive(pid):
    """run_isaac.sh exports its parent (ros2 launch) as RH8D_LAUNCHER_PID."""
    if not pid:
        return True
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        pass
    return True

parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
parser.add_argument('--urdf', required=True, help='expanded URDF, finger_coupling:=independent')
parser.add_argument('--side', default='right', choices=['left', 'right'])
parser.add_argument('--config', default='', help='YAML overriding rh8d_isaac_hand.DEFAULTS')
parser.add_argument('--objects', default='', help='YAML/JSON list of extra scene objects')
parser.add_argument('--couple-ring-little', default='true')
parser.add_argument('--headless', action='store_true')
parser.add_argument('--livestream', action='store_true',
                    help='no local window; stream the UI over WebRTC '
                         '(Isaac Sim WebRTC Streaming Client, signal port 49100)')
parser.add_argument('--public-ip', default='',
                    help='with --livestream: IP announced for the media stream, for '
                         'viewers on another network (e.g. the Tailscale IP)')
parser.add_argument('--realtime', type=float, default=1.0,
                    help='sim seconds per wall second; 0 = as fast as possible')
parser.add_argument('--publish-rate', type=float, default=100.0, help='Hz')
parser.add_argument('--render-rate', type=float, default=30.0, help='Hz (GUI only)')
parser.add_argument('--cache-dir', default=os.path.expanduser('~/.cache/seed_rh8d_isaac'))
parser.add_argument('--package', action='append', default=[], metavar='NAME:PATH',
                    help='ROS package root for package:// URIs (repeatable)')
args, _unknown = parser.parse_known_args()

from isaacsim import SimulationApp  # noqa: E402  (must precede omni imports)

# Viewport display flags (omni.kit.viewport.window legacy displayOptions):
# Isaac's usual 3286 (grid, outlines, meshes, lights, ...) plus the HUD's
# FPS (1 << 0) and resolution (1 << 3) readouts.
DISPLAY_OPTIONS = 3286 | (1 << 0) | (1 << 3)

if args.livestream:
    # headless app that still draws its UI, for the WebRTC stream
    simulation_app = SimulationApp({'headless': True, 'hide_ui': False,
                                    'width': 1280, 'height': 720,
                                    'display_options': DISPLAY_OPTIONS})
else:
    simulation_app = SimulationApp({'headless': args.headless,
                                    'display_options': DISPLAY_OPTIONS})
RENDER = args.livestream or not args.headless

# Fingertip forces go out in mN, the unit the real sensors are calibrated to
# (and what rh8d.rviz's arrow scale is sized for); the physics works in N.
MN_PER_N = 1000.0

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import isaacsim.core.experimental.utils.app as app_utils  # noqa: E402
import omni.timeline  # noqa: E402
import yaml  # noqa: E402
from isaacsim.core.rendering_manager import RenderingManager  # noqa: E402
from isaacsim.core.simulation_manager import SimulationManager  # noqa: E402

import rh8d_isaac_hand  # noqa: E402
import rh8d_model as model  # noqa: E402

# ROS 2: the system install when the launching shell sourced one (python.sh
# keeps it), otherwise the libraries bundled with the bridge extension.
app_utils.enable_extension('isaacsim.ros2.bridge')
if args.livestream:
    # As Isaac's own isaacsim.exp.full.streaming.kit, set before the extension
    # starts: follow the client's window size (without it a resize is refused
    # and the client's reconnect hits NVST_R_BUSY), client draws the cursor.
    # Not copied: quitOnSessionEnded - closing the viewer must not end the sim.
    simulation_app.set_setting('/app/window/drawMouse', False)
    simulation_app.set_setting('/app/livestream/allowResize', True)
    simulation_app.set_setting('/exts/omni.kit.livestream.app/primaryStream/allowDynamicResize', True)
    simulation_app.set_setting('/exts/omni.kit.livestream.app/primaryStream/streamType', 'webrtc')
    simulation_app.set_setting('/exts/omni.kit.livestream.app/primaryStream/signalPort', 49100)
    simulation_app.set_setting('/exts/omni.kit.livestream.app/primaryStream/streamPort', 47998)
    if args.public_ip:
        # Fixed address offered to the client for the media (UDP 47998);
        # empty leaves it to ICE, which can pick an address the viewer
        # can't reach (the LAN IP when the viewer comes in over Tailscale).
        simulation_app.set_setting('/exts/omni.kit.livestream.app/primaryStream/publicIp',
                                   args.public_ip)
    app_utils.enable_extension('omni.kit.livestream.app')
simulation_app.update()

import rclpy  # noqa: E402
import rclpy.executors  # noqa: E402
import rclpy.signals  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile  # noqa: E402
from builtin_interfaces.msg import Time  # noqa: E402
from geometry_msgs.msg import WrenchStamped  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402
from sensor_msgs.msg import JointState, Range  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from trajectory_msgs.msg import JointTrajectory  # noqa: E402


def load_yaml(path):
    if not path:
        return {}
    with open(path) as f:
        return yaml.safe_load(f) or {}


def stamp(t):
    # round once, in integer nanoseconds: rounding the fraction separately
    # turns 127.9999999997 into 127 s + 0 ns, a full second backwards
    ns = int(round(t * 1e9))
    return Time(sec=ns // 1000000000, nanosec=ns % 1000000000)


# ── scene objects ───────────────────────────────────────────────────────────

def add_objects(stage, objects):
    """Primitives for the hand to touch: sphere / box / cylinder.

    {shape, pos: [x,y,z], radius | size: [x,y,z] | radius+height,
     mass (0 or absent: static), friction}
    """
    from pxr import Gf, UsdGeom, UsdPhysics, UsdShade
    for i, o in enumerate(objects):
        path = o.get('path', f'/World/Objects/object_{i}')
        shape = o.get('shape', 'sphere')
        if shape == 'sphere':
            g = UsdGeom.Sphere.Define(stage, path)
            g.CreateRadiusAttr(float(o.get('radius', 0.025)))
        elif shape == 'cylinder':
            g = UsdGeom.Cylinder.Define(stage, path)
            g.CreateRadiusAttr(float(o.get('radius', 0.02)))
            g.CreateHeightAttr(float(o.get('height', 0.1)))
            g.CreateAxisAttr(o.get('axis', 'Z'))
        elif shape == 'box':
            g = UsdGeom.Cube.Define(stage, path)
            g.CreateSizeAttr(1.0)
        else:
            raise ValueError(f'unknown object shape "{shape}"')
        xf = UsdGeom.Xformable(g)
        xf.AddTranslateOp().Set(Gf.Vec3d(*[float(v) for v in o.get('pos', [0, 0, 0])]))
        if shape == 'box':
            xf.AddScaleOp().Set(Gf.Vec3f(*[float(v) for v in o.get('size', [0.05] * 3)]))
        g.CreateDisplayColorAttr([Gf.Vec3f(*o.get('color', [0.8, 0.35, 0.1]))])
        prim = g.GetPrim()
        UsdPhysics.CollisionAPI.Apply(prim)
        mass = float(o.get('mass', 0.0))
        if mass > 0:
            UsdPhysics.RigidBodyAPI.Apply(prim)
            UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(mass)
        mu = float(o.get('friction', 1.0))
        mat = UsdShade.Material.Define(stage, path + '_material')
        api = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
        api.CreateStaticFrictionAttr(mu)
        api.CreateDynamicFrictionAttr(mu)
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(
            mat, UsdShade.Tokens.strongerThanDescendants, 'physics')


# ── ROS node ────────────────────────────────────────────────────────────────

class RosInterface:

    def __init__(self, hand, side):
        self.hand = hand
        p = hand.p
        self.node = rclpy.create_node('rh8d_isaac_sim')
        self.log = self.node.get_logger()
        n = self.node
        n.create_subscription(JointState, 'motor_commands', self.on_motor_commands, 10)
        n.create_subscription(JointTrajectory, 'hand_controller/joint_trajectory',
                              self.on_trajectory, 10)
        self.pub_clock = n.create_publisher(Clock, '/clock', 10)
        self.pub_joints = n.create_publisher(JointState, 'joint_states', 10)
        self.pub_motors = n.create_publisher(JointState, 'motor_states', 10)
        self.pub_ir = n.create_publisher(Range, f'/rh8d/{side}/palm_ir/range', 10)
        self.pub_wrench = {}
        for f in model.FINGERS:
            base = f'/rh8d/{side}/fingertip/{f}/'
            self.pub_wrench[f] = (n.create_publisher(WrenchStamped, base + 'wrench', 10),
                                  n.create_publisher(WrenchStamped, base + 'wrench_display', 10))
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        n.create_publisher(String, 'motor_description', latched).publish(
            String(data=model.motor_panel_urdf(p, hand.couple)))
        self._warned = set()
        self.executor = rclpy.executors.SingleThreadedExecutor()
        self.executor.add_node(n)

    def spin(self, budget=10):
        """Handle up to `budget` ready callbacks, without blocking."""
        for _ in range(budget):
            self.executor.spin_once(timeout_sec=0.0)

    def _unknown(self, name):
        if name not in self._warned:
            self._warned.add(name)
            self.log.warn(f'no motor axis "{name}" - ignored (motor axes: '
                          f'{", ".join(model.MOTOR_AXES)} with prefix "{self.hand.p}")')

    def on_motor_commands(self, msg):
        for name, pos in zip(msg.name, msg.position):
            if not self.hand.set_motor_target(name, pos):
                self._unknown(name)

    def on_trajectory(self, msg):
        if not msg.points:
            return
        targets = model.trajectory_targets(self.hand.p, msg.joint_names,
                                           msg.points[-1].positions)
        for name, value in targets.items():
            self.hand.set_motor_target(name, value)

    def publish(self, t):
        hand = self.hand
        st = stamp(t)
        self.pub_clock.publish(Clock(clock=st))

        names, pos, vel, eff = hand.joint_states()
        js = JointState(name=names, position=pos, velocity=vel, effort=eff)
        js.header.stamp = st
        self.pub_joints.publish(js)

        names, pos, vel, eff = hand.motor_states()
        ms = JointState(name=names, position=pos, velocity=vel, effort=eff)
        ms.header.stamp = st
        self.pub_motors.publish(ms)

        for finger, force in hand.fingertip_forces().items():
            w = WrenchStamped()
            w.header.stamp = st
            w.header.frame_id = hand.pad_link(finger)
            w.wrench.force.x, w.wrench.force.y, w.wrench.force.z = (
                MN_PER_N * f for f in force)
            for pub in self.pub_wrench[finger]:
                pub.publish(w)

        c = hand.cfg['palm_ir']
        r = Range()
        r.header.stamp = st
        r.header.frame_id = f'{hand.p}palm_ir'
        r.radiation_type = Range.INFRARED
        r.field_of_view = 0.05
        r.min_range = float(c['min_range'])
        r.max_range = float(c['no_echo'])
        r.range = hand.palm_ir_range()
        self.pub_ir.publish(r)


# ── main ────────────────────────────────────────────────────────────────────

def frame_hand():
    """Point the viewport at the hand (palm faces -y, fingers up +z); the
    default camera sits metres away from a 30 cm hand."""
    try:
        from isaacsim.core.rendering_manager import ViewportManager
        ViewportManager.set_camera_view('/OmniverseKit_Persp', eye=[0.32, -0.42, 0.40],
                                        target=[0.0, 0.0, 0.25])
    except Exception as e:   # cosmetic only
        print(f'could not set the viewport camera: {e}')


def main():
    cfg = load_yaml(args.config)
    objects = load_yaml(args.objects) if args.objects else cfg.get('objects', [])
    if isinstance(objects, dict):
        objects = objects.get('objects', [])
    couple = args.couple_ring_little.lower() in ('1', 'true', 'yes')
    packages = dict(item.split(':', 1) for item in args.package)

    # keep our signal handlers (rclpy would install its own over them)
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    log = print

    usd = rh8d_isaac_hand.import_urdf(args.urdf, args.cache_dir, packages, log=log)
    hand = rh8d_isaac_hand.HandSim(cfg, args.side, couple, log=log)
    stage = hand.build_stage(usd)
    add_objects(stage, objects)

    if SimulationManager.get_active_physics_engine() != 'physx':
        SimulationManager.switch_physics_engine('physx')
    SimulationManager.setup_simulation(dt=hand.dt, device='cpu')
    rh8d_isaac_hand.HandSim.configure_app(render=RENDER)
    if RENDER:
        frame_hand()

    ros = RosInterface(hand, args.side)
    timeline = omni.timeline.get_timeline_interface()
    app_utils.play()
    hand.start()
    hand.reset()

    steps_per_pub = max(1, int(round(1.0 / (args.publish_rate * hand.dt))))
    pacer = model.RenderPacer(max(args.render_rate, 1e-3), min_rate=5.0)
    window = {'t': time.perf_counter(), 'renders': 0, 'sim': hand.sim_time}
    last_slow_warning = 0.0
    if args.livestream:
        mode = 'livestream (WebRTC, signal port 49100'
        mode += f', public IP {args.public_ip})' if args.public_ip else ')'
    else:
        mode = 'headless' if args.headless else 'GUI'
    ros.log.info(
        f'RH8D {args.side} in Isaac Sim: physics {1.0 / hand.dt:.0f} Hz, publishing '
        f'{1.0 / (steps_per_pub * hand.dt):.0f} Hz, {mode}, '
        f'realtime x{args.realtime:g}')

    launcher = int(os.environ.get('RH8D_LAUNCHER_PID', '0') or 0)
    wall0, sim0 = time.perf_counter(), hand.sim_time
    stopped = False
    k = 0
    warned_slow = False
    try:
        while simulation_app.is_running():
            ros.spin()
            if k % 100 == 0 and not launcher_alive(launcher):
                ros.log.info('launcher gone - shutting down')
                break

            if RENDER:
                if timeline.is_stopped():
                    stopped = True
                if not timeline.is_playing():        # paused or stopped in the GUI
                    RenderingManager.render()
                    wall0, sim0 = time.perf_counter(), hand.sim_time
                    continue
                if stopped:                          # Play after Stop: physics was rebuilt
                    stopped = False
                    hand.start()
                    hand.reset()
                    ros.log.info('simulation restarted')

            for _ in range(steps_per_pub):
                hand.step()
            k += 1
            ros.publish(hand.sim_time)

            if RENDER:
                # Frames on a fixed render_rate grid; skipped (down to 5 Hz)
                # only while the simulation lags real time by over a frame.
                now = time.perf_counter()
                lag = (now - wall0) - (hand.sim_time - sim0) / args.realtime \
                    if args.realtime > 0 else 0.0
                if pacer.due(now, lag):
                    hand.sync_render()
                    RenderingManager.render()
                    window['renders'] += 1
                # every 5 s: say so if the viewport can't keep its frame rate
                if now - window['t'] >= 5.0:
                    fps = window['renders'] / (now - window['t'])
                    rt = (hand.sim_time - window['sim']) / (now - window['t'])
                    if fps < 0.8 * args.render_rate and now - last_slow_warning > 30.0:
                        last_slow_warning = now
                        ros.log.warn(
                            f'viewport at {fps:.0f} fps (target {args.render_rate:.0f}), '
                            f'simulation x{rt:.2f} real time: rendering and the 1 kHz '
                            'physics share one loop, and keeping real time comes first')
                    window.update(t=now, renders=0, sim=hand.sim_time)

            if args.realtime > 0:
                ahead = (hand.sim_time - sim0) / args.realtime - (time.perf_counter() - wall0)
                if ahead > 0:
                    time.sleep(ahead)
                elif ahead < -0.25:                  # can't keep up: don't try to catch up
                    if not warned_slow:
                        warned_slow = True
                        ros.log.warn('simulation runs slower than real time')
                    wall0, sim0 = time.perf_counter(), hand.sim_time
    except KeyboardInterrupt:
        pass
    finally:
        try:
            ros.node.destroy_node()
            rclpy.try_shutdown()
        except Exception:
            pass
        simulation_app.close()


if __name__ == '__main__':
    main()
