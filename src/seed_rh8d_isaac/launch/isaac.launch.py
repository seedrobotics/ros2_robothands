"""RH8D in Isaac Sim with the same ROS 2 interface as the hand and Gazebo.

    ros2 launch seed_rh8d_isaac isaac.launch.py side:=right
    ros2 launch seed_rh8d_isaac isaac.launch.py side:=right motor_gui:=true rviz:=true
    ros2 launch seed_rh8d_isaac isaac.launch.py headless:=true
    ros2 launch seed_rh8d_isaac isaac.launch.py livestream:=true   # view over WebRTC
    ros2 launch seed_rh8d_isaac isaac.launch.py livestream:=true public_ip:=100.x.y.z
                                            # ... from another network (e.g. Tailscale)

Starts
  - Isaac Sim (isaac/rh8d_isaac_sim.py under $ISAAC_SIM_DIR/python.sh): the
    hand with tendon-driven fingers, fingertip force sensors and palm IR,
    taking motor_commands / hand_controller/joint_trajectory and publishing
    motor_states, joint_states, the fingertip wrenches, palm_ir/range, /clock
  - robot_state_publisher (TF for every phalanx, from joint_states)
  - driver_interface (seed_rh8d_gazebo): the driver's native tick topics
    <L_|R_>Joints / <L_|R_>speed_position / ... on top, fed by the simulated
    motors (feedback:=motor_states)
  - sensor_interface (seed_rh8d_gazebo): the fingertip sensor driver's
    <L_|R_>AllSensors / <L_|R_>sensor_user_command, fed by the fingertip
    wrenches (when ros2_sensor_pkg is built)
  - optionally the motor slider panel and RViz

Isaac Sim is found through isaac_sim_dir (default $ISAAC_SIM_DIR, else
~/isaacsim). The URDF is expanded here (finger_coupling:=independent - every
phalanx joint free, the tendons do the coupling) and converted to USD by
Isaac on first use; both are cached in ~/.cache/seed_rh8d_isaac
(SEED_RH8D_ISAAC_CACHE moves it).
"""
import ipaddress
import os

from ament_index_python.packages import (PackageNotFoundError,
                                        get_package_share_directory)
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, LogInfo,
                            OpaqueFunction)
from launch_ros.actions import Node
from seed_rh8d_description import hand_model as hm

# expanded URDFs and their USD conversions (SEED_RH8D_ISAAC_CACHE overrides)
CACHE_DIR = os.environ.get('SEED_RH8D_ISAAC_CACHE',
                           os.path.expanduser('~/.cache/seed_rh8d_isaac'))


def motor_currents(share, config_path):
    """Axis -> mA per N m of load from the parameters the simulator uses:
    isaac/rh8d_model.py's DEFAULTS merged with the config file."""
    import importlib.util
    import yaml
    spec = importlib.util.spec_from_file_location(
        'rh8d_model', os.path.join(share, 'isaac', 'rh8d_model.py'))
    model = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(model)
    override = {}
    if config_path:
        with open(config_path) as f:
            override = yaml.safe_load(f) or {}
    cfg = model.deep_merge(model.DEFAULTS, override)
    return model.current_per_effort(cfg)


def expand_urdf(side, couple_ring_little):
    import xacro
    desc = get_package_share_directory('seed_rh8d_description')
    doc = xacro.process_file(
        os.path.join(desc, 'urdf', 'rh8d.urdf.xacro'),
        mappings={'side': side, 'finger_coupling': 'independent',
                  'couple_ring_little': couple_ring_little,
                  'use_ros2_control': 'false'})
    return doc.toprettyxml(indent='  ')


def truthy(value):
    return str(value).lower() in ('1', 'true', 'yes', 'on')


def setup(context, *args, **kwargs):
    cfg = context.launch_configurations
    side = cfg['side']
    couple = 'true' if truthy(cfg['couple_ring_little']) else 'false'
    headless = truthy(cfg['headless'])
    livestream = truthy(cfg['livestream'])
    public_ip = cfg['public_ip'].strip()
    if public_ip:
        try:
            ipaddress.ip_address(public_ip)
        except ValueError:
            raise ValueError(f'public_ip:={public_ip} is not an IP address') from None
    jp = side[0] + '_'
    share = get_package_share_directory('seed_rh8d_isaac')
    desc_share = get_package_share_directory('seed_rh8d_description')

    urdf = expand_urdf(side, couple)
    os.makedirs(CACHE_DIR, exist_ok=True)
    urdf_path = os.path.join(CACHE_DIR, f'rh8d_{side}_independent_{couple}.urdf')
    with open(urdf_path, 'w') as f:
        f.write(urdf)

    actions = []
    isaac_dir = os.path.expanduser(cfg['isaac_sim_dir'])
    python_sh = os.path.join(isaac_dir, 'python.sh')
    if not os.path.isfile(python_sh):
        actions.append(LogInfo(msg=(
            f'Isaac Sim not found: {python_sh} does not exist. Set '
            'isaac_sim_dir:=<install dir> or export ISAAC_SIM_DIR. Starting '
            'the ROS side only.')))
    else:
        # run_isaac.sh: python.sh doesn't exec python, so stopping it alone
        # would orphan the simulator; the wrapper forwards the signals.
        cmd = [os.path.join(share, 'isaac', 'run_isaac.sh'), isaac_dir,
               os.path.join(share, 'isaac', 'rh8d_isaac_sim.py'),
               '--urdf', urdf_path,
               '--side', side,
               '--couple-ring-little', couple,
               '--config', cfg['config'],
               '--realtime', cfg['realtime'],
               '--render-rate', cfg['render_rate'],
               '--cache-dir', CACHE_DIR,
               '--package', f'seed_rh8d_description:{desc_share}']
        if cfg['objects']:
            cmd += ['--objects', cfg['objects']]
        if livestream:
            cmd.append('--livestream')      # no local window either way
            if public_ip:
                cmd += ['--public-ip', public_ip]
        elif headless:
            cmd.append('--headless')
        if public_ip and not livestream:
            actions.append(LogInfo(msg=(
                f'public_ip:={public_ip} ignored: it only applies with '
                'livestream:=true.')))
        actions.append(ExecuteProcess(
            cmd=cmd, name='isaac_sim', output='screen',
            sigterm_timeout='15', sigkill_timeout='5'))

    actions.append(Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': urdf, 'use_sim_time': True}]))

    if truthy(cfg['driver_interface']):
        # The driver's native tick topics, exactly as in Gazebo; the motors
        # it reads back are the simulated ones (shaft position, load).
        actions.append(Node(
            package='seed_rh8d_gazebo', executable='driver_interface.py',
            name='hand_driver_interface', output='screen',
            parameters=[{'topic_prefix': 'L_' if side == 'left' else 'R_',
                         'joint_prefix': jp,
                         'base_id': hm.BASE_ID[side],
                         'finger_coupling': 'independent',
                         'couple_ring_little': couple == 'true',
                         'output': 'motor_commands',
                         'feedback': 'motor_states',
                         # the servos' stall current / stall torque
                         **{f'calib.{axis}.current_per_effort': v for axis, v in
                            motor_currents(share, cfg['config']).items()},
                         'use_sim_time': True}],
            remappings=[('palm_ir/range', f'/rh8d/{side}/palm_ir/range')]))

    if truthy(cfg['sensor_interface']):
        # The fingertip sensor driver's <L_|R_>AllSensors, from the sim's
        # fingertip wrenches; needs ros2_sensor_pkg's messages.
        try:
            get_package_share_directory('ros2_sensor_pkg')
        except PackageNotFoundError:
            actions.append(LogInfo(msg=(
                f'{side[0].upper()}_AllSensors not published: ros2_sensor_pkg is '
                'not built (git submodule update --init src/ros2_sensor_pkg, '
                'then colcon build). The fingertip wrench topics work without it.')))
        else:
            actions.append(Node(
                package='seed_rh8d_gazebo', executable='sensor_interface.py',
                name='sensor_interface', output='screen',
                parameters=[{'side': side, 'use_sim_time': True}]))

    if truthy(cfg['motor_gui']):
        # one slider per motor; the sim latches the panel on motor_description
        actions.append(Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            remappings=[('robot_description', 'motor_description'),
                        ('joint_states', 'motor_commands')],
            parameters=[{'use_sim_time': True}]))

    if truthy(cfg['rviz']):
        actions.append(Node(
            package='rviz2', executable='rviz2',
            arguments=['-d', os.path.join(desc_share, 'rviz', 'rh8d.rviz')],
            parameters=[{'use_sim_time': True}]))
    return actions


def generate_launch_description():
    share = get_package_share_directory('seed_rh8d_isaac')
    return LaunchDescription([
        DeclareLaunchArgument('side', default_value='right',
                              choices=['left', 'right']),
        DeclareLaunchArgument('couple_ring_little', default_value='true',
                              description='ring + little on one motor spool '
                                          '(as on the hand)'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='No Isaac Sim window'),
        DeclareLaunchArgument('livestream', default_value='false',
                              description='No local window: stream the Isaac UI over '
                                          'WebRTC (Isaac Sim WebRTC Streaming Client, '
                                          'signal port 49100, stream port 47998)'),
        DeclareLaunchArgument('public_ip', default_value='',
                              description='With livestream:=true: the IP the stream '
                                          'announces for its media, for viewers on '
                                          'another network (e.g. this machine\'s '
                                          'Tailscale IP, see `tailscale ip -4`); '
                                          'empty = let WebRTC pick'),
        DeclareLaunchArgument('isaac_sim_dir',
                              default_value=os.environ.get(
                                  'ISAAC_SIM_DIR', os.path.expanduser('~/isaacsim')),
                              description='Isaac Sim install (contains python.sh)'),
        DeclareLaunchArgument('config',
                              default_value=os.path.join(share, 'config', 'rh8d_isaac.yaml'),
                              description='Tendon, motor, spring and sensor parameters'),
        DeclareLaunchArgument('objects', default_value='',
                              description='YAML list of objects to put in the scene, '
                                          'e.g. $(find-pkg-share seed_rh8d_isaac)'
                                          '/config/objects_grab_ball.yaml'),
        DeclareLaunchArgument('realtime', default_value='1.0',
                              description='sim seconds per wall second; '
                                          '0 = as fast as possible'),
        DeclareLaunchArgument('render_rate', default_value='30.0',
                              description='Viewport / stream frame rate cap (Hz); it '
                                          'shares one loop with the 1 kHz physics'),
        DeclareLaunchArgument('driver_interface', default_value='true',
                              description="The driver's native tick topics "
                                          '(<L_|R_>Joints, <L_|R_>speed_position, ...)'),
        DeclareLaunchArgument('sensor_interface', default_value='true',
                              description="The fingertip sensor driver's topics "
                                          '(<L_|R_>AllSensors, <L_|R_>sensor_user_command); '
                                          'needs ros2_sensor_pkg'),
        DeclareLaunchArgument('motor_gui', default_value='false',
                              description='Slider panel, one per real motor'),
        DeclareLaunchArgument('rviz', default_value='false'),
        OpaqueFunction(function=setup),
    ])
