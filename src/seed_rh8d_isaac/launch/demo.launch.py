"""The Isaac Sim hand with the demo scene, for scripts/rh8d_demo.py.

    ros2 launch seed_rh8d_isaac demo.launch.py side:=right livestream:=true
    ros2 run seed_rh8d_isaac rh8d_demo.py --side right        # second terminal

isaac.launch.py with config/objects_demo.yaml as the scene; the other
arguments pass through.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

PASS_THROUGH = ('side', 'livestream', 'public_ip', 'headless', 'rviz', 'render_rate')


def generate_launch_description():
    share = FindPackageShare('seed_rh8d_isaac')
    return LaunchDescription([
        DeclareLaunchArgument('side', default_value='right', choices=['left', 'right']),
        DeclareLaunchArgument('livestream', default_value='false'),
        DeclareLaunchArgument('public_ip', default_value=''),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('render_rate', default_value='30.0'),
        IncludeLaunchDescription(
            PathJoinSubstitution([share, 'launch', 'isaac.launch.py']),
            launch_arguments=dict(
                {a: LaunchConfiguration(a) for a in PASS_THROUGH},
                objects=PathJoinSubstitution([share, 'config', 'objects_demo.yaml']),
            ).items()),
    ])
