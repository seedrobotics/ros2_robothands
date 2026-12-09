"""Run an Isaac Lab-trained RH8D policy (see seed_rh8d_policy/policy_runner.py)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory('seed_rh8d_policy'), 'config', 'franka_rh8d.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('deploy_dir', description='policy export: policy.pt + deploy.json'),
        DeclareLaunchArgument('params', default_value=config, description='runner parameters (topics)'),
        DeclareLaunchArgument('namespace', default_value='', description="the hand's namespace"),
        Node(package='seed_rh8d_policy', executable='policy_runner', name='rh8d_policy_runner',
             namespace=LaunchConfiguration('namespace'), output='screen',
             parameters=[LaunchConfiguration('params'), {'deploy_dir': LaunchConfiguration('deploy_dir')}]),
    ])
