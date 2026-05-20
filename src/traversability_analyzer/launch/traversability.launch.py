"""Lance le nœud d'analyse de traversabilité."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('traversability_analyzer')
    cfg = os.path.join(pkg, 'config', 'weights.yaml')

    scenario = LaunchConfiguration('scenario')
    payload  = LaunchConfiguration('payload_kg')

    return LaunchDescription([
        DeclareLaunchArgument('scenario',  default_value='easy_terrain'),
        DeclareLaunchArgument('payload_kg', default_value='1000.0'),
        Node(
            package='traversability_analyzer',
            executable='traversability_node',
            name='traversability_analyzer',
            output='screen',
            parameters=[cfg, {
                'scenario': scenario,
                'payload_kg': payload,
                'use_sim_time': True,
            }],
        ),
    ])
