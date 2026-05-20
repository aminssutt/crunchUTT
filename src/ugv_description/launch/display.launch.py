"""Launch RViz with the UGV model and joint state publisher (no Gazebo)."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('ugv_description')
    urdf = os.path.join(pkg, 'urdf', 'ugv.urdf.xacro')
    rviz_cfg = os.path.join(pkg, 'config', 'display.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    robot_description = Command(['xacro ', urdf])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),

        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description,
                         'use_sim_time': use_sim_time}],
        ),
        Node(
            package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
            output='screen',
        ),
        Node(
            package='rviz2', executable='rviz2', output='screen',
            arguments=['-d', rviz_cfg] if os.path.exists(rviz_cfg) else [],
        ),
    ])
