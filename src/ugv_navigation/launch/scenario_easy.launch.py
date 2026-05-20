"""Raccourci scénario : terrain facile (plat avec quelques obstacles)."""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg = get_package_share_directory('ugv_navigation')
    return LaunchDescription([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'full_mission.launch.py')),
        launch_arguments={'scenario': 'easy_terrain', 'payload_kg': '1000.0'}.items()
    )])
