"""Lance Nav2 (planner/controller/bt/behavior) avec la config du UGV.

Note : le static_layer global pointe vers /traversability_grid, publié par
le nœud traversability_analyzer. Pas besoin de carte préenregistrée.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('ugv_navigation')
    params = os.path.join(pkg, 'config', 'nav2_params.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    autostart = LaunchConfiguration('autostart', default='true')

    lifecycle_nodes = [
        'controller_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
        'waypoint_follower',
        'velocity_smoother',
    ]

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('autostart', default_value='true'),

        # Remappings cmd_vel -> cmd_vel_raw : Nav2 ne sait pas qu'il existe
        # un modulateur en aval. Le velocity_modulator lira /cmd_vel_raw et
        # republiera la commande mise à l'échelle sur /cmd_vel (consommé par
        # le pont ros_gz). Le behavior_server est aussi remappé pour que les
        # comportements de recouvrement (backup, spin) passent par le scaling.
        Node(package='nav2_controller', executable='controller_server',
             name='controller_server', output='screen',
             parameters=[params, {'use_sim_time': use_sim_time}],
             remappings=[('cmd_vel', 'cmd_vel_raw')]),

        Node(package='nav2_planner', executable='planner_server',
             name='planner_server', output='screen',
             parameters=[params, {'use_sim_time': use_sim_time}]),

        Node(package='nav2_behaviors', executable='behavior_server',
             name='behavior_server', output='screen',
             parameters=[params, {'use_sim_time': use_sim_time}],
             remappings=[('cmd_vel', 'cmd_vel_raw')]),

        Node(package='nav2_bt_navigator', executable='bt_navigator',
             name='bt_navigator', output='screen',
             parameters=[params, {'use_sim_time': use_sim_time}]),

        Node(package='nav2_waypoint_follower', executable='waypoint_follower',
             name='waypoint_follower', output='screen',
             parameters=[params, {'use_sim_time': use_sim_time}]),

        Node(package='nav2_velocity_smoother', executable='velocity_smoother',
             name='velocity_smoother', output='screen',
             parameters=[params, {'use_sim_time': use_sim_time}],
             remappings=[('cmd_vel', 'cmd_vel_raw')]),

        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'use_sim_time': use_sim_time,
                          'autostart': autostart,
                          'node_names': lifecycle_nodes}]),
    ])
