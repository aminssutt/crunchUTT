"""Lance Gazebo Harmonic (gz sim) avec le monde choisi et spawne l'UGV en A=(-8,-8).

Utilisation :
    ros2 launch ugv_gazebo spawn_ugv.launch.py world:=easy_terrain
    ros2 launch ugv_gazebo spawn_ugv.launch.py world:=forest
    ros2 launch ugv_gazebo spawn_ugv.launch.py world:=rocky
    ros2 launch ugv_gazebo spawn_ugv.launch.py world:=mountain
    ros2 launch ugv_gazebo spawn_ugv.launch.py world:=muddy
    ros2 launch ugv_gazebo spawn_ugv.launch.py world:=mixed
    ros2 launch ugv_gazebo spawn_ugv.launch.py world:=blocked
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (LaunchConfiguration, Command,
                                  PathJoinSubstitution, PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_gazebo = get_package_share_directory('ugv_gazebo')
    pkg_desc = get_package_share_directory('ugv_description')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    world_name = LaunchConfiguration('world')
    world_file = LaunchConfiguration('world_file')
    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')
    z = LaunchConfiguration('z')

    # Chemin du monde packagé (par nom)
    world_path_named = PathJoinSubstitution(
        [pkg_gazebo, 'worlds', [world_name, '.world']])
    # Condition : un world_file explicite a été fourni (non vide)
    use_world_file_cond = PythonExpression(["'", world_file, "' != ''"])

    urdf_path = os.path.join(pkg_desc, 'urdf', 'ugv.urdf.xacro')
    robot_description = ParameterValue(
        Command(['xacro ', urdf_path]),
        value_type=str,
    )

    # Démarrage de gz sim avec le monde (-r = démarre immédiatement la sim).
    # Deux variantes mutuellement exclusives : chemin explicite OU monde packagé.
    gazebo_from_file = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': [world_file, ' -r -v 3']}.items(),
        condition=IfCondition(use_world_file_cond),
    )
    gazebo_from_name = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': [world_path_named, ' -r -v 3']}.items(),
        condition=UnlessCondition(use_world_file_cond),
    )

    # Publication de la description URDF
    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )

    # Spawn de l'UGV via ros_gz_sim create
    spawn = Node(
        package='ros_gz_sim', executable='create',
        arguments=['-topic', 'robot_description',
                   '-name', 'offroad_ugv',
                   '-x', x, '-y', y, '-z', z],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='easy_terrain',
                              description='Nom du monde sans extension .world'),
        DeclareLaunchArgument(
            'world_file', default_value='',
            description=("Chemin absolu d'un fichier .world (ex: "
                         "/tmp/ugv_runtime_world.world). Si non vide, "
                         "remplace l'argument 'world'.")),
        DeclareLaunchArgument('x', default_value='-8.0',
                              description='Position X de spawn'),
        DeclareLaunchArgument('y', default_value='-8.0',
                              description='Position Y de spawn'),
        DeclareLaunchArgument('z', default_value='0.4',
                              description='Position Z de spawn'),
        gazebo_from_file,
        gazebo_from_name,
        robot_state_publisher,
        spawn,
    ])
