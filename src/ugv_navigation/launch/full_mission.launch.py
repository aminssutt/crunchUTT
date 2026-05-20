"""
Launch maître — démarre toute la simulation pour un scénario donné.

Composants démarrés :
  - Gazebo + monde choisi + UGV spawné à A=(-8,-8)
  - robot_state_publisher
  - Static transform map -> odom (aligne map sur le monde Gazebo)
  - Nœud d'analyse de traversabilité
  - Stack Nav2 (planner global + DWB local + behavior tree)
  - Superviseur (tableau de bord terminal)
  - Envoi automatique du but B=(8,8) après 12 s
  - RViz2 avec config dédiée

Utilisation :
  ros2 launch ugv_navigation full_mission.launch.py scenario:=easy_terrain
  ros2 launch ugv_navigation full_mission.launch.py scenario:=forest
  ros2 launch ugv_navigation full_mission.launch.py scenario:=mountain
  ros2 launch ugv_navigation full_mission.launch.py scenario:=muddy
  ros2 launch ugv_navigation full_mission.launch.py scenario:=mixed
  ros2 launch ugv_navigation full_mission.launch.py scenario:=blocked
"""
import os
import tempfile
import time
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            ExecuteProcess, OpaqueFunction, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


# ---------------------------------------------------------------------------
# Topics enregistrés par rosbag2 (cf. AUDIT_ROADMAP D.7)
# ---------------------------------------------------------------------------
_ROSBAG_TOPICS = [
    "/scan", "/scan_front", "/scan_rear",
    "/odom", "/imu", "/navsat",
    "/cmd_vel", "/cmd_vel_raw",
    "/plan", "/local_plan",
    "/traversability_grid", "/risk_map", "/terrain_factor",
    "/tf", "/tf_static",
]


def _rosbag_output_dir(scenario_value: str) -> str:
    """Construit le dossier de sortie rosbag : <UGV_RUNTIME_DIR or tmp>/ugv_runs/<scenario>_<ts>"""
    base = os.environ.get("UGV_RUNTIME_DIR", "").strip() or tempfile.gettempdir()
    runs_root = os.path.join(base, "ugv_runs")
    try:
        os.makedirs(runs_root, exist_ok=True)
    except OSError:
        pass
    ts = time.strftime("%Y%m%d_%H%M%S")
    safe_scen = "".join(c if c.isalnum() or c in "_-" else "_"
                        for c in (scenario_value or "scenario"))
    return os.path.join(runs_root, f"{safe_scen}_{ts}")


def _make_rosbag_action(context, *args, **kwargs):
    """OpaqueFunction : crée l'ExecuteProcess rosbag2 si record=true.

    On résout la LaunchConfiguration ici pour pouvoir construire dynamiquement
    le chemin de sortie au moment du launch (un horodatage par run).
    """
    record_str = LaunchConfiguration("record").perform(context).lower()
    if record_str in ("false", "0", "no", "off"):
        return []
    scenario_value = LaunchConfiguration("scenario").perform(context)
    out_dir = _rosbag_output_dir(scenario_value)
    cmd = ["ros2", "bag", "record", "-o", out_dir, *_ROSBAG_TOPICS]
    return [TimerAction(period=5.0, actions=[
        ExecuteProcess(cmd=cmd, output="screen", name="ugv_rosbag_record"),
    ])]


def generate_launch_description():
    pkg_gz = get_package_share_directory('ugv_gazebo')
    pkg_nav = get_package_share_directory('ugv_navigation')
    pkg_trav = get_package_share_directory('traversability_analyzer')

    scenario   = LaunchConfiguration('scenario')
    world_file = LaunchConfiguration('world_file')
    payload    = LaunchConfiguration('payload_kg')
    goal_x     = LaunchConfiguration('goal_x')
    goal_y     = LaunchConfiguration('goal_y')
    rviz       = LaunchConfiguration('rviz')

    rviz_cfg = os.path.join(pkg_nav, 'rviz', 'ugv_nav.rviz')

    # On forwarde world_file à spawn_ugv : s'il est vide, le launch utilisera
    # le monde packagé correspondant à 'scenario'. S'il est rempli, ce chemin
    # remplace le monde packagé (utilisé pour les scénarios aléatoires).
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gz, 'launch', 'spawn_ugv.launch.py')),
        launch_arguments={'world': scenario,
                          'world_file': world_file}.items()
    )

    # Pont ros_gz_bridge : indispensable pour exposer en ROS 2 les topics
    # Gazebo Harmonic (cmd_vel, odom, scan, imu, navsat, clock, tf...).
    bridge_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gz, 'launch', 'bridge.launch.py')),
    )

    # Le robot spawne à (-8, -8). Son frame odom a son origine à ce point monde.
    # On aligne la frame map sur le monde Gazebo en publiant map -> odom = (-8, -8).
    static_tf = Node(
        package='tf2_ros', executable='static_transform_publisher',
        name='map_to_odom_static',
        arguments=['-8.0', '-8.0', '0.0', '0', '0', '0', 'map', 'odom'],
    )

    trav_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_trav, 'launch', 'traversability.launch.py')),
        launch_arguments={'scenario': scenario,
                          'payload_kg': payload}.items()
    )

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav, 'launch', 'navigation.launch.py')),
    )

    dashboard = Node(
        package='ugv_supervisor', executable='dashboard',
        name='ugv_supervisor_dashboard',
        output='screen',
        prefix=['xterm -fa Monospace -fs 11 -bg black -fg white -title "Superviseur UGV" -e'],
        parameters=[{
            'scenario': scenario,
            'payload_kg': payload,
            'goal_x': goal_x, 'goal_y': goal_y,
            'use_sim_time': True,
        }],
    )

    rviz_node = Node(
        package='rviz2', executable='rviz2', name='rviz2',
        output='screen',
        condition=None,  # always on; pass rviz:=false to disable below
        arguments=['-d', rviz_cfg],
        parameters=[{'use_sim_time': True}],
    )

    # Modulateur de vitesse : intercepte la sortie Nav2 (/cmd_vel_raw) et
    # publie une commande mise à l'échelle sur /cmd_vel selon le terrain.
    # Démarré après Gazebo (4 s) pour que /tmp/ugv_runtime_scenario.json soit
    # déjà écrit par le web_launcher si on est dans un scénario aléatoire.
    velocity_modulator = TimerAction(period=4.0, actions=[
        Node(package='ugv_supervisor', executable='velocity_modulator',
             name='velocity_modulator', output='screen',
             parameters=[{'use_sim_time': True}]),
    ])

    # Délai pour laisser Gazebo, robot, Nav2 démarrer
    goal_sender = TimerAction(period=14.0, actions=[
        Node(package='ugv_supervisor', executable='goal_sender',
             name='ugv_goal_sender', output='screen',
             parameters=[{
                 'scenario': scenario,
                 'payload_kg': payload,
                 'goal_x': goal_x, 'goal_y': goal_y,
                 'use_sim_time': True,
             }])
    ])

    return LaunchDescription([
        DeclareLaunchArgument('scenario',  default_value='easy_terrain'),
        DeclareLaunchArgument(
            'world_file', default_value='',
            description=("Chemin absolu d'un .world (ex : "
                         "<runtime>/ugv_runtime_world.world) qui remplace le "
                         "monde packagé associé à 'scenario'. Laisser vide "
                         "pour les scénarios statiques.")),
        DeclareLaunchArgument('payload_kg', default_value='1000.0'),
        DeclareLaunchArgument('goal_x', default_value='8.0'),
        DeclareLaunchArgument('goal_y', default_value='8.0'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument(
            'record', default_value='true',
            description=("Si 'true' (défaut) -> ros2 bag record automatique "
                         "vers <UGV_RUNTIME_DIR or /tmp>/ugv_runs/"
                         "<scenario>_<timestamp>. Passer record:=false pour "
                         "désactiver l'enregistrement.")),

        gazebo_launch,
        # Démarrage du pont après Gazebo (laisser le temps à gz sim d'apparaître)
        TimerAction(period=2.0, actions=[bridge_launch]),
        static_tf,
        TimerAction(period=4.0, actions=[trav_launch]),
        velocity_modulator,
        TimerAction(period=6.0, actions=[nav2_launch]),
        TimerAction(period=8.0, actions=[rviz_node]),
        TimerAction(period=10.0, actions=[dashboard]),
        goal_sender,
        # rosbag2 démarre 5 s après le launch (laisse Gazebo, robot et bridge
        # se mettre en place avant que les topics n'apparaissent).
        OpaqueFunction(function=_make_rosbag_action),
    ])
