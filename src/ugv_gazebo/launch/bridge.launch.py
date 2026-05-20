"""Pont ros_gz_bridge : relie les topics Gazebo Harmonic à ROS 2 Jazzy.

Bridges :
  /clock        gz Clock           -> rosgraph_msgs/Clock
  /cmd_vel      geometry_msgs/Twist <-> gz.msgs.Twist
  /odom         gz Odometry        -> nav_msgs/Odometry
  /tf           gz Pose_V          -> tf2_msgs/TFMessage
  /scan         gz LaserScan       -> sensor_msgs/LaserScan (LiDAR 3D principal)
  /scan_front   gz LaserScan       -> sensor_msgs/LaserScan (LiDAR sécu avant)
  /scan_rear    gz LaserScan       -> sensor_msgs/LaserScan (LiDAR sécu arrière)
  /imu          gz IMU             -> sensor_msgs/Imu
  /navsat       gz NavSat          -> sensor_msgs/NavSatFix (antenne avant, remappé /gps/fix)
  /navsat_rear  gz NavSat          -> sensor_msgs/NavSatFix (antenne arrière, heading dual)

Note : les caméras (cam_front/cam_left/cam_right) ne sont pas pontées ici
(rôle visuel uniquement pour le moment).
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # Pont paramétré via la syntaxe « topic@ros_msg@gz_msg »
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        parameters=[{'use_sim_time': True}],
        arguments=[
            # Horloge sim
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            # Commande de vitesse (ROS -> GZ)
            '/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
            # Odométrie (GZ -> ROS)
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            # TF dynamique des roues (GZ -> ROS)
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            # LiDAR 3D principal (GZ -> ROS) — consommé par Nav2
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            # LiDARs sécurité avant / arrière (GZ -> ROS)
            '/scan_front@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/scan_rear@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            # IMU (GZ -> ROS)
            '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            # GNSS avant (alias rétro-compat /gps/fix)
            '/navsat@sensor_msgs/msg/NavSatFix[gz.msgs.NavSat',
            # GNSS arrière (heading dual-antenna)
            '/navsat_rear@sensor_msgs/msg/NavSatFix[gz.msgs.NavSat',
            # Joint states (GZ -> ROS)
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
        ],
        remappings=[
            ('/navsat', '/gps/fix'),
        ],
    )

    return LaunchDescription([bridge])
