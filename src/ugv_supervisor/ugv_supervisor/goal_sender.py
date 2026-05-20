#!/usr/bin/env python3
"""
Envoie un but Nav2 (point B) une fois la pile entièrement levée.
Imprime un rapport final de mission lorsque le but est terminé.
"""
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry


class GoalSender(Node):
    def __init__(self):
        super().__init__('ugv_goal_sender')
        self.declare_parameter('goal_x', 8.0)
        self.declare_parameter('goal_y', 8.0)
        self.declare_parameter('goal_yaw', 0.785)
        self.declare_parameter('scenario', 'easy_terrain')
        self.declare_parameter('payload_kg', 1000.0)
        self.declare_parameter('wait_seconds', 8.0)

        self.client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.start_pose = None
        self.last_pose = None
        self.path_length = 0.0
        self.create_subscription(Odometry, '/odom', self._on_odom, 30)

        self.t_send = None
        self.timer = self.create_timer(
            float(self.get_parameter('wait_seconds').value), self.send)

    def _on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        if self.start_pose is None:
            self.start_pose = (p.x, p.y)
        if self.last_pose is not None:
            self.path_length += math.hypot(p.x - self.last_pose[0],
                                           p.y - self.last_pose[1])
        self.last_pose = (p.x, p.y)

    def send(self):
        self.timer.cancel()
        if not self.client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error("Nav2 NavigateToPose action server indisponible.")
            rclpy.shutdown()
            return

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = PoseStamped()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        gx = float(self.get_parameter('goal_x').value)
        gy = float(self.get_parameter('goal_y').value)
        gyaw = float(self.get_parameter('goal_yaw').value)
        goal_msg.pose.pose.position.x = gx
        goal_msg.pose.pose.position.y = gy
        goal_msg.pose.pose.orientation.z = math.sin(gyaw / 2)
        goal_msg.pose.pose.orientation.w = math.cos(gyaw / 2)

        self.get_logger().info(f"Envoi du but : ({gx:.2f}, {gy:.2f})")
        self.t_send = time.time()
        fut = self.client.send_goal_async(goal_msg, feedback_callback=self._feedback)
        fut.add_done_callback(self._on_goal_response)

    def _feedback(self, fb):
        pass

    def _on_goal_response(self, fut):
        gh = fut.result()
        if not gh.accepted:
            self.get_logger().error("But refusé.")
            rclpy.shutdown()
            return
        gh.get_result_async().add_done_callback(self._on_result)

    def _on_result(self, fut):
        res = fut.result()
        status = res.status
        elapsed = time.time() - (self.t_send or time.time())
        scenario = self.get_parameter('scenario').value
        payload  = float(self.get_parameter('payload_kg').value)

        print("\n" + "=" * 70)
        print(f"  RAPPORT DE MISSION — Scénario : {scenario}")
        print("=" * 70)
        print(f"  Charge utile         : {payload:.0f} kg")
        print(f"  Statut Nav2          : {status}  (4=succès, 6=échec)")
        print(f"  Distance parcourue   : {self.path_length:.2f} m")
        if self.start_pose and self.last_pose:
            d = math.hypot(self.last_pose[0] - self.start_pose[0],
                           self.last_pose[1] - self.start_pose[1])
            print(f"  Distance A → finale  : {d:.2f} m")
        print(f"  Temps de mission     : {elapsed:.1f} s")
        print(f"  Vitesse moyenne      : {self.path_length / max(elapsed, 1e-3):.2f} m/s")
        print("=" * 70 + "\n")
        rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = GoalSender()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
