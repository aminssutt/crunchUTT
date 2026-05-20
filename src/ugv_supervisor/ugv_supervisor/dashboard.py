#!/usr/bin/env python3
"""
Tableau de bord (terminal) — Superviseur du véhicule autonome.

Affichage temps réel des métriques critiques :
- Position courante / position cible
- Longueur du chemin planifié
- Risque moyen et maximal
- Pente maximale rencontrée
- Énergie estimée
- Temps écoulé / temps estimé
- Mode courant et alertes

Tout en français, suivant l'objectif de présentation.
"""
import math
import sys
import time
from typing import Optional

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32MultiArray
from action_msgs.msg import GoalStatusArray


CSI = "\033["

class Color:
    R = CSI + "31m"
    G = CSI + "32m"
    Y = CSI + "33m"
    B = CSI + "34m"
    M = CSI + "35m"
    C = CSI + "36m"
    W = CSI + "37m"
    BOLD = CSI + "1m"
    RESET = CSI + "0m"


def clear_screen():
    sys.stdout.write(CSI + "H" + CSI + "J")


class SupervisorDashboard(Node):
    def __init__(self):
        super().__init__('ugv_supervisor_dashboard')

        self.declare_parameter('goal_x', 8.0)
        self.declare_parameter('goal_y', 8.0)
        self.declare_parameter('payload_kg', 1000.0)
        self.declare_parameter('refresh_hz', 2.0)
        self.declare_parameter('scenario', 'easy_terrain')
        self.declare_parameter('max_safe_slope_deg', 18.0)

        self.goal_x = float(self.get_parameter('goal_x').value)
        self.goal_y = float(self.get_parameter('goal_y').value)
        self.payload = float(self.get_parameter('payload_kg').value)
        self.scenario = self.get_parameter('scenario').value
        self.max_slope = float(self.get_parameter('max_safe_slope_deg').value)

        # État
        self.pose = (0.0, 0.0, 0.0)
        self.path_len = 0.0
        self.avg_risk = 0.0
        self.max_risk = 0.0
        self.max_slope_seen = 0.0
        self.current_pitch_deg = 0.0
        self.energy_consumed = 0.0
        self.t_start = time.time()
        self.mode = "EN ATTENTE"
        self.last_status_text = "—"
        self.warnings: list = []
        self.last_path_stamp: Optional[float] = None

        # Abonnements
        self.create_subscription(Odometry, '/odom', self.on_odom, 30)
        self.create_subscription(Imu, '/imu', self.on_imu, 50)
        self.create_subscription(Path, '/plan', self.on_plan, 10)
        self.create_subscription(Float32MultiArray, '/traversability/info',
                                 self.on_trav_info, 10)
        self.create_subscription(GoalStatusArray,
                                 '/navigate_to_pose/_action/status',
                                 self.on_goal_status, 10)

        refresh = float(self.get_parameter('refresh_hz').value)
        self.create_timer(1.0 / refresh, self.tick)

        self.get_logger().info(
            f"Superviseur démarré. Scénario={self.scenario}, "
            f"cible=({self.goal_x:.1f}, {self.goal_y:.1f}), charge={self.payload:.0f} kg")

    # ------------------- callbacks --------------------
    def on_odom(self, msg: Odometry):
        p = msg.pose.pose
        q = p.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (p.position.x, p.position.y, yaw)
        v = msg.twist.twist.linear
        speed = math.hypot(v.x, v.y)
        # Énergie ~ proportionnelle à v^2 + facteur pente
        slope_factor = 1.0 + 0.05 * self.current_pitch_deg
        self.energy_consumed += speed * speed * slope_factor * 0.05

    def on_imu(self, msg: Imu):
        q = msg.orientation
        sinp = max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))
        pitch = math.degrees(math.asin(sinp))
        sinr = 2 * (q.w * q.x + q.y * q.z)
        cosr = 1 - 2 * (q.x * q.x + q.y * q.y)
        roll = math.degrees(math.atan2(sinr, cosr))
        slope = math.sqrt(pitch * pitch + roll * roll)
        self.current_pitch_deg = pitch
        if slope > self.max_slope_seen:
            self.max_slope_seen = slope

    def on_plan(self, msg: Path):
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        length = 0.0
        for i in range(1, len(pts)):
            length += math.hypot(pts[i][0] - pts[i-1][0],
                                 pts[i][1] - pts[i-1][1])
        self.path_len = length
        self.last_path_stamp = time.time()

    def on_trav_info(self, msg: Float32MultiArray):
        # [x, y, max_slope, mean_cost, max_cost, payload]
        if len(msg.data) >= 5:
            self.avg_risk = float(msg.data[3])
            self.max_risk = float(msg.data[4])

    def on_goal_status(self, msg: GoalStatusArray):
        if not msg.status_list:
            return
        s = msg.status_list[-1].status
        # 1=ACCEPTED 2=EXECUTING 4=SUCCEEDED 5=CANCELED 6=ABORTED
        mapping = {1: ("ACCEPTÉ", Color.Y),
                   2: ("EN COURS", Color.C),
                   4: ("OBJECTIF ATTEINT", Color.G),
                   5: ("ANNULÉ", Color.M),
                   6: ("ÉCHEC", Color.R)}
        if s in mapping:
            txt, _ = mapping[s]
            self.mode = txt
            self.last_status_text = txt

    # ------------------- helpers --------------------
    def _build_warnings(self):
        w = []
        if self.max_slope_seen > self.max_slope:
            w.append(f"Pente critique dépassée ({self.max_slope_seen:.1f}° > {self.max_slope:.1f}°)")
        if self.max_risk > 80:
            w.append(f"Cellule à risque élevé détectée (coût max {self.max_risk:.0f}/100)")
        if self.payload >= 800:
            w.append("Charge utile lourde - stabilité réduite en pente")
        dist_remaining = math.hypot(self.goal_x - self.pose[0],
                                     self.goal_y - self.pose[1])
        if self.path_len == 0.0 and dist_remaining > 1.0:
            w.append("Pas de plan global reçu")
        self.warnings = w

    def _eta(self) -> float:
        if self.path_len <= 0.1:
            return 0.0
        # Vitesse moyenne hypothèse 0.7 m/s, dégradée par risque
        risk_factor = 1.0 + (self.avg_risk / 100.0) * 0.5
        return self.path_len / max(0.4, 0.7 / risk_factor)

    # ------------------- rendu --------------------
    def tick(self):
        self._build_warnings()
        clear_screen()
        elapsed = time.time() - self.t_start
        eta = self._eta()
        dist_remaining = math.hypot(self.goal_x - self.pose[0],
                                     self.goal_y - self.pose[1])

        def line(label, value, color=Color.W):
            sys.stdout.write(f"  {Color.BOLD}{label:<32}{Color.RESET} "
                              f"{color}{value}{Color.RESET}\n")

        sys.stdout.write(f"{Color.BOLD}{Color.C}"
                          "════════════════════════════════════════════════════════════════\n")
        sys.stdout.write("        SUPERVISEUR UGV AUTONOME HORS-ROUTE — TEMPS RÉEL        \n")
        sys.stdout.write("════════════════════════════════════════════════════════════════"
                          f"{Color.RESET}\n\n")

        sys.stdout.write(f"  {Color.BOLD}Scénario :{Color.RESET} {Color.Y}{self.scenario}{Color.RESET}"
                          f"     {Color.BOLD}Mode :{Color.RESET} {Color.C}{self.mode}{Color.RESET}\n\n")

        sys.stdout.write(f"  {Color.BOLD}— Localisation —{Color.RESET}\n")
        line("Position courante (m)",
             f"x={self.pose[0]:+7.2f}  y={self.pose[1]:+7.2f}  cap={math.degrees(self.pose[2]):+6.1f}°")
        line("Objectif (point B)",
             f"x={self.goal_x:+7.2f}  y={self.goal_y:+7.2f}")
        line("Distance restante", f"{dist_remaining:6.2f} m",
             Color.G if dist_remaining < 2.0 else Color.W)

        sys.stdout.write(f"\n  {Color.BOLD}— Trajectoire & Coût —{Color.RESET}\n")
        line("Longueur du plan global", f"{self.path_len:6.2f} m")
        line("Risque moyen sur la carte", f"{self.avg_risk:5.1f} / 100",
             Color.R if self.avg_risk > 60 else (Color.Y if self.avg_risk > 30 else Color.G))
        line("Risque maximal localisé", f"{self.max_risk:5.1f} / 100",
             Color.R if self.max_risk > 80 else (Color.Y if self.max_risk > 50 else Color.G))

        sys.stdout.write(f"\n  {Color.BOLD}— Sécurité véhicule —{Color.RESET}\n")
        line("Pente max rencontrée", f"{self.max_slope_seen:5.1f}°",
             Color.R if self.max_slope_seen > self.max_slope else Color.G)
        line("Pente courante (pitch)", f"{self.current_pitch_deg:+5.1f}°")
        line("Charge utile transportée", f"{self.payload:6.0f} kg")

        sys.stdout.write(f"\n  {Color.BOLD}— Énergie & Temps —{Color.RESET}\n")
        line("Énergie estimée consommée", f"{self.energy_consumed:6.2f} unités")
        line("Temps écoulé", f"{int(elapsed):4d} s")
        line("Temps de trajet estimé (ETA)",
             f"{int(eta):4d} s" if eta > 0 else "—")

        sys.stdout.write(f"\n  {Color.BOLD}— Alertes —{Color.RESET}\n")
        if not self.warnings:
            sys.stdout.write(f"  {Color.G}  Aucune alerte active.{Color.RESET}\n")
        else:
            for w in self.warnings:
                sys.stdout.write(f"  {Color.R}  ⚠ {w}{Color.RESET}\n")

        sys.stdout.write(f"\n  {Color.BOLD}{Color.C}"
                          "────────────────────────────────────────────────────────────────"
                          f"{Color.RESET}\n")
        sys.stdout.write(f"  Touche Ctrl+C pour quitter le superviseur.\n")
        sys.stdout.flush()


def main(args=None):
    rclpy.init(args=args)
    node = SupervisorDashboard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
