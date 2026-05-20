#!/usr/bin/env python3
"""
velocity_modulator
==================

Module-tampon entre Nav2 et Gazebo : Nav2 publie sur /cmd_vel_raw, ce noeud
calcule un facteur terrain k en fonction de la position du robot et des
features du scénario courant, puis republie une commande mise à l'échelle
sur /cmd_vel (le pont ros_gz consomme /cmd_vel et le transmet au robot).

Facteurs terrain :
  - mountain                   -> 0.30  (pente raide, le robot peine)
  - mud                        -> 0.50  (adhérence réduite)
  - water / hole / tree / rock -> 0.05  (létal/bloqué : ne devrait pas
                                         arriver, mais fail-safe)
  - sol normal                 -> 1.00  (pleine vitesse)

Si plusieurs features chevauchent le robot, on prend le minimum (worst case).
Un lissage exponentiel (alpha=0.3) sur k évite les à-coups en entrée/sortie
de feature. L'angulaire est scalé en sqrt(k) pour conserver une capacité de
manoeuvre raisonnable même quand on est ralenti.

Topics :
  In  : /cmd_vel_raw        (geometry_msgs/Twist) -- sortie Nav2
  In  : /odom               (nav_msgs/Odometry)   -- position courante
  Out : /cmd_vel            (geometry_msgs/Twist) -- vers le robot Gazebo
  Out : /terrain_factor     (std_msgs/Float32)    -- k courant pour l'UI

Fichier de scénario :
  /tmp/ugv_runtime_scenario.json -- rechargé automatiquement sur changement
  de mtime (poll 1 Hz). Si absent, on reste à k=1.0 (vitesse pleine).
"""
from __future__ import annotations

import json
import math
import os
from typing import List, Optional

import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32

from ugv_supervisor import paths as ugv_paths


SCENARIO_JSON_PATH = ugv_paths.get_scenario_json()

# Watchdog : si on ne reçoit plus de /cmd_vel_raw pendant TIMEOUT_S, on
# republie un Twist nul à WATCHDOG_HZ. Empêche le robot de continuer en
# roue libre si Nav2 crashe.
WATCHDOG_HZ = 10.0
# Timeout généreux : Nav2 peut avoir des hoquets de planification de >0.5s ;
# on ne veut PAS arrêter le robot dans ces moments. Le watchdog est un
# fail-safe pour les vrais crashes (>1.5s), pas un frein qualité.
WATCHDOG_TIMEOUT_S = 1.5

# Facteurs par type de feature. Réglés pour rester rapide sur sol normal
# et ralentir SEULEMENT sur les features traversables (mountain/mud).
TERRAIN_FACTORS = {
    "mountain": 0.55,   # pente : moitié vitesse
    "mud":      0.70,   # boue : 70%
    "water":    0.10,   # létal (le robot ne devrait pas y être)
    "hole":     0.10,
    "tree":     0.10,
    "rock":     0.10,
}
DEFAULT_FACTOR = 1.0  # sol normal -> pleine vitesse

# Lissage exponentiel du facteur. Plus élevé = réaction plus rapide.
SMOOTHING_ALPHA = 0.6


class VelocityModulator(Node):
    def __init__(self):
        super().__init__('velocity_modulator')

        # Etat interne
        self._features: List[dict] = []
        self._scenario_mtime: Optional[float] = None
        self._scenario_path = SCENARIO_JSON_PATH
        self._robot_x: float = 0.0
        self._robot_y: float = 0.0
        self._have_odom: bool = False
        self._k_smoothed: float = DEFAULT_FACTOR
        self._warned_missing_scenario: bool = False

        # Watchdog : dernière réception de /cmd_vel_raw + état du watchdog.
        # ``None`` signifie qu'on n'a jamais reçu de commande -- dans ce cas
        # on N'arme PAS le watchdog (on ne publie rien tant que personne ne
        # commande, pour ne pas écraser un éventuel commandant manuel).
        self._last_cmd_raw_ns: Optional[int] = None
        self._watchdog_active: bool = False

        # QoS robustes pour les commandes haute fréquence
        cmd_qos = QoSProfile(depth=10,
                             reliability=QoSReliabilityPolicy.RELIABLE)
        odom_qos = QoSProfile(depth=30,
                              reliability=QoSReliabilityPolicy.RELIABLE)

        # Pub/Sub
        self._pub_cmd = self.create_publisher(Twist, '/cmd_vel', cmd_qos)
        self._pub_factor = self.create_publisher(Float32, '/terrain_factor', 10)

        self.create_subscription(Twist, '/cmd_vel_raw',
                                 self._on_cmd_vel_raw, cmd_qos)
        self.create_subscription(Odometry, '/odom',
                                 self._on_odom, odom_qos)

        # Poll du fichier scénario à 1 Hz
        self.create_timer(1.0, self._poll_scenario)
        # Publication périodique du facteur courant (UI)
        self.create_timer(0.5, self._publish_factor)
        # Watchdog : 10 Hz, publie Twist nul si /cmd_vel_raw silencieux > 0.3 s
        self.create_timer(1.0 / WATCHDOG_HZ, self._watchdog_tick)

        # Premier chargement immédiat
        self._poll_scenario()

        self.get_logger().info(
            "velocity_modulator prêt — /cmd_vel_raw -> /cmd_vel "
            "(k mountain=0.30, mud=0.50, létal=0.05, défaut=1.00) ; "
            f"watchdog={WATCHDOG_HZ:.0f} Hz, timeout={WATCHDOG_TIMEOUT_S:.2f} s")

    # -------------------------------------------------------------------
    # Lecture / rechargement du scénario
    # -------------------------------------------------------------------
    def _poll_scenario(self) -> None:
        """Recharge le JSON scénario si mtime a changé. Sinon ne fait rien."""
        try:
            stat = os.stat(self._scenario_path)
        except FileNotFoundError:
            if not self._warned_missing_scenario:
                self.get_logger().warn(
                    f"Fichier scénario {self._scenario_path} introuvable — "
                    "facteur terrain forcé à 1.0 (vitesse pleine).")
                self._warned_missing_scenario = True
            self._features = []
            return
        except OSError as e:
            self.get_logger().warn(f"Stat scénario impossible : {e}")
            return

        if self._scenario_mtime is not None and stat.st_mtime == self._scenario_mtime:
            return  # inchangé

        try:
            with open(self._scenario_path, 'r', encoding='utf-8') as fh:
                data = json.load(fh)
        except (OSError, json.JSONDecodeError) as e:
            self.get_logger().warn(f"Lecture scénario impossible : {e}")
            return

        features = data.get('features', []) or []
        # Validation minimale
        cleaned: List[dict] = []
        for f in features:
            try:
                cleaned.append({
                    'type': str(f['type']),
                    'x': float(f['x']),
                    'y': float(f['y']),
                    'radius': float(f['radius']),
                })
            except (KeyError, TypeError, ValueError):
                continue

        self._features = cleaned
        self._scenario_mtime = stat.st_mtime
        self._warned_missing_scenario = False
        self.get_logger().info(
            f"Scénario rechargé — {len(self._features)} features actives "
            f"(type={data.get('scenario_type', '?')}).")

    # -------------------------------------------------------------------
    # Callbacks ROS
    # -------------------------------------------------------------------
    def _on_odom(self, msg: Odometry) -> None:
        # Odom est dans la frame odom ; le scénario est dans la frame monde
        # Gazebo. Le robot spawne à (-8,-8) et odom a son origine sur ce point
        # (cf. static_tf map->odom à -8,-8). Donc x_monde = x_odom - 8.
        # NB : on doit donc convertir odom -> monde pour matcher les features.
        self._robot_x = msg.pose.pose.position.x + (-8.0)
        self._robot_y = msg.pose.pose.position.y + (-8.0)
        self._have_odom = True

    def _on_cmd_vel_raw(self, msg: Twist) -> None:
        # Watchdog : mémorise l'instant de la dernière commande Nav2.
        self._last_cmd_raw_ns = self.get_clock().now().nanoseconds
        if self._watchdog_active:
            self._watchdog_active = False
            self.get_logger().info(
                "Watchdog cmd_vel: commande reçue, sortie du mode arrêt.")

        k_target = self._compute_terrain_factor()
        # Lissage exponentiel
        self._k_smoothed = (SMOOTHING_ALPHA * k_target
                            + (1.0 - SMOOTHING_ALPHA) * self._k_smoothed)
        k = self._k_smoothed
        k_ang = math.sqrt(max(k, 1e-6))  # conserve un peu de manoeuvre

        out = Twist()
        out.linear.x = msg.linear.x * k
        out.linear.y = msg.linear.y * k
        out.linear.z = msg.linear.z
        out.angular.x = msg.angular.x
        out.angular.y = msg.angular.y
        out.angular.z = msg.angular.z * k_ang
        self._pub_cmd.publish(out)

    # -------------------------------------------------------------------
    # Watchdog
    # -------------------------------------------------------------------
    def _watchdog_tick(self) -> None:
        """Publie un Twist nul si /cmd_vel_raw est silencieux > TIMEOUT_S.

        On n'arme le watchdog qu'APRÈS la première commande reçue : sinon
        on enverrait des zéros en boucle dès le démarrage, avant que Nav2
        n'ait fini son init.
        """
        if self._last_cmd_raw_ns is None:
            return  # jamais reçu de commande -> watchdog désarmé
        now_ns = self.get_clock().now().nanoseconds
        dt_s = (now_ns - self._last_cmd_raw_ns) * 1e-9
        if dt_s <= WATCHDOG_TIMEOUT_S:
            return
        if not self._watchdog_active:
            self._watchdog_active = True
            self.get_logger().warn(
                f"Watchdog cmd_vel: aucune commande depuis {dt_s:.2f} s "
                "(>0.30 s) — publication de Twist nul à 10 Hz jusqu'au retour "
                "de la commande.")
        # Publication d'un Twist nul (arrêt complet) à WATCHDOG_HZ
        self._pub_cmd.publish(Twist())

    # -------------------------------------------------------------------
    # Calcul du facteur
    # -------------------------------------------------------------------
    def _compute_terrain_factor(self) -> float:
        """Retourne le minimum des facteurs des features chevauchant le robot."""
        if not self._features or not self._have_odom:
            return DEFAULT_FACTOR

        worst = DEFAULT_FACTOR
        for f in self._features:
            dx = self._robot_x - f['x']
            dy = self._robot_y - f['y']
            if (dx * dx + dy * dy) <= (f['radius'] * f['radius']):
                factor = TERRAIN_FACTORS.get(f['type'], DEFAULT_FACTOR)
                if factor < worst:
                    worst = factor
        return worst

    def _publish_factor(self) -> None:
        msg = Float32()
        msg.data = float(self._k_smoothed)
        self._pub_factor.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = VelocityModulator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
