#!/usr/bin/env python3
"""
traversability_analyzer
=======================

Nœud ROS 2 calculant une carte de traversabilité (coût) pour la navigation
hors-route. Pour chaque cellule d'une grille fixe en frame "map", on calcule :

    slope_score      : pente locale (depuis grille d'élévation ou hazards)
    roughness_score  : rugosité (variance locale de l'élévation/obstacles)
    obstacle_score   : densité d'obstacles vue par le LiDAR
    stability_score  : risque de basculement -- SSF Gillespie (D.2)
                       Référence : Gillespie, *Fundamentals of Vehicle
                       Dynamics*, SAE 1992, ch. 9 ; NHTSA Rollover Resistance
                       Rating FMVSS 575.
    energy_score     : coût énergétique -- modèle Bekker-Wong (D.3)
                       P = (m·g·sin θ + C_r(terrain)·m·g·cos θ)·v
                       Référence : Wong, *Theory of Ground Vehicles* 4e ed.
                       2008, eq. 3.21 ; Bekker, *Theory of Land Locomotion*
                       1956.
    safety_score     : zones dangereuses connues (boue, eau, etc.)

Cost final (cellule) =
    w_slope * slope + w_rough * roughness + w_obs * obstacle
    + w_stab * stability + w_energy * energy + w_safety * safety

Publications :
    /traversability_grid (nav_msgs/OccupancyGrid)   coût normalisé 0-100
    /risk_map            (nav_msgs/OccupancyGrid)   composantes risque
    /traversability/info (std_msgs/Float32MultiArray) métriques live

Abonnements :
    /scan       sensor_msgs/LaserScan       obstacles
    /odom       nav_msgs/Odometry           pose courante
    /imu        sensor_msgs/Imu             pente courante

Version minimale : utilise LaserScan + zones de risque statiques YAML.
Évolution : remplacer par un point cloud + GridMap.
"""
import json
import math
import os
import tempfile
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
import tf2_ros
from tf2_ros import TransformException

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan, Imu
from std_msgs.msg import Float32MultiArray, Header

from traversability_analyzer.physics import (
    compute_stability_layer,
    compute_energy_layer,
    build_terrain_type_grid,
)


# Chemin par défaut du JSON runtime. Pas d'import dur sur ugv_supervisor.paths
# (les deux paquets sont indépendants). On reproduit la même règle :
# $UGV_RUNTIME_DIR ou tempfile.gettempdir(), basename fixe.
def _default_scenario_json_path() -> str:
    base = os.environ.get("UGV_RUNTIME_DIR", "").strip() \
        or tempfile.gettempdir()
    return os.path.join(base, "ugv_runtime_scenario.json")


# --------------------------------------------------------------------------
# Configuration
# --------------------------------------------------------------------------
@dataclass
class HazardZone:
    """Zone de risque statique connue a priori (ex: boue, eau)."""
    cx: float
    cy: float
    sx: float
    sy: float
    kind: str          # 'mud' | 'water' | 'rock' | 'narrow'
    severity: float    # 0..1


@dataclass
class CostWeights:
    slope: float = 0.20
    roughness: float = 0.15
    obstacle: float = 0.30
    stability: float = 0.15
    energy: float = 0.10
    safety: float = 0.10

    def total(self):
        return (self.slope + self.roughness + self.obstacle
                + self.stability + self.energy + self.safety)


# --------------------------------------------------------------------------
# Nœud principal
# --------------------------------------------------------------------------
class TraversabilityAnalyzer(Node):
    def __init__(self):
        super().__init__('traversability_analyzer')

        # Paramètres ROS
        self.declare_parameter('grid_size_m', 40.0)
        self.declare_parameter('resolution', 0.25)
        self.declare_parameter('payload_kg', 1000.0)
        self.declare_parameter('vehicle_mass_kg', 250.0)
        self.declare_parameter('max_safe_slope_deg', 18.0)
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('publish_period_s', 0.5)
        self.declare_parameter('w_slope', 0.20)
        self.declare_parameter('w_rough', 0.15)
        self.declare_parameter('w_obstacle', 0.30)
        self.declare_parameter('w_stability', 0.15)
        self.declare_parameter('w_energy', 0.10)
        self.declare_parameter('w_safety', 0.10)
        self.declare_parameter('scenario', 'easy_terrain')
        self.declare_parameter('scenario_json_path',
                               _default_scenario_json_path())

        self.grid_size_m = self.get_parameter('grid_size_m').value
        self.res = self.get_parameter('resolution').value
        self.payload = float(self.get_parameter('payload_kg').value)
        self.veh_mass = float(self.get_parameter('vehicle_mass_kg').value)
        self.max_slope_deg = float(self.get_parameter('max_safe_slope_deg').value)
        self.frame_id = self.get_parameter('frame_id').value
        self.scenario = self.get_parameter('scenario').value
        self.scenario_json_path = self.get_parameter('scenario_json_path').value
        self._scenario_json_mtime: Optional[float] = None

        self.weights = CostWeights(
            slope=self.get_parameter('w_slope').value,
            roughness=self.get_parameter('w_rough').value,
            obstacle=self.get_parameter('w_obstacle').value,
            stability=self.get_parameter('w_stability').value,
            energy=self.get_parameter('w_energy').value,
            safety=self.get_parameter('w_safety').value,
        )

        # Grille
        self.N = int(self.grid_size_m / self.res)
        self.origin_x = -self.grid_size_m / 2.0
        self.origin_y = -self.grid_size_m / 2.0

        # Buffers persistents (cumulatifs)
        self.obstacle_hits = np.zeros((self.N, self.N), dtype=np.float32)
        self.elev_estimate = np.zeros((self.N, self.N), dtype=np.float32)
        self.elev_count    = np.zeros((self.N, self.N), dtype=np.float32)

        # Etat dynamique
        self.current_pose = (0.0, 0.0, 0.0)  # x, y, yaw
        self.current_pitch = 0.0
        self.current_roll = 0.0
        self.max_slope_seen = 0.0

        # Zones statiques : on tente d'abord le JSON runtime (scénario aléatoire),
        # sinon fallback sur les hazards câblés en dur par scénario nommé.
        self.hazards: List[HazardZone] = []
        # ``features`` : copie de la liste JSON (si dispo) — utilisée pour
        # construire la grille de terrain Bekker-Wong. Vide en mode hazards
        # câblés (l'énergie retombe alors sur du terrain ``normal`` partout).
        self.features: List[dict] = []
        if not self._try_load_scenario_json():
            self.hazards = self._load_scenario_hazards(self.scenario)
            self.features = self._hazards_to_features_compat(self.hazards)
            self.get_logger().info(
                f"Hazards chargés depuis le scénario câblé : {self.scenario}")

        # Pré-calcul des scores statiques (slope/safety) sur la grille
        self._precompute_static_layers()

        # TF
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Publishers
        qos = QoSProfile(depth=1,
                         reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_trav = self.create_publisher(OccupancyGrid, '/traversability_grid', qos)
        self.pub_risk = self.create_publisher(OccupancyGrid, '/risk_map', qos)
        self.pub_info = self.create_publisher(Float32MultiArray, '/traversability/info', 10)

        # Subscribers
        self.create_subscription(LaserScan, '/scan', self.on_scan, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 30)
        self.create_subscription(Imu, '/imu', self.on_imu, 50)

        # Timer publication
        period = float(self.get_parameter('publish_period_s').value)
        self.create_timer(period, self.publish_grids)

        # Timer de surveillance du fichier JSON runtime (2 Hz)
        # -> recharge automatique des hazards quand le scénario change.
        self.create_timer(0.5, self._poll_scenario_json)

        self.get_logger().info(
            f"Analyseur de traversabilité démarré. "
            f"Grille {self.N}x{self.N} @ {self.res} m, scénario={self.scenario}, "
            f"charge utile={self.payload:.0f} kg")

    # ------------------------------------------------------------------
    # Chargement runtime depuis le JSON (scénarios aléatoires)
    # ------------------------------------------------------------------
    # Mapping type de feature JSON -> (kind interne, fonction sévérité)
    _FEATURE_KIND = {
        'tree':     'obstacle',
        'rock':     'obstacle',
        'water':    'water',
        'mud':      'mud',
        'mountain': 'slope',
        'hole':     'wall',
    }

    # Mapping inverse pour reconstruire des "features" depuis les hazards
    # câblés. Utilisé uniquement pour pouvoir bâtir un terrain_type_grid
    # cohérent en mode fallback (pas de JSON runtime).
    _KIND_TO_FTYPE_COMPAT = {
        'obstacle': 'tree',
        'wall':     'hole',
        'slope':    'mountain',
        'mud':      'mud',
        'water':    'water',
        'rough':    'rock',
        'narrow':   'tree',
    }

    def _hazards_to_features_compat(self, hazards: List[HazardZone]) -> List[dict]:
        """Convertit HazardZone -> feature JSON (mode fallback hardcoded)."""
        out: List[dict] = []
        for h in hazards:
            ftype = self._KIND_TO_FTYPE_COMPAT.get(h.kind)
            if ftype is None:
                continue
            radius = max(h.sx, h.sy) / 2.0
            out.append({
                'type': ftype,
                'x': float(h.cx),
                'y': float(h.cy),
                'radius': float(radius),
                'severity': float(h.severity),
            })
        return out

    def _features_to_hazards(self, features: List[dict]) -> List[HazardZone]:
        """Convertit la liste de features JSON en HazardZone analyzer."""
        out: List[HazardZone] = []
        for f in features:
            ftype = f.get('type')
            kind = self._FEATURE_KIND.get(ftype)
            if kind is None:
                continue
            try:
                cx = float(f['x'])
                cy = float(f['y'])
                radius = float(f['radius'])
                severity = float(f.get('severity', 1.0))
            except (KeyError, TypeError, ValueError):
                continue
            side = max(2.0 * radius, 1e-3)
            out.append(HazardZone(cx=cx, cy=cy, sx=side, sy=side,
                                  kind=kind, severity=severity))
        return out

    def _try_load_scenario_json(self) -> bool:
        """Charge le JSON runtime s'il existe. Retourne True si chargé."""
        path = self.scenario_json_path
        if not path or not os.path.isfile(path):
            return False
        try:
            mtime = os.path.getmtime(path)
            with open(path, 'r', encoding='utf-8') as fh:
                data = json.load(fh)
            features = data.get('features', [])
            if not isinstance(features, list):
                return False
            self.hazards = self._features_to_hazards(features)
            self.features = list(features)
            self._scenario_json_mtime = mtime
            return True
        except (OSError, json.JSONDecodeError) as e:
            self.get_logger().warn(
                f"Echec lecture {path} : {e}")
            return False

    def _poll_scenario_json(self):
        """Surveille le mtime du JSON runtime. Recharge si modifié."""
        path = self.scenario_json_path
        if not path or not os.path.isfile(path):
            return
        try:
            mtime = os.path.getmtime(path)
        except OSError:
            return
        if mtime == self._scenario_json_mtime:
            return
        # Fichier nouveau ou modifié
        if self._try_load_scenario_json():
            self._precompute_static_layers()
            # On remet à zéro l'historique LiDAR : la carte a changé.
            self.obstacle_hits[:] = 0.0
            self.get_logger().info(
                f"Scénario runtime rechargé : "
                f"{len(self.hazards)} zones de risque depuis {path}")

    # ------------------------------------------------------------------
    # Configuration des hazards par scénario
    # ------------------------------------------------------------------
    def _load_scenario_hazards(self, scenario: str) -> List[HazardZone]:
        """Zones de risque connues a priori (cohérentes avec les .world)."""
        if scenario == 'muddy':
            return [
                HazardZone(2, 0, 3, 3, 'mud', 0.85),
                HazardZone(-2, 3, 2, 4, 'mud', 0.85),
                HazardZone(4, -3, 2, 2, 'water', 1.0),
            ]
        if scenario == 'mixed':
            return [
                HazardZone(0, 4, 2, 2, 'mud', 0.85),
                HazardZone(5, 5, 3, 2, 'slope', 0.6),  # ramp area
            ]
        if scenario == 'mountain':
            return [
                HazardZone(3, 3, 6, 6, 'slope', 0.7),
                HazardZone(-3, -3, 7, 7, 'slope', 0.75),
                HazardZone(5, -4, 5, 5, 'slope', 0.6),
            ]
        if scenario == 'rocky':
            # roughness elevated globally in central zone
            return [HazardZone(0, 0, 12, 12, 'rough', 0.4)]
        if scenario == 'forest':
            return [HazardZone(2, 2, 10, 10, 'narrow', 0.45)]
        if scenario == 'blocked':
            return [HazardZone(0, 0, 12, 1.5, 'wall', 1.0)]
        return []

    def _precompute_static_layers(self):
        """Calcule slope_static, safety_static, energy_base, obstacle_static à partir des hazards.

        Sémantique létalité (alignée avec path_planner._build_static_layers) :
          * tree / rock / water / hole : LÉTAUX -> obstacle_static
          * mountain (slope)           : traversable, coût élevé (PAS obstacle)
          * mud                        : traversable, coût moyen
        """
        self.slope_layer = np.zeros((self.N, self.N), dtype=np.float32)
        self.safety_layer = np.zeros((self.N, self.N), dtype=np.float32)
        self.rough_static = np.zeros((self.N, self.N), dtype=np.float32)
        self.energy_layer = np.zeros((self.N, self.N), dtype=np.float32)
        self.obstacle_static = np.zeros((self.N, self.N), dtype=np.float32)

        # Grille des types de terrain (Bekker-Wong). Reconstruite à chaque
        # changement de scénario via les features (JSON runtime ou hazards
        # convertis). Default partout : "normal".
        self.terrain_type_grid = build_terrain_type_grid(
            self.features, self.N, self.res, self.origin_x)

        ys, xs = np.indices((self.N, self.N))
        wx = self.origin_x + (xs + 0.5) * self.res
        wy = self.origin_y + (ys + 0.5) * self.res

        for h in self.hazards:
            dx = (wx - h.cx) / (h.sx / 2.0 + 1e-6)
            dy = (wy - h.cy) / (h.sy / 2.0 + 1e-6)
            r2 = dx * dx + dy * dy
            mask = np.exp(-r2 * 1.5)  # gaussian falloff

            if h.kind in ('slope',):
                # Montagne : traversable mais TRES coûteuse (pas obstacle)
                self.slope_layer = np.maximum(self.slope_layer, mask * h.severity)
                self.rough_static = np.maximum(self.rough_static, mask * h.severity * 0.5)
                self.energy_layer = np.maximum(self.energy_layer, mask * h.severity * 0.7)
            elif h.kind == 'mud':
                self.safety_layer = np.maximum(self.safety_layer, mask * h.severity)
                self.energy_layer = np.maximum(self.energy_layer, mask * (h.severity * 0.7))
            elif h.kind == 'water':
                # Eau : LÉTALE
                self.safety_layer = np.maximum(self.safety_layer, mask * h.severity)
                self.energy_layer = np.maximum(self.energy_layer, mask * (h.severity * 0.7))
                self.obstacle_static = np.maximum(self.obstacle_static, mask * h.severity)
            elif h.kind in ('rough', 'rocky'):
                self.rough_static = np.maximum(self.rough_static, mask * h.severity)
            elif h.kind in ('narrow',):
                self.safety_layer = np.maximum(self.safety_layer, mask * h.severity * 0.4)
            elif h.kind in ('wall',):
                # Trous (hole) : LÉTAUX
                self.safety_layer = np.maximum(self.safety_layer, mask * h.severity)
                self.obstacle_static = np.maximum(self.obstacle_static, mask * h.severity)
            elif h.kind in ('obstacle',):
                # Arbres / rocs : LÉTAUX
                self.safety_layer = np.maximum(self.safety_layer, mask * h.severity)
                self.rough_static = np.maximum(self.rough_static, mask * h.severity * 0.4)
                self.obstacle_static = np.maximum(self.obstacle_static, mask * h.severity)

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------
    def on_odom(self, msg: Odometry):
        p = msg.pose.pose
        q = p.orientation
        # yaw from quaternion
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        self.current_pose = (p.position.x, p.position.y, yaw)

    def on_imu(self, msg: Imu):
        q = msg.orientation
        # roll
        sinr = 2 * (q.w * q.x + q.y * q.z)
        cosr = 1 - 2 * (q.x * q.x + q.y * q.y)
        roll = math.atan2(sinr, cosr)
        # pitch
        sinp = 2 * (q.w * q.y - q.z * q.x)
        sinp = max(-1.0, min(1.0, sinp))
        pitch = math.asin(sinp)
        self.current_roll = roll
        self.current_pitch = pitch
        slope = math.degrees(math.sqrt(roll * roll + pitch * pitch))
        if slope > self.max_slope_seen:
            self.max_slope_seen = slope

    def on_scan(self, msg: LaserScan):
        """Marque les cellules touchées par chaque rayon laser."""
        x, y, yaw = self.current_pose
        angle = msg.angle_min
        for r in msg.ranges:
            if math.isfinite(r) and msg.range_min < r < msg.range_max:
                # Position dans le frame monde
                px = x + r * math.cos(yaw + angle)
                py = y + r * math.sin(yaw + angle)
                ix, iy = self.world_to_grid(px, py)
                if 0 <= ix < self.N and 0 <= iy < self.N:
                    self.obstacle_hits[iy, ix] += 1.0
            angle += msg.angle_increment

        # Décroissance lente pour oublier les mesures anciennes
        self.obstacle_hits *= 0.985

    # ------------------------------------------------------------------
    # Conversion
    # ------------------------------------------------------------------
    def world_to_grid(self, x, y) -> Tuple[int, int]:
        ix = int((x - self.origin_x) / self.res)
        iy = int((y - self.origin_y) / self.res)
        return ix, iy

    # ------------------------------------------------------------------
    # Calcul du coût et publication
    # ------------------------------------------------------------------
    def compute_costmap(self) -> Tuple[np.ndarray, np.ndarray]:
        # 1. obstacle_score : combinaison hits LiDAR + couche statique
        #    (la couche statique garantit la létalité des features connues
        #    a priori, même quand le LiDAR ne les voit pas encore).
        hits = self.obstacle_hits
        max_hits = float(hits.max()) if hits.max() > 0 else 1.0
        obstacle_lidar = np.clip(hits / max(max_hits * 0.6, 1.0), 0.0, 1.0)
        obstacle_score = np.maximum(obstacle_lidar, self.obstacle_static)

        # 2. roughness : variance locale 3x3 des hits + couche statique
        kernel = np.ones((3, 3), dtype=np.float32) / 9.0
        mean3 = _convolve2d(obstacle_score, kernel)
        var3  = np.abs(obstacle_score - mean3)
        roughness_score = np.clip(var3 * 3.0 + self.rough_static, 0.0, 1.0)

        # 3. slope_score : couche statique
        slope_score = self.slope_layer.copy()

        # 4. stability_score : SSF Gillespie (D.2)
        # h_cg = (m_chassis·h_chassis + m_payload·h_payload) / m_total
        # θ_critique = atan(t / (2·h_cg))
        # pénalité = slope_rad / θ_critique, clip [0,1].
        # Une charge utile élevée -> h_cg monte -> θ_c baisse -> pénalité haute.
        stability_pure = compute_stability_layer(slope_score,
                                                 payload_kg=self.payload)
        stability_score = np.clip(stability_pure + roughness_score * 0.3,
                                  0.0, 1.0)

        # 5. energy_score : Bekker-Wong (D.3)
        # P = (m·g·sin(θ) + C_r·m·g·cos(θ))·v normalisé par P_max.
        energy_phys = compute_energy_layer(slope_score,
                                           self.terrain_type_grid,
                                           payload_kg=self.payload)
        # Contribution rugosité (vibrations) + couche heuristique historique
        # pour ne pas casser les comportements connus en mode fallback.
        energy_score = np.clip(energy_phys + roughness_score * 0.15
                               + self.energy_layer * 0.20, 0.0, 1.0)

        # 6. safety_score
        safety_score = np.clip(self.safety_layer + obstacle_score * 0.4, 0.0, 1.0)

        # Fonction de coût finale
        w = self.weights
        total_cost = (w.slope * slope_score
                      + w.roughness * roughness_score
                      + w.obstacle * obstacle_score
                      + w.stability * stability_score
                      + w.energy * energy_score
                      + w.safety * safety_score) / max(w.total(), 1e-6)

        # Cellules "lethal" si obstacle direct > seuil
        lethal_mask = obstacle_score > 0.85
        total_cost[lethal_mask] = 1.0

        # Risk map = mélange stability + safety pour visualisation
        risk_map = np.clip(stability_score * 0.5 + safety_score * 0.5, 0.0, 1.0)

        return total_cost, risk_map

    def publish_grids(self):
        cost, risk = self.compute_costmap()
        stamp = self.get_clock().now().to_msg()

        msg_t = self._array_to_occupancygrid(cost, stamp)
        msg_r = self._array_to_occupancygrid(risk, stamp)
        self.pub_trav.publish(msg_t)
        self.pub_risk.publish(msg_r)

        # Métriques live pour le superviseur
        info = Float32MultiArray()
        info.data = [
            float(self.current_pose[0]),
            float(self.current_pose[1]),
            float(self.max_slope_seen),
            float(np.mean(cost) * 100.0),
            float(np.max(cost) * 100.0),
            float(self.payload),
        ]
        self.pub_info.publish(info)

    def _array_to_occupancygrid(self, arr: np.ndarray, stamp) -> OccupancyGrid:
        g = OccupancyGrid()
        g.header = Header(stamp=stamp, frame_id=self.frame_id)
        g.info.resolution = float(self.res)
        g.info.width = self.N
        g.info.height = self.N
        g.info.origin.position.x = float(self.origin_x)
        g.info.origin.position.y = float(self.origin_y)
        g.info.origin.position.z = 0.0
        g.info.origin.orientation.w = 1.0
        data = np.clip(arr * 100.0, 0, 100).astype(np.int8)
        g.data = data.flatten(order='C').tolist()
        return g


# --------------------------------------------------------------------------
# Convolution 2D simple sans dépendre de scipy
# --------------------------------------------------------------------------
def _convolve2d(a: np.ndarray, k: np.ndarray) -> np.ndarray:
    ph, pw = k.shape[0] // 2, k.shape[1] // 2
    pad = np.pad(a, ((ph, ph), (pw, pw)), mode='edge')
    out = np.zeros_like(a)
    for i in range(k.shape[0]):
        for j in range(k.shape[1]):
            out += k[i, j] * pad[i:i + a.shape[0], j:j + a.shape[1]]
    return out


def main(args=None):
    rclpy.init(args=args)
    node = TraversabilityAnalyzer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
