#!/usr/bin/env python3
"""
scenario_generator
==================

Generates a random scenario JSON file (per SCENARIO_FORMAT.md) and a matching
Gazebo Harmonic .world file written to /tmp.

Contract:
    * JSON  -> /tmp/ugv_runtime_scenario.json
    * WORLD -> /tmp/ugv_runtime_world.world

The frontend (web_launcher canvas) reads the JSON to draw the map.
The analyzer (traversability_node) reads the JSON to build the cost grid.
Gazebo (gz sim) loads the .world to instantiate physical obstacles.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import random
from typing import Dict, List, Optional, Tuple

from ugv_supervisor import paths as ugv_paths

# ---------------------------------------------------------------------------
# Constantes communes (cohérentes avec SCENARIO_FORMAT.md)
# ---------------------------------------------------------------------------
START: Tuple[float, float] = (-8.0, -8.0)
GOAL: Tuple[float, float] = (8.0, 8.0)
WORLD_SIZE: float = 20.0          # demi-monde = +/- 10 m autour de l'origine
SAFE_RADIUS: float = 1.5          # rayon de sécurité autour de start/goal
MIN_FEATURE_DIST: float = 0.6     # distance minimale entre 2 features (réduite pour densifier)

# Chemins résolus via ugv_supervisor.paths -- surchargeable via
# UGV_RUNTIME_DIR. Conservé en haut du module pour compat ascendante :
# du code externe importe SCENARIO_JSON_PATH.
SCENARIO_JSON_PATH: str = ugv_paths.get_scenario_json()
SCENARIO_WORLD_PATH: str = ugv_paths.get_world_file()

# Plage tirage (x, y) : on tire dans [-9.5, 9.5] pour rester dans le monde.
_BOUND: float = 9.5

# Comptes par type pour chaque scénario (min, max inclus).
# Cartes densifiées : on veut des scènes plus riches pour des tests visuellement parlants.
_COUNTS: Dict[str, Dict[str, Tuple[int, int]]] = {
    "forest_random":   {"tree": (25, 35), "rock": (2, 5)},
    "lake_random":     {"water": (2, 4),  "tree": (8, 14), "rock": (4, 8)},
    "mountain_random": {"mountain": (5, 8), "tree": (6, 12), "rock": (2, 4)},
    "holes_random":    {"hole": (8, 14),  "tree": (8, 12), "rock": (4, 6)},
    "mixed_random":    {"tree": (4, 7),   "water": (2, 3), "mountain": (3, 4),
                        "hole": (3, 5),   "rock": (4, 6)},
}

# Rayon par défaut (min, max) par type.
_RADIUS_RANGE: Dict[str, Tuple[float, float]] = {
    "tree":     (0.20, 0.45),
    "rock":     (0.30, 0.70),
    "water":    (0.80, 1.80),
    "mountain": (1.20, 2.50),
    "hole":     (0.30, 0.60),
    "mud":      (0.80, 1.50),
}

# Sévérité par défaut (min, max) par type (0..1).
# Règle sémantique :
#   tree / rock / water / hole : létaux  -> sévérité forcée >= 0.95 pour
#       que le seuil 'obstacle > 0.85' du costmap les marque létaux au centre.
#   mountain                   : traversable mais coût très élevé (~0.85)
#                                -> NON létal, le planneur 'shortest' peut le
#                                franchir, le 'safest' le contourne.
#   mud                        : traversable, coût moyen (~0.55).
_SEVERITY_RANGE: Dict[str, Tuple[float, float]] = {
    "tree":     (1.00, 1.00),
    "rock":     (0.95, 1.00),
    "water":    (0.95, 1.00),
    "mountain": (0.80, 0.85),
    "hole":     (1.00, 1.00),
    "mud":      (0.50, 0.60),
}


# ---------------------------------------------------------------------------
# Tirage aléatoire avec contraintes spatiales
# ---------------------------------------------------------------------------
def _too_close_to_anchor(x: float, y: float, radius: float) -> bool:
    """True if the feature overlaps the start/goal safety bubble."""
    for ax, ay in (START, GOAL):
        if math.hypot(x - ax, y - ay) < (SAFE_RADIUS + radius):
            return True
    return False


def _too_close_to_existing(x: float, y: float, radius: float,
                           features: List[dict]) -> bool:
    """True if the feature overlaps another already placed feature."""
    for f in features:
        d = math.hypot(x - f["x"], y - f["y"])
        if d < (MIN_FEATURE_DIST + radius + f["radius"]):
            return True
    return False


def _sample_feature(rng: random.Random, ftype: str,
                    placed: List[dict],
                    max_tries: int = 200) -> Optional[dict]:
    """Try to place a feature of given type without overlap."""
    rmin, rmax = _RADIUS_RANGE[ftype]
    smin, smax = _SEVERITY_RANGE[ftype]
    for _ in range(max_tries):
        radius = round(rng.uniform(rmin, rmax), 3)
        x = round(rng.uniform(-_BOUND, _BOUND), 3)
        y = round(rng.uniform(-_BOUND, _BOUND), 3)
        if _too_close_to_anchor(x, y, radius):
            continue
        if _too_close_to_existing(x, y, radius, placed):
            continue
        return {
            "type": ftype,
            "x": x,
            "y": y,
            "radius": radius,
            "severity": round(rng.uniform(smin, smax), 3),
        }
    return None


def _build_features(rng: random.Random, scenario_type: str) -> List[dict]:
    counts_spec = _COUNTS[scenario_type]
    features: List[dict] = []
    # On tire les types les plus contraignants (gros rayons) en premier
    # pour maximiser le taux de placement.
    order = sorted(counts_spec.keys(),
                   key=lambda t: -_RADIUS_RANGE[t][1])
    for ftype in order:
        lo, hi = counts_spec[ftype]
        n = rng.randint(lo, hi)
        for _ in range(n):
            f = _sample_feature(rng, ftype, features)
            if f is not None:
                features.append(f)
    return features


# ---------------------------------------------------------------------------
# Génération du .world Gazebo Harmonic
# ---------------------------------------------------------------------------
# Ambiance par scénario : couleurs ambient/background, sol, direction soleil.
# Permet à chaque biome d'avoir une identité visuelle propre.
_SCENE_BY_SCENARIO: Dict[str, Dict[str, str]] = {
    "forest_random": {
        "ambient":    "0.40 0.42 0.40 1",
        "background": "0.70 0.85 1.00 1",
        "sun_diffuse": "0.85 0.85 0.80 1",
        "sun_direction": "-0.5 0.1 -0.9",
        "fill_diffuse":  "0.25 0.30 0.45 1",
        "ground_ambient": "0.18 0.30 0.14 1",
        "ground_diffuse": "0.25 0.40 0.20 1",
    },
    "lake_random": {
        "ambient":    "0.38 0.42 0.50 1",
        "background": "0.45 0.65 0.95 1",  # ciel bleu profond, humide
        "sun_diffuse": "0.78 0.82 0.90 1",
        "sun_direction": "-0.5 0.1 -0.9",
        "fill_diffuse":  "0.25 0.32 0.50 1",
        "ground_ambient": "0.15 0.28 0.24 1",
        "ground_diffuse": "0.20 0.35 0.30 1",
    },
    "mountain_random": {
        "ambient":    "0.45 0.40 0.30 1",  # ambient chaude
        "background": "0.83 0.72 0.55 1",  # ciel ocre/chaud
        "sun_diffuse": "1.00 0.85 0.65 1", # lumière dorée
        "sun_direction": "-0.9 0.1 -0.4",  # soleil rasant
        "fill_diffuse":  "0.35 0.30 0.22 1",
        "ground_ambient": "0.45 0.35 0.22 1",
        "ground_diffuse": "0.55 0.45 0.30 1",
    },
    "holes_random": {
        "ambient":    "0.25 0.27 0.32 1",  # ambient froide & sombre
        "background": "0.45 0.50 0.58 1",  # ciel gris-bleu
        "sun_diffuse": "0.55 0.60 0.70 1",
        "sun_direction": "-0.5 0.2 -0.8",
        "fill_diffuse":  "0.18 0.22 0.32 1",
        "ground_ambient": "0.20 0.20 0.22 1",
        "ground_diffuse": "0.28 0.28 0.30 1",
        "fog_color":   "0.45 0.50 0.58 1",
        "fog_density": "0.012",
    },
    "mixed_random": {
        "ambient":    "0.40 0.40 0.45 1",
        "background": "0.70 0.85 1.00 1",
        "sun_diffuse": "0.80 0.80 0.80 1",
        "sun_direction": "-0.5 0.1 -0.9",
        "fill_diffuse":  "0.25 0.30 0.45 1",
        "ground_ambient": "0.40 0.40 0.35 1",
        "ground_diffuse": "0.50 0.50 0.45 1",
    },
}


def _world_header(scenario_type: str) -> str:
    """Génère le header SDF en injectant l'ambiance propre au scénario.

    Inclut :
      * <scene> avec ambient/background/sky/shadows (B.1)
      * lumière soleil + lumière d'appoint bleutée opposée (B.1)
      * sol coloré selon le biome (B.2)
      * fog optionnel pour les scénarios sombres (B.2 - holes)
    """
    scene = _SCENE_BY_SCENARIO.get(scenario_type, _SCENE_BY_SCENARIO["mixed_random"])

    fog_block = ""
    if "fog_density" in scene:
        # Brouillard léger : améliore l'ambiance "holes_random" / scènes froides.
        fog_block = f"""
      <fog>
        <type>linear</type>
        <color>{scene['fog_color']}</color>
        <density>{scene['fog_density']}</density>
        <start>5.0</start>
        <end>60.0</end>
      </fog>"""

    return f"""<?xml version="1.0" ?>
<!-- Monde généré dynamiquement par scenario_generator. Point A=(-8,-8), Point B=(8,8) -->
<!-- Scénario : {scenario_type} -->
<sdf version="1.6">
  <world name="ugv_runtime_world">
    <!-- ===== Systèmes Gazebo Harmonic obligatoires ===== -->
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>

    <physics name="default_physics" default="0" type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>

    <!-- Ambiance globale : ambient, ciel, ombres, fog optionnel (B.1, B.2) -->
    <scene>
      <ambient>{scene['ambient']}</ambient>
      <background>{scene['background']}</background>
      <sky></sky>
      <shadows>true</shadows>{fog_block}
    </scene>

    <!-- Lumière directionnelle (soleil) -->
    <light name="sun" type="directional">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>{scene['sun_diffuse']}</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>{scene['sun_direction']}</direction>
      <attenuation>
        <range>1000</range>
        <constant>0.9</constant>
        <linear>0.01</linear>
        <quadratic>0.001</quadratic>
      </attenuation>
    </light>

    <!-- Lumière d'appoint bleutée (opposée au soleil), pas d'ombre (B.1) -->
    <light name="fill" type="directional">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>{scene['fill_diffuse']}</diffuse>
      <specular>0.05 0.05 0.10 1</specular>
      <direction>0.5 -0.1 -0.3</direction>
    </light>

    <!-- Sol plan (couleur dépend du scénario, B.2) -->
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
          <surface>
            <friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction>
          </surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
          <material>
            <ambient>{scene['ground_ambient']}</ambient>
            <diffuse>{scene['ground_diffuse']}</diffuse>
            <specular>0.05 0.05 0.05 1</specular>
          </material>
        </visual>
      </link>
    </model>

    <!-- Point A marker -->
    <model name="point_a">
      <static>true</static>
      <pose>-8 -8 0.05 0 0 0</pose>
      <link name="link">
        <visual name="v"><geometry><cylinder><radius>0.4</radius><length>0.1</length></cylinder></geometry>
          <material><ambient>0.0 0.8 0.0 1</ambient><diffuse>0.0 0.8 0.0 1</diffuse></material></visual>
      </link>
    </model>

    <!-- Point B marker -->
    <model name="point_b">
      <static>true</static>
      <pose>8 8 0.05 0 0 0</pose>
      <link name="link">
        <visual name="v"><geometry><cylinder><radius>0.4</radius><length>0.1</length></cylinder></geometry>
          <material><ambient>0.8 0.1 0.1 1</ambient><diffuse>0.8 0.1 0.1 1</diffuse></material></visual>
      </link>
    </model>
"""


_WORLD_FOOTER = """
    <gui><camera name="user_camera"><pose>-15 -15 12 0 0.6 0.78</pose></camera></gui>
  </world>
</sdf>
"""


# ---------------------------------------------------------------------------
# Hash déterministe pour la variation visuelle par instance
# ---------------------------------------------------------------------------
def _hash01(x: float, y: float, salt: str = "") -> float:
    """Hash déterministe (x,y) -> [0,1[. Sert à varier couleurs et rotations
    par instance sans casser la reproductibilité (même seed -> même rendu)."""
    s = f"{salt}|{x:.4f}|{y:.4f}".encode("utf-8")
    h = hashlib.md5(s).digest()
    n = int.from_bytes(h[:4], "big")
    return (n % 10_000) / 10_000.0


def _lerp(a: float, b: float, t: float) -> float:
    return a + (b - a) * t


def _sdf_tree(name: str, f: dict) -> str:
    """Arbre bi-composant : tronc cylindre marron + canopée sphère verte (B.3).

    Le tronc fait 1.6 m et son rayon est calé sur ``feature.radius`` (le
    radius JSON pilote la taille de l'arbre : 0.20 -> petit, 0.45 -> gros).
    La canopée est une sphère verte 1.3-1.7× plus large que le tronc,
    légèrement aplatie via mise à l'échelle Z. La couleur du feuillage
    varie de manière déterministe par instance (hash de x,y) entre un vert
    sombre et un vert clair, pour casser l'uniformité.

    La collision = uniquement le tronc cylindre, pour que le LiDAR voie
    bien l'arbre comme obstacle (la canopée reste purement visuelle).
    """
    trunk_radius = max(0.08, f["radius"])  # conserve feature.radius comme facteur d'échelle
    trunk_length = 1.6
    trunk_z = trunk_length / 2.0

    # Canopée : 1.3 à 1.7 × trunk_radius, dépend du hash pour variation.
    h_size = _hash01(f["x"], f["y"], salt="tree_size")
    canopy_scale = _lerp(1.3, 1.7, h_size)
    canopy_radius = canopy_scale * max(trunk_radius, 0.25) * 2.2  # diamètre visible
    canopy_z = trunk_length + canopy_radius * 0.55  # posée au sommet du tronc

    # Couleur canopée : interpolation entre (0.18,0.40,0.18) et (0.25,0.50,0.22).
    h_col = _hash01(f["x"], f["y"], salt="tree_color")
    cr = _lerp(0.18, 0.25, h_col)
    cg = _lerp(0.40, 0.50, h_col)
    cb = _lerp(0.18, 0.22, h_col)

    # Canopée légèrement aplatie via <scale> Z=0.85 sur la sphère.
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{f['x']} {f['y']} 0 0 0 0</pose>
      <link name="l">
        <!-- Tronc : seule la collision physique de l'arbre -->
        <collision name="trunk_c">
          <pose>0 0 {trunk_z} 0 0 0</pose>
          <geometry><cylinder><radius>{trunk_radius}</radius><length>{trunk_length}</length></cylinder></geometry>
        </collision>
        <visual name="trunk_v">
          <pose>0 0 {trunk_z} 0 0 0</pose>
          <geometry><cylinder><radius>{trunk_radius}</radius><length>{trunk_length}</length></cylinder></geometry>
          <material><ambient>0.35 0.20 0.10 1</ambient><diffuse>0.45 0.25 0.12 1</diffuse></material>
        </visual>
        <!-- Canopée : visuelle uniquement, sphère verte aplatie -->
        <visual name="canopy_v">
          <pose>0 0 {canopy_z} 0 0 0</pose>
          <geometry><sphere><radius>{canopy_radius}</radius></sphere></geometry>
          <material>
            <ambient>{cr:.3f} {cg:.3f} {cb:.3f} 1</ambient>
            <diffuse>{cr + 0.05:.3f} {cg + 0.05:.3f} {cb + 0.05:.3f} 1</diffuse>
          </material>
        </visual>
      </link>
    </model>"""


def _sdf_rock(name: str, f: dict) -> str:
    """Roche polygonale (B.4) : sphère principale grise + 2 petits éclats.

    Ajoute une rotation 3D déterministe + un jitter de couleur dans la
    palette (0.40, 0.40, 0.38) -> (0.52, 0.50, 0.45), et deux sphères
    enfants visuelles (offsets aléatoires hashés) pour casser la forme
    parfaitement ronde. La collision reste la sphère principale (le LiDAR
    voit toujours la roche comme obstacle de rayon r).
    """
    r = f["radius"]
    x, y = f["x"], f["y"]

    # Rotation déterministe.
    roll = (_hash01(x, y, "rock_roll") - 0.5) * 0.6
    pitch = (_hash01(x, y, "rock_pitch") - 0.5) * 0.6
    yaw = _hash01(x, y, "rock_yaw") * 2.0 * math.pi

    # Couleur jitter.
    h_col = _hash01(x, y, "rock_color")
    cr = _lerp(0.40, 0.52, h_col)
    cg = _lerp(0.40, 0.50, h_col)
    cb = _lerp(0.38, 0.45, h_col)

    # Petits "éclats" offset.
    o1x = (_hash01(x, y, "rock_o1x") - 0.5) * 0.9 * r
    o1y = (_hash01(x, y, "rock_o1y") - 0.5) * 0.9 * r
    o1z = (_hash01(x, y, "rock_o1z") - 0.5) * 0.4 * r
    r1 = 0.45 * r
    o2x = (_hash01(x, y, "rock_o2x") - 0.5) * 0.9 * r
    o2y = (_hash01(x, y, "rock_o2y") - 0.5) * 0.9 * r
    o2z = (_hash01(x, y, "rock_o2z") - 0.5) * 0.4 * r
    r2 = 0.35 * r

    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x} {y} {r} {roll:.3f} {pitch:.3f} {yaw:.3f}</pose>
      <link name="l">
        <collision name="c">
          <geometry><sphere><radius>{r}</radius></sphere></geometry>
        </collision>
        <visual name="main_v">
          <geometry><sphere><radius>{r}</radius></sphere></geometry>
          <material>
            <ambient>{cr:.3f} {cg:.3f} {cb:.3f} 1</ambient>
            <diffuse>{cr + 0.05:.3f} {cg + 0.05:.3f} {cb + 0.05:.3f} 1</diffuse>
            <specular>0.10 0.10 0.10 1</specular>
          </material>
        </visual>
        <!-- Éclats secondaires : cassent la silhouette sphérique parfaite -->
        <visual name="chip1_v">
          <pose>{o1x:.3f} {o1y:.3f} {o1z:.3f} 0 0 0</pose>
          <geometry><sphere><radius>{r1:.3f}</radius></sphere></geometry>
          <material>
            <ambient>{cr - 0.04:.3f} {cg - 0.04:.3f} {cb - 0.04:.3f} 1</ambient>
            <diffuse>{cr:.3f} {cg:.3f} {cb:.3f} 1</diffuse>
          </material>
        </visual>
        <visual name="chip2_v">
          <pose>{o2x:.3f} {o2y:.3f} {o2z:.3f} 0 0 0</pose>
          <geometry><sphere><radius>{r2:.3f}</radius></sphere></geometry>
          <material>
            <ambient>{cr + 0.02:.3f} {cg + 0.02:.3f} {cb + 0.02:.3f} 1</ambient>
            <diffuse>{cr + 0.07:.3f} {cg + 0.07:.3f} {cb + 0.07:.3f} 1</diffuse>
          </material>
        </visual>
      </link>
    </model>"""


def _sdf_water(name: str, f: dict) -> str:
    """Plaque bleue fine, friction très faible."""
    r = f["radius"]
    sx = sy = 2.0 * r
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{f['x']} {f['y']} 0.01 0 0 0</pose>
      <link name="l">
        <collision name="c">
          <geometry><box><size>{sx} {sy} 0.02</size></box></geometry>
          <surface><friction><ode><mu>0.05</mu><mu2>0.05</mu2></ode></friction></surface>
        </collision>
        <visual name="v"><geometry><box><size>{sx} {sy} 0.02</size></box></geometry>
          <material><ambient>0.10 0.30 0.70 1</ambient><diffuse>0.15 0.40 0.85 1</diffuse></material></visual>
      </link>
    </model>"""


def _sdf_mud(name: str, f: dict) -> str:
    """Plaque marron fine, friction réduite (mu=0.10)."""
    r = f["radius"]
    sx = sy = 2.0 * r
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{f['x']} {f['y']} 0.01 0 0 0</pose>
      <link name="l">
        <collision name="c">
          <geometry><box><size>{sx} {sy} 0.02</size></box></geometry>
          <surface><friction><ode><mu>0.10</mu><mu2>0.10</mu2></ode></friction></surface>
        </collision>
        <visual name="v"><geometry><box><size>{sx} {sy} 0.02</size></box></geometry>
          <material><ambient>0.30 0.18 0.08 1</ambient><diffuse>0.38 0.23 0.10 1</diffuse></material></visual>
      </link>
    </model>"""


def _sdf_mountain(name: str, f: dict) -> str:
    """Dôme vert visuel + collision plate franchissable.

    Montagne = effet *logiciel* (ralentissement via velocity_modulator) et
    pas obstacle physique. La sphère reste visible pour l'effet visuel
    (le robot la voit dans Gazebo), mais sa collision est remplacée par
    un mince disque (h=0.05) au niveau du sol pour que le robot la
    *traverse* sans rester coincé. La pénalité de vitesse vient de la
    couche logicielle, pas de la physique.
    """
    r = f["radius"]
    sphere_r = 2.0 * r
    z = -0.6 * r  # dôme visible au-dessus du sol
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{f['x']} {f['y']} 0 0 0 0</pose>
      <link name="l">
        <visual name="dome"><pose>0 0 {z} 0 0 0</pose>
          <geometry><sphere><radius>{sphere_r}</radius></sphere></geometry>
          <material><ambient>0.15 0.35 0.15 1</ambient><diffuse>0.20 0.45 0.20 1</diffuse></material></visual>
      </link>
    </model>"""


def _sdf_hole(name: str, f: dict) -> str:
    """Marqueur visuel noir uniquement (pas de trou physique possible sur sol plan)."""
    r = f["radius"]
    sx = sy = 2.0 * r
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{f['x']} {f['y']} 0.003 0 0 0</pose>
      <link name="l">
        <visual name="v"><geometry><box><size>{sx} {sy} 0.005</size></box></geometry>
          <material><ambient>0.02 0.02 0.02 1</ambient><diffuse>0.03 0.03 0.03 1</diffuse></material></visual>
      </link>
    </model>"""


_SDF_BUILDERS = {
    "tree":     _sdf_tree,
    "rock":     _sdf_rock,
    "water":    _sdf_water,
    "mud":      _sdf_mud,
    "mountain": _sdf_mountain,
    "hole":     _sdf_hole,
}


def _build_world_sdf(features: List[dict], scenario_type: str) -> str:
    """Assemble le SDF complet : header + obstacles générés + footer.

    Le header est paramétré par ``scenario_type`` pour appliquer l'ambiance
    visuelle dédiée (couleur du sol, ciel, lumières) — voir _SCENE_BY_SCENARIO.
    """
    parts: List[str] = [_world_header(scenario_type)]
    counters: Dict[str, int] = {}
    for f in features:
        ftype = f["type"]
        counters[ftype] = counters.get(ftype, 0) + 1
        name = f"{ftype}_{counters[ftype]}"
        builder = _SDF_BUILDERS.get(ftype)
        if builder is None:
            continue
        parts.append(builder(name, f))
    parts.append(_WORLD_FOOTER)
    return "\n".join(parts)


# ---------------------------------------------------------------------------
# API publique
# ---------------------------------------------------------------------------
def generate(scenario_type: str, seed: Optional[int] = None) -> dict:
    """Generate a random scenario.

    Writes:
      * /tmp/ugv_runtime_scenario.json -- JSON per SCENARIO_FORMAT.md
      * /tmp/ugv_runtime_world.world   -- Gazebo Harmonic SDF world

    Returns the JSON dict.
    """
    if scenario_type not in _COUNTS:
        raise ValueError(
            f"scenario_type inconnu : {scenario_type!r}. "
            f"Attendu parmi : {sorted(_COUNTS.keys())}")

    if seed is None:
        seed = random.randint(0, 1_000_000)
    rng = random.Random(seed)

    features = _build_features(rng, scenario_type)

    payload = {
        "scenario_type": scenario_type,
        "seed": int(seed),
        "start": [float(START[0]), float(START[1])],
        "goal":  [float(GOAL[0]), float(GOAL[1])],
        "world_size": float(WORLD_SIZE),
        "features": features,
    }

    # Ecriture atomique du JSON
    tmp_json = SCENARIO_JSON_PATH + ".tmp"
    with open(tmp_json, "w", encoding="utf-8") as fh:
        json.dump(payload, fh, indent=2)
    os.replace(tmp_json, SCENARIO_JSON_PATH)

    # Ecriture atomique du .world
    world_sdf = _build_world_sdf(features, scenario_type)
    tmp_world = SCENARIO_WORLD_PATH + ".tmp"
    with open(tmp_world, "w", encoding="utf-8") as fh:
        fh.write(world_sdf)
    os.replace(tmp_world, SCENARIO_WORLD_PATH)

    return payload


def generate_dict(scenario_type: str, seed: Optional[int] = None) -> dict:
    """Variante de ``generate`` SANS écriture disque.

    Utilisée par ``scripts/run_benchmark.py`` pour itérer rapidement sur
    600 missions (5 scénarios × 30 seeds × 4 profils) sans saturer ``/tmp``
    ni invalider le scénario runtime en cours. Pour la même paire
    (scenario_type, seed), retourne EXACTEMENT le même dict que ``generate``.
    """
    if scenario_type not in _COUNTS:
        raise ValueError(
            f"scenario_type inconnu : {scenario_type!r}. "
            f"Attendu parmi : {sorted(_COUNTS.keys())}")

    if seed is None:
        seed = random.randint(0, 1_000_000)
    rng = random.Random(seed)
    features = _build_features(rng, scenario_type)
    return {
        "scenario_type": scenario_type,
        "seed": int(seed),
        "start": [float(START[0]), float(START[1])],
        "goal":  [float(GOAL[0]), float(GOAL[1])],
        "world_size": float(WORLD_SIZE),
        "features": features,
    }


def list_scenario_types() -> List[str]:
    """Liste des types de scénarios aléatoires connus."""
    return sorted(_COUNTS.keys())


__all__ = [
    "generate",
    "generate_dict",
    "list_scenario_types",
    "SCENARIO_JSON_PATH",
    "SCENARIO_WORLD_PATH",
    "START",
    "GOAL",
    "WORLD_SIZE",
]


if __name__ == "__main__":
    import sys
    stype = sys.argv[1] if len(sys.argv) > 1 else "mixed_random"
    seed = int(sys.argv[2]) if len(sys.argv) > 2 else None
    out = generate(stype, seed)
    print(f"Scénario généré : {stype} (seed={out['seed']}) — "
          f"{len(out['features'])} features.")
    print(f"  JSON  : {SCENARIO_JSON_PATH}")
    print(f"  WORLD : {SCENARIO_WORLD_PATH}")
