#!/usr/bin/env python3
"""
path_planner
============

Construit une grille de coût (en mémoire) à partir d'un scénario JSON conforme à
``SCENARIO_FORMAT.md`` puis exécute A* selon quatre profils de pondération
distincts pour produire plusieurs chemins candidats.

Le résultat est consommé par :
  * ``ugv_supervisor.web_launcher`` (canvas / SSE)

IMPORTANT - Synchronisation avec ``traversability_analyzer.traversability_node``
-------------------------------------------------------------------------------
La fonction ``_build_static_layers`` et la formule finale dans
``build_cost_grid`` reproduisent volontairement (à l'identique) la logique de
``TraversabilityAnalyzer._precompute_static_layers`` et
``TraversabilityAnalyzer.compute_costmap``. Si l'une évolue, l'autre DOIT être
mise à jour aussi -- sinon le chemin "safest" affiché dans la page ne
ressemblera plus à celui calculé par le noeud ROS.

L'A* (step cost = distance * (1 + 8 * coût_cellule)) est repris de
``demo_local.py::astar``.

Modèles physiques (D.2 / D.3)
-----------------------------
* Stabilité : Static Stability Factor (SSF) — Gillespie, *Fundamentals of
  Vehicle Dynamics*, SAE 1992, ch. 9 ; NHTSA Rollover Resistance Rating
  FMVSS 575.
* Énergie : Bekker-Wong — Wong, *Theory of Ground Vehicles*, 4e ed. 2008,
  eq. 3.21 ; Bekker, *Theory of Land Locomotion*, 1956.

Implémentation dans ``ugv_supervisor.physics``.
"""
from __future__ import annotations

import heapq
import math
import os
from typing import Dict, List, Optional, Tuple

import numpy as np

from ugv_supervisor.physics import (
    compute_stability_layer,
    compute_energy_layer,
    build_terrain_type_grid,
)


# ---------------------------------------------------------------------------
# Configuration de la grille
# ---------------------------------------------------------------------------
# Monde +/-10 m (cohérent avec scenario_generator.WORLD_SIZE = 20.0)
WORLD_HALF = 10.0
DEFAULT_RES = 0.20            # même résolution que demo_local.py
GRID_SIZE = int(2 * WORLD_HALF / DEFAULT_RES)   # 100

# Mapping JSON feature.type -> kind interne, identique à
# TraversabilityAnalyzer._FEATURE_KIND.
_FEATURE_KIND: Dict[str, str] = {
    "tree":     "obstacle",
    "rock":     "obstacle",
    "water":    "water",
    "mud":      "mud",
    "mountain": "slope",
    "hole":     "wall",
}


# Quatre profils de pondération. Le profil "safest" est la référence Nav2.
WEIGHT_PROFILES: Dict[str, Dict[str, float]] = {
    "shortest":  {"slope": 0.0,  "rough": 0.0,  "obstacle": 0.0,
                  "stability": 0.0, "energy": 0.0,  "safety": 0.0},
    "safest":    {"slope": 0.20, "rough": 0.15, "obstacle": 0.30,
                  "stability": 0.15, "energy": 0.10, "safety": 0.10},
    "energy":    {"slope": 0.30, "rough": 0.10, "obstacle": 0.15,
                  "stability": 0.05, "energy": 0.30, "safety": 0.10},
    "obstacles": {"slope": 0.05, "rough": 0.05, "obstacle": 0.50,
                  "stability": 0.05, "energy": 0.05, "safety": 0.30},
}

# Apparence des chemins dans le frontend.
PATH_STYLES: Dict[str, Dict[str, str]] = {
    "shortest":  {"label": "Plus court",            "color": "#ff5252"},
    "safest":    {"label": "Plus sûr (choisi)",     "color": "#4caf50"},
    "energy":    {"label": "Économie d'énergie",    "color": "#2196f3"},
    "obstacles": {"label": "Évite obstacles",       "color": "#ffc107"},
}


# ---------------------------------------------------------------------------
# Fallback : scénarios fixes (cohérents avec demo_local.py::SCENARIOS et
# traversability_node._load_scenario_hazards). Utilisé par /alternatives
# quand aucun JSON runtime n'est disponible (scénario câblé sélectionné).
# Chaque entrée est convertie au format SCENARIO_FORMAT.md (feature list).
# ---------------------------------------------------------------------------
# Mapping inverse kind interne -> type feature JSON.
_KIND_TO_FTYPE: Dict[str, str] = {
    "obstacle": "tree",
    "wall":     "hole",
    "slope":    "mountain",
    "mud":      "mud",
    "water":    "water",
    "rough":    "rock",
    "narrow":   "tree",
}


def _hazard_to_features(cx: float, cy: float, sx: float, sy: float,
                        kind: str, severity: float) -> List[dict]:
    """Convertit une HazardZone (analyzer) en une feature JSON."""
    ftype = _KIND_TO_FTYPE.get(kind)
    if ftype is None:
        return []
    radius = max(sx, sy) / 2.0
    return [{
        "type": ftype,
        "x": float(cx),
        "y": float(cy),
        "radius": float(radius),
        "severity": float(severity),
    }]


# Identiques à demo_local.py::SCENARIOS.
_STATIC_HAZARDS: Dict[str, List[Tuple[float, float, float, float, str, float]]] = {
    "easy_terrain": [
        (2, -2, 1.5, 1.5, "obstacle", 1.0),
        (-3, 3, 1.8, 1.5, "obstacle", 1.0),
        (4, 1, 1.2, 1.2, "obstacle", 1.0),
    ],
    "forest": [
        (2, 0, 0.8, 0.8, "obstacle", 1.0),
        (4, -2, 0.8, 0.8, "obstacle", 1.0),
        (-2, 3, 0.8, 0.8, "obstacle", 1.0),
        (0, 5, 0.8, 0.8, "obstacle", 1.0),
        (5, 4, 0.8, 0.8, "obstacle", 1.0),
        (-4, -2, 0.8, 0.8, "obstacle", 1.0),
        (2, 2, 10, 10, "narrow", 0.30),
    ],
    "rocky": [
        (0, 0, 12, 12, "rough", 0.45),
        (2, 1, 1.0, 1.0, "obstacle", 0.85),
        (-1, 2, 1.0, 1.0, "obstacle", 0.85),
        (3, -3, 1.2, 1.2, "obstacle", 0.85),
        (-4, -1, 1.0, 1.0, "obstacle", 0.85),
    ],
    "mountain": [
        (3, 3, 6, 6, "slope", 0.75),
        (-3, -3, 7, 7, "slope", 0.80),
        (5, -4, 5, 5, "slope", 0.60),
    ],
    "muddy": [
        (2, 0, 3, 3, "mud", 0.85),
        (-2, 3, 2, 4, "mud", 0.85),
        (4, -3, 2, 2, "water", 1.0),
    ],
    "mixed": [
        (1, 2, 0.8, 0.8, "obstacle", 1.0),
        (-2, -1, 0.8, 0.8, "obstacle", 1.0),
        (3, -2, 1.0, 1.0, "obstacle", 0.85),
        (-3, 4, 1.0, 1.0, "obstacle", 0.85),
        (5, 5, 3, 2, "slope", 0.60),
        (0, 4, 2, 2, "mud", 0.85),
        (-1, -3, 4, 0.4, "wall", 1.0),
    ],
    "blocked": [
        (0, 0, 12, 1.0, "wall", 1.0),
    ],
}


def static_scenario_to_dict(name: str) -> Optional[dict]:
    """Construit un dict au format SCENARIO_FORMAT.md pour un scénario fixe.

    Retourne ``None`` si ``name`` ne correspond pas à un scénario fixe connu.
    """
    hazards = _STATIC_HAZARDS.get(name)
    if hazards is None:
        return None
    features: List[dict] = []
    for cx, cy, sx, sy, kind, severity in hazards:
        features.extend(_hazard_to_features(cx, cy, sx, sy, kind, severity))
    return {
        "scenario_type": name,
        "seed": 0,
        "start": [-8.0, -8.0],
        "goal":  [8.0, 8.0],
        "world_size": 20.0,
        "features": features,
    }


# ---------------------------------------------------------------------------
# Couches statiques -- MIROIR de TraversabilityAnalyzer._precompute_static_layers
# ---------------------------------------------------------------------------
def _build_static_layers(
    features: List[dict],
    n: int,
    res: float,
    origin: float,
) -> Dict[str, np.ndarray]:
    """Calcule slope/rough/safety/energy/obstacle à partir des features JSON.

    Doit rester EN PHASE avec
    ``TraversabilityAnalyzer._precompute_static_layers`` (même mapping de kinds,
    même falloff gaussien * 1.5, même couplage energy *= 0.7, etc.).
    """
    slope = np.zeros((n, n), dtype=np.float32)
    rough = np.zeros((n, n), dtype=np.float32)
    safety = np.zeros((n, n), dtype=np.float32)
    energy = np.zeros((n, n), dtype=np.float32)
    obstacle = np.zeros((n, n), dtype=np.float32)

    ys, xs = np.indices((n, n))
    wx = origin + (xs + 0.5) * res
    wy = origin + (ys + 0.5) * res

    for f in features:
        ftype = f.get("type")
        kind = _FEATURE_KIND.get(ftype)
        if kind is None:
            continue
        try:
            cx = float(f["x"])
            cy = float(f["y"])
            radius = float(f["radius"])
            severity = float(f.get("severity", 1.0))
        except (KeyError, TypeError, ValueError):
            continue

        sx = sy = max(2.0 * radius, 1e-3)
        dx = (wx - cx) / (sx / 2.0 + 1e-6)
        dy = (wy - cy) / (sy / 2.0 + 1e-6)
        r2 = dx * dx + dy * dy
        mask = np.exp(-r2 * 1.5)

        if kind == "slope":
            # Montagnes : traversables mais TRES coûteuses. On NE TOUCHE PAS
            # la couche 'obstacle' afin de rester non létales -- le planneur
            # 'shortest' peut donc passer dessus si nécessaire.
            slope = np.maximum(slope, mask * severity)
            rough = np.maximum(rough, mask * severity * 0.5)
            energy = np.maximum(energy, mask * severity * 0.7)
        elif kind == "mud":
            # Boue : traversable, coût moyen.
            safety = np.maximum(safety, mask * severity)
            energy = np.maximum(energy, mask * severity * 0.7)
        elif kind == "water":
            # Eau : LÉTALE -> on marque aussi la couche obstacle.
            safety = np.maximum(safety, mask * severity)
            energy = np.maximum(energy, mask * severity * 0.7)
            obstacle = np.maximum(obstacle, mask * severity)
        elif kind in ("rough", "rocky"):
            rough = np.maximum(rough, mask * severity)
        elif kind == "narrow":
            safety = np.maximum(safety, mask * severity * 0.4)
        elif kind == "wall":
            # Trous (hole) : LÉTAUX -> couche obstacle.
            safety = np.maximum(safety, mask * severity)
            obstacle = np.maximum(obstacle, mask * severity)
        elif kind == "obstacle":
            # Arbres / rocs : LÉTAUX (marqueurs durs).
            safety = np.maximum(safety, mask * severity)
            rough = np.maximum(rough, mask * severity * 0.4)
            obstacle = np.maximum(obstacle, mask * severity)

    return {
        "slope": slope, "rough": rough, "safety": safety,
        "energy": energy, "obstacle": obstacle,
    }


def build_cost_grid(
    features: List[dict],
    weights: Dict[str, float],
    payload_kg: float = 200.0,
    n: int = GRID_SIZE,
    res: float = DEFAULT_RES,
) -> Tuple[np.ndarray, float, float, np.ndarray]:
    """Construit la grille de coût total (n x n, float in [0, 1]).

    Retourne (cost, origin, res, lethal_mask).

    ``lethal_mask`` reste calculée à partir de la couche "obstacle" SANS
    dépendance aux poids (un mur reste un mur même pour le profil "shortest")
    afin que le profil "plus court" continue à contourner les arbres.
    """
    origin = -n * res / 2.0
    layers = _build_static_layers(features, n, res, origin)

    obstacle = layers["obstacle"]
    slope = layers["slope"]
    rough = layers["rough"]
    safety_base = layers["safety"]
    energy_base = layers["energy"]

    # Reproduction des combinaisons de TraversabilityAnalyzer.compute_costmap.
    # --- Stabilité (D.2) : SSF Gillespie / NHTSA FMVSS 575 -----------------
    # Remplacement du facteur heuristique ``0.5 + 0.5*payload/1000`` par le
    # modèle physique Static Stability Factor. Une charge utile lourde lève
    # le CG et abaisse l'angle critique, donc la même pente devient plus
    # pénalisante. Cf. ``ugv_supervisor.physics.compute_stability_layer``.
    stability_pure = compute_stability_layer(slope, payload_kg=payload_kg)
    # On conserve une contribution rugosité résiduelle (corps qui vibre +
    # risque de perte de contact roues / sol) pondérée à 30 %.
    stability = np.clip(stability_pure + rough * 0.3, 0.0, 1.0)

    safety = np.clip(safety_base + obstacle * 0.4, 0.0, 1.0)

    # --- Énergie (D.3) : Bekker-Wong --------------------------------------
    # P = (m·g·sin(θ) + C_r·m·g·cos(θ))·v, normalisé par P_max théorique.
    # Cf. ``ugv_supervisor.physics.compute_energy_layer``.
    terrain_grid = build_terrain_type_grid(features, n, res, origin)
    energy_phys = compute_energy_layer(slope, terrain_grid, payload_kg=payload_kg)
    # On ajoute une contribution rugosité (vibrations / glissement) qui
    # n'apparaît pas dans Bekker-Wong pur. Le terme ``energy_base`` (hazards
    # boue/eau heuristique) est repris pour rester rétro-compatible avec
    # l'analyzer historique avant migration complète.
    energy = np.clip(energy_phys + rough * 0.15 + energy_base * 0.20, 0.0, 1.0)

    w_sum = sum(weights.values())
    if w_sum < 1e-6:
        # Profil "shortest" : tous les poids = 0 -> coût uniforme.
        total = np.zeros_like(obstacle)
    else:
        total = (
            weights["slope"]    * slope
            + weights["rough"]  * rough
            + weights["obstacle"] * obstacle
            + weights["stability"] * stability
            + weights["energy"] * energy
            + weights["safety"] * safety
        ) / w_sum

    # Cellules létales : on s'aligne sur compute_costmap (obstacle > 0.85).
    # Toujours létales, même pour "shortest", pour éviter de traverser les murs.
    lethal_mask = obstacle > 0.85
    total = np.clip(total, 0.0, 1.0)
    total[lethal_mask] = 1.0
    return total, origin, res, lethal_mask


# ---------------------------------------------------------------------------
# A* sur la grille (repris de demo_local.py::astar)
# ---------------------------------------------------------------------------
def _astar(
    cost: np.ndarray,
    start_xy: Tuple[float, float],
    goal_xy: Tuple[float, float],
    origin: float,
    res: float,
) -> Tuple[Optional[List[Tuple[float, float]]], float]:
    n = cost.shape[0]

    def w2g(x: float, y: float) -> Tuple[int, int]:
        return int((x - origin) / res), int((y - origin) / res)

    sx, sy = w2g(*start_xy)
    gx, gy = w2g(*goal_xy)

    if not (0 <= sx < n and 0 <= sy < n):
        return None, float("inf")
    if not (0 <= gx < n and 0 <= gy < n):
        return None, float("inf")

    def h(a: Tuple[int, int], b: Tuple[int, int]) -> float:
        return math.hypot(a[0] - b[0], a[1] - b[1])

    g_score: Dict[Tuple[int, int], float] = {(sx, sy): 0.0}
    parent: Dict[Tuple[int, int], Optional[Tuple[int, int]]] = {(sx, sy): None}
    pq: List[Tuple[float, Tuple[int, int]]] = [(h((sx, sy), (gx, gy)), (sx, sy))]
    neigh = [(-1, 0), (1, 0), (0, -1), (0, 1),
             (-1, -1), (-1, 1), (1, -1), (1, 1)]

    while pq:
        _, (x, y) = heapq.heappop(pq)
        if (x, y) == (gx, gy):
            break
        for dx, dy in neigh:
            nx, ny = x + dx, y + dy
            if not (0 <= nx < n and 0 <= ny < n):
                continue
            c = float(cost[ny, nx])
            if c >= 0.99:
                continue
            step = math.hypot(dx, dy)
            ng = g_score[(x, y)] + step * (1.0 + 8.0 * c)
            if ng < g_score.get((nx, ny), float("inf")):
                g_score[(nx, ny)] = ng
                parent[(nx, ny)] = (x, y)
                f = ng + h((nx, ny), (gx, gy))
                heapq.heappush(pq, (f, (nx, ny)))

    if (gx, gy) not in parent:
        return None, float("inf")

    path: List[Tuple[float, float]] = []
    node: Optional[Tuple[int, int]] = (gx, gy)
    while node is not None:
        gx_, gy_ = node
        wx = origin + (gx_ + 0.5) * res
        wy = origin + (gy_ + 0.5) * res
        path.append((wx, wy))
        node = parent[node]
    path.reverse()
    return path, g_score[(gx, gy)]


def _path_length_m(path: List[Tuple[float, float]]) -> float:
    if len(path) < 2:
        return 0.0
    total = 0.0
    for i in range(1, len(path)):
        total += math.hypot(path[i][0] - path[i - 1][0],
                            path[i][1] - path[i - 1][1])
    return total


def _downsample_path(path: List[Tuple[float, float]],
                     max_pts: int = 200) -> List[List[float]]:
    if not path:
        return []
    if len(path) <= max_pts:
        return [[round(x, 3), round(y, 3)] for x, y in path]
    step = max(1, len(path) // max_pts)
    out = [[round(path[i][0], 3), round(path[i][1], 3)]
           for i in range(0, len(path), step)]
    last = [round(path[-1][0], 3), round(path[-1][1], 3)]
    if out[-1] != last:
        out.append(last)
    return out


def _downsample_grid(cost: np.ndarray, max_dim: int = 100) -> np.ndarray:
    n = cost.shape[0]
    if n <= max_dim:
        return cost
    step = max(1, n // max_dim)
    return cost[::step, ::step]


# ---------------------------------------------------------------------------
# API publique
# ---------------------------------------------------------------------------
def compute_alternatives(scenario: dict,
                         payload_kg: float = 200.0) -> dict:
    """Calcule 4 chemins candidats pour un scénario.

    Le scénario doit suivre ``SCENARIO_FORMAT.md`` (clé ``features`` + start /
    goal). Si ``start`` ou ``goal`` manquent on retombe sur (-8,-8) -> (8,8).

    Retourne un dict prêt à être envoyé en JSON (utilisable tel quel par le
    frontend).
    """
    features = scenario.get("features", []) or []
    start = tuple(scenario.get("start") or (-8.0, -8.0))
    goal = tuple(scenario.get("goal") or (8.0, 8.0))

    paths: List[dict] = []
    grid_payload: Optional[dict] = None

    for name, weights in WEIGHT_PROFILES.items():
        cost, origin, res, _ = build_cost_grid(
            features=features,
            weights=weights,
            payload_kg=payload_kg,
        )

        path, total_cost = _astar(cost, start, goal, origin, res)

        # Pour le payload "grid", on garde celui calculé avec le profil "safest"
        # car c'est lui que l'utilisateur veut voir en arrière-plan.
        if name == "safest":
            ds = _downsample_grid(cost, max_dim=100)
            data = np.clip(ds * 100.0, 0, 100).astype(np.int16).flatten(order="C").tolist()
            grid_payload = {
                "resolution": float(res * (cost.shape[0] // ds.shape[0])),
                "origin": [float(origin), float(origin)],
                "size": int(ds.shape[0]),
                "data": data,
            }

        if path is None:
            paths.append({
                "name": name,
                "label": PATH_STYLES[name]["label"],
                "color": PATH_STYLES[name]["color"],
                "points": [],
                "length_m": 0.0,
                "total_cost": float("inf"),
            })
            continue

        length_m = _path_length_m(path)
        paths.append({
            "name": name,
            "label": PATH_STYLES[name]["label"],
            "color": PATH_STYLES[name]["color"],
            "points": _downsample_path(path, max_pts=200),
            "length_m": round(length_m, 3),
            "total_cost": round(float(total_cost), 3),
        })

    return {"paths": paths, "grid": grid_payload}


def compute_alternatives_from_file(path: str,
                                   payload_kg: float = 200.0) -> Optional[dict]:
    """Helper : charge un JSON de scénario depuis le disque puis applique
    ``compute_alternatives``."""
    if not os.path.isfile(path):
        return None
    import json
    with open(path, "r", encoding="utf-8") as fh:
        scenario = json.load(fh)
    return compute_alternatives(scenario, payload_kg=payload_kg)


__all__ = [
    "compute_alternatives",
    "compute_alternatives_from_file",
    "build_cost_grid",
    "WEIGHT_PROFILES",
    "PATH_STYLES",
]
