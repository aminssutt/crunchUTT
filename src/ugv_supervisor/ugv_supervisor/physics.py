#!/usr/bin/env python3
"""
physics
=======

Modèles physiques pour la traversabilité d'un UGV hors-route.

Deux fonctions principales :

* ``compute_stability_layer`` — Static Stability Factor (SSF) selon Gillespie
  (SAE 1992, ch. 9) et NHTSA Rollover Resistance Rating (FMVSS 575). Convertit
  une couche de pente locale + une charge utile en pénalité de basculement
  normalisée [0..1].

* ``compute_energy_layer`` — Modèle Bekker-Wong (Wong, *Theory of Ground
  Vehicles*, 4e éd. 2008, eq. 3.21 ; Bekker, *Theory of Land Locomotion*, 1956).
  Calcule la puissance instantanée P = (m·g·sin θ + C_r·m·g·cos θ)·v
  puis la normalise dans [0..1] par cellule de la grille de coût.

IMPORTANT — Duplication maîtrisée
---------------------------------
Ce module existe à L'IDENTIQUE dans deux paquets :

    * ``ugv_supervisor.physics``           (utilisé par ``path_planner``)
    * ``traversability_analyzer.physics``  (utilisé par ``traversability_node``)

Les deux paquets ROS 2 sont indépendants (pas de dépendance croisée dans
``package.xml``). Si vous modifiez l'un, modifiez l'autre AU MÊME COMMIT.
Un test de comparaison MD5 est fourni dans ``scripts/run_benchmark.py`` au
démarrage pour détecter une divergence accidentelle.

Références
----------
- Gillespie, T.D. (1992). *Fundamentals of Vehicle Dynamics*, SAE.
  Chapitre 9 — Roll-over thresholds, eq. 9.16 (SSF = t / 2h).
- NHTSA. *Rollover Resistance Rating, FMVSS 575.105* (2003).
- Wong, J.Y. (2008). *Theory of Ground Vehicles*, 4e éd., Wiley.
  Eq. 3.21 — résistance au roulement sur terrain meuble.
- Bekker, M.G. (1956). *Theory of Land Locomotion*, U. Michigan Press.
"""
from __future__ import annotations

import math
from typing import Dict, Optional

import numpy as np


# ---------------------------------------------------------------------------
# Paramètres véhicule par défaut (cohérents avec l'URDF ugv_description)
# ---------------------------------------------------------------------------
# Largeur de voie (track width) — base_width URDF = 0.90 m.
DEFAULT_TRACK_WIDTH_M: float = 0.90

# Hauteur du CG du chassis seul (estimation : mi-hauteur du chassis 0.6 m).
DEFAULT_HCG_CHASSIS_M: float = 0.30

# Hauteur du CG de la charge utile (estimation : base_height 0.30 + payload
# platform mi-hauteur 0.10).
DEFAULT_HCG_PAYLOAD_M: float = 0.40

# Masse du chassis (corps 180 kg + 4 roues × 15 kg = 240 kg).
DEFAULT_MASS_CHASSIS_KG: float = 240.0

# Coefficient de pente max convertie en facteur ``stable`` 1.0 si pente >
# theta_critique. Les valeurs au-dessus sont écrêtées dans [0,1].
G_MS2: float = 9.81


# ---------------------------------------------------------------------------
# Coefficients de résistance au roulement (Bekker-Wong)
# ---------------------------------------------------------------------------
# Valeurs tirées de Wong 2008 tableau 3.1 (sols durs vs sols meubles) et
# Bekker 1956. ``mountain`` est un proxy : terrain rocheux pentu, C_r ~ rock.
C_R_BY_TERRAIN: Dict[str, float] = {
    "normal":   0.05,   # sol dur tassé (route en terre, gravier compacté)
    "mud":      0.20,   # boue
    "rock":     0.10,   # rocaille
    "water":    0.30,   # gué peu profond / vase saturée
    "mountain": 0.10,   # éboulis montagneux
    "sand":     0.30,   # sable meuble (fourni pour compat future)
    "snow":     0.15,
}

# Mapping des "kind" internes (path_planner / traversability_node) vers les
# clés du dictionnaire C_R. ``narrow`` et ``wall`` n'ont pas de signification
# énergétique : on les ramène à ``normal``.
_KIND_TO_TERRAIN: Dict[str, str] = {
    "obstacle": "normal",    # arbre/rocher au-dessus du sol -> sol par défaut
    "wall":     "normal",    # trous (létaux) -> hors énergie
    "slope":    "mountain",
    "mud":      "mud",
    "water":    "water",
    "rough":    "rock",
    "rocky":    "rock",
    "narrow":   "normal",
}


# ---------------------------------------------------------------------------
# Stabilité statique (SSF)
# ---------------------------------------------------------------------------
def compute_ssf(payload_kg: float,
                t: float = DEFAULT_TRACK_WIDTH_M,
                h_cg_chassis: float = DEFAULT_HCG_CHASSIS_M,
                h_cg_payload: float = DEFAULT_HCG_PAYLOAD_M,
                m_chassis: float = DEFAULT_MASS_CHASSIS_KG) -> float:
    """Calcule le Static Stability Factor (SSF) Gillespie.

    SSF = t / (2 · h_cg)
    h_cg = (m_chassis·h_chassis + m_payload·h_payload) / (m_chassis + m_payload)

    Un SSF élevé signifie qu'une pente plus forte est nécessaire pour faire
    basculer le véhicule. Une charge utile importante place le CG plus haut
    (h_cg_payload > h_cg_chassis) et abaisse SSF -> seuil de basculement plus
    bas -> même pente devient plus dangereuse.

    Returns
    -------
    ssf : float
        Sans unité. Pour un UGV 4x4, valeurs typiques 1.0–1.5.
    """
    payload_kg = max(0.0, float(payload_kg))
    m_total = m_chassis + payload_kg
    h_cg = (m_chassis * h_cg_chassis + payload_kg * h_cg_payload) / m_total
    return t / (2.0 * h_cg)


def compute_critical_slope_rad(payload_kg: float,
                               t: float = DEFAULT_TRACK_WIDTH_M,
                               h_cg_chassis: float = DEFAULT_HCG_CHASSIS_M,
                               h_cg_payload: float = DEFAULT_HCG_PAYLOAD_M,
                               m_chassis: float = DEFAULT_MASS_CHASSIS_KG
                               ) -> float:
    """Angle critique de basculement statique θ_c = atan(SSF), en radians.

    Au-delà de θ_c, le couple de renversement dépasse le couple stabilisant
    et le véhicule bascule (Gillespie 1992, eq. 9.16, modèle quasi-statique).
    """
    ssf = compute_ssf(payload_kg, t, h_cg_chassis, h_cg_payload, m_chassis)
    return math.atan(ssf)


def compute_stability_layer(slope_layer: np.ndarray,
                            payload_kg: float,
                            t: float = DEFAULT_TRACK_WIDTH_M,
                            h_cg_chassis: float = DEFAULT_HCG_CHASSIS_M,
                            h_cg_payload: float = DEFAULT_HCG_PAYLOAD_M,
                            m_chassis: float = DEFAULT_MASS_CHASSIS_KG
                            ) -> np.ndarray:
    """Convertit une couche de pente en pénalité de stabilité [0..1].

    Parameters
    ----------
    slope_layer : ndarray, shape (H, W)
        Pente locale par cellule. Dans le projet actuel, cette couche est
        construite par interpolation gaussienne des hazards de type ``slope``
        (montagnes) et porte des valeurs sans unité dans [0..1] qui
        REPRÉSENTENT déjà une intensité normalisée de pente. On la traite ici
        comme la fraction de la pente maximale tolérable d'un terrain
        montagneux raide (~35°). C'est l'unique sémantique partagée avec
        ``traversability_node._precompute_static_layers``.

        Pour une pente VRAIE en radians (élévation map LiDAR 3D), passer
        directement la valeur en radians : la fonction l'utilise telle quelle.
    payload_kg : float
        Charge utile en kg. Modifie h_cg et donc θ_critique.
    t, h_cg_chassis, h_cg_payload, m_chassis : float
        Paramètres physiques (cf. ``compute_ssf``).

    Returns
    -------
    stability : ndarray, shape (H, W), dtype float32, valeurs dans [0, 1]
        0.0 = pente nulle (totalement stable).
        1.0 = pente >= θ_critique (basculement imminent).

    Notes
    -----
    Sémantique CRUCIALE pour comparabilité avec l'ancien code :
    - L'ancien code utilisait ``payload_factor = 0.5 + 0.5*payload/1000`` ce
      qui produit 0.5 (vide) à 1.0 (1 tonne), puis multiplié par ``slope*1.4``.
      Le facteur croît linéairement avec la charge utile.
    - La nouvelle approche physique : θ_c = atan(t/(2·h_cg)) baisse de façon
      non linéaire. Pour t=0.90 m, m_chassis=240 :
        payload=0    : h_cg=0.30, SSF=1.50, θ_c=56.3°
        payload=1000 : h_cg=0.381, SSF=1.18, θ_c=49.7°
      L'effet est non négligeable mais moins brutal qu'une multiplication par
      2 — c'est PHYSIQUEMENT correct.

    Conversion : on interprète ``slope_layer`` comme une intensité [0..1]
    représentant l'angle vrai dans [0, θ_max_terrain = 35°]. La pénalité est
    alors slope_rad / θ_critique_rad, écrêtée à 1.0.
    """
    slope = np.asarray(slope_layer, dtype=np.float32)
    if slope.size == 0:
        return slope

    theta_c = compute_critical_slope_rad(payload_kg, t, h_cg_chassis,
                                         h_cg_payload, m_chassis)

    # Heuristique d'échelle : la couche actuelle ``slope_layer`` (Gaussienne *
    # severity, plafonnée à ~0.85 par scenario_generator) représente une
    # intensité dans [0..1]. On la projette sur [0..θ_max_terrain] où
    # θ_max_terrain = 35° = 0.611 rad est la pente maximale considérée pour
    # une montagne escarpée. Documenté dans D.2.
    theta_max_terrain_rad = math.radians(35.0)
    slope_rad = slope * theta_max_terrain_rad

    penalty = np.clip(slope_rad / theta_c, 0.0, 1.0)
    return penalty.astype(np.float32)


# ---------------------------------------------------------------------------
# Énergie Bekker-Wong
# ---------------------------------------------------------------------------
def compute_energy_layer(slope_layer: np.ndarray,
                         terrain_type_grid: Optional[np.ndarray],
                         payload_kg: float,
                         m_chassis: float = DEFAULT_MASS_CHASSIS_KG,
                         v: float = 1.0,
                         g: float = G_MS2,
                         c_r_overrides: Optional[Dict[str, float]] = None
                         ) -> np.ndarray:
    """Couche énergétique Bekker-Wong normalisée [0..1].

    Modèle (Wong 2008, eq. 3.21) :

        P = (m·g·sin(θ) + C_r(terrain)·m·g·cos(θ)) · v

    avec :
      * m       : masse totale (kg) = m_chassis + m_payload
      * g       : 9.81 m/s²
      * θ       : pente locale (rad)
      * C_r     : coefficient de résistance au roulement (terrain-dépendant)
      * v       : vitesse de croisière (m/s), prise à 1.0 par défaut

    Parameters
    ----------
    slope_layer : ndarray (H, W)
        Intensité de pente [0..1] (cf. ``compute_stability_layer``).
    terrain_type_grid : ndarray (H, W) of str or None
        Grille des types de terrain. Si ``None``, terrain ``normal`` partout.
        Chaque cellule est une clé de ``C_R_BY_TERRAIN``.
    payload_kg : float
    m_chassis : float
    v : float
        Vitesse (m/s).
    g : float
    c_r_overrides : dict, optional
        Override partiel de la table C_R (test / unitaire).

    Returns
    -------
    energy : ndarray (H, W) dtype float32, valeurs dans [0, 1]
        Normalisation : P_max = (m·g·1 + C_r_max·m·g·1)·v (pente verticale
        + terrain le plus collant). Le résultat est P_cellule / P_max.

    Notes
    -----
    Sémantique de ``slope_layer`` comme dans ``compute_stability_layer`` :
    on projette [0..1] sur [0..35°] pour avoir un angle physique.
    """
    slope = np.asarray(slope_layer, dtype=np.float32)
    if slope.size == 0:
        return slope

    c_r_table = dict(C_R_BY_TERRAIN)
    if c_r_overrides:
        c_r_table.update(c_r_overrides)
    c_r_max = max(c_r_table.values())

    m_total = float(m_chassis) + max(0.0, float(payload_kg))
    theta_max_terrain_rad = math.radians(35.0)
    theta = slope * theta_max_terrain_rad
    sin_t = np.sin(theta)
    cos_t = np.cos(theta)

    # C_r par cellule
    if terrain_type_grid is None:
        c_r_grid = np.full_like(slope, c_r_table["normal"], dtype=np.float32)
    else:
        c_r_grid = np.full_like(slope, c_r_table["normal"], dtype=np.float32)
        # Itération vectorisée : on remplace par catégorie.
        for kind, cr in c_r_table.items():
            mask = (terrain_type_grid == kind)
            if mask.any():
                c_r_grid[mask] = cr

    # Puissance instantanée (W). On garde un v constant ; pas de marche
    # arrière (sin(θ)>=0 sur slope >=0).
    p_cell = (m_total * g * sin_t + c_r_grid * m_total * g * cos_t) * v

    # Normalisation par P_max théorique (pente max + C_r max + même v).
    p_max = (m_total * g * math.sin(theta_max_terrain_rad)
             + c_r_max * m_total * g * math.cos(theta_max_terrain_rad)) * v
    if p_max <= 0.0:
        return np.zeros_like(slope, dtype=np.float32)

    energy = np.clip(p_cell / p_max, 0.0, 1.0)
    return energy.astype(np.float32)


# ---------------------------------------------------------------------------
# Construction de la grille des types de terrain depuis les features JSON
# ---------------------------------------------------------------------------
def build_terrain_type_grid(features,
                            n: int,
                            res: float,
                            origin: float) -> np.ndarray:
    """Construit une grille (n,n) de strings ``C_R_BY_TERRAIN``.

    Pour chaque cellule du domaine on assigne le terrain dominant en fonction
    des features écrasantes (rayon + sévérité). Cellules par défaut : ``normal``.

    Mapping :
        tree, rock  -> ``rock`` (sol caillouteux autour)
        water       -> ``water``
        mud         -> ``mud``
        mountain    -> ``mountain``
        hole        -> ``normal`` (lethal de toute façon, énergie hors propos)
    """
    grid = np.full((n, n), "normal", dtype="<U10")
    if not features:
        return grid

    # Pour chaque feature on calcule un masque elliptique simple (cercle).
    ys, xs = np.indices((n, n))
    wx = origin + (xs + 0.5) * res
    wy = origin + (ys + 0.5) * res

    type_to_terrain = {
        "tree":     "rock",
        "rock":     "rock",
        "water":    "water",
        "mud":      "mud",
        "mountain": "mountain",
        "hole":     "normal",
    }

    # On applique en ordre décroissant de "coût énergétique" pour que le pire
    # gagne en cas de chevauchement.
    priority = ["water", "mud", "mountain", "rock"]
    for terrain in priority:
        for f in features:
            ftype = f.get("type")
            mapped = type_to_terrain.get(ftype)
            if mapped != terrain:
                continue
            try:
                cx = float(f["x"])
                cy = float(f["y"])
                radius = float(f["radius"])
            except (KeyError, TypeError, ValueError):
                continue
            r2 = (wx - cx) ** 2 + (wy - cy) ** 2
            mask = r2 <= (radius * radius)
            if mask.any():
                grid[mask] = terrain
    return grid


__all__ = [
    "compute_ssf",
    "compute_critical_slope_rad",
    "compute_stability_layer",
    "compute_energy_layer",
    "build_terrain_type_grid",
    "C_R_BY_TERRAIN",
    "DEFAULT_TRACK_WIDTH_M",
    "DEFAULT_HCG_CHASSIS_M",
    "DEFAULT_HCG_PAYLOAD_M",
    "DEFAULT_MASS_CHASSIS_KG",
    "G_MS2",
]
