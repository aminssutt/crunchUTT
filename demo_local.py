#!/usr/bin/env python3
"""
DEMO LOCALE - Visualisation du systeme de traversabilite hors-route.
====================================================================

Reproduit la meme fonction de cout que le noeud ROS 2
(traversability_analyzer/traversability_node.py) mais en standalone Python.
Aucune dependance ROS / Gazebo. Affiche pour chaque scenario :

  - La carte de cout normalisee (chaleur)
  - Le plus court chemin (ligne droite forcee)
  - Le chemin le plus sur trouve par A* sur la grille de cout
  - Les points A et B et les metriques de chaque chemin

Lancement :
    python demo_local.py
"""

import heapq
import math
from dataclasses import dataclass
from typing import List, Tuple

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap


# --------------------------------------------------------------------
# Reproduction de la logique du noeud ROS 2 (en standalone)
# --------------------------------------------------------------------
@dataclass
class HazardZone:
    cx: float
    cy: float
    sx: float
    sy: float
    kind: str
    severity: float


SCENARIOS = {
    'easy_terrain': [
        HazardZone(2, -2, 1.5, 1.5, 'obstacle', 1.0),
        HazardZone(-3, 3, 1.8, 1.5, 'obstacle', 1.0),
        HazardZone(4, 1, 1.2, 1.2, 'obstacle', 1.0),
    ],
    'forest': [
        HazardZone(2, 0, 0.8, 0.8, 'obstacle', 1.0),
        HazardZone(4, -2, 0.8, 0.8, 'obstacle', 1.0),
        HazardZone(-2, 3, 0.8, 0.8, 'obstacle', 1.0),
        HazardZone(0, 5, 0.8, 0.8, 'obstacle', 1.0),
        HazardZone(5, 4, 0.8, 0.8, 'obstacle', 1.0),
        HazardZone(-4, -2, 0.8, 0.8, 'obstacle', 1.0),
        HazardZone(2, 2, 10, 10, 'narrow', 0.30),
    ],
    'rocky': [
        HazardZone(0, 0, 12, 12, 'rough', 0.45),
        HazardZone(2, 1, 1.0, 1.0, 'obstacle', 0.85),
        HazardZone(-1, 2, 1.0, 1.0, 'obstacle', 0.85),
        HazardZone(3, -3, 1.2, 1.2, 'obstacle', 0.85),
        HazardZone(-4, -1, 1.0, 1.0, 'obstacle', 0.85),
    ],
    'mountain': [
        HazardZone(3, 3, 6, 6, 'slope', 0.75),
        HazardZone(-3, -3, 7, 7, 'slope', 0.80),
        HazardZone(5, -4, 5, 5, 'slope', 0.60),
    ],
    'muddy': [
        HazardZone(2, 0, 3, 3, 'mud', 0.85),
        HazardZone(-2, 3, 2, 4, 'mud', 0.85),
        HazardZone(4, -3, 2, 2, 'water', 1.0),
    ],
    'mixed': [
        HazardZone(1, 2, 0.8, 0.8, 'obstacle', 1.0),
        HazardZone(-2, -1, 0.8, 0.8, 'obstacle', 1.0),
        HazardZone(3, -2, 1.0, 1.0, 'obstacle', 0.85),
        HazardZone(-3, 4, 1.0, 1.0, 'obstacle', 0.85),
        HazardZone(5, 5, 3, 2, 'slope', 0.60),
        HazardZone(0, 4, 2, 2, 'mud', 0.85),
        HazardZone(-1, -3, 4, 0.4, 'wall', 1.0),
    ],
    'blocked': [
        # Mur diagonal qui bloque le chemin direct A-B
        HazardZone(0, 0, 12, 1.0, 'wall', 1.0),
    ],
}

# Poids de la fonction de cout (identiques au noeud ROS 2)
W = dict(slope=0.20, rough=0.15, obstacle=0.30,
         stability=0.15, energy=0.10, safety=0.10)


def build_cost_grid(scenario: str, payload_kg: float = 1000.0,
                    size: float = 20.0, res: float = 0.20):
    """Construit la grille de cout finale pour un scenario."""
    N = int(size / res)
    origin = -size / 2.0
    ys, xs = np.indices((N, N))
    wx = origin + (xs + 0.5) * res
    wy = origin + (ys + 0.5) * res

    slope = np.zeros((N, N), dtype=np.float32)
    rough = np.zeros((N, N), dtype=np.float32)
    obstacle = np.zeros((N, N), dtype=np.float32)
    safety = np.zeros((N, N), dtype=np.float32)
    energy = np.zeros((N, N), dtype=np.float32)

    for h in SCENARIOS.get(scenario, []):
        dx = (wx - h.cx) / (h.sx / 2.0 + 1e-6)
        dy = (wy - h.cy) / (h.sy / 2.0 + 1e-6)
        r2 = dx * dx + dy * dy
        # Falloff plus pointu pour les obstacles / murs
        if h.kind in ('obstacle', 'wall'):
            mask = np.exp(-r2 * 4.0)
            obstacle = np.maximum(obstacle, mask * h.severity)
        elif h.kind == 'slope':
            mask = np.exp(-r2 * 1.5)
            slope = np.maximum(slope, mask * h.severity)
            energy = np.maximum(energy, mask * h.severity * 0.7)
        elif h.kind in ('mud', 'water'):
            mask = np.exp(-r2 * 2.0)
            safety = np.maximum(safety, mask * h.severity)
            energy = np.maximum(energy, mask * h.severity * 0.6)
        elif h.kind in ('rough', 'rocky'):
            mask = np.exp(-r2 * 1.0)
            rough = np.maximum(rough, mask * h.severity)
        elif h.kind == 'narrow':
            mask = np.exp(-r2 * 1.0)
            safety = np.maximum(safety, mask * h.severity * 0.4)

    # Stability : pente + charge utile
    payload_factor = 0.5 + 0.5 * (payload_kg / 1000.0)
    stability = np.clip(slope * payload_factor * 1.4 + rough * 0.3, 0, 1)
    safety = np.clip(safety + obstacle * 0.4, 0, 1)
    energy = np.clip(slope * 0.7 + energy + rough * 0.3, 0, 1)

    total = (W['slope'] * slope + W['rough'] * rough
             + W['obstacle'] * obstacle + W['stability'] * stability
             + W['energy'] * energy + W['safety'] * safety) / sum(W.values())

    # Letal au-dessus d'un seuil obstacle
    total[obstacle > 0.7] = 1.0
    return total, origin, res


# --------------------------------------------------------------------
# A* sur la grille de cout
# --------------------------------------------------------------------
def astar(cost: np.ndarray, start_xy: Tuple[float, float],
          goal_xy: Tuple[float, float], origin: float, res: float):
    N = cost.shape[0]

    def w2g(x, y):
        return int((x - origin) / res), int((y - origin) / res)

    sx, sy = w2g(*start_xy)
    gx, gy = w2g(*goal_xy)

    if not (0 <= sx < N and 0 <= sy < N):
        return None, float('inf')

    def h(a, b):
        return math.hypot(a[0] - b[0], a[1] - b[1])

    g = {(sx, sy): 0.0}
    parent = {(sx, sy): None}
    pq = [(h((sx, sy), (gx, gy)), (sx, sy))]
    neigh = [(-1, 0), (1, 0), (0, -1), (0, 1),
             (-1, -1), (-1, 1), (1, -1), (1, 1)]

    while pq:
        _, (x, y) = heapq.heappop(pq)
        if (x, y) == (gx, gy):
            break
        for dx, dy in neigh:
            nx, ny = x + dx, y + dy
            if not (0 <= nx < N and 0 <= ny < N):
                continue
            step = math.hypot(dx, dy)
            # Cout du deplacement : distance + 8x penalite de cout cellule
            c = cost[ny, nx]
            if c >= 0.99:
                continue
            ng = g[(x, y)] + step * (1.0 + 8.0 * c)
            if ng < g.get((nx, ny), float('inf')):
                g[(nx, ny)] = ng
                parent[(nx, ny)] = (x, y)
                f = ng + h((nx, ny), (gx, gy))
                heapq.heappush(pq, (f, (nx, ny)))

    if (gx, gy) not in parent:
        return None, float('inf')

    path = []
    node = (gx, gy)
    while node is not None:
        gx_, gy_ = node
        wx = origin + (gx_ + 0.5) * res
        wy = origin + (gy_ + 0.5) * res
        path.append((wx, wy))
        node = parent[node]
    path.reverse()
    return path, g[(gx, gy)]


def straight_line_metrics(start, goal, cost, origin, res):
    """Cout integre le long de la ligne droite A->B (chemin le plus court)."""
    N = cost.shape[0]
    pts = 100
    total = 0.0
    max_c = 0.0
    crosses_lethal = False
    for t in np.linspace(0, 1, pts):
        x = start[0] + (goal[0] - start[0]) * t
        y = start[1] + (goal[1] - start[1]) * t
        ix = int((x - origin) / res)
        iy = int((y - origin) / res)
        if 0 <= ix < N and 0 <= iy < N:
            c = float(cost[iy, ix])
            total += c
            if c > max_c:
                max_c = c
            if c >= 0.99:
                crosses_lethal = True
    return total / pts * 100.0, max_c * 100.0, crosses_lethal


# --------------------------------------------------------------------
# Rendu
# --------------------------------------------------------------------
def main():
    scenarios = ['easy_terrain', 'forest', 'rocky', 'mountain',
                 'muddy', 'mixed', 'blocked']
    A = (-8.0, -8.0)
    B = (8.0, 8.0)
    payload = 1000.0

    # Heatmap colormap : vert -> jaune -> rouge -> noir (letal)
    cmap = LinearSegmentedColormap.from_list(
        "trav", [(0.0, "#1a8c1a"),   # vert sur (cout=0)
                 (0.25, "#a4d219"),  # vert-jaune
                 (0.5, "#f0c419"),   # jaune
                 (0.75, "#e65c00"),  # orange
                 (1.0, "#7a0000")])  # rouge tres fonce

    fig, axes = plt.subplots(2, 4, figsize=(20, 10))
    axes = axes.flatten()

    print()
    print("=" * 78)
    print("  DEMO LOCALE - Comparaison plus court chemin vs plus sur chemin")
    print(f"  Charge utile : {payload:.0f} kg  |  A=({A[0]},{A[1]})  ->  B=({B[0]},{B[1]})")
    print("=" * 78)
    print(f"{'Scenario':<14} {'Plus court':<28} {'Plus sur (A*)':<28}")
    print(f"{'':14} {'  cout_moy   max  letal':<28} {'  longueur   cout_total':<28}")
    print("-" * 78)

    for ax, name in zip(axes, scenarios):
        cost, origin, res = build_cost_grid(name, payload)
        path, total_cost = astar(cost, A, B, origin, res)
        sl_mean, sl_max, sl_lethal = straight_line_metrics(A, B, cost, origin, res)

        extent = [origin, origin + cost.shape[1] * res,
                  origin, origin + cost.shape[0] * res]
        im = ax.imshow(cost, origin='lower', extent=extent,
                       cmap=cmap, vmin=0, vmax=1, alpha=0.92)
        ax.set_title(name, fontsize=12, fontweight='bold')
        ax.set_xlim(-10, 10); ax.set_ylim(-10, 10)
        ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")

        # Ligne droite
        sl_color = 'red' if sl_lethal else 'blue'
        ax.plot([A[0], B[0]], [A[1], B[1]], '--',
                color=sl_color, linewidth=1.5, alpha=0.8,
                label=f"Ligne droite ({sl_mean:.0f}/100)")

        # Chemin A*
        if path is not None:
            xs = [p[0] for p in path]; ys = [p[1] for p in path]
            ax.plot(xs, ys, '-', color='white', linewidth=3.5)
            ax.plot(xs, ys, '-', color='lime', linewidth=2.0,
                    label=f"A* sur (long={total_cost:.1f})")
            sur_str = f"  long={len(path)*res:5.1f}m  total={total_cost:6.1f}"
        else:
            sur_str = "  AUCUN CHEMIN"

        # Points A et B
        ax.scatter(*A, color='lime', s=180, edgecolor='black',
                   zorder=10, label='A')
        ax.scatter(*B, color='red',  s=180, edgecolor='black',
                   zorder=10, label='B')

        ax.legend(loc='upper left', fontsize=8)
        ax.grid(alpha=0.2)

        sl_str = f"  moy={sl_mean:5.1f} max={sl_max:5.1f} {'LETAL' if sl_lethal else 'OK '}"
        print(f"{name:<14} {sl_str:<28} {sur_str:<28}")

    # Dernier subplot : legende globale
    axes[7].axis('off')
    axes[7].text(0.05, 0.95,
                 "ROS 2 Off-Road UGV - Demo locale\n\n"
                 "* Tile gris/vert = traversable (cout faible)\n"
                 "* Tile orange/rouge = dangereux (cout eleve)\n"
                 "* Tile noir = letal (mur, eau profonde)\n\n"
                 "Ligne pointillee bleue = plus court chemin\n"
                 "Ligne pointillee ROUGE = ligne droite letale\n"
                 "Ligne verte continue = chemin A* le plus sur\n\n"
                 "Fonction de cout :\n"
                 "  C = 0.20*slope + 0.15*rough\n"
                 "    + 0.30*obstacle + 0.15*stab\n"
                 "    + 0.10*energy + 0.10*safety\n\n"
                 "stability *= (0.5 + 0.5 * payload/1000)\n"
                 f"Charge utile courante : {payload:.0f} kg",
                 fontsize=10, family='monospace',
                 verticalalignment='top')

    plt.suptitle("Carte de traversabilite et planification A* securisee  -  "
                 f"UGV {payload:.0f} kg  -  A=(-8,-8) vers B=(8,8)",
                 fontsize=14, fontweight='bold')

    cax = fig.add_axes([0.92, 0.15, 0.012, 0.7])
    plt.colorbar(im, cax=cax, label="cout de cellule  (0 = sur, 1 = letal)")

    plt.tight_layout(rect=[0, 0, 0.91, 0.95])
    print("-" * 78)
    print("Fenetre matplotlib affichee. Fermer la fenetre pour quitter.\n")
    plt.show()


if __name__ == "__main__":
    main()
