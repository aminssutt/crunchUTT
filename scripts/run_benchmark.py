#!/usr/bin/env python3
"""
run_benchmark
=============

Suite de benchmark reproductible pour la planification de trajectoire UGV
hors-route (item D.5 de ``AUDIT_ROADMAP.md``).

Boucle déterministe :

    5 scenario_types × 30 seeds × 4 profils = 600 missions

KPIs calculés par mission :

    success            : 1 si A* a trouvé un chemin, 0 sinon
    length_m           : longueur géométrique du chemin (m)
    total_cost         : coût A* accumulé (sans unité, lisible relativement)
    path_efficiency    : L_geodesic / L_actual, ∈ [0, 1] (1 = ligne droite)
    frechet_to_safest  : distance Fréchet discrète au chemin "safest"

Agrégés par (scenario, profile) dans ``benchmark/summary.csv``.

Sorties
-------
    benchmark/results.csv
    benchmark/summary.csv
    benchmark/plots/success_rate.png
    benchmark/plots/length_box.png
    benchmark/plots/frechet_heatmap.png

Reproductibilité
----------------
Pour une même paire (scenario_type, seed), ``scenario_generator.generate_dict``
retourne le même dict, donc ``path_planner.compute_alternatives`` retourne
les mêmes paths. Aucune source d'aléa supplémentaire dans le pipeline.

Utilisation
-----------
    # Run complet (~5 min sur i7) :
    python3 scripts/run_benchmark.py

    # Subset rapide :
    python3 scripts/run_benchmark.py --scenarios mountain_random --seeds 0,1,2

    # Output dir custom :
    python3 scripts/run_benchmark.py --out /tmp/bench

Aucune dépendance ROS. Numpy + matplotlib uniquement.

Note Fréchet discrète
---------------------
Implémentée à la main (Eiter & Mannila 1994) avec mémo O(n·m). Si les paths
ont des longueurs très différentes, on les ré-échantillonne d'abord à 100
points équidistants pour borner la complexité. Suffisant comme proxy "à
quel point ce profil dévie du safest".
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import sys
import time
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

# Permet de lancer le script directement depuis le workspace SANS sourcer
# install/. On ajoute les dossiers sources au path.
_HERE = os.path.dirname(os.path.abspath(__file__))
_WS = os.path.abspath(os.path.join(_HERE, ".."))
for _pkg in ("ugv_supervisor", "traversability_analyzer"):
    _p = os.path.join(_WS, "src", _pkg)
    if _p not in sys.path:
        sys.path.insert(0, _p)

from ugv_supervisor import scenario_generator as scen   # noqa: E402
from ugv_supervisor import path_planner as planner       # noqa: E402

# ---------------------------------------------------------------------------
# Constantes du benchmark
# ---------------------------------------------------------------------------
DEFAULT_SCENARIOS: List[str] = scen.list_scenario_types()
DEFAULT_SEEDS: List[int] = list(range(30))
DEFAULT_PROFILES: List[str] = list(planner.WEIGHT_PROFILES.keys())

# Distance euclidienne start->goal (start = (-8,-8), goal = (8,8)).
L_GEODESIC_M: float = math.hypot(
    scen.GOAL[0] - scen.START[0], scen.GOAL[1] - scen.START[1])  # = 22.6274


# ---------------------------------------------------------------------------
# Fréchet discrète
# ---------------------------------------------------------------------------
def _resample_path(pts: Sequence[Sequence[float]], n: int) -> np.ndarray:
    """Ré-échantillonne un polyline à ``n`` points équidistants en arc-length."""
    arr = np.asarray(pts, dtype=np.float64)
    if arr.shape[0] < 2:
        # Path trivial : on duplique
        return np.tile(arr, (n, 1)) if arr.shape[0] == 1 else np.zeros((n, 2))
    seg = np.diff(arr, axis=0)
    seg_len = np.hypot(seg[:, 0], seg[:, 1])
    cum = np.concatenate(([0.0], np.cumsum(seg_len)))
    total = cum[-1]
    if total <= 0.0:
        return np.tile(arr[0], (n, 1))
    targets = np.linspace(0.0, total, n)
    xs = np.interp(targets, cum, arr[:, 0])
    ys = np.interp(targets, cum, arr[:, 1])
    return np.stack([xs, ys], axis=1)


def discrete_frechet(p: Sequence[Sequence[float]],
                     q: Sequence[Sequence[float]],
                     resample_n: int = 100) -> float:
    """Distance Fréchet discrète (Eiter & Mannila 1994) entre deux polylines.

    Re-échantillonne d'abord chaque path à ``resample_n`` points
    équidistants pour borner la complexité à O(n^2). Suffisant comme proxy
    "à quel point ce profil dévie du safest".

    Returns
    -------
    d : float
        Distance en mètres (positif). +inf si l'un des paths est vide.
    """
    if not p or not q:
        return float("inf")
    pa = _resample_path(p, resample_n)
    pb = _resample_path(q, resample_n)
    n, m = pa.shape[0], pb.shape[0]

    # Matrice de distances 2D vectorisée
    # diff[i, j] = ||pa[i] - pb[j]||
    diff = pa[:, None, :] - pb[None, :, :]
    d = np.hypot(diff[:, :, 0], diff[:, :, 1])

    # Programmation dynamique : ca[i, j] = max sur le chemin optimal jusqu'ici.
    ca = np.full((n, m), -1.0, dtype=np.float64)
    ca[0, 0] = d[0, 0]
    for i in range(1, n):
        ca[i, 0] = max(ca[i - 1, 0], d[i, 0])
    for j in range(1, m):
        ca[0, j] = max(ca[0, j - 1], d[0, j])
    for i in range(1, n):
        for j in range(1, m):
            ca[i, j] = max(min(ca[i - 1, j], ca[i - 1, j - 1], ca[i, j - 1]),
                           d[i, j])
    return float(ca[n - 1, m - 1])


# ---------------------------------------------------------------------------
# Exécution d'une mission unique
# ---------------------------------------------------------------------------
def run_one(scenario_type: str, seed: int, payload_kg: float) -> Dict[str, dict]:
    """Calcule les 4 alternatives pour (scenario, seed) et retourne par profil."""
    scenario = scen.generate_dict(scenario_type, seed)
    result = planner.compute_alternatives(scenario, payload_kg=payload_kg)
    by_profile: Dict[str, dict] = {p["name"]: p for p in result["paths"]}
    return by_profile


def kpis_for(per_profile: Dict[str, dict]) -> Dict[str, dict]:
    """Calcule les KPIs par profil pour une mission donnée."""
    out: Dict[str, dict] = {}
    safest = per_profile.get("safest", {})
    safest_pts = safest.get("points") or []
    shortest_cost = per_profile.get("shortest", {}).get("total_cost", math.inf)
    for name, info in per_profile.items():
        pts = info.get("points") or []
        length = float(info.get("length_m", 0.0) or 0.0)
        total_cost = info.get("total_cost", math.inf)
        success = 1 if pts else 0
        # path_efficiency : 1.0 = ligne droite ; 0 = chemin infini.
        if length > 0:
            path_eff = L_GEODESIC_M / length
        else:
            path_eff = 0.0
        # path_optimality : <=1, 1 = aussi efficace que shortest, plus petit =
        # le profil paie un surcoût important.
        if (shortest_cost not in (None, math.inf)
                and total_cost not in (None, math.inf)
                and total_cost > 0):
            path_opt = float(shortest_cost) / float(total_cost)
        else:
            path_opt = float("nan")
        # Fréchet par rapport au "safest". Diagonale safest<->safest = 0.0.
        if name == "safest":
            frechet = 0.0
        elif pts and safest_pts:
            frechet = discrete_frechet(pts, safest_pts)
        else:
            frechet = float("nan")
        out[name] = {
            "length_m": length,
            "total_cost": float(total_cost) if total_cost != math.inf else math.inf,
            "success": success,
            "path_efficiency": path_eff,
            "path_optimality_vs_shortest": path_opt,
            "frechet_to_safest": frechet,
        }
    return out


# ---------------------------------------------------------------------------
# Boucle principale
# ---------------------------------------------------------------------------
def run_benchmark(scenarios: Sequence[str],
                  seeds: Sequence[int],
                  profiles: Sequence[str],
                  payload_kg: float,
                  out_dir: str) -> Tuple[List[dict], List[dict]]:
    """Boucle complète. Retourne (rows_per_mission, summary_rows)."""
    os.makedirs(out_dir, exist_ok=True)
    plots_dir = os.path.join(out_dir, "plots")
    os.makedirs(plots_dir, exist_ok=True)

    rows: List[dict] = []
    t0 = time.time()
    total = len(scenarios) * len(seeds)
    done = 0
    for scenario_type in scenarios:
        for seed in seeds:
            per_profile = run_one(scenario_type, seed, payload_kg)
            kpi = kpis_for(per_profile)
            for profile in profiles:
                k = kpi.get(profile, {})
                rows.append({
                    "scenario": scenario_type,
                    "seed": int(seed),
                    "profile": profile,
                    "length_m": round(k.get("length_m", 0.0), 4),
                    "total_cost": (
                        round(k.get("total_cost", math.inf), 4)
                        if k.get("total_cost", math.inf) != math.inf
                        else ""
                    ),
                    "success": int(k.get("success", 0)),
                    "path_efficiency": round(k.get("path_efficiency", 0.0), 4),
                    "path_optimality_vs_shortest": (
                        round(k.get("path_optimality_vs_shortest", float("nan")), 4)
                        if not math.isnan(k.get("path_optimality_vs_shortest",
                                                float("nan")))
                        else ""
                    ),
                    "frechet_to_safest": (
                        round(k.get("frechet_to_safest", float("nan")), 4)
                        if not math.isnan(k.get("frechet_to_safest", float("nan")))
                        else ""
                    ),
                })
            done += 1
            if done % 5 == 0 or done == total:
                elapsed = time.time() - t0
                rate = done / max(elapsed, 1e-6)
                eta = (total - done) / max(rate, 1e-6)
                print(f"  [{done}/{total}] {scenario_type} seed={seed} "
                      f"({rate:.1f} miss/s, ETA {eta:.0f}s)")
    return rows, _aggregate(rows, scenarios, profiles)


def _aggregate(rows: List[dict],
               scenarios: Sequence[str],
               profiles: Sequence[str]) -> List[dict]:
    """Stats agrégées par (scenario, profile)."""
    summary: List[dict] = []
    for s in scenarios:
        for p in profiles:
            sub = [r for r in rows if r["scenario"] == s and r["profile"] == p]
            if not sub:
                continue
            n = len(sub)
            succ = sum(1 for r in sub if r["success"] == 1)
            lengths = [r["length_m"] for r in sub if r["success"] == 1]
            pe = [r["path_efficiency"] for r in sub if r["success"] == 1]
            costs = [float(r["total_cost"]) for r in sub
                     if r["success"] == 1 and r["total_cost"] != ""]
            fr = [float(r["frechet_to_safest"]) for r in sub
                  if r["success"] == 1 and r["frechet_to_safest"] != ""]
            summary.append({
                "scenario": s,
                "profile": p,
                "n_missions": n,
                "success_rate": round(succ / n, 4) if n else 0.0,
                "length_mean": round(np.mean(lengths), 4) if lengths else "",
                "length_std": round(np.std(lengths), 4) if lengths else "",
                "length_median": round(np.median(lengths), 4) if lengths else "",
                "path_efficiency_mean": round(np.mean(pe), 4) if pe else "",
                "cost_mean": round(np.mean(costs), 4) if costs else "",
                "frechet_to_safest_mean": round(np.mean(fr), 4) if fr else "",
            })
    return summary


# ---------------------------------------------------------------------------
# Sortie disque
# ---------------------------------------------------------------------------
def write_csv(path: str, rows: List[dict]) -> None:
    if not rows:
        return
    with open(path, "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)


def write_plots(rows: List[dict],
                summary: List[dict],
                scenarios: Sequence[str],
                profiles: Sequence[str],
                plots_dir: str) -> None:
    """Génère 3 plots matplotlib. Import différé (gain au -h/--help)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    # (a) Bar chart : taux de succès par scénario, groupé par profil ---------
    fig, ax = plt.subplots(figsize=(10, 5))
    width = 0.8 / max(1, len(profiles))
    xs = np.arange(len(scenarios))
    for i, p in enumerate(profiles):
        rates = []
        for s in scenarios:
            match = [r for r in summary
                     if r["scenario"] == s and r["profile"] == p]
            rates.append(match[0]["success_rate"] if match else 0.0)
        ax.bar(xs + i * width, rates, width, label=p)
    ax.set_xticks(xs + width * (len(profiles) - 1) / 2.0)
    ax.set_xticklabels(scenarios, rotation=20, ha="right")
    ax.set_ylim(0, 1.05)
    ax.set_ylabel("Success rate")
    ax.set_title("Success rate par (scenario, profile)")
    ax.legend(loc="lower right")
    ax.grid(axis="y", alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(plots_dir, "success_rate.png"), dpi=120)
    plt.close(fig)

    # (b) Box plot : longueur de chemin par profil par scénario --------------
    fig, axes = plt.subplots(1, len(scenarios), figsize=(3.4 * len(scenarios), 5),
                             sharey=True)
    if len(scenarios) == 1:
        axes = [axes]
    for ax, s in zip(axes, scenarios):
        data = []
        labels = []
        for p in profiles:
            lengths = [r["length_m"] for r in rows
                       if r["scenario"] == s and r["profile"] == p
                       and r["success"] == 1]
            data.append(lengths)
            labels.append(p)
        # ``tick_labels`` (matplotlib >=3.9) vs ``labels`` (legacy) : on
        # essaie le moderne, fallback sur l'ancien.
        try:
            ax.boxplot(data, tick_labels=labels)
        except TypeError:
            ax.boxplot(data, labels=labels)
        ax.set_title(s)
        ax.set_ylabel("Longueur (m)")
        ax.axhline(L_GEODESIC_M, color="red", linestyle="--",
                   alpha=0.5, label="géodésique")
        ax.tick_params(axis="x", rotation=20)
        ax.grid(axis="y", alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(plots_dir, "length_box.png"), dpi=120)
    plt.close(fig)

    # (c) Heatmap Fréchet moyenne au safest par (scenario, profile) ----------
    matrix = np.zeros((len(scenarios), len(profiles)), dtype=np.float64)
    for i, s in enumerate(scenarios):
        for j, p in enumerate(profiles):
            match = [r for r in summary
                     if r["scenario"] == s and r["profile"] == p]
            if match and match[0]["frechet_to_safest_mean"] != "":
                matrix[i, j] = float(match[0]["frechet_to_safest_mean"])
            else:
                matrix[i, j] = np.nan
    fig, ax = plt.subplots(figsize=(8, 5))
    im = ax.imshow(matrix, aspect="auto", cmap="viridis")
    ax.set_xticks(range(len(profiles)))
    ax.set_xticklabels(profiles)
    ax.set_yticks(range(len(scenarios)))
    ax.set_yticklabels(scenarios)
    ax.set_title("Fréchet moyenne au profil 'safest' (m)")
    for i in range(len(scenarios)):
        for j in range(len(profiles)):
            v = matrix[i, j]
            if not np.isnan(v):
                ax.text(j, i, f"{v:.2f}", ha="center", va="center",
                        color="white" if v > np.nanmean(matrix) else "black",
                        fontsize=9)
    fig.colorbar(im, ax=ax, label="Fréchet (m)")
    fig.tight_layout()
    fig.savefig(os.path.join(plots_dir, "frechet_heatmap.png"), dpi=120)
    plt.close(fig)


def print_markdown_table(summary: List[dict]) -> None:
    """Imprime un tableau markdown lisible (succès + longueur moyenne)."""
    if not summary:
        print("(Aucun résultat à afficher)")
        return
    cols = ["scenario", "profile", "n_missions", "success_rate",
            "length_mean", "path_efficiency_mean", "frechet_to_safest_mean"]
    header = "| " + " | ".join(cols) + " |"
    sep = "|" + "|".join(["---"] * len(cols)) + "|"
    print()
    print(header)
    print(sep)
    for row in summary:
        cells = [str(row.get(c, "")) for c in cols]
        print("| " + " | ".join(cells) + " |")
    print()


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------
def _parse_list(arg: str, default: List) -> List:
    if not arg:
        return default
    return [x.strip() for x in arg.split(",") if x.strip()]


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="UGV planner benchmark suite")
    parser.add_argument("--scenarios", default="",
                        help="Liste CSV de scenario_types (default: tous)")
    parser.add_argument("--seeds", default="",
                        help="Liste CSV ou plage 'a-b' (default: 0..29)")
    parser.add_argument("--profiles", default="",
                        help="Liste CSV de profils (default: 4 profils)")
    parser.add_argument("--payload", type=float, default=200.0,
                        help="Charge utile (kg). Default 200.")
    parser.add_argument("--out", default=os.path.join(_WS, "benchmark"),
                        help="Répertoire de sortie")
    parser.add_argument("--no-plots", action="store_true",
                        help="Skip plot generation (debug)")
    args = parser.parse_args(argv)

    scenarios = _parse_list(args.scenarios, DEFAULT_SCENARIOS)
    seeds_raw = args.seeds.strip()
    if not seeds_raw:
        seeds = DEFAULT_SEEDS
    elif "-" in seeds_raw and "," not in seeds_raw:
        a, b = seeds_raw.split("-", 1)
        seeds = list(range(int(a), int(b) + 1))
    else:
        seeds = [int(x) for x in seeds_raw.split(",") if x.strip()]
    profiles = _parse_list(args.profiles, DEFAULT_PROFILES)

    print(f"Benchmark : {len(scenarios)} scenarios × {len(seeds)} seeds "
          f"× {len(profiles)} profils = "
          f"{len(scenarios) * len(seeds) * len(profiles)} lignes")
    print(f"  scenarios = {scenarios}")
    print(f"  seeds     = {seeds[:5]}{'...' if len(seeds) > 5 else ''}")
    print(f"  profiles  = {profiles}")
    print(f"  payload   = {args.payload} kg")
    print(f"  out       = {args.out}")
    print()

    t0 = time.time()
    rows, summary = run_benchmark(scenarios, seeds, profiles,
                                  payload_kg=args.payload,
                                  out_dir=args.out)
    dt = time.time() - t0
    print(f"\nTerminé en {dt:.1f}s ({len(rows)} lignes).")

    write_csv(os.path.join(args.out, "results.csv"), rows)
    write_csv(os.path.join(args.out, "summary.csv"), summary)
    print(f"CSV écrits dans {args.out}")

    if not args.no_plots:
        try:
            write_plots(rows, summary, scenarios, profiles,
                        os.path.join(args.out, "plots"))
            print(f"Plots écrits dans {args.out}/plots/")
        except Exception as e:
            print(f"WARN : génération des plots échouée : {e}")

    print_markdown_table(summary)
    return 0


if __name__ == "__main__":
    sys.exit(main())
