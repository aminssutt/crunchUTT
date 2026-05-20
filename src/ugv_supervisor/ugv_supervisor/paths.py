#!/usr/bin/env python3
"""
paths
=====

Module utilitaire centralisant les chemins du workspace et du runtime.

Objectif : éliminer les chemins en dur (chemins locaux absolus et
``/tmp/ugv_runtime_*``) éparpillés dans le code. Tous les modules qui ont
besoin de localiser :

* le workspace ROS 2 (pour `install/setup.bash`),
* le JSON courant du scénario,
* le fichier ``.world`` Gazebo généré,

doivent passer par ce module.

Surcharges supportées via variables d'environnement :

* ``UGV_WORKSPACE`` -- racine du workspace ROS 2 (contenant ``install/``).
* ``UGV_RUNTIME_DIR`` -- répertoire d'écriture du JSON / .world / rosbags
  (par défaut ``tempfile.gettempdir()``).

Aucune nouvelle variable n'est obligatoire : les défauts conservent le
comportement historique (``/tmp/ugv_runtime_*.json|.world`` sur WSL).
"""
from __future__ import annotations

import os
import tempfile
from pathlib import Path
from typing import Optional


# ---------------------------------------------------------------------------
# Workspace ROS 2
# ---------------------------------------------------------------------------
def _autodetect_workspace() -> Optional[str]:
    """Cherche la racine du workspace en remontant depuis ce fichier.

    Critère : un dossier qui contient ``install/setup.bash`` ET ``src/``. On
    remonte au plus 6 niveaux pour éviter d'aller trop loin sur le disque.
    """
    here = Path(__file__).resolve()
    for parent in [here, *here.parents][:8]:
        try:
            if (parent / "install" / "setup.bash").is_file() \
                    and (parent / "src").is_dir():
                return str(parent)
        except OSError:
            continue
    return None


def get_workspace() -> str:
    """Retourne la racine du workspace ROS 2.

    Ordre de résolution :
      1. ``$UGV_WORKSPACE`` si défini.
      2. Auto-détection en remontant depuis ce fichier.
      3. Fallback ``$PWD``.
    """
    env = os.environ.get("UGV_WORKSPACE", "").strip()
    if env:
        return env
    auto = _autodetect_workspace()
    if auto:
        return auto
    # Dernier recours : le cwd. Sera probablement faux mais évite de planter.
    return os.getcwd()


# ---------------------------------------------------------------------------
# Runtime directory (JSON, world, rosbags...)
# ---------------------------------------------------------------------------
def get_runtime_dir() -> str:
    """Répertoire de runtime (créé s'il n'existe pas).

    Défaut : ``tempfile.gettempdir()`` (typiquement ``/tmp`` sur Linux).
    Surcharge possible via ``UGV_RUNTIME_DIR``.
    """
    env = os.environ.get("UGV_RUNTIME_DIR", "").strip()
    base = env if env else tempfile.gettempdir()
    try:
        os.makedirs(base, exist_ok=True)
    except OSError:
        pass
    return base


# ---------------------------------------------------------------------------
# Chemins concrets
# ---------------------------------------------------------------------------
def get_scenario_json() -> str:
    """Chemin absolu du JSON décrivant le scénario courant."""
    return os.path.join(get_runtime_dir(), "ugv_runtime_scenario.json")


def get_world_file() -> str:
    """Chemin absolu du fichier .world Gazebo généré pour le scénario courant."""
    return os.path.join(get_runtime_dir(), "ugv_runtime_world.world")


def get_rosbag_dir() -> str:
    """Dossier où placer les rosbags d'enregistrement (créé si nécessaire)."""
    d = os.path.join(get_runtime_dir(), "ugv_runs")
    try:
        os.makedirs(d, exist_ok=True)
    except OSError:
        pass
    return d


# ---------------------------------------------------------------------------
# Constantes "evaluées une fois" pour usage rapide en module-level.
# Note : si une variable d'env change après import elles ne sont PAS
# rafraîchies. Les modules sensibles doivent appeler get_* directement.
# ---------------------------------------------------------------------------
WORKSPACE = get_workspace()
RUNTIME_DIR = get_runtime_dir()
SCENARIO_JSON = get_scenario_json()
WORLD_FILE = get_world_file()
ROSBAG_DIR = get_rosbag_dir()


__all__ = [
    "get_workspace",
    "get_runtime_dir",
    "get_scenario_json",
    "get_world_file",
    "get_rosbag_dir",
    "WORKSPACE",
    "RUNTIME_DIR",
    "SCENARIO_JSON",
    "WORLD_FILE",
    "ROSBAG_DIR",
]
