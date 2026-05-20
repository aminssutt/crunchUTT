#!/usr/bin/env python3
"""
Serveur web minimal pour lancer les scénarios UGV depuis le navigateur.

Utilisation (dans WSL Ubuntu) :
    python3 -m ugv_supervisor.web_launcher
    # puis ouvrir http://localhost:8765 dans Chrome

Aucune dépendance externe : http.server + subprocess de la stdlib.
Lance / arrête `ros2 launch ugv_navigation full_mission.launch.py scenario:=X`
en arrière-plan et expose un petit JSON d'état pour le frontend.

Extensions :
- 5 scénarios aléatoires (forest/lake/mountain/holes/mixed) avec seed
- POST /generate-scenario : appelle ugv_supervisor.scenario_generator.generate()
- GET  /scenario          : renvoie le JSON courant écrit par le generator
- GET  /stream            : Server-Sent Events (odom, plan, grid, scan)
- Canvas 2D live dans la page (heatmap coût + robot + path + features + lidar)
"""
from __future__ import annotations

import argparse
import base64
import json
import math
import os
import queue
import re
import signal
import shutil
import subprocess
import threading
import time
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path, PureWindowsPath

from ugv_supervisor import paths as ugv_paths

# ----------------------------------------------------------------------
# Configuration
# ----------------------------------------------------------------------
PORT = 8765
WORKSPACE = ugv_paths.get_workspace()
ROS_SETUP = os.environ.get("UGV_ROS_SETUP", "/opt/ros/jazzy/setup.bash")

SCENARIO_JSON_PATH = ugv_paths.get_scenario_json()
WORLD_FILE_PATH = ugv_paths.get_world_file()

# Chemin du launcher shell (idempotent). Cherché dans :
#   1. $WORKSPACE/scripts/run_mission.sh (repo)
#   2. share/ugv_supervisor/scripts/run_mission.sh (paquet installé colcon)
#   3. dossier scripts/ frère du module source
def _resolve_runner_script() -> str:
    candidates = [
        os.path.join(WORKSPACE, "scripts", "run_mission.sh"),
        os.path.join(os.path.dirname(os.path.dirname(__file__)),
                     "scripts", "run_mission.sh"),
    ]
    # Optionnel : partage colcon (ament)
    try:
        from ament_index_python.packages import get_package_share_directory
        try:
            share = get_package_share_directory("ugv_supervisor")
            candidates.append(os.path.join(share, "scripts", "run_mission.sh"))
        except Exception:
            pass
    except ImportError:
        pass
    for c in candidates:
        if os.path.isfile(c):
            return c
    # Dernier recours : retourner le chemin attendu (échouera côté Popen avec
    # un message d'erreur clair plutôt qu'un crash silencieux).
    return candidates[0]


RUN_MISSION_SCRIPT = _resolve_runner_script()
IS_WINDOWS_HOST = os.name == "nt"


def _windows_path_to_wsl(path: str) -> str:
    """Convertit C:\foo\bar en /mnt/c/foo/bar pour lancer ROS dans WSL.

    Le web launcher est souvent demarre depuis PowerShell parce que la page
    s'ouvre bien sur Windows. ROS/Gazebo vivent pourtant cote WSL : sans cette
    conversion, le clic frontend regenere le monde mais ``ros2 launch`` ne peut
    pas etre demarre correctement.
    """
    if not IS_WINDOWS_HOST:
        return path
    if not path:
        return path
    if path.startswith("/"):
        return path

    drive = PureWindowsPath(path).drive
    if not drive or not drive.endswith(":"):
        return path.replace("\\", "/")

    drive_letter = drive[0].lower()
    rest = str(PureWindowsPath(path).relative_to(drive + "\\"))
    rest = rest.replace("\\", "/")
    return f"/mnt/{drive_letter}/{rest}"


def _ros_arg_path(path: str) -> str:
    """Chemin a passer a ros2 launch selon l'OS qui execute le serveur."""
    return _windows_path_to_wsl(path) if IS_WINDOWS_HOST else path


def _build_process_argv(ros_launch_args: list[str]) -> list[str]:
    """Construit l'argv Popen en gardant les arguments separes.

    Sur Linux/WSL natif, on execute directement run_mission.sh.
    Sur Windows, on passe par ``wsl.exe bash`` et on convertit les chemins
    locaux en chemins /mnt/<drive>/... lisibles par ROS/Gazebo.
    """
    if not IS_WINDOWS_HOST:
        return [
            RUN_MISSION_SCRIPT,
            WORKSPACE,
            ROS_SETUP,
            "ugv_navigation",
            "full_mission.launch.py",
            *ros_launch_args,
        ]

    return [
        "wsl.exe",
        "bash",
        "-lc",
        'exec bash "$@"',
        "_",
        _windows_path_to_wsl(RUN_MISSION_SCRIPT),
        _windows_path_to_wsl(WORKSPACE),
        _windows_path_to_wsl(ROS_SETUP),
        "ugv_navigation",
        "full_mission.launch.py",
        *ros_launch_args,
    ]

# Validation stricte du chemin .world reçu sur /launch. On accepte uniquement
# les .world écrits par le scenario_generator dans le RUNTIME_DIR courant.
# Format imposé : <RUNTIME_DIR>/ugv_runtime_world(_suffix)?.world
# où suffix ne contient que [a-z0-9_-].
_WORLD_FILE_BASENAME_RE = re.compile(
    r"^ugv_runtime_world(_[a-z0-9_-]+)?\.world$"
)

# Translation map -> odom publiée par full_mission.launch.py
# (static_transform_publisher arguments=['-8.0', '-8.0', '0.0', ...]).
# Un point en odom (x_o, y_o) a pour coords en map : (x_o + MAP_TO_ODOM_X, y_o + MAP_TO_ODOM_Y).
MAP_TO_ODOM_X = -8.0
MAP_TO_ODOM_Y = -8.0

# Statique : 7 scénarios pré-construits
STATIC_SCENARIOS = {
    "easy_terrain": {"label": "Terrain Facile",
                     "desc": "Plat avec 3 obstacles épars", "color": "#4caf50"},
    "forest":       {"label": "Forêt",
                     "desc": "Passages étroits entre arbres", "color": "#2e7d32"},
    "rocky":        {"label": "Terrain Rocailleux",
                     "desc": "Roches dispersées, rugosité élevée", "color": "#795548"},
    "mountain":     {"label": "Montagne",
                     "desc": "Collines, pentes prononcées", "color": "#3e2723"},
    "muddy":        {"label": "Boue & Eau",
                     "desc": "Zones à faible friction", "color": "#5d4037"},
    "mixed":        {"label": "Terrain Mixte",
                     "desc": "Arbres + rocs + pente + boue + passage étroit", "color": "#9c27b0"},
    "blocked":      {"label": "Chemin Bloqué",
                     "desc": "Mur diagonal — contournement obligatoire", "color": "#c62828"},
}

# Aléatoire : 5 générateurs (cf. SCENARIO_FORMAT.md)
RANDOM_SCENARIOS = {
    "forest_random":   {"label": "Forêt aléatoire",
                        "desc": "12–18 arbres semés au hasard",
                        "color": "#388e3c", "icon": "tree-pine"},
    "lake_random":     {"label": "Lac aléatoire",
                        "desc": "1–3 zones d'eau + arbres + rocs",
                        "color": "#1976d2", "icon": "droplets"},
    "mountain_random": {"label": "Montagnes aléatoires",
                        "desc": "3–5 collines + arbres",
                        "color": "#5d4037", "icon": "mountain"},
    "holes_random":    {"label": "Trous aléatoires",
                        "desc": "5–10 trous mortels + arbres + rocs",
                        "color": "#212121", "icon": "circle-dot"},
    "mixed_random":    {"label": "Mixte aléatoire",
                        "desc": "Arbres + eau + montagnes + trous + rocs",
                        "color": "#7b1fa2", "icon": "dices"},
}

# Tous (utilisé par la validation de /launch)
ALL_SCENARIOS = {**RANDOM_SCENARIOS, **STATIC_SCENARIOS}


# ----------------------------------------------------------------------
# Gestion du processus mission en cours
# ----------------------------------------------------------------------
class MissionRunner:
    def __init__(self):
        self.proc: subprocess.Popen | None = None
        self.scenario: str | None = None
        self.started_at: float | None = None
        self.last_log_lines: list[str] = []
        self.lock = threading.Lock()

    def is_running(self) -> bool:
        return self.proc is not None and self.proc.poll() is None

    @staticmethod
    def _validate_world_file(world_file: str) -> tuple[bool, str]:
        """Valide qu'un chemin de .world est sûr à passer à ros2 launch.

        Règles :
          * Chemin absolu, pas de ``..``.
          * Doit résider sous ``ugv_paths.get_runtime_dir()``.
          * Basename doit matcher ``ugv_runtime_world(_suffix)?.world`` où
            ``suffix`` est ``[a-z0-9_-]+`` (cohérent avec l'audit).
          * Le fichier doit exister.
        """
        if not world_file:
            return False, "world_file vide"
        if not isinstance(world_file, str):
            return False, "world_file doit être une chaîne"
        if not os.path.isabs(world_file):
            return False, "world_file doit être un chemin absolu"
        # Empêche les ".." même normalisés
        norm = os.path.normpath(world_file)
        if norm != world_file:
            return False, "world_file contient des composants non normalisés"
        if ".." in norm.split(os.sep):
            return False, "world_file contient '..'"

        # Doit être sous le runtime dir
        runtime_dir = os.path.realpath(ugv_paths.get_runtime_dir())
        try:
            real_world = os.path.realpath(norm)
        except OSError as e:
            return False, f"world_file inaccessible : {e}"
        if os.path.commonpath([real_world, runtime_dir]) != runtime_dir:
            return False, (f"world_file doit être sous {runtime_dir}, "
                           f"reçu : {real_world}")

        base = os.path.basename(real_world)
        if not _WORLD_FILE_BASENAME_RE.match(base):
            return False, (
                "world_file ne respecte pas le format attendu "
                "ugv_runtime_world(_<slug>)?.world")

        if not os.path.isfile(real_world):
            return False, f"world_file introuvable : {real_world}"

        return True, real_world

    def start(self, scenario: str, payload_kg: float = 200.0,
              world_file: str | None = None) -> tuple[bool, str]:
        with self.lock:
            if self.is_running():
                return False, f"Une mission est déjà en cours : {self.scenario}"

            if scenario not in ALL_SCENARIOS:
                return False, f"Scénario inconnu : {scenario}"

            # Validation stricte payload (rejet NaN / valeurs absurdes)
            try:
                payload_kg = float(payload_kg)
            except (TypeError, ValueError):
                return False, "payload_kg doit être un nombre"
            if not math.isfinite(payload_kg) or payload_kg < 0.0 \
                    or payload_kg > 10000.0:
                return False, "payload_kg hors bornes (0..10000)"

            # world_file : pour un scénario aléatoire on en a besoin,
            # pour les statiques il doit être absent (ou rejeté).
            validated_world: str | None = None
            if scenario.endswith("_random"):
                if not world_file:
                    world_file = WORLD_FILE_PATH
                ok, info = self._validate_world_file(world_file)
                if not ok:
                    return False, (
                        f"world_file invalide : {info}. "
                        f"Appelle d'abord POST /generate-scenario."
                    )
                validated_world = info
            elif world_file:
                # Scénario statique : on accepte un override, MAIS on le valide
                # quand même -- pas question de laisser passer une chaîne libre.
                ok, info = self._validate_world_file(world_file)
                if not ok:
                    return False, f"world_file invalide : {info}"
                validated_world = info

            # Construction de la commande en LISTE -- aucun "shell=True",
            # aucune concaténation. run_mission.sh fait le source + cd.
            launch_args = [
                f"scenario:={scenario}",
                f"payload_kg:={payload_kg}",
            ]
            if validated_world is not None:
                launch_args.append(f"world_file:={_ros_arg_path(validated_world)}")

            argv = _build_process_argv(launch_args)

            if not os.path.isfile(RUN_MISSION_SCRIPT):
                return False, (f"Lanceur introuvable : {RUN_MISSION_SCRIPT}. "
                               "Reconstruis le workspace ou vérifie scripts/")
            if IS_WINDOWS_HOST and shutil.which("wsl.exe") is None:
                return False, (
                    "wsl.exe introuvable : lance ce serveur depuis WSL, "
                    "ou installe/active WSL pour demarrer Gazebo et RViz."
                )

            # Assure que le script est exécutable (idempotent)
            try:
                st = os.stat(RUN_MISSION_SCRIPT)
                if not (st.st_mode & 0o111):
                    os.chmod(RUN_MISSION_SCRIPT, st.st_mode | 0o755)
            except OSError:
                pass

            try:
                popen_kwargs = {
                    "stdout": subprocess.PIPE,
                    "stderr": subprocess.STDOUT,
                    "bufsize": 1,
                    "text": True,
                }
                if IS_WINDOWS_HOST:
                    popen_kwargs["creationflags"] = \
                        subprocess.CREATE_NEW_PROCESS_GROUP
                else:
                    popen_kwargs["preexec_fn"] = os.setsid

                self.proc = subprocess.Popen(
                    argv,
                    **popen_kwargs,
                )
            except (OSError, ValueError) as e:
                return False, f"Démarrage impossible : {e}"
            self.scenario = scenario
            self.started_at = time.time()
            self.last_log_lines.clear()

            # Lecteur de log async (les 200 dernières lignes)
            threading.Thread(target=self._consume_log, daemon=True).start()

            return True, f"Mission lancée : {scenario}"

    def _consume_log(self):
        if self.proc is None or self.proc.stdout is None:
            return
        for raw in self.proc.stdout:
            line = raw.rstrip()
            if not line:
                continue
            self.last_log_lines.append(line)
            if len(self.last_log_lines) > 200:
                self.last_log_lines = self.last_log_lines[-200:]

    def stop(self) -> tuple[bool, str]:
        """Arrête la mission courante. Toujours sûr à appeler, même si on
        croit qu'aucune mission ne tourne -- nettoie en best effort tout
        process orphelin (gz sim, ros2 launch lancés par cette instance).
        """
        with self.lock:
            scen = self.scenario or "?"
            had_proc = self.proc is not None

            if had_proc:
                pid = self.proc.pid
                if IS_WINDOWS_HOST:
                    try:
                        self.proc.terminate()
                    except OSError:
                        pass
                    try:
                        self.proc.wait(timeout=4)
                    except subprocess.TimeoutExpired:
                        subprocess.run(
                            ["taskkill", "/PID", str(pid), "/T", "/F"],
                            stdout=subprocess.DEVNULL,
                            stderr=subprocess.DEVNULL,
                            check=False,
                        )
                        try:
                            self.proc.wait(timeout=2)
                        except subprocess.TimeoutExpired:
                            pass
                else:
                    try:
                        pgid = os.getpgid(pid)
                    except ProcessLookupError:
                        pgid = None

                    # SIGTERM doux puis SIGKILL au groupe -- pas de pkill global.
                    if pgid is not None:
                        try:
                            os.killpg(pgid, signal.SIGTERM)
                        except ProcessLookupError:
                            pass
                    try:
                        self.proc.wait(timeout=4)
                    except subprocess.TimeoutExpired:
                        if pgid is not None:
                            try:
                                os.killpg(pgid, signal.SIGKILL)
                            except ProcessLookupError:
                                pass
                        try:
                            self.proc.wait(timeout=2)
                        except subprocess.TimeoutExpired:
                            pass

            # Reset systématique de l'état même si proc était déjà None.
            self.proc = None
            self.scenario = None
            self.started_at = None

            if had_proc:
                return True, f"Mission {scen} arrêtée"
            return True, "Aucune mission active — état réinitialisé"

    def status(self) -> dict:
        running = self.is_running()
        elapsed = None
        if running and self.started_at is not None:
            elapsed = round(time.time() - self.started_at, 1)
        return {
            "running": running,
            "scenario": self.scenario,
            "elapsed_seconds": elapsed,
            "last_log": self.last_log_lines[-25:],
        }


runner = MissionRunner()


# ----------------------------------------------------------------------
# Bus SSE : un broker thread-safe, une file par client
# ----------------------------------------------------------------------
class EventBroker:
    """Distribue les messages JSON à tous les clients SSE connectés."""

    def __init__(self):
        self._clients: list[queue.Queue] = []
        self._lock = threading.Lock()

    def subscribe(self) -> queue.Queue:
        q: queue.Queue = queue.Queue(maxsize=200)
        with self._lock:
            self._clients.append(q)
        return q

    def unsubscribe(self, q: queue.Queue):
        with self._lock:
            try:
                self._clients.remove(q)
            except ValueError:
                pass

    def publish(self, payload: dict):
        # On sérialise une fois ici pour ne pas le refaire par client
        msg = json.dumps(payload, separators=(",", ":"))
        with self._lock:
            clients = list(self._clients)
        for q in clients:
            try:
                q.put_nowait(msg)
            except queue.Full:
                # client trop lent : on jette le plus vieux
                try:
                    q.get_nowait()
                    q.put_nowait(msg)
                except (queue.Empty, queue.Full):
                    pass


broker = EventBroker()


# ----------------------------------------------------------------------
# Thread rclpy : souscriptions /odom /plan /traversability_grid /scan
# ----------------------------------------------------------------------
class RosBridge:
    """Lance un thread rclpy qui republie les topics-clés dans le broker SSE."""

    def __init__(self):
        self._thread: threading.Thread | None = None
        self._running = False
        self._last_odom_pub = 0.0
        self._last_grid_pub = 0.0
        self._last_scan_pub = 0.0
        self.ready = False
        self.error: str | None = None

    def start(self):
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._running = True
        self._thread.start()

    def _run(self):
        try:
            import rclpy
            from rclpy.node import Node
            from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
            from nav_msgs.msg import Odometry, Path, OccupancyGrid
            from sensor_msgs.msg import LaserScan
        except Exception as exc:
            self.error = f"rclpy indisponible : {exc}"
            self._running = False
            return

        try:
            rclpy.init()
        except Exception:
            # Déjà init (réutilisation possible)
            pass

        node = rclpy.create_node("web_launcher_bridge")
        sensor_qos = QoSProfile(depth=10,
                                reliability=ReliabilityPolicy.BEST_EFFORT,
                                durability=DurabilityPolicy.VOLATILE)
        latched_qos = QoSProfile(depth=1,
                                 reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)

        node.create_subscription(Odometry, "/odom", self._on_odom, sensor_qos)
        node.create_subscription(Path, "/plan", self._on_plan, 10)
        node.create_subscription(OccupancyGrid, "/traversability_grid",
                                 self._on_grid, latched_qos)
        node.create_subscription(LaserScan, "/scan", self._on_scan, sensor_qos)

        self.ready = True
        try:
            while self._running:
                rclpy.spin_once(node, timeout_sec=0.1)
        except Exception as exc:
            self.error = f"erreur rclpy : {exc}\n{traceback.format_exc()}"
        finally:
            try:
                node.destroy_node()
                rclpy.shutdown()
            except Exception:
                pass

    # ---- callbacks ----------------------------------------------------
    def _on_odom(self, msg):
        now = time.time()
        if now - self._last_odom_pub < 0.2:  # 5 Hz max
            return
        self._last_odom_pub = now
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        # Yaw depuis quaternion
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        # /odom publie dans le frame 'odom'. Le canvas et le scenario JSON
        # utilisent le frame 'map' (= monde Gazebo). On applique la translation
        # map -> odom statique pour aligner robot/scan sur features + grid + plan.
        broker.publish({"t": "odom",
                        "x": round(p.x + MAP_TO_ODOM_X, 3),
                        "y": round(p.y + MAP_TO_ODOM_Y, 3),
                        "yaw": round(yaw, 4)})

    def _on_plan(self, msg):
        pts = [[round(ps.pose.position.x, 3), round(ps.pose.position.y, 3)]
               for ps in msg.poses]
        # Down-sample si très long
        if len(pts) > 200:
            step = max(1, len(pts) // 200)
            pts = pts[::step]
        broker.publish({"t": "plan", "pts": pts})

    def _on_grid(self, msg):
        now = time.time()
        if now - self._last_grid_pub < 1.0:  # 1 Hz max
            return
        self._last_grid_pub = now
        info = msg.info
        w, h = info.width, info.height
        if w == 0 or h == 0:
            return
        # Down-sample en ~80x80 max pour rester léger en SSE
        max_dim = 80
        sx = max(1, w // max_dim)
        sy = max(1, h // max_dim)
        new_w = w // sx
        new_h = h // sy
        data = msg.data
        flat: list[int] = []
        for j in range(new_h):
            row_start = j * sy * w
            for i in range(new_w):
                v = data[row_start + i * sx]
                # OccupancyGrid : -1 inconnu, sinon 0..100
                if v < 0:
                    v = -1
                flat.append(int(v))
        broker.publish({
            "t": "grid",
            "w": new_w, "h": new_h,
            "res": float(info.resolution) * sx,
            "ox": float(info.origin.position.x),
            "oy": float(info.origin.position.y),
            "data": flat,
        })

    def _on_scan(self, msg):
        now = time.time()
        if now - self._last_scan_pub < 0.2:
            return
        self._last_scan_pub = now
        ranges = list(msg.ranges)
        n = len(ranges)
        if n == 0:
            return
        target = 120
        step = max(1, n // target)
        pts = []
        amin = msg.angle_min
        ainc = msg.angle_increment
        rmax = msg.range_max
        for i in range(0, n, step):
            r = ranges[i]
            if not (math.isfinite(r) and 0.05 < r < rmax):
                continue
            a = amin + i * ainc
            pts.append([round(r * math.cos(a), 3),
                        round(r * math.sin(a), 3)])
        broker.publish({"t": "scan", "pts": pts})


ros_bridge = RosBridge()


# ----------------------------------------------------------------------
# Page HTML (servie sur GET /)
# ----------------------------------------------------------------------
def build_random_card(key: str, info: dict) -> str:
    icon = info.get('icon', 'dices')
    return f"""
    <button class="card card-random" data-scenario="{key}"
            style="--accent: {info['color']};">
      <div class="card-icon"><svg class="ic" data-ic="{icon}" width="18" height="18" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round"><use href="#ic-{icon}"/></svg></div>
      <div class="card-title">{info['label']}<span class="card-spinner" aria-hidden="true"><svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round"><path d="M21 12a9 9 0 1 1-6.219-8.56"/></svg></span></div>
      <div class="card-key">scenario={key}</div>
      <div class="card-desc">{info['desc']}</div>
      <div class="card-actions">
        <span class="regen-btn" data-regen="{key}" title="Régénérer avec un nouveau seed">
          <svg width="12" height="12" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round" style="vertical-align:-2px;margin-right:3px;"><use href="#ic-dices"/></svg>Régénérer
        </span>
        <span class="seed-label" id="seed-{key}">seed: —</span>
      </div>
    </button>"""


def build_scenario_card(key: str, info: dict) -> str:
    return f"""
    <button class="card" data-scenario="{key}"
            style="--accent: {info['color']};">
      <div class="card-title">{info['label']}<span class="card-spinner" aria-hidden="true"><svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round"><path d="M21 12a9 9 0 1 1-6.219-8.56"/></svg></span></div>
      <div class="card-key">scenario={key}</div>
      <div class="card-desc">{info['desc']}</div>
    </button>"""


def build_index_html() -> str:
    random_cards = "\n".join(build_random_card(k, v) for k, v in RANDOM_SCENARIOS.items())
    static_cards = "\n".join(build_scenario_card(k, v) for k, v in STATIC_SCENARIOS.items())
    return f"""<!doctype html>
<html lang="fr">
<head>
<meta charset="utf-8">
<title>Lanceur UGV — Simulation hors-route</title>
<style>
:root {{
  --bg: #0b0e14;
  --panel: #131822;
  --panel-2: #1a2030;
  --border: #2a3140;
  --text: #e6edf3;
  --muted: #8b949e;
  --muted-2: #6b7280;
  --accent: #f97316;
  --ok: #3fb950;
  --err: #f85149;
  --cyan: #56d4dd;
  --p-shortest: #ff5252;
  --p-safest:   #4caf50;
  --p-energy:   #2196f3;
  --p-obs:      #ffc107;
}}
* {{ box-sizing: border-box; }}
html, body {{ height: 100%; }}
body {{
  margin: 0; padding: 18px 22px; font-family: 'Inter', 'Segoe UI', system-ui, sans-serif;
  background: var(--bg); color: var(--text); min-height: 100vh;
  font-size: 14px; line-height: 1.45;
}}
header.app-head {{
  display: flex; align-items: flex-start; justify-content: space-between;
  gap: 16px; margin-bottom: 14px;
}}
header.app-head .brand {{
  display: flex; align-items: center; gap: 12px;
}}
header.app-head .robot-svg {{
  color: var(--accent); flex-shrink: 0;
  filter: drop-shadow(0 0 6px rgba(249,115,22,0.25));
}}
header.app-head h1 {{
  margin: 0; font-size: 22px; font-weight: 700; letter-spacing: -0.01em;
  line-height: 1.15;
}}
header.app-head .sub {{
  color: var(--muted); font-size: 12px; margin-top: 4px;
  display: flex; align-items: center; gap: 6px; flex-wrap: wrap;
}}
header.app-head .tech-badge {{
  background: var(--panel-2);
  padding: 2px 8px;
  border-radius: 4px;
  font: 10px 'JetBrains Mono', 'Consolas', monospace;
  color: var(--text);
  border: 1px solid var(--border);
  letter-spacing: 0.02em;
}}
header.app-head .head-right {{
  display: flex; flex-direction: column; align-items: flex-end; gap: 4px;
}}
header.app-head .version-badge {{
  background: var(--panel-2);
  border: 1px solid var(--border);
  color: var(--accent);
  padding: 3px 9px;
  border-radius: 5px;
  font: 10px 'JetBrains Mono', 'Consolas', monospace;
  letter-spacing: 0.02em;
}}

.layout {{
  display: grid; gap: 18px;
  grid-template-columns: minmax(0, 0.85fr) minmax(0, 1.4fr);
  align-items: start;
}}
@media (min-width: 1600px) {{
  .layout {{ grid-template-columns: minmax(0, 0.7fr) minmax(0, 1.6fr); }}
}}
@media (max-width: 1100px) {{
  .layout {{ grid-template-columns: 1fr; }}
}}

.section-title {{
  margin: 6px 0 8px 2px; font-size: 11px; color: var(--muted);
  text-transform: uppercase; letter-spacing: 0.10em; font-weight: 600;
}}

/* ---------- LEFT column ---------------------------------------------- */
.col-left, .col-right {{ display: flex; flex-direction: column; gap: 12px; min-width: 0; }}

.grid-scenarios {{
  display: grid; gap: 8px; grid-template-columns: repeat(2, minmax(0, 1fr));
}}
.card {{
  background: var(--panel);
  border: 1px solid var(--border);
  border-left: 3px solid var(--accent);
  border-radius: 8px;
  padding: 9px 11px;
  text-align: left;
  cursor: pointer;
  color: var(--text);
  transition: transform .12s ease, box-shadow .12s ease, border-color .12s ease, background .12s;
  font: inherit;
  position: relative;
  min-height: 64px;
}}
.card:hover:not(:disabled) {{
  transform: translateY(-1px);
  background: var(--panel-2);
  border-color: var(--accent);
}}
.card:disabled {{ opacity: .35; cursor: not-allowed; transform: none; }}
.card.launching:disabled {{ opacity: 1; }}
.card-title  {{ font-weight: 600; font-size: 13px; margin-bottom: 2px; line-height: 1.2; }}
.card-key    {{ color: var(--muted-2); font-size: 10px; font-family: 'JetBrains Mono', monospace; margin-bottom: 4px; }}
.card-desc   {{ color: var(--muted); font-size: 11px; line-height: 1.3; }}
.card-random {{ background: linear-gradient(180deg, var(--panel-2) 0%, var(--panel) 100%); }}
.card-icon {{
  position: absolute; top: 7px; right: 9px; opacity: .75;
  color: var(--accent); pointer-events: none;
  display: flex; align-items: center; justify-content: center;
}}
.card-icon svg {{ display: block; }}
.card-title {{ display: flex; align-items: center; gap: 6px; }}
.card-spinner {{
  display: none; color: var(--accent); align-items: center;
  animation: ugv-spin .9s linear infinite;
  transform-origin: 50% 50%;
}}
.card.launching {{
  animation: ugv-pulse 1.6s ease-out infinite;
  border-color: var(--accent);
}}
.card.launching .card-spinner {{ display: inline-flex; }}
@keyframes ugv-spin {{ to {{ transform: rotate(360deg); }} }}
@keyframes ugv-pulse {{
  0%, 100% {{ box-shadow: 0 0 0 0 rgba(249,115,22,0.7); }}
  50%      {{ box-shadow: 0 0 0 6px rgba(249,115,22,0); }}
}}
.card-actions {{
  margin-top: 6px; display: flex; align-items: center;
  justify-content: space-between; gap: 6px;
}}
.regen-btn {{
  display: inline-block; padding: 2px 7px;
  background: rgba(255,255,255,0.05); border: 1px solid var(--border);
  border-radius: 5px; font-size: 10px; cursor: pointer;
  color: var(--text); transition: background .12s ease;
}}
.regen-btn:hover {{ background: rgba(249,115,22,0.18); border-color: var(--accent); }}
.seed-label {{ color: var(--muted-2); font-size: 10px; font-family: 'JetBrains Mono', monospace; }}

.controls, .statusbar, .panel {{
  background: var(--panel); border: 1px solid var(--border);
  border-radius: 10px; padding: 10px 14px;
}}
.row {{ display: flex; align-items: center; gap: 12px; flex-wrap: wrap; font-size: 13px; }}
.row > label {{ color: var(--muted); font-size: 12px; }}
input[type=number] {{
  background: var(--bg); color: var(--text);
  border: 1px solid var(--border); border-radius: 6px;
  padding: 5px 8px; width: 90px; font: inherit; font-size: 13px;
}}
button.stop {{
  background: var(--err); color: white; border: 0; border-radius: 7px;
  padding: 7px 16px; font-weight: 600; cursor: pointer; font: inherit; font-size: 13px;
}}
button.stop:hover:not(:disabled) {{ filter: brightness(1.1); }}
button.stop:disabled {{ opacity: .35; cursor: not-allowed; }}

.statusbar {{
  display: flex; align-items: center; gap: 10px; flex-wrap: wrap;
}}
.dot {{ width: 9px; height: 9px; border-radius: 50%; background: var(--muted); }}
.dot.on  {{ background: var(--ok); box-shadow: 0 0 8px var(--ok); }}
.dot.off {{ background: var(--muted-2); }}
.dot.stream-on {{ background: var(--cyan); box-shadow: 0 0 8px var(--cyan); }}

.log-wrap {{ display: flex; flex-direction: column; gap: 6px; }}
.log-head {{
  display: flex; align-items: center; gap: 8px;
  font-size: 11px; color: var(--muted); cursor: pointer;
  user-select: none;
}}
.log-head .chev {{ font-size: 10px; transition: transform .15s; display: inline-block; width: 10px; }}
.log-head.collapsed .chev {{ transform: rotate(-90deg); }}
.log-head .err-badge {{
  display: none; width: 7px; height: 7px; border-radius: 50%;
  background: var(--err); box-shadow: 0 0 6px var(--err);
}}
.log-head.has-err .err-badge {{ display: inline-block; }}
.log-head.has-err.pulse-once .err-badge {{ animation: ugv-err-pulse 1.1s ease-out 1; }}
@keyframes ugv-err-pulse {{
  0%   {{ transform: scale(1); box-shadow: 0 0 0 0 rgba(248,81,73,0.7); }}
  50%  {{ transform: scale(1.35); box-shadow: 0 0 0 6px rgba(248,81,73,0); }}
  100% {{ transform: scale(1); box-shadow: 0 0 6px var(--err); }}
}}
.log-clear {{
  background: transparent; color: var(--muted); border: 1px solid var(--border);
  border-radius: 5px; padding: 2px 8px; font: inherit; font-size: 10px;
  cursor: pointer; transition: background .12s, color .12s;
}}
.log-clear:hover {{ background: rgba(248,81,73,0.12); color: var(--err); border-color: var(--err); }}
.log {{
  background: #07090e; border: 1px solid var(--border); border-radius: 8px;
  padding: 9px 12px; font-family: 'JetBrains Mono', 'Consolas', monospace;
  font-size: 11px; line-height: 1.5; max-height: 180px; overflow-y: auto;
  color: var(--muted); white-space: pre-wrap; word-break: break-all;
}}
.log.hidden {{ display: none; }}

/* ---------- RIGHT column (canvas hero) ------------------------------- */
.viz-wrap {{
  background: var(--panel); border: 1px solid var(--border);
  border-radius: 10px; padding: 12px;
}}
.viz-head {{
  display: flex; align-items: center; justify-content: space-between;
  gap: 10px; margin-bottom: 8px; font-size: 12px;
}}
.viz-head .title {{ font-weight: 600; font-size: 13px; }}
.viz-stats {{
  color: var(--muted); font-size: 11px;
  font-family: 'JetBrains Mono', monospace;
}}
.canvas-box {{
  position: relative;
  background: radial-gradient(circle at 50% 50%, #0a1220 0%, #03050a 75%);
  border-radius: 8px; padding: 6px;
  border: 1px solid var(--border);
}}
canvas#viz {{
  display: block; background: transparent;
  width: 100%; height: auto; aspect-ratio: 1 / 1;
  border-radius: 5px;
}}

/* Legend des chemins candidats */
.paths-legend {{
  margin-top: 10px;
  display: grid; gap: 6px; grid-template-columns: repeat(2, minmax(0,1fr));
}}
.path-item {{
  display: grid; grid-template-columns: 14px 1fr auto;
  align-items: center; gap: 8px;
  padding: 6px 9px;
  background: var(--panel-2);
  border: 1px solid var(--border);
  border-radius: 6px;
  font-size: 11px;
  transition: opacity .15s, border-color .15s;
}}
.path-item.dim {{ opacity: .55; }}
.path-item.selected {{ border-color: var(--p-safest); box-shadow: 0 0 0 1px var(--p-safest) inset; }}
.path-item .sw {{ width: 12px; height: 3px; border-radius: 2px; }}
.path-item .lbl {{ color: var(--text); font-weight: 500; }}
.path-item .meta {{
  color: var(--muted); font-family: 'JetBrains Mono', monospace; font-size: 10px;
}}

/* Metric panel below canvas */
.metrics {{
  margin-top: 10px;
  display: grid; gap: 8px; grid-template-columns: repeat(3, 1fr);
}}
.metric {{
  background: var(--panel-2); border: 1px solid var(--border);
  border-radius: 7px; padding: 8px 11px;
}}
.metric .k {{ color: var(--muted); font-size: 10px; text-transform: uppercase;
              letter-spacing: 0.06em; font-weight: 600; }}
.metric .v {{
  font-size: 18px; font-weight: 700; margin-top: 2px;
  font-family: 'JetBrains Mono', monospace; color: var(--text);
}}
.metric .u {{ font-size: 10px; color: var(--muted); font-weight: 400; margin-left: 3px; }}
.risk-gauge {{
  margin-top: 5px; width: 100%; height: 4px; border-radius: 2px;
  background: rgba(255,255,255,0.05); overflow: hidden;
}}
.risk-gauge .fill {{
  height: 100%; width: 0%;
  background: linear-gradient(90deg, #3fb950 0%, #f9d71c 50%, #f85149 100%);
  border-radius: 2px; transition: width .25s ease;
}}

/* Features legend (smaller) */
.features-legend {{
  margin-top: 10px;
  display: flex; gap: 9px; flex-wrap: wrap;
  font-size: 10px; color: var(--muted);
}}
.features-legend .lg {{ display: inline-flex; align-items: center; gap: 4px; }}
.features-legend .sw {{ width: 9px; height: 9px; border-radius: 2px; display: inline-block; }}

footer {{ color: var(--muted-2); font-size: 11px; margin-top: 14px; text-align: center; }}
</style>
</head>
<body>
  <!-- SVG icon library (referenced via <use href="#ic-..."/>) -->
  <svg width="0" height="0" style="position:absolute" aria-hidden="true">
    <defs>
      <symbol id="ic-tree-pine" viewBox="0 0 24 24">
        <path d="M17 14 L12 4 L7 14 L9 14 L5 20 L11 20 L11 22 L13 22 L13 20 L19 20 L15 14 Z"/>
      </symbol>
      <symbol id="ic-droplets" viewBox="0 0 24 24">
        <path d="M7 16.5 a 4 4 0 1 1 8 0 c 0 2.5 -2 4.5 -4 6 c -2 -1.5 -4 -3.5 -4 -6 z"/>
        <path d="M12.5 4.5 c 1.5 1.5 3 3 3 4.5 a 3 3 0 0 1 -6 0 c 0 -1.5 1.5 -3 3 -4.5 z"/>
      </symbol>
      <symbol id="ic-mountain" viewBox="0 0 24 24">
        <path d="M3 20 L9 9 L13 15 L16 11 L21 20 Z"/>
        <circle cx="9" cy="6.5" r="1.2"/>
      </symbol>
      <symbol id="ic-circle-dot" viewBox="0 0 24 24">
        <circle cx="12" cy="12" r="9"/>
        <circle cx="12" cy="12" r="2.5" fill="currentColor" stroke="none"/>
      </symbol>
      <symbol id="ic-dices" viewBox="0 0 24 24">
        <rect x="3" y="9" width="11" height="11" rx="2"/>
        <rect x="10" y="3" width="11" height="11" rx="2"/>
        <circle cx="7" cy="13" r="0.9" fill="currentColor" stroke="none"/>
        <circle cx="10" cy="17" r="0.9" fill="currentColor" stroke="none"/>
        <circle cx="15" cy="7" r="0.9" fill="currentColor" stroke="none"/>
        <circle cx="18" cy="11" r="0.9" fill="currentColor" stroke="none"/>
      </symbol>
    </defs>
  </svg>

  <header class="app-head">
    <div class="brand">
      <svg class="robot-svg" viewBox="0 0 24 24" width="32" height="32" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true">
        <rect x="4" y="8" width="16" height="10" rx="2"/>
        <circle cx="9" cy="13" r="1.2" fill="currentColor"/>
        <circle cx="15" cy="13" r="1.2" fill="currentColor"/>
        <path d="M12 4 V 8 M9 18 V 21 M15 18 V 21"/>
      </svg>
      <div>
        <h1>UGV Autonome Hors-Route</h1>
        <div class="sub">
          <span>Lanceur de Scénarios · A=(-8,-8) → B=(8,8)</span>
          <span class="tech-badge">ROS 2 Jazzy</span>
          <span class="tech-badge">Gazebo Harmonic</span>
          <span class="tech-badge">Nav2</span>
        </div>
      </div>
    </div>
    <div class="head-right">
      <span class="version-badge">v0.3 · build local</span>
      <span class="sub" style="margin-top:0">Port {PORT}</span>
    </div>
  </header>

  <div class="layout">
    <!-- ============ LEFT ================================================ -->
    <div class="col-left">
      <div class="section-title">Scénarios aléatoires</div>
      <div class="grid-scenarios" id="grid-random">
        {random_cards}
      </div>

      <div class="section-title">Scénarios fixes</div>
      <div class="grid-scenarios" id="grid-static">
        {static_cards}
      </div>

      <div class="controls">
        <div class="row">
          <label for="payload">Charge utile</label>
          <input id="payload" type="number" value="200" min="0" max="1500" step="50">
          <span style="color:var(--muted);font-size:11px;">kg</span>
          <span style="color:var(--muted-2);font-size:11px;margin-left:auto;">
            (coût logiciel — masse physique fixée à 200 kg)
          </span>
        </div>
      </div>

      <div class="statusbar">
        <span class="dot" id="dot"></span>
        <span id="state" style="font-size:13px;">Aucune mission en cours.</span>
        <span style="flex:1;"></span>
        <span class="dot off" id="stream-dot" title="Flux SSE"></span>
        <span style="color:var(--muted);font-size:11px;">stream</span>
        <button class="stop" id="stop" disabled>■ Arrêter</button>
      </div>

      <div class="log-wrap">
        <div class="log-head collapsed" id="log-toggle">
          <span class="chev">▾</span>
          <span>Journal</span>
          <span id="log-count" style="color:var(--muted-2);font-size:10px;">(0)</span>
          <span class="err-badge" id="log-err-badge" title="Erreur dans le journal"></span>
          <span style="flex:1;"></span>
          <button class="log-clear" id="log-clear" type="button" title="Effacer le journal">Effacer</button>
        </div>
        <div class="log hidden" id="log">En attente…</div>
      </div>
    </div>

    <!-- ============ RIGHT =============================================== -->
    <div class="col-right">
      <div class="viz-wrap">
        <div class="viz-head">
          <span class="title">Visualisation temps réel</span>
          <span class="viz-stats" id="viz-stats">en attente du flux…</span>
        </div>
        <div class="canvas-box">
          <canvas id="viz" width="900" height="900"></canvas>
        </div>

        <div class="section-title" style="margin-top:14px;">Chemins candidats</div>
        <div class="paths-legend" id="paths-legend">
          <div class="path-item dim" data-path="shortest">
            <span class="sw" style="background:var(--p-shortest)"></span>
            <span class="lbl">Plus court</span>
            <span class="meta" data-meta="shortest">—</span>
          </div>
          <div class="path-item selected" data-path="safest">
            <span class="sw" style="background:var(--p-safest)"></span>
            <span class="lbl">Plus sûr (choisi)</span>
            <span class="meta" data-meta="safest">—</span>
          </div>
          <div class="path-item dim" data-path="energy">
            <span class="sw" style="background:var(--p-energy)"></span>
            <span class="lbl">Économie d'énergie</span>
            <span class="meta" data-meta="energy">—</span>
          </div>
          <div class="path-item dim" data-path="obstacles">
            <span class="sw" style="background:var(--p-obs)"></span>
            <span class="lbl">Évite obstacles</span>
            <span class="meta" data-meta="obstacles">—</span>
          </div>
        </div>

        <div class="metrics">
          <div class="metric">
            <div class="k">Distance restante</div>
            <div class="v"><span id="m-dist">—</span><span class="u">m</span></div>
          </div>
          <div class="metric">
            <div class="k">Risque max</div>
            <div class="v"><span id="m-risk">—</span><span class="u">/100</span></div>
            <div class="risk-gauge"><div class="fill" id="risk-fill"></div></div>
          </div>
          <div class="metric">
            <div class="k">Énergie estimée</div>
            <div class="v"><span id="m-nrj">—</span><span class="u">u</span></div>
          </div>
        </div>

        <div class="features-legend">
          <span class="lg"><span class="sw" style="background:#f97316;border-radius:50%"></span>Robot</span>
          <span class="lg"><span class="sw" style="background:#56d4dd"></span>LiDAR</span>
          <span class="lg"><span class="sw" style="background:#3fb950;border-radius:50%"></span>A</span>
          <span class="lg"><span class="sw" style="background:#f85149;border-radius:50%"></span>B</span>
          <span class="lg"><span class="sw" style="background:#c62828"></span>Arbre</span>
          <span class="lg"><span class="sw" style="background:#424242"></span>Roche</span>
          <span class="lg"><span class="sw" style="background:#1976d2"></span>Eau</span>
          <span class="lg"><span class="sw" style="background:#1b5e20"></span>Montagne</span>
          <span class="lg"><span class="sw" style="background:#000"></span>Trou</span>
          <span class="lg"><span class="sw" style="background:#6d4c41"></span>Boue</span>
        </div>
      </div>
    </div>
  </div>

  <footer>
    Serveur Python http.server · Port {PORT} · Ouvre Gazebo + RViz + xterm sur l'écran WSL.
  </footer>

<script>
// ---------- state -----------------------------------------------------
const dot        = document.getElementById('dot');
const streamDot  = document.getElementById('stream-dot');
const state      = document.getElementById('state');
const stopBtn    = document.getElementById('stop');
const logBox     = document.getElementById('log');
const logToggle  = document.getElementById('log-toggle');
const cards      = document.querySelectorAll('.card');
const payloadInput = document.getElementById('payload');
const vizStats   = document.getElementById('viz-stats');
const canvas     = document.getElementById('viz');
const ctx        = canvas.getContext('2d');
const mDist      = document.getElementById('m-dist');
const mRisk      = document.getElementById('m-risk');
const mNrj       = document.getElementById('m-nrj');

// World rectangle drawn by the canvas: (-10,-10) .. (10,10)
const WORLD_MIN = -10, WORLD_MAX = 10;
const WORLD_SPAN = WORLD_MAX - WORLD_MIN;

// Dernier état reçu via SSE
const liveState = {{
  odom: null,        // {{x, y, yaw}}
  plan: [],          // [[x,y], ...]
  grid: null,        // {{w,h,res,ox,oy,data}}
  scan: [],          // [[x,y], ...] dans le repère robot
  scenario: null,    // JSON courant
  alternatives: null,// {{paths:[...], grid:{{...}}}}
  lastEvent: 0,
}};

const featureColors = {{
  tree:     '#c62828',
  rock:     '#424242',
  water:    '#1976d2',
  mountain: '#1b5e20',
  hole:     '#000000',
  mud:      '#6d4c41',
}};

const pathColors = {{
  shortest:  '#ff5252',
  safest:    '#4caf50',
  energy:    '#2196f3',
  obstacles: '#ffc107',
}};

// ---------- coordinate helpers ---------------------------------------
function worldToCanvas(wx, wy) {{
  const px = ((wx - WORLD_MIN) / WORLD_SPAN) * canvas.width;
  // canvas Y est inversé : world +y vers le haut
  const py = (1 - (wy - WORLD_MIN) / WORLD_SPAN) * canvas.height;
  return [px, py];
}}

function gridCellColor(v) {{
  // -1 = inconnu (gris foncé), 0 = libre (vert), 100 = létal (noir)
  if (v < 0) return 'rgba(40,45,55,0.55)';
  if (v >= 95) return 'rgba(0,0,0,0.85)';
  // Interpolation green -> yellow -> red
  const t = Math.min(1, Math.max(0, v / 95));
  let r, g;
  if (t < 0.5) {{
    const k = t / 0.5;
    r = Math.round(40 + (220 - 40) * k);
    g = Math.round(180 + (210 - 180) * k);
  }} else {{
    const k = (t - 0.5) / 0.5;
    r = Math.round(220 + (200 - 220) * k);
    g = Math.round(210 + (40 - 210) * k);
  }}
  const a = 0.45 + 0.4 * t;
  return `rgba(${{r}},${{g}},60,${{a}})`;
}}

// ---------- drawing ---------------------------------------------------
function drawGrid() {{
  // Fond : gradient radial nuit (rendu côté CSS sur .canvas-box ; on garde
  // un voile sombre ici pour les écrans qui n'aiment pas le mix-blend)
  const grad = ctx.createRadialGradient(
    canvas.width/2, canvas.height/2, 0,
    canvas.width/2, canvas.height/2, canvas.width * 0.75
  );
  grad.addColorStop(0, '#0a1220');
  grad.addColorStop(1, '#03050a');
  ctx.fillStyle = grad;
  ctx.fillRect(0, 0, canvas.width, canvas.height);

  // Grille fine cyan très atténuée
  ctx.strokeStyle = 'rgba(86,212,221,0.08)';
  ctx.lineWidth = 1;
  for (let v = WORLD_MIN; v <= WORLD_MAX; v += 2) {{
    const [, py] = worldToCanvas(0, v);
    ctx.beginPath(); ctx.moveTo(0, py); ctx.lineTo(canvas.width, py); ctx.stroke();
    const [px] = worldToCanvas(v, 0);
    ctx.beginPath(); ctx.moveTo(px, 0); ctx.lineTo(px, canvas.height); ctx.stroke();
  }}

  // Axes 0
  ctx.strokeStyle = 'rgba(255,255,255,0.12)';
  ctx.lineWidth = 1.2;
  const [zx, zy] = worldToCanvas(0, 0);
  ctx.beginPath(); ctx.moveTo(0, zy); ctx.lineTo(canvas.width, zy); ctx.stroke();
  ctx.beginPath(); ctx.moveTo(zx, 0); ctx.lineTo(zx, canvas.height); ctx.stroke();

  // Labels des axes (X en bas, Y à gauche)
  ctx.fillStyle = 'rgba(139,148,158,0.5)';
  ctx.font = '10px "JetBrains Mono", monospace';
  ctx.textBaseline = 'alphabetic';
  for (const v of [-10, -5, 0, 5, 10]) {{
    const label = v > 0 ? '+' + v : '' + v;
    const [px] = worldToCanvas(v, 0);
    ctx.textAlign = 'center';
    ctx.fillText(label, px, canvas.height - 4);
    const [, py] = worldToCanvas(0, v);
    ctx.textAlign = 'left';
    ctx.fillText(label, 4, py - 2);
  }}
}}

function drawCostGrid() {{
  const g = liveState.grid;
  if (!g) return;
  const cellW = (g.res / WORLD_SPAN) * canvas.width;
  const cellH = (g.res / WORLD_SPAN) * canvas.height;
  // Anti-gap : on ajoute 1 px à chaque cellule (overdraw léger)
  const w = Math.max(1, Math.ceil(cellW) + 1);
  const h = Math.max(1, Math.ceil(cellH) + 1);
  for (let j = 0; j < g.h; j++) {{
    for (let i = 0; i < g.w; i++) {{
      const v = g.data[j * g.w + i];
      if (v === 0) continue; // libre = transparent
      const wx = g.ox + i * g.res;
      const wy = g.oy + j * g.res;
      const [px, py] = worldToCanvas(wx, wy + g.res);
      ctx.fillStyle = gridCellColor(v);
      ctx.fillRect(Math.floor(px), Math.floor(py), w, h);
    }}
  }}
}}

function drawFeatures() {{
  const s = liveState.scenario;
  if (!s || !s.features) return;
  ctx.lineWidth = 1.5;
  for (const f of s.features) {{
    const [cx, cy] = worldToCanvas(f.x, f.y);
    const rx = (f.radius / WORLD_SPAN) * canvas.width;
    ctx.fillStyle = featureColors[f.type] || '#888';
    ctx.strokeStyle = 'rgba(255,255,255,0.35)';
    ctx.beginPath();
    ctx.arc(cx, cy, Math.max(3, rx), 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();
  }}
}}

function drawStartGoal() {{
  const s = liveState.scenario;
  const start = (s && s.start) ? s.start : [-8, -8];
  const goal  = (s && s.goal)  ? s.goal  : [ 8,  8];
  for (const [pt, color, label] of [[start, '#3fb950', 'A'], [goal, '#f85149', 'B']]) {{
    const [px, py] = worldToCanvas(pt[0], pt[1]);
    ctx.fillStyle = color;
    ctx.strokeStyle = 'white';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(px, py, 10, 0, Math.PI * 2);
    ctx.fill(); ctx.stroke();
    ctx.fillStyle = 'white';
    ctx.font = 'bold 12px system-ui';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(label, px, py);
  }}
}}

function drawAlternatives() {{
  const a = liveState.alternatives;
  if (!a || !a.paths) return;
  ctx.lineCap = 'round';
  ctx.lineJoin = 'round';
  for (const p of a.paths) {{
    if (!p.points || p.points.length < 2) continue;
    if (p.name === 'safest') continue;   // tracé en bold par-dessus par drawPlan
    const color = pathColors[p.name] || '#aaa';
    ctx.globalAlpha = 0.60;
    ctx.strokeStyle = color;
    ctx.lineWidth = 1.8;
    ctx.setLineDash([6, 4]);
    ctx.beginPath();
    for (let i = 0; i < p.points.length; i++) {{
      const [px, py] = worldToCanvas(p.points[i][0], p.points[i][1]);
      if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
    }}
    ctx.stroke();
  }}
  ctx.setLineDash([]);
  ctx.globalAlpha = 1.0;
}}

function drawSafestAlternative() {{
  // Trace le chemin "safest" A* avec un trait moyen, en sous-couche, au cas
  // où le plan Nav2 n'est pas encore arrivé.
  const a = liveState.alternatives;
  if (!a || !a.paths) return;
  const safest = a.paths.find(p => p.name === 'safest');
  if (!safest || !safest.points || safest.points.length < 2) return;
  ctx.strokeStyle = 'rgba(76,175,80,0.45)';
  ctx.lineWidth = 2.5;
  ctx.beginPath();
  for (let i = 0; i < safest.points.length; i++) {{
    const [px, py] = worldToCanvas(safest.points[i][0], safest.points[i][1]);
    if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
  }}
  ctx.stroke();
}}

function drawPlan() {{
  const pts = liveState.plan;
  if (!pts || pts.length < 2) return;

  // Trouve le waypoint le plus proche du robot pour scinder
  // segment parcouru (atténué) / segment restant (vif + animé).
  let splitIdx = 0;
  const odom = liveState.odom;
  if (odom) {{
    let best = Infinity;
    for (let i = 0; i < pts.length; i++) {{
      const dx = pts[i][0] - odom.x, dy = pts[i][1] - odom.y;
      const d = dx*dx + dy*dy;
      if (d < best) {{ best = d; splitIdx = i; }}
    }}
  }}

  // Halo blanc fin pour faire ressortir le trait sur le fond (full path)
  ctx.setLineDash([]);
  ctx.strokeStyle = 'rgba(255,255,255,0.25)';
  ctx.lineWidth = 5;
  ctx.beginPath();
  for (let i = 0; i < pts.length; i++) {{
    const [px, py] = worldToCanvas(pts[i][0], pts[i][1]);
    if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
  }}
  ctx.stroke();

  // Segment parcouru : vert atténué (sans dash)
  if (splitIdx > 0) {{
    ctx.strokeStyle = 'rgba(76,175,80,0.25)';
    ctx.lineWidth = 3.2;
    ctx.beginPath();
    for (let i = 0; i <= splitIdx; i++) {{
      const [px, py] = worldToCanvas(pts[i][0], pts[i][1]);
      if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
    }}
    ctx.stroke();
  }}

  // Segment restant : vert vif + animation de tirets en flux vers le but
  ctx.strokeStyle = 'rgba(76,175,80,1.0)';
  ctx.lineWidth = 3.2;
  ctx.setLineDash([10, 6]);
  ctx.lineDashOffset = -(performance.now() * 0.04 % 16);
  ctx.beginPath();
  const startI = Math.max(0, splitIdx);
  for (let i = startI; i < pts.length; i++) {{
    const [px, py] = worldToCanvas(pts[i][0], pts[i][1]);
    if (i === startI) ctx.moveTo(px, py); else ctx.lineTo(px, py);
  }}
  ctx.stroke();
  ctx.setLineDash([]);
  ctx.lineDashOffset = 0;
}}

function drawScan() {{
  const o = liveState.odom;
  const pts = liveState.scan;
  if (!o || !pts || pts.length === 0) return;
  const cos = Math.cos(o.yaw), sin = Math.sin(o.yaw);
  ctx.fillStyle = 'rgba(86,212,221,0.85)';
  for (const [lx, ly] of pts) {{
    const wx = o.x + lx * cos - ly * sin;
    const wy = o.y + lx * sin + ly * cos;
    const [px, py] = worldToCanvas(wx, wy);
    ctx.beginPath();
    ctx.arc(px, py, 1.6, 0, Math.PI * 2);
    ctx.fill();
  }}
}}

function drawRobot() {{
  const o = liveState.odom;
  if (!o) return;
  const [px, py] = worldToCanvas(o.x, o.y);
  // cercle orange
  ctx.fillStyle = '#f97316';
  ctx.strokeStyle = 'white';
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.arc(px, py, 9, 0, Math.PI * 2);
  ctx.fill(); ctx.stroke();
  // triangle de cap
  const r = 18;
  const a = -o.yaw; // canvas Y inversé : on inverse le sens
  const tipX = px + r * Math.cos(a);
  const tipY = py + r * Math.sin(a);
  const leftX = px + 6 * Math.cos(a + Math.PI * 0.85);
  const leftY = py + 6 * Math.sin(a + Math.PI * 0.85);
  const rightX = px + 6 * Math.cos(a - Math.PI * 0.85);
  const rightY = py + 6 * Math.sin(a - Math.PI * 0.85);
  ctx.fillStyle = '#f97316';
  ctx.beginPath();
  ctx.moveTo(tipX, tipY);
  ctx.lineTo(leftX, leftY);
  ctx.lineTo(rightX, rightY);
  ctx.closePath();
  ctx.fill(); ctx.stroke();
}}

function render() {{
  drawGrid();
  drawCostGrid();
  drawFeatures();
  // back to front: alternatives (thin, dashed, semi-transparent),
  // puis safest A* en sous-couche, puis le plan Nav2 (bold, opaque)
  drawAlternatives();
  drawSafestAlternative();
  drawPlan();
  drawScan();
  drawStartGoal();
  drawRobot();
  requestAnimationFrame(render);
}}
requestAnimationFrame(render);

// ---------- legend + metrics -----------------------------------------
function fmtCost(c) {{
  if (c === undefined || c === null) return '—';
  if (!isFinite(c)) return '∞';
  return c.toFixed(0);
}}
function fmtLen(L) {{
  if (L === undefined || L === null) return '—';
  return L.toFixed(1) + ' m';
}}

function updatePathsLegend() {{
  const a = liveState.alternatives;
  if (!a || !a.paths) return;
  for (const p of a.paths) {{
    const meta = document.querySelector(`[data-meta="${{p.name}}"]`);
    if (meta) {{
      meta.textContent = `${{fmtLen(p.length_m)}} · c=${{fmtCost(p.total_cost)}}`;
    }}
  }}
}}

function updateMetrics() {{
  const a = liveState.alternatives;
  const safest = a && a.paths ? a.paths.find(p => p.name === 'safest') : null;
  const energy = a && a.paths ? a.paths.find(p => p.name === 'energy') : null;
  const planPts = liveState.plan;
  const odom = liveState.odom;

  // Distance restante : on prend le plan Nav2 si disponible, sinon le safest
  // candidate, et on coupe à partir du point le plus proche du robot.
  let pts = (planPts && planPts.length > 1) ? planPts
            : (safest && safest.points && safest.points.length > 1 ? safest.points : null);
  let dist = null;
  if (pts && pts.length > 1) {{
    let startIdx = 0;
    if (odom) {{
      let best = Infinity;
      for (let i = 0; i < pts.length; i++) {{
        const dx = pts[i][0] - odom.x, dy = pts[i][1] - odom.y;
        const d = dx*dx + dy*dy;
        if (d < best) {{ best = d; startIdx = i; }}
      }}
    }}
    dist = 0;
    for (let i = Math.max(1, startIdx); i < pts.length; i++) {{
      const dx = pts[i][0] - pts[i-1][0], dy = pts[i][1] - pts[i-1][1];
      dist += Math.hypot(dx, dy);
    }}
  }}
  mDist.textContent = (dist === null) ? '—' : dist.toFixed(1);

  // Risque max : valeur max trouvée dans la cost grid SSE
  let riskVal = null;
  if (liveState.grid && liveState.grid.data) {{
    let mx = 0;
    for (const v of liveState.grid.data) if (v > mx) mx = v;
    riskVal = mx;
    mRisk.textContent = mx.toFixed(0);
  }} else if (safest && isFinite(safest.total_cost)) {{
    mRisk.textContent = '—';
  }} else {{
    mRisk.textContent = '—';
  }}
  // Jauge sous le métrique : 0..100 -> width 0..100%
  const riskFill = document.getElementById('risk-fill');
  if (riskFill) {{
    const pct = (riskVal === null) ? 0 : Math.max(0, Math.min(100, riskVal));
    riskFill.style.width = pct + '%';
  }}

  // Énergie estimée : on prend le total_cost du profil "energy" comme proxy
  if (energy && isFinite(energy.total_cost)) {{
    mNrj.textContent = energy.total_cost.toFixed(0);
  }} else if (safest && isFinite(safest.total_cost)) {{
    mNrj.textContent = safest.total_cost.toFixed(0);
  }} else {{
    mNrj.textContent = '—';
  }}
}}

// ---------- SSE -------------------------------------------------------
let evt = null;
function connectStream() {{
  if (evt) try {{ evt.close(); }} catch (_) {{}}
  evt = new EventSource('/stream');
  evt.onopen = () => {{ streamDot.className = 'dot stream-on'; }};
  evt.onerror = () => {{
    streamDot.className = 'dot off';
    setTimeout(connectStream, 2000);
  }};
  evt.onmessage = (ev) => {{
    let msg;
    try {{ msg = JSON.parse(ev.data); }} catch (e) {{ return; }}
    liveState.lastEvent = Date.now();
    if (msg.t === 'odom') {{
      liveState.odom = msg;
      vizStats.textContent =
        `robot=(${{msg.x.toFixed(2)}}, ${{msg.y.toFixed(2)}}) ` +
        `yaw=${{(msg.yaw*180/Math.PI).toFixed(0)}}°  · ` +
        `plan=${{liveState.plan.length}}p · ` +
        `grid=${{liveState.grid ? liveState.grid.w+'x'+liveState.grid.h : '—'}} · ` +
        `scan=${{liveState.scan.length}}p`;
      updateMetrics();
    }} else if (msg.t === 'plan') {{
      liveState.plan = msg.pts || [];
      updateMetrics();
    }} else if (msg.t === 'grid') {{
      liveState.grid = msg;
      updateMetrics();
    }} else if (msg.t === 'scan') {{
      liveState.scan = msg.pts || [];
    }} else if (msg.t === 'alternatives') {{
      liveState.alternatives = {{ paths: msg.paths, grid: msg.grid }};
      updatePathsLegend();
      updateMetrics();
    }}
  }};
}}
connectStream();

// ---------- actions ---------------------------------------------------
async function refreshScenario() {{
  try {{
    const r = await fetch('/scenario');
    if (r.ok) {{
      const j = await r.json();
      liveState.scenario = j;
      if (j && j.scenario_type && j.seed !== undefined) {{
        const seedEl = document.getElementById('seed-' + j.scenario_type);
        if (seedEl) seedEl.textContent = 'seed: ' + j.seed;
      }}
    }}
  }} catch (e) {{}}
  await refreshAlternatives();
}}

async function refreshAlternatives() {{
  try {{
    const r = await fetch('/alternatives');
    if (!r.ok) return;
    const j = await r.json();
    if (j && j.paths) {{
      liveState.alternatives = {{ paths: j.paths, grid: j.grid }};
      updatePathsLegend();
      updateMetrics();
    }}
  }} catch (e) {{}}
}}

async function generateScenario(type, seed) {{
  state.textContent = 'Génération de ' + type + ' (seed=' + seed + ') …';
  const r = await fetch('/generate-scenario', {{
    method: 'POST',
    headers: {{'Content-Type': 'application/json'}},
    body: JSON.stringify({{type, seed}}),
  }});
  const j = await r.json();
  if (!r.ok) {{
    state.textContent = 'Erreur génération : ' + (j.message || r.statusText);
    return null;
  }}
  liveState.scenario = j.scenario || null;
  if (j.scenario && j.scenario.scenario_type) {{
    const seedEl = document.getElementById('seed-' + j.scenario.scenario_type);
    if (seedEl) seedEl.textContent = 'seed: ' + j.scenario.seed;
  }}
  // Alternatives sont incluses dans la réponse
  const alts = (j.scenario && j.scenario.alternatives) || j.alternatives;
  if (alts) {{
    liveState.alternatives = alts;
    updatePathsLegend();
    updateMetrics();
  }}
  state.textContent = 'Scénario ' + type + ' prêt (seed=' + j.scenario.seed + ')';
  return j;
}}

function setLaunchingCard(key) {{
  cards.forEach(c => {{
    if (c.dataset.scenario === key) c.classList.add('launching');
    else c.classList.remove('launching');
  }});
}}
function clearLaunchingCards() {{
  cards.forEach(c => c.classList.remove('launching'));
}}

async function launchScenario(key) {{
  setLaunchingCard(key);
  // Pour un scénario aléatoire : génère d'abord si pas déjà fait
  if (key.endsWith('_random')) {{
    const current = liveState.scenario;
    if (!current || current.scenario_type !== key) {{
      const seed = Math.floor(Math.random() * 1000000);
      const j = await generateScenario(key, seed);
      if (!j) {{ clearLaunchingCards(); return; }}
    }}
  }}
  state.textContent = 'Démarrage de ' + key + ' …';
  // Le serveur résout lui-même le world_file pour les scénarios aléatoires
  // (cf. MissionRunner.start). On n'envoie PAS de chemin depuis le client
  // -- évite toute confusion sur le runtime_dir effectif côté serveur.
  const body = {{scenario: key, payload_kg: parseFloat(payloadInput.value || 200)}};
  try {{
    const r = await fetch('/launch', {{
      method: 'POST',
      headers: {{'Content-Type': 'application/json'}},
      body: JSON.stringify(body),
    }});
    const j = await r.json();
    state.textContent = j.message;
    if (!r.ok) clearLaunchingCards();
  }} catch (e) {{
    state.textContent = 'Erreur réseau au lancement';
    clearLaunchingCards();
  }}
  // Récupère les alternatives (utile pour les scénarios fixes)
  setTimeout(refreshAlternatives, 500);
}}

async function regenerate(key) {{
  const seed = Math.floor(Math.random() * 1000000);
  await generateScenario(key, seed);
}}

async function stopMission() {{
  const r = await fetch('/stop', {{method: 'POST'}});
  const j = await r.json();
  state.textContent = j.message;
}}

async function poll() {{
  try {{
    const r = await fetch('/status');
    const j = await r.json();
    if (j.running) {{
      dot.className = 'dot on';
      state.textContent =
        'Mission EN COURS : ' + j.scenario +
        ' (' + j.elapsed_seconds + ' s écoulées)';
      stopBtn.disabled = false;
      cards.forEach(c => c.disabled = true);
      // Mission confirmée par le backend → on coupe l'animation launching
      // et on remet l'état "running" uniquement sur la carte concernée.
      clearLaunchingCards();
    }} else {{
      dot.className = 'dot off';
      if (state.textContent.startsWith('Mission EN COURS'))
        state.textContent = 'Mission terminée.';
      stopBtn.disabled = true;
      cards.forEach(c => c.disabled = false);
      clearLaunchingCards();
    }}
    if (j.last_log && j.last_log.length) {{
      const text = j.last_log.join('\\n');
      logBox.textContent = text;
      logBox.scrollTop = logBox.scrollHeight;
      updateLogMeta(j.last_log.length, text);
    }}
  }} catch (e) {{
    state.textContent = 'Erreur de communication avec le serveur';
  }}
}}

let _lastErrSeen = false;
function updateLogMeta(count, text) {{
  const cnt = document.getElementById('log-count');
  if (cnt) cnt.textContent = '(' + count + ')';
  const hasErr = /\\[ERROR\\]|FATAL/.test(text || '');
  if (hasErr) {{
    logToggle.classList.add('has-err');
    if (!_lastErrSeen) {{
      logToggle.classList.add('pulse-once');
      // Reset pulse animation pour permettre re-déclenchement plus tard
      setTimeout(() => logToggle.classList.remove('pulse-once'), 1500);
      _lastErrSeen = true;
    }}
  }} else {{
    logToggle.classList.remove('has-err');
    _lastErrSeen = false;
  }}
}}

// ---------- bindings --------------------------------------------------
cards.forEach(c => {{
  c.addEventListener('click', (e) => {{
    // Si on a cliqué sur le bouton Régénérer, ne pas lancer la mission
    if (e.target.classList.contains('regen-btn')) {{
      e.preventDefault();
      e.stopPropagation();
      regenerate(e.target.dataset.regen);
      return;
    }}
    launchScenario(c.dataset.scenario);
  }});
}});
stopBtn.addEventListener('click', stopMission);

// Log collapse — collapsed par défaut (cf. HTML)
function syncLogChevron() {{
  const chev = logToggle.querySelector('.chev');
  if (chev) chev.textContent = logToggle.classList.contains('collapsed') ? '▸' : '▾';
}}
if (logToggle) {{
  syncLogChevron();
  logToggle.addEventListener('click', (e) => {{
    // Ne pas toggle quand on clique sur le bouton "Effacer"
    if (e.target.closest('.log-clear')) return;
    logToggle.classList.toggle('collapsed');
    logBox.classList.toggle('hidden');
    syncLogChevron();
  }});
}}

// Bouton "Effacer" du journal
const logClearBtn = document.getElementById('log-clear');
if (logClearBtn) {{
  logClearBtn.addEventListener('click', (e) => {{
    e.stopPropagation();
    logBox.textContent = 'Journal effacé.';
    updateLogMeta(0, '');
  }});
}}

setInterval(poll, 1500);
poll();
refreshScenario();
</script>
</body>
</html>
"""


# ----------------------------------------------------------------------
# Handler HTTP
# ----------------------------------------------------------------------
class Handler(BaseHTTPRequestHandler):
    server_version = "UGVLauncher/0.2"
    # Pour ne pas garder un buffer trop gros côté SSE
    wbufsize = 0

    def log_message(self, format, *args):
        # Réduire le bruit dans la console
        pass

    def _json(self, code: int, payload: dict):
        body = json.dumps(payload).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _read_json_body(self) -> dict:
        length = int(self.headers.get("Content-Length") or 0)
        raw = self.rfile.read(length) if length else b"{}"
        try:
            return json.loads(raw.decode("utf-8") or "{}")
        except json.JSONDecodeError:
            return {}

    # ---- GET ----------------------------------------------------------
    def do_GET(self):
        if self.path == "/" or self.path == "/index.html":
            body = build_index_html().encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return

        if self.path == "/status":
            self._json(200, runner.status())
            return

        if self.path == "/scenario":
            p = Path(SCENARIO_JSON_PATH)
            if not p.exists():
                self._json(404, {"ok": False,
                                 "message": "Aucun scénario généré pour l'instant"})
                return
            try:
                data = json.loads(p.read_text(encoding="utf-8"))
            except Exception as exc:
                self._json(500, {"ok": False,
                                 "message": f"Lecture impossible : {exc}"})
                return
            self._json(200, data)
            return

        if self.path.startswith("/alternatives"):
            self._handle_alternatives()
            return

        if self.path == "/stream":
            self._handle_stream()
            return

        self.send_error(404)

    # ---- POST ---------------------------------------------------------
    def do_POST(self):
        data = self._read_json_body()

        if self.path == "/launch":
            scen = (data.get("scenario") or "").strip()
            payload = float(data.get("payload_kg") or 200.0)
            world_file = data.get("world_file")
            ok, msg = runner.start(scen, payload, world_file=world_file)
            self._json(200 if ok else 409, {"ok": ok, "message": msg})
            return

        if self.path == "/stop":
            ok, msg = runner.stop()
            self._json(200, {"ok": ok, "message": msg})
            return

        if self.path == "/generate-scenario":
            self._handle_generate(data)
            return

        self.send_error(404)

    # ---- handlers spécifiques ----------------------------------------
    def _handle_generate(self, data: dict):
        scen_type = (data.get("type") or "").strip()
        seed = data.get("seed")

        if scen_type not in RANDOM_SCENARIOS:
            self._json(400, {"ok": False,
                             "message": f"Type aléatoire inconnu : {scen_type}"})
            return

        try:
            seed_int = int(seed) if seed is not None else None
        except (TypeError, ValueError):
            self._json(400, {"ok": False,
                             "message": "Le seed doit être un entier"})
            return

        # Import paresseux : si le module n'existe pas encore, on renvoie 503
        try:
            from ugv_supervisor import scenario_generator  # type: ignore
        except Exception as exc:
            self._json(503, {
                "ok": False,
                "message": (
                    "scenario_generator non disponible "
                    f"({exc.__class__.__name__}: {exc}). "
                    "Module en cours de développement par l'agent backend."
                ),
            })
            return

        try:
            result = scenario_generator.generate(scen_type, seed_int)
        except Exception as exc:
            self._json(500, {
                "ok": False,
                "message": f"Erreur de génération : {exc.__class__.__name__}: {exc}",
                "trace": traceback.format_exc().splitlines()[-6:],
            })
            return

        # Le générateur peut renvoyer le dict, ou écrire le fichier et renvoyer None.
        scenario_dict: dict | None = None
        if isinstance(result, dict):
            scenario_dict = result
        elif Path(SCENARIO_JSON_PATH).exists():
            try:
                scenario_dict = json.loads(
                    Path(SCENARIO_JSON_PATH).read_text(encoding="utf-8"))
            except Exception:
                scenario_dict = None

        # Calcul des 4 chemins candidats (A* multi-profil) pour le frontend.
        alternatives: dict | None = None
        if scenario_dict is not None:
            try:
                from ugv_supervisor import path_planner  # type: ignore
                alternatives = path_planner.compute_alternatives(scenario_dict)
                scenario_dict["alternatives"] = alternatives
                # Broadcast SSE pour les clients déjà connectés
                broker.publish({"t": "alternatives", **alternatives})
            except Exception as exc:
                # On n'échoue pas la génération si le planner crashe.
                alternatives = None
                print(f"[web_launcher] compute_alternatives error: {exc}")

        self._json(200, {
            "ok": True,
            "message": f"Scénario {scen_type} généré",
            "scenario": scenario_dict,
            "alternatives": alternatives,
            "world_file": WORLD_FILE_PATH
            if Path(WORLD_FILE_PATH).exists() else None,
        })

    def _handle_alternatives(self):
        """GET /alternatives : recompute les 4 chemins candidats.

        Stratégie :
          * Si /tmp/ugv_runtime_scenario.json existe, on lit ses features
            (scénario aléatoire).
          * Sinon, si un scénario fixe a été lancé récemment, on reconstruit
            une feature list à partir des hazards câblés
            (path_planner.static_scenario_to_dict).
          * Sinon, 404.
        """
        try:
            from ugv_supervisor import path_planner  # type: ignore
        except Exception as exc:
            self._json(503, {
                "ok": False,
                "message": f"path_planner indisponible : {exc}",
            })
            return

        scenario: dict | None = None
        source = "runtime_json"
        path = Path(SCENARIO_JSON_PATH)
        if path.exists():
            try:
                scenario = json.loads(path.read_text(encoding="utf-8"))
            except Exception as exc:
                self._json(500, {"ok": False,
                                 "message": f"Lecture JSON impossible : {exc}"})
                return

        # Si on tourne sur un scénario fixe, on reconstruit depuis les hazards.
        active = runner.scenario
        if active and not active.endswith("_random"):
            scen_static = path_planner.static_scenario_to_dict(active)
            if scen_static is not None:
                scenario = scen_static
                source = f"static:{active}"

        if scenario is None:
            self._json(404, {
                "ok": False,
                "message": ("Aucun scénario actif. Génère un scénario aléatoire "
                            "ou lance un scénario fixe d'abord."),
            })
            return

        try:
            alts = path_planner.compute_alternatives(scenario)
        except Exception as exc:
            self._json(500, {
                "ok": False,
                "message": f"Erreur de calcul : {exc.__class__.__name__}: {exc}",
            })
            return

        self._json(200, {"ok": True, "source": source, **alts})

    def _handle_stream(self):
        # Headers SSE
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-cache, no-store")
        self.send_header("Connection", "keep-alive")
        self.send_header("X-Accel-Buffering", "no")
        self.end_headers()

        q = broker.subscribe()
        try:
            # Hello initial pour activer le client
            hello = json.dumps({
                "t": "hello",
                "ros_ready": ros_bridge.ready,
                "ros_error": ros_bridge.error,
            })
            self.wfile.write(f"data: {hello}\n\n".encode("utf-8"))
            self.wfile.flush()

            last_keepalive = time.time()
            while True:
                try:
                    msg = q.get(timeout=1.0)
                    self.wfile.write(f"data: {msg}\n\n".encode("utf-8"))
                    self.wfile.flush()
                except queue.Empty:
                    # Keep-alive toutes les 15 s
                    if time.time() - last_keepalive > 15:
                        self.wfile.write(b": keepalive\n\n")
                        self.wfile.flush()
                        last_keepalive = time.time()
        except (BrokenPipeError, ConnectionResetError, OSError):
            return
        finally:
            broker.unsubscribe(q)


# ----------------------------------------------------------------------
# Entrée
# ----------------------------------------------------------------------
def main():
    # CLI :
    #   --bind  adresse d'écoute (par défaut 127.0.0.1, donc accessible
    #           uniquement depuis la machine locale -- évite l'exposition
    #           accidentelle d'un endpoint POST /launch sans auth sur le LAN).
    #   --port  port HTTP (défaut PORT).
    parser = argparse.ArgumentParser(
        prog="ugv_supervisor.web_launcher",
        description="Serveur web local pour lancer / arrêter les missions UGV.",
    )
    parser.add_argument(
        "--bind", default="127.0.0.1",
        help=("Adresse d'écoute (défaut 127.0.0.1). "
              "Mettre 0.0.0.0 UNIQUEMENT en réseau de confiance : "
              "les endpoints POST /launch et /stop ne sont pas authentifiés."),
    )
    parser.add_argument(
        "--port", type=int, default=PORT,
        help=f"Port HTTP (défaut {PORT}).",
    )
    args = parser.parse_args()

    # Démarre le pont ROS en arrière-plan (silencieux si rclpy indisponible)
    ros_bridge.start()

    server = ThreadingHTTPServer((args.bind, args.port), Handler)
    bound = args.bind
    if bound == "0.0.0.0":
        print(f"[ATTENTION] Serveur exposé sur 0.0.0.0:{args.port} -- "
              "endpoints POST non authentifiés. Restreindre via firewall.")
    print(f"Lanceur UGV démarré : http://{bound}:{args.port}")
    print(f"Workspace        = {WORKSPACE}")
    print(f"Runtime dir      = {ugv_paths.get_runtime_dir()}")
    print(f"Run mission via  = {RUN_MISSION_SCRIPT}")
    print("Ctrl+C pour arrêter le serveur.")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nArrêt du serveur web.")
        runner.stop()


if __name__ == "__main__":
    main()
