#!/usr/bin/env bash
# ============================================================================
# run_mission.sh -- lanceur minimal et idempotent d'une mission UGV
# ============================================================================
#
# Utilisé par ``ugv_supervisor.web_launcher`` pour démarrer Gazebo + Nav2 +
# le reste de la stack via ``ros2 launch``. Ce script existe pour éviter de
# construire une chaîne shell à partir d'arguments fournis par HTTP : tous
# les arguments à passer à ``ros2 launch`` arrivent ici en argv (POSIX),
# jamais via interpolation de chaîne.
#
# Usage :
#   run_mission.sh <workspace> <ros_setup> <pkg> <launch_file> [arg=value ...]
#
# Le script :
#   1. source <ros_setup> (typiquement /opt/ros/jazzy/setup.bash)
#   2. cd <workspace> (déjà construit -- ne fait PAS colcon build)
#   3. source install/setup.bash
#   4. exec ros2 launch <pkg> <launch_file> <arg=value> ...
#
# Aucune entrée venant de POST n'est interpolée dans un shell. ``exec`` au
# bout transforme le shell en ros2 launch, ce qui permet à
# ``os.killpg(getpgid(pid), SIGTERM)`` côté Python de stopper toute la
# hiérarchie de processus enfants en une fois.
# ============================================================================
# Note : on n'active PAS `set -u` ici. Les scripts de setup ROS (ament_index)
# référencent des variables non définies (ex: AMENT_TRACE_SETUP_FILES) ce qui
# ferait échouer le source en mode nounset. -e et pipefail restent activés.
set -eo pipefail

if [ "$#" -lt 4 ]; then
    echo "usage: $0 <workspace> <ros_setup> <pkg> <launch_file> [arg=val ...]" >&2
    exit 64
fi

WORKSPACE="$1"
ROS_SETUP="$2"
PKG="$3"
LAUNCH_FILE="$4"
shift 4

if [ ! -f "$ROS_SETUP" ]; then
    echo "run_mission.sh: ROS setup introuvable : $ROS_SETUP" >&2
    exit 65
fi
if [ ! -d "$WORKSPACE" ]; then
    echo "run_mission.sh: workspace introuvable : $WORKSPACE" >&2
    exit 66
fi
if [ ! -f "$WORKSPACE/install/setup.bash" ]; then
    echo "run_mission.sh: $WORKSPACE/install/setup.bash absent -- build d'abord" >&2
    exit 67
fi

# Désactive temporairement -u pendant les sourcings ROS (cf. note ci-dessus).
set +u
# shellcheck disable=SC1090
source "$ROS_SETUP"
cd "$WORKSPACE"
# shellcheck disable=SC1091
source "install/setup.bash"
set -u 2>/dev/null || true

# exec : remplace le shell, garde le même PID -> killpg propre côté parent.
exec ros2 launch "$PKG" "$LAUNCH_FILE" "$@"
