# CRUNCH UTT Innovation - Simulation d'UGV autonome hors-route

Projet ROS 2 réalisé dans le cadre de **CRUNCH UTT Innovation**.

L'objectif est de simuler un **véhicule terrestre autonome** (*Unmanned Ground Vehicle*, UGV) capable de transporter une charge utile dans un environnement hors-route. Le robot ne cherche pas seulement le chemin le plus court : il choisit une trajectoire praticable en tenant compte des obstacles, de la pente, de la boue, de l'eau, de la rugosité du terrain et du coût énergétique.

Le projet s'appuie sur **ROS 2 Jazzy**, **Gazebo Harmonic**, **Nav2**, **RViz** et un analyseur de traversabilité développé pour cette simulation.

## Vue d'ensemble

Le système permet de :

- simuler un UGV skid-steer dans Gazebo ;
- lancer des scénarios hors-route fixes ou aléatoires ;
- générer une carte de traversabilité dynamique ;
- planifier une trajectoire avec Nav2 ;
- visualiser la mission dans Gazebo et RViz ;
- piloter les lancements depuis un dashboard web local ;
- comparer plusieurs stratégies de chemin avec les outils de benchmark.

## Fonctionnalités

| Fonctionnalité | Description |
|---|---|
| Simulation Gazebo | Mondes physiques, obstacles, capteurs et dynamique du véhicule |
| Navigation Nav2 | Planification globale, contrôle local, costmaps et comportement autonome |
| Analyse de traversabilité | Carte de coût publiée sur `/traversability_grid` |
| Scénarios fixes | `easy_terrain`, `forest`, `rocky`, `mountain`, `muddy`, `mixed`, `blocked` |
| Scénarios aléatoires | Génération de mondes `.world` et de descriptions JSON |
| Dashboard web | Génération, lancement, arrêt et suivi de mission depuis le navigateur |
| Visualisation | Gazebo pour la simulation, RViz pour TF, LiDAR, costmaps et trajectoires |

## Architecture du projet

```text
ros2_offroad_ugv_ws/
├── src/
│   ├── ugv_description/
│   │   └── Modèle URDF/Xacro du robot et configuration RViz simple
│   ├── ugv_gazebo/
│   │   └── Mondes Gazebo, spawn du robot et bridge ROS/Gazebo
│   ├── ugv_navigation/
│   │   └── Configuration Nav2, RViz mission et launch principal
│   ├── traversability_analyzer/
│   │   └── Analyse terrain et publication des cartes de coût
│   └── ugv_supervisor/
│       └── Dashboard web, superviseur, génération de scénarios et envoi de but
├── scripts/
│   └── Scripts de lancement et de benchmark
├── benchmark/
│   └── Résultats CSV et figures
├── install_ros2_wsl.sh
└── README.md
```

Les dossiers `build/`, `install/` et `log/` sont générés localement par `colcon`. Ils sont volontairement ignorés par Git.

## Fonctionnement de la simulation

Le lancement principal est défini dans :

```text
src/ugv_navigation/launch/full_mission.launch.py
```

Il démarre toute la pile :

1. Gazebo charge le monde choisi.
2. L'UGV est placé au point de départ, proche de `(-8, -8)`.
3. `robot_state_publisher` publie le modèle du robot et les frames TF.
4. `ros_gz_bridge` convertit les topics Gazebo vers ROS 2.
5. `traversability_analyzer` calcule la carte de risque du terrain.
6. Nav2 planifie et contrôle le déplacement.
7. RViz affiche le robot, les scans LiDAR, les costmaps et le plan.
8. `goal_sender` envoie automatiquement l'objectif vers `(8, 8)`.

La carte `/traversability_grid` encode les zones dangereuses ou coûteuses. Elle est utilisée comme couche statique dans le costmap global de Nav2.

## Capteurs simulés

| Capteur | Topic ROS 2 | Rôle |
|---|---|---|
| LiDAR principal | `/scan` | Détection d'obstacles et alimentation des costmaps Nav2 |
| LiDAR avant | `/scan_front` | Sécurité courte portée devant le robot |
| LiDAR arrière | `/scan_rear` | Sécurité courte portée derrière le robot |
| IMU | `/imu` | Inclinaison, stabilité et future fusion d'état |
| GNSS avant | `/navsat`, `/gps/fix` | Position globale simulée |
| GNSS arrière | `/navsat_rear` | Base pour un futur cap dual-antenna |
| Odométrie | `/odom` | Position locale et retour de mouvement |
| Caméras | `cam_*/image_raw` côté Gazebo | Perception visuelle future |

## Prérequis

Configuration recommandée :

- Ubuntu 24.04 ou WSL2 sous Windows ;
- ROS 2 Jazzy ;
- Gazebo Harmonic ;
- Python 3 ;
- `colcon`, `pytest`, `numpy`, `xterm`.

Installation des paquets principaux :

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-desktop \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-ros-gz \
  ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-joint-state-publisher-gui \
  ros-jazzy-tf2-ros \
  xterm \
  python3-numpy \
  python3-pytest \
  python3-colcon-common-extensions
```

Un script d'aide est également fourni :

```bash
chmod +x install_ros2_wsl.sh
./install_ros2_wsl.sh
```

## Installation locale

```bash
git clone https://github.com/aminssutt/crunchUTT.git
cd crunchUTT

source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Si le workspace est placé ailleurs ou si le dashboard ne détecte pas le bon chemin :

```bash
export UGV_WORKSPACE="$PWD"
export UGV_ROS_SETUP=/opt/ros/jazzy/setup.bash
```

## Lancer une mission complète

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 launch ugv_navigation full_mission.launch.py scenario:=mountain
```

Scénarios disponibles :

```text
easy_terrain
forest
rocky
mountain
muddy
mixed
blocked
```

Exemples utiles :

```bash
ros2 launch ugv_navigation full_mission.launch.py scenario:=forest
ros2 launch ugv_navigation full_mission.launch.py scenario:=mixed payload_kg:=250.0
ros2 launch ugv_navigation full_mission.launch.py scenario:=mountain record:=false
```

## Lancer le dashboard web

Le dashboard local permet de choisir une carte, générer un scénario aléatoire, lancer Gazebo/RViz et stopper la mission.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash

python3 -m ugv_supervisor.web_launcher --bind 127.0.0.1 --port 8765
```

Puis ouvrir :

```text
http://127.0.0.1:8765
```

Sous Windows, il est conseillé de lancer cette commande depuis WSL. Le navigateur Windows peut ensuite ouvrir la page locale.

## Tests

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash

python3 -m pytest src/ugv_supervisor/test -q
```

## Benchmark

Le dossier `benchmark/` contient des résultats CSV et plusieurs figures.

Exemple :

```bash
python3 scripts/run_benchmark.py --scenarios mountain_random --seeds 0,1,2
```

## Évolutions futures

- Fusionner odométrie, IMU et GNSS avec `robot_localization`.
- Utiliser des heightmaps Gazebo pour des pentes plus réalistes.
- Exploiter le LiDAR 3D pour construire une carte d'élévation.
- Brancher les caméras sur ROS 2 et ajouter une segmentation visuelle du terrain.
- Remplacer la traction simplifiée par un contrôle quatre roues motrices via `ros2_control`.
- Améliorer le dashboard avec WebSocket, FastAPI ou une interface plus complète.

## Conventions de code

- Les packages ROS sont séparés par responsabilité.
- Les chemins locaux doivent passer par `ugv_supervisor.paths`.
- Les dossiers générés par `colcon` ne doivent pas être versionnés.
- Les scripts de lancement évitent les chaînes shell construites depuis des entrées HTTP.
- Les tests Python sont placés dans `src/ugv_supervisor/test`.

## Vidéo de démonstration

Une vidéo de démonstration pourra être ajoutée ici.

```markdown
[Voir la démonstration](LIEN_DE_LA_VIDEO)
```

## Licence

MIT.
