# CRUNCH UTT Innovation - Simulation UGV autonome hors-route

Projet ROS 2 realise dans le cadre de **CRUNCH UTT Innovation**.  
L'objectif est de simuler un vehicule terrestre autonome, ou UGV, capable de transporter une charge utile dans un environnement hors-route en choisissant un chemin praticable, pas seulement le chemin le plus court.

Le projet combine **ROS 2 Jazzy**, **Gazebo Harmonic**, **Nav2**, **RViz** et un analyseur de traversabilite maison. Il permet de lancer des scenarios fixes ou aleatoires depuis une interface web locale, puis d'observer la mission dans Gazebo et RViz.

## Fonctionnalites

- Simulation physique d'un UGV skid-steer dans Gazebo.
- Scenarios hors-route : terrain facile, foret, roches, montagne, boue, mixte et chemin bloque.
- Generation de scenarios aleatoires avec fichier `.world` Gazebo et description JSON.
- Analyse de traversabilite publiee sur `/traversability_grid`.
- Navigation Nav2 avec costmaps, planner global et controleur local.
- Capteurs simules : LiDAR principal, LiDARs avant/arriere, IMU, GNSS, odometrie roues et cameras visuelles.
- Dashboard web local pour generer, lancer et stopper une mission.
- Rapport court disponible dans `rapport/`.

## Architecture

```text
ros2_offroad_ugv_ws/
├── src/
│   ├── ugv_description/          # Modele robot URDF/Xacro et RViz simple
│   ├── ugv_gazebo/               # Mondes Gazebo, spawn du robot et bridge ROS/Gazebo
│   ├── ugv_navigation/           # Configuration Nav2, RViz mission et launch principal
│   ├── traversability_analyzer/  # Carte de cout terrain et analyse des capteurs
│   └── ugv_supervisor/           # Dashboard web, envoi de but, superviseur et outils
├── scripts/                      # Scripts de lancement et benchmark
├── benchmark/                    # Resultats et figures de benchmark
├── rapport/                      # Rapport de presentation du projet
└── README.md
```

Les dossiers `build/`, `install/` et `log/` sont generes localement par `colcon` et ne sont pas versionnes.

## Fonctionnement de la simulation

Le launch principal `ugv_navigation/full_mission.launch.py` demarre toute la pile :

1. Gazebo charge le monde choisi.
2. L'UGV est spawne au point de depart, proche de `(-8, -8)`.
3. `robot_state_publisher` publie le modele et les frames TF.
4. `ros_gz_bridge` expose les topics Gazebo en ROS 2.
5. `traversability_analyzer` calcule la carte de risque terrain.
6. Nav2 planifie et controle le deplacement.
7. RViz affiche le robot, les scans LiDAR, les costmaps et le plan.
8. `goal_sender` envoie automatiquement le but vers `(8, 8)`.

La carte `/traversability_grid` encode les zones dangereuses : pente, eau, boue, obstacles, rugosite et cout energetique. Nav2 l'utilise comme couche statique dans le costmap global.

## Capteurs simules

| Capteur | Topic ROS 2 | Role |
|---|---|---|
| LiDAR principal | `/scan` | Detection d'obstacles et costmaps Nav2 |
| LiDAR avant | `/scan_front` | Securite courte portee devant le robot |
| LiDAR arriere | `/scan_rear` | Securite courte portee derriere le robot |
| IMU | `/imu` | Inclinaison, stabilite et future fusion d'etat |
| GNSS avant | `/navsat`, `/gps/fix` | Position globale simulee |
| GNSS arriere | `/navsat_rear` | Base pour un futur cap dual-antenna |
| Odometrie | `/odom` | Position locale et retour de mouvement |
| Cameras | `cam_*/image_raw` cote Gazebo | Perception visuelle future |

## Prerequis

Le projet est prevu pour **Ubuntu 24.04 / ROS 2 Jazzy**. Sous Windows, utiliser **WSL2**.

Paquets principaux :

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

Un script d'aide est fourni :

```bash
chmod +x install_ros2_wsl.sh
./install_ros2_wsl.sh
```

## Installation locale

Depuis un terminal WSL ou Ubuntu :

```bash
git clone https://github.com/aminssutt/crunchUTT.git
cd crunchUTT

source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Si le workspace est place ailleurs ou si le dashboard ne detecte pas le bon chemin :

```bash
export UGV_WORKSPACE="$PWD"
export UGV_ROS_SETUP=/opt/ros/jazzy/setup.bash
```

## Lancer une mission complete

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 launch ugv_navigation full_mission.launch.py scenario:=mountain
```

Scenarios disponibles :

```bash
easy_terrain
forest
rocky
mountain
muddy
mixed
blocked
```

Exemples :

```bash
ros2 launch ugv_navigation full_mission.launch.py scenario:=forest
ros2 launch ugv_navigation full_mission.launch.py scenario:=mixed payload_kg:=250.0
ros2 launch ugv_navigation full_mission.launch.py scenario:=mountain record:=false
```

## Lancer le dashboard web

Le dashboard local permet de choisir une carte, generer un scenario aleatoire, lancer Gazebo/RViz et stopper la mission.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash

python3 -m ugv_supervisor.web_launcher --bind 127.0.0.1 --port 8765
```

Puis ouvrir :

```text
http://127.0.0.1:8765
```

Sous Windows, lancer cette commande depuis WSL. Le navigateur Windows peut ensuite ouvrir la page locale.

## Tests

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash

python3 -m pytest src/ugv_supervisor/test -q
```

## Benchmark

Le dossier `benchmark/` contient des resultats CSV et quelques figures. Le script principal est :

```bash
python3 scripts/run_benchmark.py --scenarios mountain_random --seeds 0,1,2
```

## Rapport

Un rapport court en francais est fourni :

```text
rapport/rapport_simulation_ugv.md
```

Il presente le fonctionnement de la simulation, les capteurs prevus et les evolutions possibles.

## Evolutions futures

- Fusion odometrie, IMU et GNSS avec `robot_localization`.
- Heightmaps Gazebo pour des pentes plus realistes.
- Exploitation du LiDAR 3D en carte d'elevation ou `grid_map`.
- Bridge ROS 2 des cameras et segmentation visuelle du terrain.
- Controle 4 roues motrices via `ros2_control`.
- Dashboard plus avance avec WebSocket ou FastAPI.

## Conventions de code

- Les packages ROS sont separes par responsabilite.
- Les chemins locaux doivent passer par `ugv_supervisor.paths`.
- Les dossiers generes par `colcon` ne doivent pas etre commit.
- Les scripts de lancement evitent les chaines shell construites depuis des entrees HTTP.
- Les tests Python sont places dans `src/ugv_supervisor/test`.

## Licence

MIT.
