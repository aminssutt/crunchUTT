# Rapport court - Simulation UGV hors-route

## Page 1 - Fonctionnement général de la simulation

Ce projet met en place une simulation ROS 2 d'un UGV, c'est-a-dire un vehicule terrestre autonome, charge de se deplacer dans un environnement hors-route. La simulation combine trois blocs principaux : Gazebo pour la physique et les capteurs, ROS 2 pour la communication entre les noeuds, et Nav2 pour la navigation autonome.

Le robot est decrit dans un fichier URDF/Xacro. Ce modele contient le chassis, les roues, la charge utile, les capteurs et les plugins Gazebo. Dans Gazebo, le vehicule est place dans un monde choisi : terrain facile, foret, montagne, boue, terrain mixte, chemin bloque, ou scenario aleatoire genere dynamiquement. Les scenarios aleatoires produisent a la fois un fichier `.world` pour Gazebo et un fichier JSON qui decrit les obstacles et zones de risque.

Le lancement complet passe par `full_mission.launch.py`. Ce launch demarre Gazebo, spawn le robot, publie les transformations TF, lance l'analyseur de traversabilite, demarre Nav2, ouvre RViz, puis envoie automatiquement un objectif. Le robot part du point A, environ `(-8, -8)`, et doit rejoindre le point B, environ `(8, 8)`.

La logique de navigation repose sur une carte de cout. Le noeud `traversability_analyzer` lit les informations du terrain et les donnees capteurs pour publier `/traversability_grid`. Cette carte indique quelles zones sont faciles, dangereuses, couteuses en energie ou presque infranchissables. Nav2 utilise ensuite cette carte dans son costmap global, en plus des obstacles detectes localement par le LiDAR.

RViz sert a verifier visuellement le systeme : position du robot, TF, LiDAR, plan global, costmaps et carte de traversabilite. Le dashboard web permet de choisir un scenario depuis une page locale et de lancer ou arreter la mission sans retaper les commandes ROS.

---

## Page 2 - Capteurs prevus et role dans la simulation

Le robot simule plusieurs capteurs essentiels pour un UGV autonome. Le capteur principal est le LiDAR monte en hauteur. Il est modelise comme un LiDAR `gpu_lidar` avec une couverture horizontale a 360 degres, 720 echantillons, 16 couches verticales, une portee maximale de 30 m et une frequence d'environ 15 Hz. Dans ROS 2, il alimente principalement le topic `/scan`. Nav2 l'utilise pour eviter les obstacles et l'analyseur de traversabilite l'utilise pour estimer les zones occupees.

Deux LiDARs de securite sont aussi prevus : un a l'avant et un a l'arriere. Ils couvrent chacun environ 180 degres avec une portee plus courte, autour de 5 m. Ils publient sur `/scan_front` et `/scan_rear`. Leur role est plutot bas niveau : detecter rapidement un obstacle proche devant ou derriere le vehicule.

L'IMU publie sur `/imu`. Elle sert a estimer l'orientation et les inclinaisons du robot. Dans un systeme plus avance, elle permettrait de mieux evaluer les pentes, les vibrations, le roulis et le tangage. Dans ce projet, elle peut contribuer a la notion de traversabilite, notamment pour distinguer un terrain plat d'une zone difficile.

Le GNSS/GPS est represente par deux antennes : une avant et une arriere. Elles publient sur `/navsat` et `/navsat_rear`, avec un alias `/gps/fix` cote bridge. L'idee est de permettre une localisation globale et, a terme, un cap estime par double antenne. Dans la simulation actuelle, la localisation repose encore beaucoup sur l'odom et une transformation statique entre `map` et `odom`.

L'odometrie est fournie par le plugin de traction differentielle Gazebo. Elle publie sur `/odom` et donne la position estimee du robot a partir du mouvement des roues. C'est indispensable pour Nav2, le superviseur, le modulateur de vitesse et l'envoi de l'objectif.

Des cameras sont deja presentes dans le modele : une frontale et deux laterales. Pour l'instant elles sont surtout visuelles dans Gazebo et ne sont pas encore exploitees dans la pile ROS. Elles pourraient devenir utiles pour de la perception semantique : detection d'eau, boue, vegetation, obstacles non detectes par le LiDAR ou classification du terrain.

---

## Page 3 - Implementation actuelle et evolutions futures

L'implementation actuelle fonctionne comme une architecture modulaire. Gazebo simule le monde physique, `ros_gz_bridge` convertit les topics Gazebo vers ROS 2, Nav2 planifie le chemin, et `traversability_analyzer` produit une carte de risque. Le fichier JSON de scenario permet de relier le monde visuel Gazebo et la logique de cout utilisee par le planner.

Pour implementer proprement la suite, il faut garder cette separation. Les mondes et obstacles doivent rester dans `ugv_gazebo`, le modele robot dans `ugv_description`, la navigation dans `ugv_navigation`, et les algorithmes terrain dans `traversability_analyzer` ou `ugv_supervisor`. Cela permet de remplacer un bloc sans casser toute la pile.

Une premiere evolution importante serait d'ameliorer la localisation. Aujourd'hui, le systeme utilise surtout l'odometrie et une transformation statique `map -> odom`. Une implementation plus realiste utiliserait `robot_localization`, avec un `ekf_node` fusionnant odometrie, IMU et GNSS. Cela donnerait une estimation plus stable et plus proche d'un robot reel.

Une deuxieme evolution serait de rendre les terrains plus realistes. Les montagnes et pentes sont actuellement approximees par des formes simples dans Gazebo et par des zones de cout dans la carte. Une future version pourrait utiliser des heightmaps, des nuages de points 3D ou une vraie carte d'elevation. Le LiDAR 3D pourrait alors produire une estimation de pente et de rugosite directement depuis la geometrie du sol.

Une troisieme piste concerne la perception. Les cameras pourraient etre bridgees vers ROS 2, puis utilisees avec OpenCV ou un modele de segmentation pour reconnaitre boue, eau, herbe, roche ou chemin praticable. Ces informations pourraient completer le LiDAR, qui voit bien la geometrie mais comprend moins bien la nature du sol.

Enfin, le controle du vehicule pourrait etre ameliore. La simulation actuelle utilise une traction differentielle simplifiee sur les roues avant, avec des roues arriere passives pour faciliter le skid-steer. Une implementation future plus fidele passerait par `ros2_control`, avec un controleur 4 roues motrices, une meilleure gestion de la charge utile, du glissement et de la friction. Cela rapprocherait la simulation du comportement d'un UGV reel sur terrain difficile.

En resume, la base actuelle est deja suffisante pour tester des scenarios, visualiser la navigation et comparer des chemins. Les prochaines ameliorations devraient viser trois axes : localisation plus robuste, perception terrain plus riche, et dynamique vehicule plus realiste.
