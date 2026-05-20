# Audit & Roadmap — Simulation UGV Hors-Route

Synthèse des **3 audits parallèles** (technique, visuel/UX, scientifique). Document destiné à transformer la simulation actuelle en un livrable professionnel utilisable en démo industrie / soutenance d'ingé.

---

## Verdict général

| Dimension | Niveau actuel | Cible production | Écart |
|---|---|---|---|
| **Fonctionnel** | Prototype démo | Démo industrielle | 70 % atteint |
| **Visuel** | Boîtes & cylindres flat | Rendu réaliste textures + ombres | 30 % atteint |
| **Algorithmique** | Heuristiques empiriques | Modèles physiques publiables | 40 % atteint |
| **Robustesse** | Mono-user WSL | Multi-tenant secure | 25 % atteint |
| **Sécurité** | Ouverte (injection shell) | Auth + bind localhost | 10 % atteint |

**Conclusion** : la simulation fonctionne pour un pitch one-shot mais n'est ni belle ni défendable scientifiquement. Trois axes à attaquer en parallèle : **sécurité (bloquant)**, **visuel (impact démo immédiat)**, **fondations scientifiques (défense jury)**.

---

## Top 10 priorités (par ordre d'attaque)

| # | Priorité | Catégorie | Effort | Impact |
|---|---|---|---|---|
| 1 | **Sécuriser web_launcher** — injection shell + bind 0.0.0.0 sans auth | Sécurité | 1 h | 🔴 Critique |
| 2 | **Quick-wins visuels Gazebo** : lumière d'appoint + scene ambient + sky + ground texture par scénario | Visuel | 2 h | 🟢 Wow factor |
| 3 | **Arbres bi-composants** (tronc + canopée verte) + roches mesh | Visuel | 1 h | 🟢 Reconnaissance immédiate |
| 4 | **Header web pro** (logo SVG + badges techno + version + icônes Lucide) | UX | 30 min | 🟢 Crédibilité visuelle |
| 5 | **Suite de benchmarks déterministe** (30 seeds, KPIs, CSV export) | Scientifique | 4 h | 🟡 Défense jury |
| 6 | **Remplacer hardcoded paths** `/tmp/...` et chemins locaux absolus | Tech | 30 min | 🟡 Portabilité |
| 7 | **Watchdog cmd_vel + LifecycleNode** sur modulator/analyzer | Robustesse | 2 h | 🟡 Safety robot 200 kg |
| 8 | **EKF robot_localization + GNSS spherical** | Scientifique | 3 h | 🟡 Vraisemblance |
| 9 | **rosbag2 record automatique + replay** | Scientifique | 1 h | 🟢 Reproductibilité |
| 10 | **Caméra frontale bridgée + mini-viewport dans le dashboard** | Visuel + UX | 3 h | 🟢 Démo "ce que voit le robot" |

---

## Roadmap thématique

### A. Sécurité & robustesse (priorité absolue avant toute démo publique)

#### A.1 — Injection shell dans `/launch` (CRITIQUE)
- **Bug** : `world_file` du POST passé sans validation à `subprocess.Popen(["bash", "-lc", cmd])`. Une chaîne `world_file=/tmp/foo; rm -rf $HOME` est exécutée.
- **Fix** : (a) whitelist regex `^/tmp/ugv_runtime_world(_[a-z0-9_-]+)?\.world$` ; (b) passer les args au launch via env vars ou liste, jamais via concat shell ; (c) bind `127.0.0.1` par défaut.

#### A.2 — Serveur HTTP ouvert sans auth
- Bind `127.0.0.1` + flag `--bind 0.0.0.0` explicite si besoin. Ajouter un token CSRF sur POST.

#### A.3 — Watchdog `velocity_modulator`
- Timer 10 Hz : si pas de cmd_vel_raw depuis 0.3 s → publier `Twist()` zéro. Empêche le robot de continuer en cas de crash Nav2.

#### A.4 — `pkill -f 'gz sim'` brutal dans `MissionRunner.stop()`
- Stocker le PID et utiliser `os.killpg(os.getpgid(self.proc.pid), SIGTERM)`. Pas de `pkill` global qui tue les Gazebo d'autres utilisateurs.

#### A.5 — Hardcoded paths
- `WORKSPACE = "<chemin-local-absolu>"` → `os.environ.get('UGV_WORKSPACE', ...)`
- `/tmp/ugv_runtime_*.json` → `tempfile.gettempdir()` ou `os.environ.get('UGV_RUNTIME_DIR', ...)`

---

### B. Beauté visuelle Gazebo (Top 5 quick-wins)

#### B.1 — Scene header enrichi (15 min)
Dans `scenario_generator._WORLD_HEADER`, ajouter :
```xml
<scene>
  <ambient>0.4 0.4 0.45 1</ambient>
  <background>0.7 0.85 1.0 1</background>
  <sky></sky>
  <shadows>true</shadows>
</scene>
<light name="fill" type="directional">
  <diffuse>0.25 0.30 0.45 1</diffuse>
  <direction>0.5 -0.5 -0.3</direction>
  <cast_shadows>false</cast_shadows>
</light>
```

#### B.2 — Diversité par scénario (40 min)
Dict `_GROUND_COLOR_BY_SCENARIO` + `_SKY_BY_SCENARIO` :
- `forest_random` : sol vert `0.25 0.40 0.20`, ciel clair
- `lake_random` : ciel bleu humide, sol vert-bleu
- `mountain_random` : lumière rasante 70°, ciel ocre `#d4b896`, fog léger
- `holes_random` : fog dense, lumière froide
- `mixed_random` : neutre

#### B.3 — Arbres 2 composants
```python
def _sdf_tree(name, f):
    # Tronc marron 1.6m + canopée verte sphère aplatie
    trunk = f"<cylinder><radius>0.10</radius><length>1.6</length></cylinder>"
    canopy = f"<sphere><radius>{1.5*f['radius']}</radius></sphere>"
    # Couleur canopée légèrement randomisée
    return f"""<model name='{name}'> ... </model>"""
```

#### B.4 — Roches mesh ou polygonales
Au lieu de sphères grises lisses, soit importer `rock_low_poly.dae` (Poly Haven, CC0), soit utiliser une box aplatie avec rotation aléatoire 3D.

#### B.5 — Robot habillé
- Bumper noir avant
- Phares jaunes (2 sphères Ø 6 cm)
- Feux rouges arrière
- Bande réfléchissante latérale
- Caisse de fret marron sur la plateforme au lieu d'une plaque grise

---

### C. UX dashboard web

#### C.1 — Identité visuelle (15 min)
- SVG robot inline 32x32 dans le header
- Badges techno : `[ROS 2 Jazzy] [Gazebo Harmonic] [Nav2]`
- Version "v0.2 · build local"

#### C.2 — Emojis → icônes Lucide (20 min)
Remplacer 🌲 💧 ⛰️ 🕳️ 🎲 par SVG inline (`tree-pine`, `droplets`, `mountain`, `circle-dot`, `dices`).

#### C.3 — Canvas amélioré (30 min)
- Fond : gradient radial nuit `#0a1220 → #03050a`
- Grille : `rgba(86,212,221,0.08)` + labels axes
- Path animé : `lineDashOffset` flow + segment parcouru/restant distingués
- Jauge sous "Risque max" : barre 100%×4px gradient vert→rouge

#### C.4 — Layout rééquilibré (5 min)
Canvas hero passe à 58% de largeur :
```css
.layout { grid-template-columns: minmax(0, 0.85fr) minmax(0, 1.4fr); }
```

#### C.5 — Mini-viewport caméra frontale (3 h)
1. Bridger `/cam_front/image_raw` via `ros_gz_image`
2. Endpoint SSE qui pousse JPEG à 10 Hz
3. `<canvas>` 300×225 px en haut-droite, MJPEG-like via SSE
4. Effet "ce que voit le robot" — élément le plus impressionnant possible

#### C.6 — Animations & feedback
- Spinner sur la carte cliquée (transition `.launching`)
- Audio feedback discret (blip launch, chime succès — toggle muet)
- Log collapsed par défaut

---

### D. Profondeur scientifique

#### D.1 — Élévation map réelle (LiDAR 3D → grid_map)
Sans cette étape, les composants `slope`, `roughness`, `stability` sont des proxys arbitraires. Référence : Fankhauser & Hutter, IROS 2014 ; Miki et al., `elevation_mapping_cupy` 2022.
- Activer le LiDAR 3D 16 rings (existant URDF, déjà publié)
- Souscrire `/points` au lieu de `/scan` dans l'analyzer
- Calculer pente = `atan2(||∇z||, 1)` sur chaque cellule
- Roughness = `std(z - z_plane_fit)`

#### D.2 — Stability physique (SRP)
Remplacer `payload_factor = 0.5 + 0.5·payload/1000` par :
```
SSF = t / (2 · h_cg)
h_cg = (m_payload·h_payload + m_chassis·h_chassis) / (m_total)
seuil_θ_critique = atan(SSF)
```
Référence : Gillespie SAE 1992, NHTSA Rollover Resistance Rating.

#### D.3 — Énergie Bekker-Wong
Remplacer `0.7·slope + 0.6·mud + 0.3·rough` par :
```
P = (m·g·sin(θ) + C_r(terrain)·m·g·cos(θ)) · v
```
avec table `C_r` (asphalte 0.02, sol dur 0.05, boue 0.20, sable 0.30). Référence : Wong, *Theory of Ground Vehicles* 2008.

#### D.4 — Localisation EKF + GNSS
- Supprimer la TF statique `map→odom = (-8, -8)`
- `robot_localization/ekf_node` fusionnant `/odom` + `/imu` + `/navsat`
- `<spherical_coordinates>` ancré à une vraie localisation (école)
- Supprimer `MAP_TO_ODOM_X = -8.0` dans `velocity_modulator` → `tf_buffer.lookup_transform('map', 'base_footprint')`

#### D.5 — Suite de benchmark + KPIs
```
scripts/run_benchmark.py
└── 30 seeds × 5 scenario_types × 4 profils = 600 missions
   ├─ Success rate
   ├─ Path efficiency = L_geodesic / L_actual
   ├─ Cost overrun = cost_actual / cost_lethal_only
   ├─ Time-to-goal(payload)
   ├─ Energy consumed vs theoretical
   └─ Fréchet(A*_offline, /plan_Nav2)
```
Export CSV + plots matplotlib. CI gate `success_rate >= 0.85`.

#### D.6 — Caméras : décision binaire
Soit on les utilise (segmentation sémantique terrain via RUGD/RELLIS-3D dataset), soit on les retire de l'URDF. Les laisser non-bridgées est un loupé jury.

#### D.7 — rosbag2 automatique
`rosbag2 record -a -o /tmp/ugv_runs/{scenario}_{seed}_{timestamp}` dans `full_mission.launch.py`. Permet replay debug + comparaison A/B.

---

### E. Code & architecture (dette technique)

#### E.1 — Dédoublonner cost-map logic
`traversability_node._precompute_static_layers` ET `path_planner._build_static_layers` doivent rester "manuellement en phase" (commentaire actuel). Extraire dans un module commun `ugv_traversability_core/cost_layers.py`.

#### E.2 — Externaliser magic numbers
Coefficients terrain (0.55, 0.70...), seuils, délais TimerAction → YAML chargés via `declare_parameter`.

#### E.3 — Tests unitaires
Répertoires `test/` existent mais sont vides. Tests minimaux :
- `_build_static_layers` reproduit le même grid pour mêmes inputs
- `_astar` retourne le shortest path sur grille triviale
- `_compute_terrain_factor` retourne 1.0 hors features et < 1.0 dedans
- CI GitHub Actions sur `colcon test`

#### E.4 — QoS sensor_data sur LiDAR
Aligner `qos_profile_sensor_data` (BEST_EFFORT, depth=5) sur tous abonnés LiDAR/IMU/odom. Évite les mismatches DDS silencieux.

#### E.5 — Vectoriser le LiDAR loop
`on_scan` itère en Python sur 720 rayons à 15 Hz + multiplication décroissante grille entière. Vectoriser avec `numpy.where(np.isfinite(ranges))` + `np.add.at`.

---

## Plan d'attaque suggéré (3 sprints de 1 jour chacun)

### Sprint 1 — Sécurité + Quick-wins visuels (jour 1)
1. Fix injection shell + bind localhost (A.1, A.2)
2. Watchdog cmd_vel + arrêt propre (A.3, A.4)
3. Hardcoded paths (A.5)
4. Scene header Gazebo (B.1)
5. Arbres bi-composants + diversité (B.2, B.3)
6. Header web + icônes (C.1, C.2)
7. Canvas polish (C.3, C.4)

**Livrable** : démo polie, sécurisée, défensible visuellement.

### Sprint 2 — Profondeur scientifique (jour 2)
1. Élévation map LiDAR 3D (D.1)
2. SRP + énergie Bekker-Wong (D.2, D.3)
3. Suite benchmark + KPIs (D.5)
4. rosbag2 automatique (D.7)

**Livrable** : claims algorithmiques défendables devant jury, métriques publiables.

### Sprint 3 — Robustesse + extras (jour 3)
1. EKF robot_localization (D.4)
2. Caméra frontale bridgée + mini-viewport (C.5, D.6)
3. Tests unitaires + CI (E.3)
4. Lifecycle nodes (E)
5. Dédoublonnage cost-map (E.1, E.2)

**Livrable** : projet production-ready, transférable à robot réel.

---

## Quick wins (<2 h chacun) pour démo demain

Si tu n'as **qu'une journée** avant la présentation, fais ces 5 :

1. **Fix sécurité minimal** (30 min) — bind localhost + whitelist world_file
2. **Scene + lumière + ciel Gazebo** (20 min) — copier-coller le bloc `<scene>` ci-dessus
3. **Arbres tronc+canopée verte** (40 min) — réécrire `_sdf_tree`
4. **Header web pro** (15 min) — SVG + badges + version
5. **Canvas polish** (30 min) — gradient + path animé + jauge risque

Total : ~2h15. Impact : démo qui passe de "side project" à "produit early-stage crédible".

---

## Références scientifiques citées

- Krüsi et al., "Driving on Point Clouds", JFR 2017
- Fankhauser et al., `grid_map`, IROS 2014 ; `elevation_mapping_cupy`, 2022
- Gillespie, *Fundamentals of Vehicle Dynamics*, SAE 1992
- Wong, *Theory of Ground Vehicles*, 4e éd., 2008
- Wang et al., "Terrain Traversability Survey", IEEE TIV 2022
- Papadakis, "Terrain traversability methods", EAAI 2013
- Moore & Stouch, `robot_localization`, IAS-13 2014
- Wigness et al., RUGD dataset, ICRA 2019
- Macenski et al., "Marathon 2", IROS 2020
- Williams et al., "Information-Theoretic MPC" (MPPI), ICRA 2017
- Olson, "Probabilistic Self-Localization", IEEE T-RO 2000
- Sadrpour et al., "Mission energy prediction UGV", JFR 2013
- Thrun, *Probabilistic Robotics*, MIT Press 2005

---

*Audit produit par 3 agents en parallèle (code-reviewer, fullstack-engineer, ml-engineer) le 2026-05-19. Roadmap exécutable triée par ROI démo × difficulté.*
