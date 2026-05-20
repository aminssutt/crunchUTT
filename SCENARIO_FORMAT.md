# Format commun des scénarios aléatoires

Ce document est le contrat partagé entre :
- **Backend** (`ugv_supervisor.scenario_generator`) : génère le JSON et le SDF
- **Frontend** (`ugv_supervisor.web_launcher` + canvas) : lit le JSON pour dessiner
- **Analyzer** (`traversability_analyzer.traversability_node`) : lit le JSON pour construire la grille de coût

## Emplacement

Le fichier JSON est écrit dans :

```
/tmp/ugv_runtime_scenario.json
```

À chaque clic sur un scénario depuis le web_launcher, ce fichier est régénéré.

## Schéma

```json
{
  "scenario_type": "forest_random",
  "seed": 42,
  "start": [-8.0, -8.0],
  "goal":  [ 8.0,  8.0],
  "world_size": 20.0,
  "features": [
    { "type": "tree",     "x":  2.3, "y": -1.5, "radius": 0.30, "severity": 1.00 },
    { "type": "water",    "x": -2.0, "y":  3.5, "radius": 1.50, "severity": 0.85 },
    { "type": "mountain", "x":  5.0, "y": -3.0, "radius": 2.00, "severity": 0.70 },
    { "type": "hole",     "x":  1.0, "y":  4.0, "radius": 0.40, "severity": 1.00 },
    { "type": "rock",     "x": -3.0, "y": -2.0, "radius": 0.50, "severity": 0.80 }
  ]
}
```

## Types de features

| `type`     | Couleur frontend | Effet physique (Gazebo) | Effet logiciel (cost grid)        |
|------------|------------------|--------------------------|------------------------------------|
| `tree`     | rouge            | cylindre vertical solide | obstacle hard (létal)              |
| `rock`     | gris foncé       | sphère solide            | obstacle dur                       |
| `water`    | bleu             | patch plat low-friction  | safety high + energy high          |
| `mountain` | vert sombre      | sphère aplatie surélevée | slope high + energy high           |
| `hole`     | noir             | dépression               | létal                              |
| `mud`      | marron           | patch plat               | safety mid + energy high           |

## Règles de génération aléatoire

- `seed` détermine le tirage. Même seed = même scénario (reproductible).
- Aucune feature ne chevauche `start` ou `goal` (rayon de sécurité 1.5 m).
- Distance minimale entre features : 0.8 m.
- Nombre de features par type selon `scenario_type` :
  - `forest_random`   : 12-18 trees, 0-2 rocks
  - `lake_random`     : 1-3 water, 4-8 trees, 2-4 rocks
  - `mountain_random` : 3-5 mountains, 4-8 trees
  - `holes_random`    : 5-10 holes, 4-8 trees, 2-4 rocks
  - `mixed_random`    : 4-6 trees, 1-2 water, 1-2 mountains, 1-3 holes, 2-4 rocks

## Endpoints HTTP attendus dans web_launcher

| Méthode | Route                     | Réponse                                  |
|---------|---------------------------|------------------------------------------|
| POST    | `/generate-scenario`      | body: `{type, seed?}` -> regénère le JSON |
| GET     | `/scenario`               | renvoie le JSON courant                  |
| POST    | `/launch`                 | lance la mission                         |
| POST    | `/stop`                   | tue la mission                           |
| GET     | `/status`                 | état de la mission                       |
| GET     | `/stream` (SSE)           | flux temps réel : odom + plan + grid     |
