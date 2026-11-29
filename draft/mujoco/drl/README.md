# rl_arm: apprentissage par renforcement du bras sur le robot complet

Entraîner le bras ElRobot (7 axes + pince) à aller **vite, en douceur et sans collision**
vers une cible (position, et orientation pour l'insertion de lettre), dans MuJoCo,
avec la géométrie réelle du robot issue du **STEP complet** (`cad/full_robot_box_complete.step`).

![Modèle MuJoCo](docs/model.png)

## Ce qui est en place

| Fichier | Rôle |
|---|---|
| `setup.sh` | Crée `rl_arm/.venv` (PyTorch CPU, MuJoCo, Stable-Baselines3, OpenCascade, CoACD) et télécharge l'URDF officiel ElRobot |
| `build_scene.py` | Conversion **unique** du STEP : arbre d'assemblage, séparation bras / châssis, **recalage automatique du bras** (ICP), maillages visuels + pièces convexes de collision |
| `model.py` | Modèle MuJoCo : URDF du bras posé sur le châssis du STEP, servos de position (couple max 2,94 N·m), pince couplée comme dans l'URDF |
| `view.py` | Visualiseur MuJoCo interactif du robot complet |
| `check_model.py` | Contrôles : pose du bras dans la CAO, collisions, rendu PNG |
| `env.py` | Environnement Gymnasium `ArmReachEnv` (atteindre une pose) |
| `tasks.py`, `ik.py`, `env_postal.py` | Les 3 gestes postaux : géométrie, cinématique inverse + états de départ, environnement |
| `watch.py` | Voir l'entraînement en direct |
| `train.py` / `evaluate.py` | Entraînement SAC/PPO et évaluation (taux de réussite, temps, à-coups, GIF, vue 3D) |
| `test_env.py` | Tests rapides du modèle et de l'environnement |

## Démarrage

Depuis la racine du dépôt :

```bash
bash rl_arm/setup.sh                                                      # ~5 min, une fois
rl_arm/.venv/bin/python rl_arm/build_scene.py cad/full_robot_box_complete.step   # ~5 min, une fois
MUJOCO_GL=egl rl_arm/.venv/bin/python -m rl_arm.check_model --png /tmp/robot.png
rl_arm/.venv/bin/python -m unittest rl_arm.test_env -v
```

Voir le robot en 3D (fenêtre MuJoCo via WSLg, bouger les articulations avec les curseurs du panneau *Control*) :

```bash
rl_arm/.venv/bin/python -m rl_arm.view
```

Entraîner (CPU, ~330 pas/s avec 8 environnements) :

```bash
# 1. position seule (plus facile)
rl_arm/.venv/bin/python -m rl_arm.train --name reach_pos --no-orientation --steps 500000
# 2. position + orientation, en repartant du modèle précédent
rl_arm/.venv/bin/python -m rl_arm.train --name reach_pose --steps 1000000 --resume rl_arm/runs/reach_pos/best_model.zip
# suivi
rl_arm/.venv/bin/tensorboard --logdir rl_arm/runs
```

Regarder l'entraînement **en direct** (fenêtre 3D qui rejoue la politique en cours, rechargée toutes les ~10k étapes) :

```bash
rl_arm/.venv/bin/python -m rl_arm.watch <nom_du_run>      # ex. grasp, present
```

Évaluer / regarder :

```bash
rl_arm/.venv/bin/python -m rl_arm.evaluate rl_arm/runs/reach_pos/best_model.zip
rl_arm/.venv/bin/python -m rl_arm.evaluate rl_arm/runs/reach_pos/best_model.zip --viewer   # fenêtre 3D (WSLg)
MUJOCO_GL=egl rl_arm/.venv/bin/python -m rl_arm.evaluate rl_arm/runs/reach_pos/best_model.zip --gif /tmp/reach.gif
```

## Le modèle du robot

- **Repère** : celui de la CAO, en mètres. Origine au centre du dessus de la plaque LeKiwi, z vers le haut. Sol à z = −0,093 m (bas des roues).
- **Bras** : URDF officiel NormaCore (commit `6b494f7`, le même que `arm_control`).
  Sa pose sur le châssis est **calculée** en recalant le `base_link` du STEP sur celui de l'URDF :
  `xyz = (−3,5 ; 18,9 ; 0) mm`, **lacet −7,1°**, erreur RMS 0,96 mm.
  Avec cette pose, le bras du STEP correspond à la **pose zéro** de l'URDF (écart < 2 mm par lien) : le recalage est cohérent.
- **Châssis** : 31 pièces du STEP (LeKiwi, distributeur de lettres, boîte supérieure). Les pièces presque convexes ont leur enveloppe convexe ; les pièces creuses (boîte, distributeur, supports) sont décomposées avec CoACD pour garder leurs cavités. Les entretoises < 1 cm³ sont visuelles seulement.
- **Collisions** : bras contre lui-même (hors liens voisins et mécanisme de pince), contre le châssis/la boîte et contre le sol.
- **Servos** : actionneurs de position, gain 50 N·m/rad, amortissement 0,6, couple limité à 2,94 N·m. **Ces valeurs sont estimées**, à identifier sur le vrai ST3215. Avec ce gain, la gravité fait fléchir le bras de quelques mm : la politique apprend à compenser.

## L'environnement `ArmReachEnv`

- **Action** (20 Hz) : variation des 7 consignes articulaires, au plus 0,06 rad par pas (1,2 rad/s). C'est la même interface que la Station (consignes de position).
- **Observation** (45) : positions et vitesses articulaires, position et orientation du TCP, cible, erreur, action précédente.
- **Cible** : pose du TCP pour une configuration aléatoire sans collision, donc **toujours atteignable**. On peut aussi imposer `options={'goal': [x, y, z]}` dans `reset`.
- **Récompense** : − erreur de position − erreur d'orientation (si activée) − variation d'action (fluidité) − taille d'action − proximité des butées ; **+10** quand la cible est tenue (1 cm, 0,1 rad, bras presque arrêté) ; **−10** et fin d'épisode à la moindre collision.
- **Randomisation** (sim-to-real) : gain et amortissement de chaque servo tirés entre ×0,7 et ×1,3 à chaque épisode.
- Épisodes de 100 pas (5 s). TCP = 10 cm devant le support de pince (entre les mors), configurable dans `model.py`.

## Les 3 gestes postaux (`env_postal.py`, une politique par geste)

| Geste | Départ | Objectif (exprimé sur la lettre) | Réussite |
|---|---|---|---|
| `grasp` | pose libre aléatoire, pince ouverte | pincer la lettre près d'un bord qui dépasse du distributeur, mâchoires perpendiculaires à la lettre | point de prise < 4 mm de la zone, axe < 10° |
| `present` | lettre tout juste sortie du distributeur | face du nom vers la caméra Kiwi (à 20–30 cm), lettre entière dans l'image, texte à un multiple de 90° | < 2 cm, face < 20°, rotation du texte < 10° |
| `insert` | lettre présentée à la caméra | point d'approche devant la fente, puis poussée bord long en premier | centre de la lettre 1,5 cm après la fente, inclinaison < 20°, biais < 35° |

Toute collision (bras, lettre, châssis, boîte aux lettres, sol) termine l'épisode. Les états de départ
viennent de `ik.py` : cinématique inverse avec collisions, calculée une fois et mise en cache dans `assets/pools.npz`
(60 prises valides, 38 poses de présentation).

```bash
rl_arm/.venv/bin/python -m rl_arm.train --task grasp   --name grasp   --steps 3000000 --envs 5 --threads 3
rl_arm/.venv/bin/python -m rl_arm.train --task present --name present --steps 3000000 --envs 5 --threads 3
rl_arm/.venv/bin/python -m rl_arm.train --task insert  --name insert  --steps 3000000 --envs 5 --threads 3
rl_arm/.venv/bin/python -m rl_arm.watch grasp                       # en direct
MUJOCO_GL=egl rl_arm/.venv/bin/python -m rl_arm.evaluate rl_arm/runs/present/best_model.zip --gif /tmp/kiwi.gif --camera kiwi
```

### Ce que l'étude d'atteignabilité a montré (avant entraînement)

- **Prise** : impossible si la lettre ne dépasse que de 4 cm (le corps de la pince touche la porte). Avec **8 cm qui dépassent**,
  la seule prise faisable est **par le petit côté +x**, doigts le long de la lettre. La paume de la pince est à ~1 cm derrière
  le point de prise : on ne peut pincer que près d'un bord.
- **Présentation** : avec cette prise, la lettre est présentée **verticalement**. Il faut **tourner l'image de 90° avant l'OCR**
  (à signaler pour `ocr_base.py`). Lettre entière dans l'image à partir de ~22 cm de la caméra.
- **Insertion** : une fente **droit devant** n'est presque jamais atteignable sans collision. La meilleure zone trouvée est
  **sur le côté du robot (+x), à ~24 cm du bras, fente à 36 cm du sol**, avec une entrée oblique (≤ 35°) et légèrement inclinée (≤ 20°).
  Les mâchoires (7 cm de haut) ne passent pas dans une fente de 6 cm : on pousse la lettre aux 2/3, puis on la lâche.

Toutes ces valeurs (lettre 12 × 9 cm, sortie du distributeur, caméra, boîte) sont dans `tasks.py`, marquées `MEASURE`.

## Modèles sauvegardés

`rl_arm/models/` contient les meilleures politiques au 15/11 (grasp, present, insert, reach_pos) et leurs résultats :
voir [models/RESULTS.md](models/RESULTS.md). Elles atteignent la bonne position mais n'orientent pas encore
la lettre ou la pince (0 % de réussite pour l'instant).

```bash
rl_arm/.venv/bin/python -m rl_arm.evaluate rl_arm/models/present.zip --viewer --episodes 5
```

## Limites actuelles et suite

- Paramètres physiques non identifiés (gain des servos, frottements, retard de communication).
- Lâcher de la lettre et chute dans la boîte non simulés (la prise est une liaison rigide).
- À comparer au planificateur IK + Ruckig de `arm_control/` sur les mêmes cibles.
- Avant tout essai réel : bras calibré (`arm_control/COMMISSIONING.md`), couche de sécurité (butées, vitesse max) entre la politique et la Station, base immobile.
- Le STEP (170 Mo) est trop gros pour Git sans LFS. Les maillages générés (`assets/robot/`, ~8 Mo) peuvent être partagés à la place.
