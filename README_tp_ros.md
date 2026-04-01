# tp_ros — Centrage Automatique dans une Arène

Ce package ROS fait naviguer un TurtleBot3 vers le **centre géométrique d'une arène rectangulaire** en utilisant uniquement le lidar. Le robot calcule sa position relative dans l'arène à partir des distances aux quatre murs, puis se déplace vers le centre. Il recommence automatiquement si l'arène ou le robot est déplacé.

---

## Principe de fonctionnement

Le robot lit les distances lidar dans les quatre directions (devant, derrière, gauche, droite) et calcule le décalage par rapport au centre de l'arène :

```
centre_x = (dist_devant - dist_derrière) / 2
centre_y = (dist_gauche  - dist_droite)  / 2
```

Si ce décalage dépasse un seuil d'incertitude (0.05 m), le robot envoie un goal au système de navigation pour se rapprocher du centre. L'opération se répète en boucle : si l'arène est déplacée ou si le robot est poussé, il recalcule et se recentre automatiquement.

---

## Architecture — Trois nœuds

```
/scan (lidar)
    |
    v
move_to_center        ← calcule le décalage, publie le goal
    |
    | /move_base_simple/goal
    v
point_and_shoot       ← convertit le goal en angle + distance
    |
    | /tourner  /avancer
    v
bouger                ← exécute les mouvements, expose les services
    |
    v
/cmd_vel              ← commandes envoyées au robot
```

### `bouger` (bouger.cpp)

Nœud de bas niveau. Reçoit des consignes de distance (`/avancer`) et d'angle (`/tourner`) et génère les commandes `Twist` sur `/cmd_vel`. Il expose deux services :

- `mvmt_en_cours` : retourne l'état courant du robot (position, angle, si en mouvement)
- `stop_bouger` : arrête le mouvement en cours et vide la file d'actions

Il intègre une protection anti-collision : si le lidar détecte un obstacle à moins de 0.30 m devant (±25°) ou derrière (±25°), il bloque le mouvement correspondant.

Les vitesses sont lues dynamiquement depuis le paramètre serveur :

```bash
rosparam set /vitesse_lineaire 0.1
rosparam set /vitesse_angulaire 0.1
```

### `point_and_shoot` (point_and_shoot.cpp)

Nœud intermédiaire. Reçoit un goal en coordonnées monde (`/move_base_simple/goal`), le convertit en angle à tourner puis en distance à parcourir, et envoie ces consignes à `bouger` via `/tourner` et `/avancer` dans cet ordre. Il attend que `bouger` soit libre avant d'envoyer la prochaine consigne. Il expose le service `stop_point_and_shoot` pour vider sa file de goals.

### `move_to_center` (move_to_center.cpp)

Nœud principal. Lit les distances lidar dans les quatre directions, calcule le décalage par rapport au centre de l'arène, convertit ce décalage en coordonnées monde (repère odom) et publie un goal sur `/move_base_simple/goal`. Il boucle à 2 Hz et surveille en permanence si le centre a été atteint ou perdu.

---

## Prérequis

- ROS Noetic
- TurtleBot3 (`turtlebot3_gazebo`, `turtlebot3_bringup`)
- Gazebo 11

---

## Build

```bash
cd ~/workspace
catkin_make
source devel/setup.bash
export TURTLEBOT3_MODEL=burger
```

---

## Lancement (simulation)

```bash
roslaunch tp_ros point_and_shoot.launch
```

Ce launch file démarre automatiquement :
- Le monde Gazebo `turtlebot3_stage_1` (arène carrée avec murs)
- Le nœud `bouger`
- Le nœud `point_and_shoot`
- Le nœud `move_to_center`

---

## Services ROS

| Service | Nœud | Description |
|---|---|---|
| `mvmt_en_cours` | `bouger` | Retourne position, angle et état du robot |
| `stop_bouger` | `bouger` | Arrête le mouvement et vide la file |
| `stop_point_and_shoot` | `point_and_shoot` | Vide la file de goals en attente |

### Définition du service `mvmt_en_cours`

```
# Requête
int8 duration       # durée de pause entre actions (secondes)
---
# Réponse
string etat         # "Avancer", "Tourner" ou "Rien"
int8 bouger         # 1 = en mouvement, 0 = libre
float64 x           # position X courante (repère odom)
float64 y           # position Y courante (repère odom)
float64 angle       # cap courant en radians (yaw)
```

---

## Paramètres

| Paramètre | Défaut | Description |
|---|---|---|
| `/vitesse_lineaire` | 0.1 m/s | Vitesse d'avance du robot |
| `/vitesse_angulaire` | 0.1 rad/s | Vitesse de rotation |
| `incertitudedistance` | 0.05 m | Seuil pour ignorer un écart de distance lidar |
| `incertitudeposition` | 0.05 m | Seuil pour considérer le centre atteint |

Les vitesses peuvent être modifiées sans relancer les nœuds :

```bash
rosparam set /vitesse_lineaire 0.15
rosparam set /vitesse_angulaire 0.2
```

---

## Comportement détaillé

1. Au démarrage, `move_to_center` attend que le lidar donne des mesures non nulles.
2. Il calcule le décalage `(pr.x, pr.y)` du robot par rapport au centre dans le repère robot.
3. Si le décalage est supérieur au seuil, il convertit ce point en repère odom et publie le goal.
4. `point_and_shoot` reçoit le goal, calcule l'angle à tourner et la distance à parcourir, les envoie séquentiellement à `bouger`.
5. `bouger` exécute les mouvements. Une fois libre, `move_to_center` recalcule.
6. Quand `|pr.x| < 0.05` et `|pr.y| < 0.05`, le centre est déclaré atteint. `stop_bouger` et `stop_point_and_shoot` sont appelés pour arrêter tout mouvement.
7. Si le robot est ensuite déplacé hors du centre (arène bougée ou poussée), le cycle recommence automatiquement.

---

## Notes importantes

- Le calcul du centre suppose une **arène rectangulaire avec des murs parallèles**. Si l'arène est de forme irrégulière ou si des obstacles internes sont présents, le calcul peut être faussé.
- La fréquence de boucle de `move_to_center` est de **2 Hz**. Entre chaque itération, le robot peut avoir bougé, ce qui est pris en compte via le service `mvmt_en_cours` qui retourne la position courante.
- Si le lidar retourne 0 pour toutes les directions (robot hors arène ou lidar non initialisé), `move_to_center` attend sans envoyer de goal.
- Ce projet est **simulation uniquement** — il utilise `turtlebot3_stage_1.launch` qui nécessite Gazebo.
