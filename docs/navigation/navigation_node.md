# Navigation autonome — `navigation_node`

<div class="node-meta">
  <div class="node-meta-item"><strong>Fichier</strong>navigation/navigation_node.py</div>
  <div class="node-meta-item"><strong>Entry point</strong>navigation_node</div>
  <div class="node-meta-item"><strong>Algorithme</strong>A* + contrôleur proportionnel</div>
  <div class="node-meta-item"><strong>Localisation</strong>Odométrie open-loop</div>
</div>

---

## Rôle

Nœud central de navigation autonome pour le robot Pepper. Il charge une **carte d'occupation statique** (PGM/YAML), se localise à l'aide de l'odométrie publiée sur `/odom`, planifie un chemin via **A\*** et suit ce chemin avec un **contrôleur proportionnel** (cap + vitesse).

Aucune dépendance à Nav2 — la planification, la localisation et le contrôle sont dans un seul nœud.

---

## Interaction RViz

| Bouton RViz | Topic | Effet |
|-------------|-------|-------|
| **2D Pose Estimate** | `/initialpose` | Définit la pose initiale du robot dans la carte |
| **2D Nav Goal** | `/goal_pose` | Déclenche la planification A* et le suivi de chemin |

---

## Topics

=== "Souscriptions"

    | Topic | Type | Description |
    |-------|------|-------------|
    | `/odom` | `nav_msgs/Odometry` | Pose courante intégrée |
    | `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | Recalage pose initiale (RViz) |
    | `/goal_pose` | `geometry_msgs/PoseStamped` | Goal de navigation (RViz) |
    | `/nav_mux/teleop_active` | `std_msgs/Bool` | Safety mux — téléop prioritaire |

=== "Publications"

    | Topic | Type | Description |
    |-------|------|-------------|
    | `/cmd_vel` | `geometry_msgs/Twist` | Commandes moteur |
    | `/map` | `nav_msgs/OccupancyGrid` | Carte statique (Transient Local) |
    | `/navigation/path` | `nav_msgs/Path` | Chemin planifié (visualisation RViz) |
    | `/navigation/status` | `std_msgs/String` | État lisible du nœud |

---

## Paramètres

### Carte

| Paramètre | Défaut | Description |
|-----------|--------|-------------|
| `map_yaml` | `config/map.yaml` | Chemin du YAML de la carte |
| `inflation_radius` | `0.40` m | Rayon de dilatation des obstacles pour la planification |

### Contrôleur

| Paramètre | Défaut | Description |
|-----------|--------|-------------|
| `control_rate` | `10.0` Hz | Fréquence de la boucle de contrôle |
| `goal_tolerance` | `0.20` m | Distance d'arrivée au goal |
| `linear_speed` | `0.15` m/s | Vitesse linéaire maximale |
| `angular_speed` | `0.25` rad/s | Vitesse angulaire maximale |
| `heading_gain` | `1.20` | Gain proportionnel cap |
| `waypoint_dist` | `0.30` m | Distance de passage au waypoint suivant |
| `accel_linear` | `0.05` m/s/step | Rampe d'accélération linéaire |
| `accel_angular` | `0.04` rad/s/step | Rampe d'accélération angulaire |
| `dead_zone_v` | `0.005` m/s | Seuil mort vitesse linéaire |
| `dead_zone_w` | `0.010` rad/s | Seuil mort vitesse angulaire |

---

## Machine d'état

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> PLANNING : goal reçu
    PLANNING --> FOLLOWING : chemin trouvé
    PLANNING --> FAILED : aucun chemin
    FOLLOWING --> ARRIVED : dist_goal < goal_tol
    FOLLOWING --> IDLE : nouveau /initialpose
    ARRIVED --> IDLE : nouveau goal
    FAILED --> IDLE : nouveau goal
```

---

## Planification A*

```mermaid
flowchart TD
    GOAL["/goal_pose reçu"] --> W2C["world_to_cell\\n(robot_x, robot_y) → (row, col)"]
    W2C --> FREE{"Départ/Goal\\ndans obstacle ?"}
    FREE -->|"oui"| NEAREST["nearest_free()\\nrecherche rayon 20 cells"]
    FREE -->|"non"| HEAP["Initialisation open_heap"]
    NEAREST --> HEAP
    HEAP --> ASTAR["A* 8-connexe\\nheuristique octile (Chebyshev)"]
    ASTAR -->|"chemin trouvé"| SIMPLIFY["Simplification\\n1 point / N (≤80 waypoints)"]
    ASTAR -->|"échec"| FAIL["État FAILED"]
    SIMPLIFY --> FOLLOW["État FOLLOWING"]
    style FAIL fill:#ff444422,stroke:#ff4444
    style FOLLOW fill:#7c4dff22,stroke:#7c4dff
```

**Heuristique octile** (grille 8-connexe) :

$$
h(n) = \max(\Delta r, \Delta c) + (\sqrt{2} - 1) \cdot \min(\Delta r, \Delta c)
$$

Le coût diagonal est $\sqrt{2} \approx 1.414$ contre $1.0$ pour les déplacements cardinaux.

---

## Contrôleur de suivi

```mermaid
flowchart TD
    WP["Waypoint actif (wx, wy)"] --> ERR["Erreur de cap\\nδ = atan2(dy, dx) − yaw"]
    ERR --> V["v_target = v_max · max(0, cos(δ))"]
    ERR --> W["w_target = clamp(kp_h · δ, ±w_max)"]
    V --> RAMP["Rate limiter\\n(rampe ±accel)"]
    W --> RAMP
    RAMP --> DZ["Dead-zone\\n|cmd| < seuil → 0"]
    DZ --> TWIST["/cmd_vel\\n(Twist)"]
    style TWIST fill:#7c4dff22,stroke:#7c4dff
```

Le contrôleur **ralentit automatiquement** quand le cap est incorrect (`cos(δ)` → 0 quand `δ → 90°`) et tourne sur place si nécessaire. La rampe d'accélération protège les moteurs de Pepper contre les à-coups.

---

## Safety Mux

Quand `teleop.py` envoie `True` sur `/nav_mux/teleop_active` :

1. Le nœud s'arrête immédiatement (`_stop()`)
2. La boucle de contrôle ne publie plus sur `/cmd_vel`
3. À la reprise (`False`), la navigation reprend au waypoint en cours

---

## Dépendances

```mermaid
flowchart LR
    MAP["navigation_map.pgm\\n(Map_Solidifier)"] --> NAV["navigation_node"]
    ODOM["/odom"] --> NAV
    RVIZ["RViz\\n(2D Pose / 2D Goal)"] --> NAV
    MUX["/nav_mux/teleop_active\\n(teleop.py)"] --> NAV
    NAV -->|"/cmd_vel"| ROBOT["Pepper"]
    NAV -->|"/navigation/path"| RVIZ
    style NAV fill:#7c4dff22,stroke:#7c4dff
```
