# Simulateur robot — `robot_simulator_node`

<div class="node-meta">
  <div class="node-meta-item"><strong>Fichier</strong>navigation/robot_simulator_node.py</div>
  <div class="node-meta-item"><strong>Entry point</strong>robot_simulator_node</div>
  <div class="node-meta-item"><strong>Modèle</strong>Unicycle (entraînement différentiel)</div>
  <div class="node-meta-item"><strong>Usage</strong>Test navigation sans robot physique</div>
</div>

---

## Rôle

Simule le comportement cinématique du robot Pepper pour **tester la navigation sans robot physique**. Il reçoit les commandes `/cmd_vel`, intègre le modèle unicycle, et publie `/odom` ainsi que le TF `odom → base_link` — rendant le reste du pipeline (navigation_node, RViz) complètement transparent à l'absence du vrai robot.

---

## Topics

=== "Souscriptions"

    | Topic | Type | Description |
    |-------|------|-------------|
    | `/cmd_vel` | `geometry_msgs/Twist` | Commandes de vitesse |

=== "Publications"

    | Topic | Type | Description |
    |-------|------|-------------|
    | `/odom` | `nav_msgs/Odometry` | Odométrie simulée |
    | `/tf` | `odom → base_link` | Transform pour RViz et les autres nœuds |

---

## Paramètres

| Paramètre | Défaut | Description |
|-----------|--------|-------------|
| `start_x` | `0.0` m | Position X initiale |
| `start_y` | `0.0` m | Position Y initiale |
| `start_yaw` | `0.0` rad | Cap initial |
| `sim_rate` | `20.0` Hz | Fréquence d'intégration |
| `verbose` | `True` | Affichage terminal (toutes les 0.5 s) |

---

## Modèle cinématique

Le simulateur utilise le **modèle unicycle** (robot à entraînement différentiel) :

$$
x_{t+1} = x_t + v \cdot \cos(\theta_t) \cdot \Delta t
$$

$$
y_{t+1} = y_t + v \cdot \sin(\theta_t) \cdot \Delta t
$$

$$
\theta_{t+1} = \theta_t + \omega \cdot \Delta t
$$

où $v$ est la vitesse linéaire (m/s) et $\omega$ la vitesse angulaire (rad/s) extraites de `/cmd_vel`.

---

## Affichage terminal

Avec `verbose=True`, le simulateur affiche l'état toutes les ~0.5 s :

```
[sim] →  cmd_vel: v=+0.120 m/s  w=+0.000 rad/s  │  pose: x=+1.234  y=+0.056  yaw=+0.1°
[sim] →  cmd_vel: v=+0.120 m/s  w=-0.050 rad/s  │  pose: x=+1.456  y=+0.067  yaw=-1.4°
[sim] ·  cmd_vel: v=+0.000 m/s  w=+0.000 rad/s  │  pose: x=+1.456  y=+0.067  yaw=-1.4°
```

Le symbole `→` indique que le robot est en mouvement, `·` qu'il est à l'arrêt.

---

## Pipeline de simulation

```mermaid
flowchart TD
    CMD["/cmd_vel\\n(Twist)"] --> CB["_cmd_vel_cb\\nmémorise (v, ω)"]
    TIMER["Timer 20 Hz"] --> STEP["_step()\\nintégration unicycle"]
    CB --> STEP
    STEP --> TF["TF broadcast\\nodom → base_link"]
    STEP --> ODOM["/odom\\n(nav_msgs/Odometry)"]
    STEP --> PRINT["Terminal (verbose)\\ntoutes les 10 steps"]

    style ODOM fill:#7c4dff22,stroke:#7c4dff
    style TF   fill:#00e5ff22,stroke:#00e5ff
```

---

## Utilisation

```bash title="Lancer le simulateur + navigation"
# Terminal 1 — simulateur
ros2 run pepper_slam_navigation robot_simulator_node

# Terminal 2 — navigation
ros2 run pepper_slam_navigation navigation_node \
    --ros-args -p map_yaml:=/path/to/navigation_map.yaml
```

Dans RViz :
1. Bouton **2D Pose Estimate** → cliquer sur la position de départ dans la carte
2. Bouton **2D Nav Goal** → cliquer sur la destination

Le simulateur répond aux commandes de `navigation_node` et met à jour la position visible dans RViz en temps réel.
