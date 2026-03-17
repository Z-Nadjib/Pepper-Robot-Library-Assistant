# Carte d'occupation — `visual_occupancy_map_node`

<div class="node-meta">
  <div class="node-meta-item"><strong>Fichier</strong>vslam_boumeh/visual_occupancy_map_node.py</div>
  <div class="node-meta-item"><strong>Entry point</strong>visual_occupancy_map_node</div>
  <div class="node-meta-item"><strong>Algorithme</strong>Log-odds dual-source</div>
  <div class="node-meta-item"><strong>Sortie</strong>OccupancyGrid 0.05 m/cell</div>
</div>

---

## Rôle

Construit la **carte 2D d'occupation** en fusionnant deux sources d'information par représentation log-odds, avec lancer de rayons pour marquer l'espace libre. Produit une carte compatible Nav2/ROS 2.

---

## Topics

=== "Souscriptions"

    | Topic | Type | Description |
    |-------|------|-------------|
    | `/camera/depth/augmented` | `sensor_msgs/Image` (32FC1) | Profondeur dense (source 1) |
    | `/vslam/semantic_cloud` | `sensor_msgs/PointCloud2` | Nuage sémantique (source 2) |
    | `/pepper_robot/camera/depth/camera_info` | `sensor_msgs/CameraInfo` | Intrinsèques depth |
    | `/tf` | — | Transformations `odom → camera_depth` |

=== "Publications"

    | Topic | Type | Description |
    |-------|------|-------------|
    | `/vslam/map` | `nav_msgs/OccupancyGrid` | Grille d'occupation finale |
    | `/vslam/map/debug_points` | `sensor_msgs/Image` | Visualisation de la grille |

=== "Services"

    | Service | Type | Description |
    |---------|------|-------------|
    | `/vslam/save_map` | `std_srvs/Trigger` | Sauvegarde PGM + YAML |

---

## Paramètres

### Grille

| Paramètre | Valeur | Description |
|-----------|--------|-------------|
| `resolution` | `0.05` m/cell | Résolution spatiale |
| `width` / `height` | `400` cells | Taille de la grille (20m × 20m) |
| `origin_x` / `origin_y` | `−10.0` m | Origine dans le monde |

### Log-odds

| Paramètre | Valeur | Signification |
|-----------|--------|---------------|
| `l_occ` | `2.0` | Incrément occupation (nuage sémantique) |
| `rgbd_l_occ` | `1.2` | Incrément occupation (RGBD brut) |
| `l_free` | `−0.4` | Incrément espace libre |
| `l_min` | `−5.0` | Saturation libre |
| `l_max` | `+5.0` | Saturation occupé |

### Filtres

| Paramètre | Valeur | Description |
|-----------|--------|-------------|
| `h_min` | `0.1` m | Hauteur min pour garder un point |
| `h_max` | `2.2` m | Hauteur max (exclut le plafond) |
| `rgbd_stride` | `4` | Sous-échantillonnage source RGBD |
| `use_raycasting` | `True` | Activer le lancer de rayons |

---

## Architecture de fusion

```mermaid
flowchart TD
    subgraph S1["Source 1 — RGBD Dense (poids faible)"]
        D["/camera/depth/augmented"] --> BP1["Rétro-projection\nstride=4 → ~1/16 pixels"]
        BP1 --> TF1["TF2: camera → odom"]
        TF1 --> H1["Filtre hauteur\n[0.1, 2.2] m"]
        H1 --> LOG1["log-odds += l_occ_rgbd (1.2)"]
    end

    subgraph S2["Source 2 — Nuage sémantique (poids fort)"]
        C["/vslam/semantic_cloud"] --> H2["Filtre hauteur\n[0.1, 2.2] m"]
        H2 --> LOG2["log-odds += l_occ (2.0)"]
    end

    LOG1 --> GRID["Grille log-odds\n400×400 cells"]
    LOG2 --> GRID

    GRID --> RAY["Lancer de rayons\n(Bresenham)\nlog-odds += l_free (−0.4)"]
    RAY --> CONV["Conversion → OccupancyGrid\n0=libre, 100=occupé, −1=inconnu"]
    CONV --> PUB["/vslam/map"]

    style S1   fill:#00e5ff11,stroke:#00e5ff44
    style S2   fill:#7c4dff22,stroke:#7c4dff
    style PUB  fill:#7c4dff22,stroke:#7c4dff
```

---

## Log-odds → OccupGrid

$$
p(m_i) = 1 - \frac{1}{1 + e^{l(m_i)}}
$$

| Condition | Valeur publiée | Signification |
|-----------|----------------|---------------|
| \(l(m_i) > 0.1\) | `100` | Occupé |
| \(l(m_i) < -0.1\) | `0` | Libre |
| \(\|l(m_i)\| \leq 0.1\) | `−1` | Inconnu |

---

## Visualisation

![Grille d'occupation générée](../../assets/images/occup_grid.png){ style="display: block; margin: 0 auto; width: 85%;" }

---

## Sauvegarde de la carte

```bash title="Sauvegarde manuelle via service ROS"
ros2 service call /vslam/save_map std_srvs/srv/Trigger
```

La carte est sauvegardée automatiquement toutes les **15 secondes** dans :

```
resource/map/session_YYYYMMDD_HHMMSS/
├── map.pgm    # Image PGM (0=occupé, 254=libre, 205=inconnu)
└── map.yaml   # Métadonnées Nav2-compatibles
```

```yaml title="Format map.yaml"
image: map.pgm
resolution: 0.05
origin: [-10.0, -10.0, 0.0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
```
