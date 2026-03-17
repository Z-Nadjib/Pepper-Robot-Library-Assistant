# Nuage sémantique — `semantic_cloud_node`

<div class="node-meta">
  <div class="node-meta-item"><strong>Fichier</strong>vslam_boumeh/semantic_cloud_node.py</div>
  <div class="node-meta-item"><strong>Entry point</strong>semantic_cloud_node</div>
  <div class="node-meta-item"><strong>Rôle</strong>Rétro-projection RGB-D dense</div>
  <div class="node-meta-item"><strong>Sortie</strong>PointCloud2 (repère odom)</div>
</div>

!!! success "Remerciements"
    Ce module de rétro-projection n'aurait jamais vu le jour sans le cours de **Réalité Augmentée** de **M. Gilles SIMON** — qui nous a appris à projeter des points dans l'espace bien avant qu'on sache pourquoi on en avait besoin. Merci M. Simon, le robot se souvient de vous à chaque pixel back-projeté.

---

## Rôle

Génère un **nuage de points 3D dense** en rétro-projetant les pixels de profondeur correspondant aux objets détectés par YOLO (masque sémantique). Ce nuage est exprimé dans le repère `odom` et sert d'entrée haute-confiance pour la carte d'occupation.

---

## Topics

=== "Souscriptions"

    | Topic | Type | Description |
    |-------|------|-------------|
    | `/camera/depth/augmented` | `sensor_msgs/Image` (32FC1) | Profondeur augmentée en mètres |
    | `/camera/seg_mask` | `sensor_msgs/Image` (mono8) | Masque binaire des obstacles YOLO |
    | `/pepper_robot/camera/depth/camera_info` | `sensor_msgs/CameraInfo` | Intrinsèques depth (une fois) |

=== "Publications"

    | Topic | Type | Description |
    |-------|------|-------------|
    | `/vslam/semantic_cloud` | `sensor_msgs/PointCloud2` | Nuage 3D dans le repère `odom` |
    | `/vslam/debug/semantic` | `sensor_msgs/Image` | Visualisation debug |

---

## Paramètres

| Paramètre | Défaut | Description |
|-----------|--------|-------------|
| `stride` | `3` | Sous-échantillonnage (1=tous les pixels) |
| `depth_min` | `0.3` m | Profondeur minimale valide |
| `depth_max` | `5.0` m | Profondeur maximale valide |
| `map_frame` | `odom` | Repère de sortie |
| `sync_slop` | `0.15` s | Tolérance de synchronisation des messages |
| `publish_debug` | `True` | Activer la visualisation |

---

## Visualisation

![Nuage de points sémantique généré](../../assets/images/pointcloud_sementique.png){ style="display: block; margin: 0 auto; width: 85%;" }

---

## Algorithme — Rétro-projection

Pour chaque pixel \((u, v)\) dans le masque sémantique avec profondeur \(Z\) valide :

$$
X = \frac{(u - c_x) \cdot Z}{f_x}, \qquad Y = \frac{(v - c_y) \cdot Z}{f_y}, \qquad Z = Z
$$

où \((f_x, f_y, c_x, c_y)\) sont les paramètres intrinsèques de la caméra depth.

Le point \((X, Y, Z)\) est ensuite transformé du repère caméra vers le repère `odom` via TF2.

```mermaid
flowchart TD
    DEPTH["/camera/depth/augmented"] --> SYNC["message_filters\nApproximateTimeSynchronizer"]
    MASK["/camera/seg_mask"] --> SYNC
    SYNC --> FILTER["Filtrage pixels masqués\n+ stride + range [0.3, 5.0] m"]
    FILTER --> BACKPROJ["Rétro-projection\n(u,v,Z) → (X,Y,Z) caméra"]
    BACKPROJ --> TF2["Transformation TF2\ncamera → odom"]
    TF2 --> PC2["/vslam/semantic_cloud\n(PointCloud2 XYZ)"]
    style PC2 fill:#7c4dff22,stroke:#7c4dff
```

---

## Dépendances

```mermaid
flowchart LR
    YOLO["yolo_preprocessing_node"] -->|"/camera/depth/augmented"| SC["semantic_cloud_node"]
    YOLO -->|"/camera/seg_mask"| SC
    BAG["Rosbag"] -->|"/depth/camera_info (once)"| SC
    TF["TF tree (odom→camera_depth)"] --> SC
    SC -->|"/vslam/semantic_cloud"| MAP["visual_occupancy_map_node"]
    style SC fill:#7c4dff22,stroke:#7c4dff
```
