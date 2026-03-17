# Odométrie visuelle — `landmarks_vslam_node`

<div class="node-meta">
  <div class="node-meta-item"><strong>Fichier</strong>vslam_boumeh/landmarks_vslam_node.py</div>
  <div class="node-meta-item"><strong>Entry point</strong>landmarks_vslam_node</div>
  <div class="node-meta-item"><strong>Algorithme</strong>ORB + Matrice Essentielle</div>
  <div class="node-meta-item"><strong>Sortie</strong>Pose à échelle arbitraire</div>
</div>

---

## Rôle

Ce nœud implémente l'**odométrie visuelle monoculaire** : il estime le déplacement de la caméra entre deux frames consécutifs en utilisant les features ORB et la géométrie épipolaire.

!!! warning "Échelle arbitraire"
    Ce nœud produit une translation dont la **norme est normalisée à 1**. La pose est dans des **unités arbitraires** et doit être mise à l'échelle par [`scale_estimator_node`](scale_estimator.md).

---

## Visualisation

![Appariement de landmarks ORB entre deux frames](../../assets/images/landmark.png){ style="display: block; margin: 0 auto; width: 85%;" }

---

## Topics

=== "Souscriptions"

    | Topic | Type | Description |
    |-------|------|-------------|
    | `/camera/masked/image_raw` | `sensor_msgs/Image` (BGR8) | Image RGB avec personnes masquées |
    | `/pepper_robot/camera/front/camera_info` | `sensor_msgs/CameraInfo` | Intrinsèques caméra (reçu une seule fois) |

=== "Publications"

    | Topic | Type | Description |
    |-------|------|-------------|
    | `/vslam/pose_raw` | `geometry_msgs/PoseStamped` | Pose courante (échelle arbitraire) |
    | `/vslam/trajectory_raw` | `nav_msgs/Path` | Trajectoire accumulée (non mise à l'échelle) |
    | `/vslam/debug/matches` | `sensor_msgs/Image` | Visualisation des matches ORB (si activé) |

---

## Paramètres

| Paramètre | Défaut | Description |
|-----------|--------|-------------|
| `input_topic` | `/camera/masked/image_raw` | Topic image d'entrée |
| `camera_info_topic` | `/pepper_robot/camera/front/camera_info` | Topic calibration |
| `max_features` | `2000` | Nombre max de features ORB par frame |
| `min_matches` | `20` | Matches minimum pour valider un frame |
| `lowe_ratio` | `0.75` | Seuil du ratio test de Lowe |
| `publish_debug` | `True` | Activer la visualisation des matches |

---


## Algorithme

```mermaid
flowchart TD
    IMG["Image RGB masquée (t)"] --> ORB["ORB.detectAndCompute\n2000 features max"]
    ORB --> BFM["BFMatcher\n(distance Hamming)"]
    BFM --> LOWE["Lowe ratio test\nd1/d2 < 0.75"]
    LOWE -->|"< min_matches"| SKIP["Frame ignoré\n(pas assez de matches)"]
    LOWE -->|"≥ min_matches"| E["findEssentialMat\n(RANSAC, threshold=1.0px)"]
    E --> DECOMP["recoverPose\n→ (R, t)  avec ‖t‖=1"]
    DECOMP --> ACCUM["Accumulation SE(3)\nT_global = T_prev · ΔT"]
    ACCUM --> PUB["/vslam/pose_raw\n/vslam/trajectory_raw"]

    style SKIP fill:#ff444422,stroke:#ff4444
    style PUB  fill:#7c4dff22,stroke:#7c4dff
```

### Détail de l'accumulation

La pose globale est maintenue comme une matrice de transformation homogène :

$$
\mathbf{T}_t = \mathbf{T}_{t-1} \cdot \begin{pmatrix} \mathbf{R}_t & \mathbf{t}_t \\ \mathbf{0} & 1 \end{pmatrix}
$$

La position publiée est extraite de la 4ème colonne de \(\mathbf{T}_t\), la rotation est convertie en quaternion.

---

## Dépendances

```mermaid
flowchart LR
    YOLO["yolo_preprocessing_node"] -->|"/camera/masked/image_raw"| LM["landmarks_vslam_node"]
    BAG["Rosbag"] -->|"/camera_info (once)"| LM
    LM -->|"/vslam/pose_raw"| SCALE["scale_estimator_node"]
    style LM fill:#7c4dff22,stroke:#7c4dff
```
