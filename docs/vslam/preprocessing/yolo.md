# YOLO Preprocessing — `yolo_preprocessing_node`

<div class="node-meta">
  <div class="node-meta-item"><strong>Fichier</strong>processing/yolo_preprocessing.py</div>
  <div class="node-meta-item"><strong>Entry point</strong>yolo_preprocessing_node</div>
  <div class="node-meta-item"><strong>Modèle</strong>YOLOv8n-seg</div>
  <div class="node-meta-item"><strong>Sorties</strong>3 topics en une inférence</div>
</div>

---

## Rôle

Effectue une **inférence YOLO unique** par frame pour produire simultanément trois sorties :

1. Image RGB avec les **personnes masquées** (pour l'odométrie visuelle)
2. Image de profondeur **augmentée** — personnes supprimées + obstacles texturés
3. **Masque binaire** des obstacles (pour le nuage sémantique)

---

## Topics

=== "Souscriptions"

    | Topic | Type | Description |
    |-------|------|-------------|
    | `/pepper_robot/camera/front/image_raw` | `sensor_msgs/Image` (BGR8) | Image RGB brute |
    | `/pepper_robot/camera/depth/image_raw` | `sensor_msgs/Image` | Profondeur brute (16UC1 ou 32FC1) |
    | `/pepper_robot/camera/depth/camera_info` | `sensor_msgs/CameraInfo` | Dimensions depth (une fois) |

=== "Publications"

    | Topic | Type | Description |
    |-------|------|-------------|
    | `/camera/masked/image_raw` | `sensor_msgs/Image` (BGR8) | Personnes zéroïsées |
    | `/camera/depth/augmented` | `sensor_msgs/Image` (32FC1) | Depth personnes=0, obstacles texturés |
    | `/camera/seg_mask` | `sensor_msgs/Image` (mono8) | Masque binaire obstacles |
    | `/camera/debug/image_raw` | `sensor_msgs/Image` (BGR8) | Overlay de visualisation |

---

## Paramètres

| Paramètre | Défaut | Description |
|-----------|--------|-------------|
| `model_path` | `yolov8n-seg.pt` | Poids YOLO |
| `confidence` | `0.45` | Seuil de confiance de détection |
| `noise_sigma` | `0.02` | Intensité du bruit gaussien synthétique |
| `sync_slop` | `0.15` s | Tolérance synchronisation RGB-Depth |
| `publish_debug` | `True` | Activer le topic debug |

---

## Classes YOLO utilisées

| Groupe | Classes COCO | Traitement |
|--------|-------------|------------|
| Personnes | `0` (person) | Masquage — pixels mis à zéro |
| Obstacles | `56–73` (chaise, table, laptop, livre…) | Texturation synthétique |

---

## Visualisation des sorties

### Détection YOLO brute

![Détection YOLO — personnes et obstacles](../../assets/images/seg.png){ style="display: block; margin: 0 auto; width: 85%;" }

L'inférence YOLOv8-seg produit les masques d'instance pour chaque objet détecté. Les personnes (classe 0) et les obstacles statiques (classes 56–73) sont différenciés avant tout traitement.

---

### Segmentation multiclasse

![Segmentation sémantique — masques par classe](../../assets/images/seg_sem.png){ style="display: block; margin: 0 auto; width: 85%;" }

Les masques sont séparés par catégorie : les personnes sont isolées pour être supprimées du flux RGB, les obstacles statiques sont conservés pour la texturation. Chaque instance reçoit un traitement distinct selon sa classe.

---

### Depth filtré par segmentation

![Profondeur RGBD filtrée par les masques sémantiques](../../assets/images/rgbd_filtre_seg.png){ style="display: block; margin: 0 auto; width: 85%;" }

La carte de profondeur après application des masques : les pixels correspondant aux personnes sont mis à zéro, les pixels des obstacles reçoivent la texture synthétique (gradient + damier + bruit). C'est ce flux `/camera/depth/augmented` qui alimente la cartographie.

---

## Pipeline de traitement

```mermaid
flowchart TD
    RGB["/camera/front/image_raw"] --> SYNC["ApproximateTimeSynchronizer\nslop=0.15s"]
    DEPTH["/camera/depth/image_raw"] --> SYNC

    SYNC --> YOLO["YOLOv8n-seg\nInférence unique"]

    YOLO --> P["Personnes\n(classe 0)"]
    YOLO --> O["Obstacles\n(classes 56–73)"]

    P -->|"mask = 0"| MRGB["/camera/masked/image_raw\nPersonnes supprimées"]
    P -->|"depth = 0"| MDEPTH["depth partielle"]

    O -->|"texture synthétique"| TDEPTH["depth augmentée"]
    O -->|"mask = 255"| SMASK["/camera/seg_mask"]

    MDEPTH --> MERGE["Fusion depth"]
    TDEPTH --> MERGE
    MERGE --> ADEPTH["/camera/depth/augmented"]

    style MRGB   fill:#7c4dff22,stroke:#7c4dff
    style ADEPTH fill:#7c4dff22,stroke:#7c4dff
    style SMASK  fill:#7c4dff22,stroke:#7c4dff
```

---

## Texture synthétique des obstacles

Pour permettre à ORB de détecter des features sur les surfaces planes (tables, bureaux), chaque instance obstacle reçoit une **texture synthétique** :

```python
# Profondeur de référence : médiane des pixels valides du masque
z_ref = np.median(depth[mask > 0])

# Gradient linéaire sur la surface de l'objet
gradient = np.linspace(-0.05, 0.05, width)

# Patron en damier 8×8 pixels
checker = ((u // 8 + v // 8) % 2) * 0.02

# Bruit gaussien
noise = np.random.normal(0, noise_sigma, shape)

# Texture finale (clampée à ±0.25m autour de z_ref)
depth_augmented = np.clip(z_ref + gradient + checker + noise,
                          z_ref - 0.25, z_ref + 0.25)
```

!!! tip "Pourquoi cette texture ?"
    ORB nécessite des **variations d'intensité locales** pour détecter des corners.
    Les surfaces uniformes (murs blancs, tables) ne produisent aucune feature.
    Le damier + gradient crée des discontinuités stables entre frames.
