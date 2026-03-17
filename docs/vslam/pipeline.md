# Vue d'ensemble du pipeline

<div class="node-meta">
  <div class="node-meta-item"><strong>Noeuds actifs</strong>4 nœuds ROS 2</div>
  <div class="node-meta-item"><strong>Source</strong>Rosbag / Pepper (NAOqi)</div>
  <div class="node-meta-item"><strong>Sortie</strong>Grille d'occupation 0.05 m/cell</div>
</div>

---

## Architecture complète

![Architecture générale du pipeline V-SLAM](../assets/images/architecture_vslam.png)

---

## Flux de topics

Le tableau suivant liste toutes les communications inter-noeuds :

| Topic | Type | Producteur | Consommateur(s) |
|-------|------|-----------|-----------------|
| `/pepper_robot/camera/front/image_raw` | `sensor_msgs/Image` | Rosbag | `yolo_preprocessing` |
| `/pepper_robot/camera/depth/image_raw` | `sensor_msgs/Image` | Rosbag | `yolo_preprocessing` |
| `/pepper_robot/camera/depth/camera_info` | `sensor_msgs/CameraInfo` | Rosbag | `landmarks_vslam`, `semantic_cloud`, `visual_occupancy_map` |
| `/tf` | `tf2_msgs/TFMessage` | Rosbag | `tf_to_odom`, `semantic_cloud`, `visual_occupancy_map` |
| `/odom` | `nav_msgs/Odometry` | `tf_to_odom` | `scale_estimator` |
| `/camera/masked/image_raw` | `sensor_msgs/Image` | `yolo_preprocessing` | `landmarks_vslam` |
| `/camera/depth/augmented` | `sensor_msgs/Image` | `yolo_preprocessing` | `semantic_cloud`, `visual_occupancy_map` |
| `/camera/seg_mask` | `sensor_msgs/Image` | `yolo_preprocessing` | `semantic_cloud` |
| `/vslam/pose_raw` | `geometry_msgs/PoseStamped` | `landmarks_vslam` | `scale_estimator` |
| `/vslam/odom` | `nav_msgs/Odometry` | `scale_estimator` | `visual_occupancy_map` |
| `/vslam/scale` | `std_msgs/Float64` | `scale_estimator` | *(monitoring)* |
| `/vslam/semantic_cloud` | `sensor_msgs/PointCloud2` | `semantic_cloud` | `visual_occupancy_map` |
| `/vslam/map` | `nav_msgs/OccupancyGrid` | `visual_occupancy_map` | RViz, Navigation |

---

## Lancement

```bash title="Lancer le pipeline complet"
ros2 launch pepper_slam_navigation vslam_launch.xml \
    bag_path:=/chemin/vers/bag \
    yolo_model:=yolov8n-seg.pt
```



---

## Ordre de démarrage des noeuds

!!! warning "Dépendances d'initialisation"
    Certains noeuds attendent un premier message de calibration avant de démarrer.
    L'ordre de démarrage dans `vslam_launch.xml` respecte ces dépendances.

```
1. Rosbag player          → fournit tous les topics bruts + horloge simulée
2. tf_to_odom_node        → extrait /odom depuis le TF du bag
3. yolo_preprocessing_node → traite RGB+Depth (attend CameraInfo une fois)
4. landmarks_vslam_node   → démarre après réception de CameraInfo
5. scale_estimator_node   → fusionne /vslam/pose_raw + /odom
6. vslam_trajectory_node  → consomme /vslam/odom
7. semantic_cloud_node    → attend CameraInfo depth + TF valide
8. visual_occupancy_map_node → fusionne depth augmenté + nuage sémantique
9. RViz                   → visualisation
```
