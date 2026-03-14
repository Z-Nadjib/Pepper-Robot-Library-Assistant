#!/usr/bin/env python3
"""
visual_occupancy_map_node.py
────────────────────────────
Carte d'occupation 2D (log-odds) construite par fusion de deux sources RGB-D :

  Source 1 — /camera/depth/augmented  (Image 32FC1, mètres)
    Image de profondeur produite par yolo_preprocessing_node (trous inpaintés,
    zones dynamiques masquées). Chaque frame est sous-échantillonnée selon un
    stride configurable, puis chaque pixel valide est back-projeté en 3D via
    les intrinsèques de la caméra depth. Le nuage résultant est transformé dans
    le repère odom (TF2) et projeté dans la grille. Cette source couvre la
    structure complète de la scène : murs, sol, obstacles statiques.

  Source 2 — /vslam/semantic_cloud  (PointCloud2, coordonnées odom)
    Nuage dense produit par semantic_cloud_node à partir des masques de
    segmentation YOLO. Les points sont déjà dans le repère odom (pas de TF
    requis ici). Cette source cible spécifiquement les objets identifiés
    (tables, chaises, étagères, …) et reçoit un poids log-odds plus élevé
    car sa précision géométrique est supérieure.

Les deux sources mettent à jour la même grille log-odds. Un ray-casting
Bresenham optionnel marque les cellules libres entre la caméra et chaque
point occupé, ce qui améliore la cohérence de la carte en zones dégagées.

Topics entrée :
  /camera/depth/augmented                  (sensor_msgs/Image 32FC1)
  /pepper_robot/camera/depth/camera_info   (sensor_msgs/CameraInfo, one-shot)
  /vslam/semantic_cloud                    (sensor_msgs/PointCloud2)
  /tf

Topics sortie :
  /vslam/map                               (nav_msgs/OccupancyGrid)
  /vslam/map/debug_points                  (sensor_msgs/Image, optionnel)
"""

import os
import threading
import datetime
import struct

import numpy as np
import cv2

import rclpy
import rclpy.duration
import rclpy.time
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, CameraInfo, PointCloud2
from nav_msgs.msg import OccupancyGrid, MapMetaData
from geometry_msgs.msg import Pose
from cv_bridge import CvBridge
from std_srvs.srv import Trigger

import tf2_ros
from tf2_ros import TransformException
from ament_index_python.packages import get_package_share_directory

_SENSOR_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
)


class VisualOccupancyMapNode(Node):
    """
    Noeud ROS 2 de cartographie d'occupation par fusion RGBD + sémantique.

    Maintient une grille log-odds 2D mise à jour à chaque frame depth
    et à chaque nuage sémantique reçu. Publie périodiquement l'OccupancyGrid
    résultante pour Nav2 ou RViz. Supporte la sauvegarde PGM/YAML via service
    ROS, timer automatique ou touche 's' au clavier.
    """

    def __init__(self):
        super().__init__('visual_occupancy_map_node')

        # ── Paramètres grille ─────────────────────────────────────────────
        self.declare_parameter('resolution',  0.05)
        self.declare_parameter('width',       400)
        self.declare_parameter('height',      400)
        self.declare_parameter('origin_x',   -10.0)
        self.declare_parameter('origin_y',   -10.0)

        # ── Paramètres log-odds ───────────────────────────────────────────
        self.declare_parameter('l_occ',    2.0)
        self.declare_parameter('l_free',  -0.4)
        self.declare_parameter('l_min',   -5.0)
        self.declare_parameter('l_max',    5.0)

        # ── Paramètres filtrage 3D ────────────────────────────────────────
        self.declare_parameter('h_min',      0.1)
        self.declare_parameter('h_max',      2.2)
        self.declare_parameter('depth_min',  0.3)
        self.declare_parameter('depth_max',  5.0)

        # ── Paramètres RGBD dense ─────────────────────────────────────────
        # stride=4 → ~1/16 des pixels ; diminuer pour plus de densité
        self.declare_parameter('rgbd_stride',    4)
        # pondération l_occ pour le RGBD (moins fort que le sémantique)
        self.declare_parameter('rgbd_l_occ',     1.2)

        # ── Paramètres comportement ───────────────────────────────────────
        self.declare_parameter('map_frame',      'odom')
        self.declare_parameter('publish_rate',   1.0)
        self.declare_parameter('publish_debug',  True)
        self.declare_parameter('use_raycasting', True)
        self.declare_parameter('map_save_dir',   '')
        self.declare_parameter('map_auto_save',  15.0)

        res      = self.get_parameter('resolution').value
        width    = int(self.get_parameter('width').value)
        height   = int(self.get_parameter('height').value)
        origin_x = self.get_parameter('origin_x').value
        origin_y = self.get_parameter('origin_y').value

        self.l_occ  = self.get_parameter('l_occ').value
        self.l_free = self.get_parameter('l_free').value
        self.l_min  = self.get_parameter('l_min').value
        self.l_max  = self.get_parameter('l_max').value

        self.h_min     = self.get_parameter('h_min').value
        self.h_max     = self.get_parameter('h_max').value
        self.depth_min = self.get_parameter('depth_min').value
        self.depth_max = self.get_parameter('depth_max').value

        self.rgbd_stride = int(self.get_parameter('rgbd_stride').value)
        self.rgbd_l_occ  = self.get_parameter('rgbd_l_occ').value

        self.map_frame      = self.get_parameter('map_frame').value
        pub_rate            = self.get_parameter('publish_rate').value
        self.pub_debug      = self.get_parameter('publish_debug').value
        self.use_raycasting = self.get_parameter('use_raycasting').value

        map_save_dir   = self.get_parameter('map_save_dir').value
        auto_save_rate = self.get_parameter('map_auto_save').value
        if not map_save_dir:
            pkg_share    = get_package_share_directory('pepper_slam_navigation')
            map_save_dir = os.path.join(pkg_share, 'resource', 'map')
        session_ts        = datetime.datetime.now().strftime('session_%Y%m%d_%H%M%S')
        self.map_save_dir = os.path.join(map_save_dir, session_ts)
        os.makedirs(self.map_save_dir, exist_ok=True)
        self.save_counter = 0

        # ── Grille log-odds ───────────────────────────────────────────────
        self.res      = res
        self.width    = width
        self.height   = height
        self.origin_x = origin_x
        self.origin_y = origin_y
        self.log_odds = np.zeros((height, width), dtype=np.float32)

        # ── Métadonnées OccupancyGrid ─────────────────────────────────────
        origin_pose = Pose()
        origin_pose.position.x    = origin_x
        origin_pose.position.y    = origin_y
        origin_pose.orientation.w = 1.0
        self.map_meta            = MapMetaData()
        self.map_meta.resolution = res
        self.map_meta.width      = width
        self.map_meta.height     = height
        self.map_meta.origin     = origin_pose

        # ── Intrinsèques caméra depth ─────────────────────────────────────
        self.K            = None    # matrice 3×3
        self.camera_frame = None   # nom du frame TF

        # ── TF2 ───────────────────────────────────────────────────────────
        self.tf_buffer   = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.bridge      = CvBridge()
        self.frame_count = 0

        # ── Subscribers ───────────────────────────────────────────────────
        # CameraInfo one-shot : intrinsèques + frame_id
        self.create_subscription(
            CameraInfo,
            '/pepper_robot/camera/depth/camera_info',
            self._cam_info_cb, 1)

        # Source 1 — depth dense RGBD (image augmentée après YOLO)
        self.create_subscription(
            Image,
            '/camera/depth/augmented',
            self._depth_cb,
            qos_profile=_SENSOR_QOS)

        # Source 2 — nuage sémantique (objets YOLO, déjà dans odom)
        self.create_subscription(
            PointCloud2,
            '/vslam/semantic_cloud',
            self._cloud_cb, 10)

        # ── Publishers ────────────────────────────────────────────────────
        self.map_pub = self.create_publisher(OccupancyGrid, '/vslam/map', 1)
        if self.pub_debug:
            self.debug_pub = self.create_publisher(Image, '/vslam/map/debug_points', 5)

        self.create_timer(1.0 / pub_rate, self._publish_map)

        # ── Service save_map ──────────────────────────────────────────────
        self.create_service(Trigger, '/vslam/save_map', self._save_map_srv)
        if auto_save_rate > 0.0:
            self.create_timer(auto_save_rate, self._save_map)

        # ── Thread clavier (touche 's' → save) ───────────────────────────
        threading.Thread(target=self._keyboard_listener, daemon=True).start()

        self.get_logger().info(
            f'VisualOccupancyMapNode prêt — fusion RGBD + Sémantique\n'
            f'  /camera/depth/augmented  (stride={self.rgbd_stride})\n'
            f'  /vslam/semantic_cloud    (PointCloud2 odom)\n'
            f'  Grille     : {width}×{height} @ {res}m/cell\n'
            f'  Hauteur    : [{self.h_min}, {self.h_max}] m\n'
            f'  Depth range: [{self.depth_min}, {self.depth_max}] m\n'
            f'  Raycasting : {self.use_raycasting}\n'
            f'  Session    : {self.map_save_dir}'
        )

    # ══════════════════════════════════════════════════════════════════════
    #  CAMERA INFO
    # ══════════════════════════════════════════════════════════════════════

    def _cam_info_cb(self, msg: CameraInfo):
        """Récupère les intrinsèques et le frame TF de la caméra depth (one-shot)."""
        if self.K is None:
            self.K            = np.array(msg.k).reshape(3, 3)
            self.camera_frame = msg.header.frame_id.lstrip('/')
            self.get_logger().info(
                f'Intrinsèques depth reçus | frame={self.camera_frame}\n{self.K}'
            )

    # ══════════════════════════════════════════════════════════════════════
    #  SOURCE 1 — DEPTH DENSE RGBD
    # ══════════════════════════════════════════════════════════════════════

    def _depth_cb(self, msg: Image):
        """
        Back-projection de l'image depth augmentée vers la grille log-odds.

        Les pixels sont sous-échantillonnés par stride (paramètre rgbd_stride)
        pour conserver des performances temps-réel. Chaque pixel valide est
        back-projeté en 3D (repère caméra) via les intrinsèques K, puis
        transformé dans le repère odom via TF2 avant projection dans la grille.
        Cette source reçoit un l_occ plus faible (rgbd_l_occ) que le nuage
        sémantique car elle inclut aussi le sol et les zones peu pertinentes.
        """
        if self.K is None or self.camera_frame is None:
            return

        # TF odom → camera depth
        R_wc, t_wc = self._lookup_tf(self.camera_frame)
        if R_wc is None:
            return

        # Décodage depth → float32 mètres
        depth = self._decode_depth(msg)
        if depth is None:
            return

        fx = self.K[0, 0];  fy = self.K[1, 1]
        cx = self.K[0, 2];  cy = self.K[1, 2]

        # Grille de pixels régulière sous-échantillonnée par stride
        rows = np.arange(0, depth.shape[0], self.rgbd_stride)
        cols = np.arange(0, depth.shape[1], self.rgbd_stride)
        vv, uu = np.meshgrid(rows, cols, indexing='ij')   # vv=ligne, uu=colonne
        vv = vv.ravel();  uu = uu.ravel()

        ds = depth[vv, uu].astype(np.float32)
        valid = (ds > self.depth_min) & (ds < self.depth_max) & np.isfinite(ds)
        if not valid.any():
            return

        uu_v = uu[valid];  vv_v = vv[valid];  ds_v = ds[valid]

        # Back-projection vectorisée → repère caméra
        Xc = (uu_v.astype(np.float32) - cx) * ds_v / fx
        Yc = (vv_v.astype(np.float32) - cy) * ds_v / fy
        Zc = ds_v
        pts_cam   = np.stack([Xc, Yc, Zc], axis=1)

        # Transformation → repère odom
        pts_world = (R_wc @ pts_cam.T).T + t_wc   # N × 3

        # Filtre hauteur
        h_ok = (pts_world[:, 2] > self.h_min) & (pts_world[:, 2] < self.h_max)
        pts_ok = pts_world[h_ok]
        if len(pts_ok) == 0:
            return

        gxs, gys = self._pts_to_grid(pts_ok)
        in_g = (gxs >= 0) & (gxs < self.width) & (gys >= 0) & (gys < self.height)

        # Mise à jour log-odds avec le l_occ spécifique RGBD (plus léger)
        np.add.at(self.log_odds, (gys[in_g], gxs[in_g]), self.rgbd_l_occ)
        np.clip(self.log_odds, self.l_min, self.l_max, out=self.log_odds)

        if self.use_raycasting:
            cx0, cy0 = self._world_to_grid(t_wc[0], t_wc[1])
            self._do_raycasting(cx0, cy0, gxs[in_g], gys[in_g])

    # ══════════════════════════════════════════════════════════════════════
    #  SOURCE 2 — NUAGE SÉMANTIQUE (YOLO)
    # ══════════════════════════════════════════════════════════════════════

    def _cloud_cb(self, msg: PointCloud2):
        """
        Intègre le nuage sémantique dans la grille log-odds.

        Les points proviennent de semantic_cloud_node qui a déjà effectué
        la back-projection et la transformation TF. Ils sont donc directement
        en coordonnées odom. On leur applique le l_occ principal (plus élevé
        que le RGBD) car leur localisation est plus précise : ils correspondent
        exclusivement à des surfaces d'objets identifiés par YOLO.
        """
        pts = self._unpack_cloud(msg)
        if pts is None or len(pts) == 0:
            return

        # Filtre hauteur (Z dans odom ≈ hauteur sol)
        h_ok   = (pts[:, 2] > self.h_min) & (pts[:, 2] < self.h_max)
        pts_ok = pts[h_ok]
        if len(pts_ok) == 0:
            return

        gxs, gys = self._pts_to_grid(pts_ok)
        in_g = (gxs >= 0) & (gxs < self.width) & (gys >= 0) & (gys < self.height)

        # l_occ sémantique = fort (objets bien identifiés par YOLO)
        np.add.at(self.log_odds, (gys[in_g], gxs[in_g]), self.l_occ)
        np.clip(self.log_odds, self.l_min, self.l_max, out=self.log_odds)

        if self.use_raycasting and self.camera_frame is not None:
            R_wc, t_wc = self._lookup_tf(self.camera_frame)
            if t_wc is not None:
                cx0, cy0 = self._world_to_grid(t_wc[0], t_wc[1])
                self._do_raycasting(cx0, cy0, gxs[in_g], gys[in_g])

        self.frame_count += 1
        if self.pub_debug:
            self._publish_debug(gxs[in_g], gys[in_g])

        if self.frame_count % 50 == 0:
            n_occ  = int(np.sum(self.log_odds >  0.5))
            n_free = int(np.sum(self.log_odds < -0.5))
            self.get_logger().info(
                f'[map] frames={self.frame_count} | '
                f'sem_pts={len(pts_ok)} | '
                f'occupées={n_occ} | libres={n_free} cells'
            )

    # ══════════════════════════════════════════════════════════════════════
    #  RAY-CASTING
    # ══════════════════════════════════════════════════════════════════════

    def _do_raycasting(self, cx0: int, cy0: int,
                       gxs: np.ndarray, gys: np.ndarray):
        """
        Marque les cellules libres entre la caméra et chaque point occupé.

        Pour chaque cellule (gx1, gy1) de la liste, trace un segment discret
        (Bresenham) depuis l'origine caméra (cx0, cy0) et décrémente le
        log-odds de chaque cellule traversée (signe l_free < 0). La liste
        est sous-échantillonnée pour limiter le coût CPU.
        """
        if not self._in_grid(cx0, cy0):
            return
        step = max(1, len(gxs) // 200)
        for gx1, gy1 in zip(gxs[::step], gys[::step]):
            for bx, by in self._bresenham(cx0, cy0, int(gx1), int(gy1)):
                if not self._in_grid(bx, by):
                    break
                self.log_odds[by, bx] = np.clip(
                    self.log_odds[by, bx] + self.l_free,
                    self.l_min, self.l_max
                )

    # ══════════════════════════════════════════════════════════════════════
    #  DEBUG
    # ══════════════════════════════════════════════════════════════════════

    def _publish_debug(self, gxs: np.ndarray, gys: np.ndarray):
        """
        Publie une image de debug sur /vslam/map/debug_points.

        La grille log-odds est convertie en probabilités puis rendue en
        niveaux de gris BGR. Les cellules issues du nuage sémantique
        reçues dans ce cycle sont surimprimées en vert.
        """
        try:
            prob = 1.0 - 1.0 / (1.0 + np.exp(self.log_odds))
            gray = (prob * 255).astype(np.uint8)
            dbg  = np.stack([gray, gray, gray], axis=-1)

            step = max(1, len(gxs) // 300)
            for gx, gy in zip(gxs[::step], gys[::step]):
                if self._in_grid(int(gx), int(gy)):
                    dbg[int(gy), int(gx)] = (0, 255, 0)

            cv2.putText(dbg,
                        f'F{self.frame_count} sem={len(gxs)}pts',
                        (6, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)

            out = self.bridge.cv2_to_imgmsg(dbg, encoding='bgr8')
            self.debug_pub.publish(out)
        except Exception as e:
            self.get_logger().error(f'Debug publish: {e}')

    # ══════════════════════════════════════════════════════════════════════
    #  PUBLICATION CARTE
    # ══════════════════════════════════════════════════════════════════════

    def _publish_map(self):
        """
        Convertit la grille log-odds en OccupancyGrid et la publie.

        Les cellules dont |log-odds| < 0.1 sont marquées inconnues (-1).
        Les autres sont converties en probabilités [0, 100] via la fonction
        sigmoïde inverse du log-odds.
        """
        grid = OccupancyGrid()
        grid.header.stamp    = self.get_clock().now().to_msg()
        grid.header.frame_id = self.map_frame
        grid.info            = self.map_meta

        prob = 1.0 - 1.0 / (1.0 + np.exp(self.log_odds))
        data        = np.full((self.height, self.width), -1, dtype=np.int8)
        known       = np.abs(self.log_odds) > 0.1
        data[known] = np.clip((prob[known] * 100).astype(np.int8), 0, 100)

        grid.data = data.flatten().tolist()
        self.map_pub.publish(grid)

    # ══════════════════════════════════════════════════════════════════════
    #  SAUVEGARDE MAP (PGM + YAML)
    # ══════════════════════════════════════════════════════════════════════

    def _keyboard_listener(self):
        """
        Thread daemon d'écoute clavier.
        Appuyer sur 's' déclenche une sauvegarde immédiate de la carte.
        Silencieux si stdin n'est pas un vrai terminal (cas launch file).
        """
        import sys, tty, termios
        try:
            fd  = sys.stdin.fileno()
            old = termios.tcgetattr(fd)
            tty.setraw(fd)
            try:
                while True:
                    if sys.stdin.read(1).lower() == 's':
                        self._save_map()
            finally:
                termios.tcsetattr(fd, termios.TCSADRAIN, old)
        except Exception:
            pass

    def _save_map_srv(self, _request, response):
        """Callback du service /vslam/save_map (std_srvs/Trigger)."""
        path = self._save_map()
        response.success = path is not None
        response.message = path if path else 'Erreur lors de la sauvegarde'
        return response

    def _save_map(self):
        """
        Sauvegarde la carte courante au format PGM P5 + YAML (compatible Nav2).

        Chaque sauvegarde crée une paire de fichiers numérotée dans le dossier
        de session. Les seuils d'occupation (0.65) et de libre (0.196) suivent
        la convention standard de nav2_map_server.
        """
        try:
            self.save_counter += 1
            ts        = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
            stem      = f'{self.save_counter:04d}_{ts}'
            pgm_name  = f'{stem}.pgm'
            yaml_name = f'{stem}.yaml'
            pgm_path  = os.path.join(self.map_save_dir, pgm_name)
            yaml_path = os.path.join(self.map_save_dir, yaml_name)

            prob = 1.0 - 1.0 / (1.0 + np.exp(self.log_odds))
            img  = np.full((self.height, self.width), 205, dtype=np.uint8)  # 205 = inconnu
            img[prob > 0.65]  = 0      # occupé  → noir (0)
            img[prob < 0.196] = 254    # libre   → blanc (254)

            with open(pgm_path, 'wb') as f:
                f.write(f'P5\n{self.width} {self.height}\n255\n'.encode())
                f.write(img.tobytes())

            with open(yaml_path, 'w') as f:
                f.write(
                    f'image: {pgm_name}\n'
                    f'resolution: {self.res}\n'
                    f'origin: [{self.origin_x}, {self.origin_y}, 0.0]\n'
                    f'negate: 0\n'
                    f'occupied_thresh: 0.65\n'
                    f'free_thresh: 0.196\n'
                )
            self.get_logger().info(f'[save_map] {pgm_path}')
            return yaml_path
        except Exception as e:
            self.get_logger().error(f'[save_map] {e}')
            return None

    # ══════════════════════════════════════════════════════════════════════
    #  UTILITAIRES
    # ══════════════════════════════════════════════════════════════════════

    def _lookup_tf(self, child_frame: str):
        """
        Récupère la transformation odom → child_frame depuis TF2.

        Retourne (R_wc, t_wc) où R_wc est la matrice de rotation 3×3 et
        t_wc le vecteur de translation 3D, tous deux en coordonnées odom.
        Retourne (None, None) si la transformation n'est pas disponible.
        """
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame, child_frame,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.0)
            )
        except TransformException as e:
            self.get_logger().warn(
                f'TF {self.map_frame}→{child_frame}: {e}',
                throttle_duration_sec=5.0
            )
            return None, None
        q = tf.transform.rotation
        t = tf.transform.translation
        x, y, z, w = q.x, q.y, q.z, q.w
        R = np.array([
            [1 - 2*(y*y + z*z),   2*(x*y - w*z),   2*(x*z + w*y)],
            [    2*(x*y + w*z), 1 - 2*(x*x + z*z),  2*(y*z - w*x)],
            [    2*(x*z - w*y),   2*(y*z + w*x), 1 - 2*(x*x + y*y)],
        ])
        return R, np.array([t.x, t.y, t.z])

    def _decode_depth(self, msg: Image):
        """
        Décode un message Image depth en tableau numpy float32 en mètres.
        Gère les encodages 16UC1/16SC1 (mm → m) et 32FC1 (déjà en mètres).
        """
        try:
            raw = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
            if msg.encoding in ('16UC1', '16SC1'):
                return raw.astype(np.float32) / 1000.0
            return raw.astype(np.float32)
        except Exception as e:
            self.get_logger().error(f'Decode depth: {e}')
            return None

    def _pts_to_grid(self, pts: np.ndarray):
        """
        Projette un tableau de points 3D monde (N×3) en indices de grille.

        Applique la transformation : gx = (x - origin_x) / resolution
        Les indices retournés peuvent être hors grille, l'appelant est
        responsable du filtrage avec _in_grid.
        """
        gxs = ((pts[:, 0] - self.origin_x) / self.res).astype(int)
        gys = ((pts[:, 1] - self.origin_y) / self.res).astype(int)
        return gxs, gys

    @staticmethod
    def _unpack_cloud(msg: PointCloud2):
        """
        Désérialise un PointCloud2 XYZ float32 en tableau numpy (N, 3).

        Lit les champs x, y, z à offset 0, 4, 8 dans chaque point (little-endian).
        Les points contenant NaN ou inf sont filtrés avant retour.
        Retourne None si le message est vide ou mal formé.
        """
        if msg.point_step < 12 or msg.width == 0:
            return None
        n    = msg.width * msg.height
        step = msg.point_step
        raw  = bytes(msg.data)
        pts  = []
        for i in range(n):
            base = i * step
            x, y, z = struct.unpack_from('<fff', raw, base)
            pts.append((x, y, z))
        arr   = np.array(pts, dtype=np.float32)
        valid = np.isfinite(arr).all(axis=1)
        return arr[valid]

    def _world_to_grid(self, wx, wy):
        """Convertit une position monde (wx, wy) en indice de cellule grille."""
        return (int((wx - self.origin_x) / self.res),
                int((wy - self.origin_y) / self.res))

    def _in_grid(self, gx, gy):
        """Vérifie qu'un indice (gx, gy) est à l'intérieur de la grille."""
        return 0 <= gx < self.width and 0 <= gy < self.height

    @staticmethod
    def _bresenham(x0, y0, x1, y1):
        """
        Algorithme de Bresenham : liste des cellules (x, y) sur le segment.

        Le point final (x1, y1) est exclu pour ne pas marquer libre la
        cellule occupée elle-même. Retourne une liste vide si x0==x1 et y0==y1.
        """
        cells = []
        dx, dy = abs(x1 - x0), abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy
        x, y = x0, y0
        while True:
            cells.append((x, y))
            if x == x1 and y == y1:
                break
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                x   += sx
            if e2 < dx:
                err += dx
                y   += sy
        return cells[:-1]


def main(args=None):
    rclpy.init(args=args)
    node = VisualOccupancyMapNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
