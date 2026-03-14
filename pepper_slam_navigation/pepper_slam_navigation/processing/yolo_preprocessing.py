#!/usr/bin/env python3
"""
yolo_preprocessing.py
──────────────────────
Nœud YOLO de prétraitement : une seule inférence par frame pour deux sorties.

  Sortie 1 — /camera/masked/image_raw  (BGR)
    Personnes masquées (pixels → 0) pour que ORB/vSLAM ne les tracke pas.

  Sortie 2 — /camera/depth/augmented  (32FC1 mètres)
    a) Personnes   → depth mis à 0 (invalide pour le nœud de carte)
    b) Obstacles   → texture synthétique injectée PAR INSTANCE (damier + gradient + bruit)
       (table, laptop, clavier, réfrigérateur, chaise, canapé, écran, …)
       → surfaces détectables par ORB → objets visibles dans la map

  Sortie 3 — /camera/debug/image_raw  (BGR, optionnel)
    Overlay : rouge = personnes masquées, vert = obstacles texturés.

Topics entrée :
  /pepper_robot/camera/front/image_raw    (sensor_msgs/Image BGR)
  /pepper_robot/camera/depth/image_raw    (sensor_msgs/Image 16UC1|32FC1)
  /pepper_robot/camera/depth/camera_info  (one-shot, pour les dimensions)

Topics sortie :
  /camera/masked/image_raw
  /camera/depth/augmented
  /camera/seg_mask
  /camera/debug/image_raw  (si publish_debug=true)
"""

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
import cv2
from ultralytics import YOLO
import message_filters

# Classes COCO à supprimer (masque RGB + depth = 0)
PERSON_CLASS = 0

# Classes COCO dont on injecte une texture synthétique dans le depth
# (par instance → chaque objet a sa propre profondeur de référence)
OBSTACLE_CLASSES = {
    56: 'chaise',
    59: 'lit',
    60: 'table',
    63: 'laptop',
    64: 'souris',
    66: 'clavier',
    68: 'micro-ondes',
    71: 'évier',
    73: 'livre',
}

_SENSOR_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
)


class YoloMaskingNode(Node):

    def __init__(self):
        super().__init__('yolo_masking_node')

        # ── Paramètres ────────────────────────────────────────────────────
        self.declare_parameter('model_path',     'yolov8n-seg.pt')
        self.declare_parameter('confidence',      0.45)
        self.declare_parameter('input_topic',    '/pepper_robot/camera/front/image_raw"')
        self.declare_parameter('depth_topic',    '/pepper_robot/camera/depth/image_raw')
        self.declare_parameter('dep_info_topic', '/pepper_robot/camera/depth/camera_info')
        self.declare_parameter('output_topic',   '/camera/masked/image_raw')
        self.declare_parameter('debug_topic',    '/camera/debug/image_raw')
        self.declare_parameter('noise_sigma',     0.02)
        self.declare_parameter('publish_debug',   True)
        self.declare_parameter('sync_slop',       0.15)

        model_path     = self.get_parameter('model_path').value
        self.conf      = self.get_parameter('confidence').value
        input_topic    = self.get_parameter('input_topic').value
        depth_topic    = self.get_parameter('depth_topic').value
        dep_info_top   = self.get_parameter('dep_info_topic').value
        output_topic   = self.get_parameter('output_topic').value
        debug_topic    = self.get_parameter('debug_topic').value
        self.sigma     = self.get_parameter('noise_sigma').value
        self.pub_debug = self.get_parameter('publish_debug').value
        sync_slop      = self.get_parameter('sync_slop').value

        # ── YOLO ──────────────────────────────────────────────────────────
        self.get_logger().info(f'Loading YOLO model: {model_path}')
        self.model  = YOLO(model_path)
        self.bridge = CvBridge()
        self.get_logger().info('YOLO model loaded.')

        # ── Taille depth (one-shot) ───────────────────────────────────────
        self.dep_wh = None
        self.create_subscription(CameraInfo, dep_info_top, self._dep_info_cb, 1)

        # ── Sync RGB + Depth ──────────────────────────────────────────────
        rgb_sub   = message_filters.Subscriber(self, Image, input_topic,  qos_profile=_SENSOR_QOS)
        depth_sub = message_filters.Subscriber(self, Image, depth_topic,  qos_profile=_SENSOR_QOS)
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [rgb_sub, depth_sub], queue_size=10, slop=sync_slop
        )
        self.sync.registerCallback(self._sync_cb)

        # ── Publishers ────────────────────────────────────────────────────
        self.pub_masked = self.create_publisher(Image, output_topic,               10)
        self.pub_aug    = self.create_publisher(Image, '/camera/depth/augmented',  10)
        self.pub_seg    = self.create_publisher(Image, '/camera/seg_mask',         10)
        if self.pub_debug:
            self.pub_dbg = self.create_publisher(Image, debug_topic, 10)

        self.frame_count   = 0
        self.masked_frames = 0

        self.get_logger().info(
            f'YoloMaskingNode ready.\n'
            f'  Input  : {input_topic}\n'
            f'  Depth  : {depth_topic}\n'
            f'  Output : {output_topic}\n'
            f'  Aug    : /camera/depth/augmented\n'
            f'  Debug  : {debug_topic} (enabled={self.pub_debug})\n'
            f'  Conf   : {self.conf}'
        )

    # _____________________________________________________________________ 

    def _dep_info_cb(self, msg: CameraInfo):
        if self.dep_wh is None:
            self.dep_wh = (msg.width, msg.height)

    def _sync_cb(self, rgb_msg: Image, depth_msg: Image):
        # ── Décoder ───────────────────────────────────────────────────────
        try:
            frame = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'RGB decode: {e}')
            return
        try:
            raw   = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough')
            depth = (raw.astype(np.float32) / 1000.0
                     if depth_msg.encoding in ('16UC1', '16SC1')
                     else raw.astype(np.float32))
        except Exception as e:
            self.get_logger().error(f'Depth decode: {e}')
            return

        rh, rw = frame.shape[:2]
        dh, dw = depth.shape[:2]

        # ── YOLO ──────────────────────────────────────────────────────────
        results = self.model(frame, conf=self.conf, verbose=False)

        person_mask_rgb  = np.zeros((rh, rw), dtype=bool)
        person_mask_dep  = np.zeros((dh, dw), dtype=bool)
        # Liste de masques depth par instance d'obstacle (pour injection par objet)
        obstacle_masks   = []   # chaque élément : np.ndarray (dh, dw) bool
        obstacle_all_dep = np.zeros((dh, dw), dtype=bool)  # union (debug)
        person_count     = 0
        obstacle_count   = 0

        if results and results[0].masks is not None:
            masks   = results[0].masks.data.cpu().numpy()
            classes = results[0].boxes.cls.cpu().numpy().astype(int)

            for i, cls_id in enumerate(classes):
                m_dep = (cv2.resize(masks[i], (dw, dh),
                                    interpolation=cv2.INTER_NEAREST) > 0.5)
                if cls_id == PERSON_CLASS:
                    m_rgb = (cv2.resize(masks[i], (rw, rh),
                                        interpolation=cv2.INTER_NEAREST) > 0.5)
                    person_mask_rgb |= m_rgb
                    person_mask_dep |= m_dep
                    person_count += 1
                elif cls_id in OBSTACLE_CLASSES:
                    obstacle_masks.append(m_dep)
                    obstacle_all_dep |= m_dep
                    obstacle_count += 1

        if person_count > 0:
            self.masked_frames += 1

        # ── Sortie 1 : RGB masqué ─────────────────────────────────────────
        masked_frame = frame.copy()
        masked_frame[person_mask_rgb] = 0
        try:
            out        = self.bridge.cv2_to_imgmsg(masked_frame, encoding='bgr8')
            out.header = rgb_msg.header
            self.pub_masked.publish(out)
        except Exception as e:
            self.get_logger().error(f'Publish masked: {e}')

        # ── Sortie 2 : depth augmentée ────────────────────────────────────
        depth_aug = depth.copy()
        depth_aug[person_mask_dep] = 0.0
        # Injection par instance : chaque objet garde sa propre profondeur
        for obs_mask in obstacle_masks:
            depth_aug = self._inject_obstacle_texture(depth_aug, obs_mask)
        try:
            out        = self.bridge.cv2_to_imgmsg(depth_aug, encoding='32FC1')
            out.header = depth_msg.header
            self.pub_aug.publish(out)
        except Exception as e:
            self.get_logger().error(f'Publish augmented: {e}')

        # ── Masque de segmentation (résolution depth) => semantic_cloud_node ─
        try:
            seg_out        = self.bridge.cv2_to_imgmsg(
                (obstacle_all_dep.astype(np.uint8) * 255), encoding='mono8')
            seg_out.header = depth_msg.header
            self.pub_seg.publish(seg_out)
        except Exception as e:
            self.get_logger().error(f'Publish seg_mask: {e}')

        self.frame_count += 1

        # ── Sortie 3 : debug ──────────────────────────────────────────────
        if self.pub_debug:
            self._publish_debug(frame, masked_frame, person_mask_rgb,
                                obstacle_all_dep, rw, rh,
                                person_count, obstacle_count, rgb_msg.header)

        if self.frame_count % 50 == 0:
            ratio = self.masked_frames / self.frame_count * 100
            self.get_logger().info(
                f'Frames: {self.frame_count} | '
                f'persons: {self.masked_frames} ({ratio:.1f}%) | '
                f'obstacles texturés: {obstacle_count}'
            )

    # ══════════════════════════════════════════════════════════════════════

    def _inject_obstacle_texture(self, depth: np.ndarray, obs_mask: np.ndarray) -> np.ndarray:
        """Injecte une texture synthétique (damier + gradient + bruit) sur un masque d'obstacle."""
        depth_out = depth.copy()
        ys, xs = np.where(obs_mask)
        if len(xs) == 0:
            return depth_out

        # Profondeur de référence = médiane des pixels valides dans le masque
        valid_in = obs_mask & (depth > 0.1) & np.isfinite(depth)
        if valid_in.any():
            d_ref = float(np.median(depth[valid_in]))
        else:
            # Fallback : bordure dilatée autour du masque
            kernel  = np.ones((15, 15), np.uint8)
            dilated = cv2.dilate(obs_mask.astype(np.uint8), kernel) > 0
            border  = dilated & ~obs_mask & (depth > 0.1) & np.isfinite(depth)
            d_ref   = float(np.median(depth[border])) if border.any() else 1.5

        x_min, x_max = xs.min(), xs.max()
        y_min, y_max = ys.min(), ys.max()
        span_x = max(x_max - x_min, 1)
        span_y = max(y_max - y_min, 1)

        gradient = 0.04 * (xs - x_min) / span_x + 0.03 * (ys - y_min) / span_y
        checker  = 0.018 * (((xs // 8) + (ys // 8)) % 2).astype(np.float32)
        noise    = np.random.normal(0.0, self.sigma, len(xs)).astype(np.float32)

        depth_out[ys, xs] = np.clip(
            d_ref + gradient + checker + noise,
            d_ref - 0.12, d_ref + 0.25
        ).astype(np.float32)
        return depth_out

    def _publish_debug(self, original, masked, person_mask_rgb, obstacle_mask_dep,
                       rw, rh, n_p, n_obs, header):
        dbg = original.copy()
        if person_mask_rgb.any():
            diff = (original.astype(int) - masked.astype(int))
            tint = np.zeros_like(original)
            tint[:, :, 2] = np.clip(diff.max(axis=2), 0, 255).astype(np.uint8)
            dbg = cv2.addWeighted(original, 0.6, tint, 0.8, 0)
        if obstacle_mask_dep.any():
            _dh, _dw = obstacle_mask_dep.shape
            obs_rgb = cv2.resize(obstacle_mask_dep.astype(np.uint8), (rw, rh),
                                 interpolation=cv2.INTER_NEAREST).astype(bool)
            ov = dbg.copy()
            ov[obs_rgb] = (0, 200, 0)
            dbg = cv2.addWeighted(dbg, 0.4, ov, 0.6, 0)
        cv2.putText(
            dbg,
            f'F{self.frame_count} | persons={n_p} (rouge) | obstacles={n_obs} (vert=texturé)',
            (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1
        )
        try:
            out        = self.bridge.cv2_to_imgmsg(dbg, encoding='bgr8')
            out.header = header
            self.pub_dbg.publish(out)
        except Exception as e:
            self.get_logger().error(f'Debug publish: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = YoloMaskingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down YoloMaskingNode.')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
