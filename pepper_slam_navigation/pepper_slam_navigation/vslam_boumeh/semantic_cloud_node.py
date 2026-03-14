#!/usr/bin/env python3
"""
semantic_cloud_node.py
──────────────────────
Génère un nuage de points 3D DENSE à partir des pixels des objets sémantiques
(masques YOLO) dans l'image de profondeur augmentée.

Tous les pixels du masque de segmentation sont back-projetés en 3D
(sous-échantillonnés par stride pour limiter le volume).
→ couverture complète de chaque objet (table, laptop, chaise, …)
→ envoyé à visual_occupancy_map_node via /vslam/semantic_cloud

Pipeline par frame :
  1. Reçoit /camera/seg_mask        (mono8, résolution depth)
  2. Reçoit /camera/depth/augmented (32FC1, mètres)
  3. Pour chaque pixel masqué : lit depth, back-projection vectorisée
  4. Transform TF → frame odom
  5. Publie PointCloud2 + image debug

Topics entrée :
  /camera/depth/augmented                (sensor_msgs/Image 32FC1)
  /camera/seg_mask                       (sensor_msgs/Image mono8)
  /pepper_robot/camera/depth/camera_info (sensor_msgs/CameraInfo, one-shot)

Topics sortie :
  /vslam/semantic_cloud  (sensor_msgs/PointCloud2) → visual_occupancy_map_node
  /vslam/debug/semantic  (sensor_msgs/Image, optionnel)
"""

import rclpy
import rclpy.duration
import rclpy.time
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, CameraInfo, PointCloud2, PointField
from cv_bridge import CvBridge
import cv2
import numpy as np
import message_filters
import tf2_ros

_SENSOR_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
)


class SemanticCloudNode(Node):

    def __init__(self):
        super().__init__('semantic_cloud_node')

        self.declare_parameter('stride',        3)    # sous-échantillonnage (1=tous les pixels)
        self.declare_parameter('depth_min',     0.3)
        self.declare_parameter('depth_max',     5.0)
        self.declare_parameter('map_frame',    'odom')
        self.declare_parameter('publish_debug', True)
        self.declare_parameter('sync_slop',     0.15)

        self.stride    = int(self.get_parameter('stride').value)
        self.depth_min = self.get_parameter('depth_min').value
        self.depth_max = self.get_parameter('depth_max').value
        self.map_frame = self.get_parameter('map_frame').value
        self.pub_debug = self.get_parameter('publish_debug').value
        sync_slop      = self.get_parameter('sync_slop').value

        self.K            = None
        self.camera_frame = None
        self.bridge       = CvBridge()

        self.tf_buffer   = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Intrinsèques caméra depth (one-shot)
        self.create_subscription(
            CameraInfo,
            '/pepper_robot/camera/depth/camera_info',
            self._cam_info_cb, 1
        )

        # Sync depth augmentée + masque sémantique
        depth_sub = message_filters.Subscriber(
            self, Image, '/camera/depth/augmented', qos_profile=_SENSOR_QOS)
        seg_sub   = message_filters.Subscriber(
            self, Image, '/camera/seg_mask',        qos_profile=_SENSOR_QOS)

        self.sync = message_filters.ApproximateTimeSynchronizer(
            [depth_sub, seg_sub], queue_size=10, slop=sync_slop
        )
        self.sync.registerCallback(self._sync_cb)

        self.cloud_pub = self.create_publisher(PointCloud2, '/vslam/semantic_cloud', 10)
        if self.pub_debug:
            self.debug_pub = self.create_publisher(Image, '/vslam/debug/semantic', 5)

        self.frame_count = 0
        self.get_logger().info(
            f'SemanticCloudNode prêt — mode dense\n'
            f'  stride={self.stride} | depth=[{self.depth_min},{self.depth_max}]m\n'
            f'  /camera/depth/augmented + /camera/seg_mask → /vslam/semantic_cloud'
        )

    # ══════════════════════════════════════════════════════════════════════

    def _cam_info_cb(self, msg: CameraInfo):
        if self.K is None:
            self.K = np.array(msg.k).reshape(3, 3)
            self.camera_frame = msg.header.frame_id.lstrip('/')
            self.get_logger().info(
                f'Depth camera info | frame={self.camera_frame}\n{self.K}'
            )

    def _sync_cb(self, depth_msg: Image, seg_msg: Image):
        if self.K is None or self.camera_frame is None:
            return

        try:
            raw  = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough')
            depth = (raw.astype(np.float32) / 1000.0
                     if depth_msg.encoding in ('16UC1', '16SC1')
                     else raw.astype(np.float32))
            seg_raw  = self.bridge.imgmsg_to_cv2(seg_msg, desired_encoding='mono8')
            seg_mask = seg_raw > 127
        except Exception as e:
            self.get_logger().error(f'Decode: {e}')
            return

        if not seg_mask.any():
            return

        # TF caméra depth → odom
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame, self.camera_frame,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.0)
            )
        except Exception:
            return

        q = tf.transform.rotation
        t = tf.transform.translation
        R = self._quat_to_rot(q.x, q.y, q.z, q.w)
        T = np.array([t.x, t.y, t.z])

        # ── Pixels sémantiques sous-échantillonnés ────────────────────────
        fx = self.K[0, 0];  fy = self.K[1, 1]
        cx = self.K[0, 2];  cy = self.K[1, 2]

        ys, xs = np.where(seg_mask)
        if len(xs) == 0:
            return

        sel  = np.arange(0, len(xs), self.stride)
        ys_s = ys[sel];  xs_s = xs[sel]

        ds = depth[ys_s, xs_s].astype(np.float32)
        valid = (ds >= self.depth_min) & (ds <= self.depth_max) & np.isfinite(ds)
        if not valid.any():
            return

        ys_v = ys_s[valid];  xs_v = xs_s[valid];  ds_v = ds[valid]

        # ── Back-projection vectorisée ────────────────────────────────────
        Xc = (xs_v.astype(np.float32) - cx) * ds_v / fx
        Yc = (ys_v.astype(np.float32) - cy) * ds_v / fy
        Zc = ds_v

        pts_cam   = np.stack([Xc, Yc, Zc], axis=1)   # N × 3
        pts_world = (R @ pts_cam.T).T + T              # N × 3

        self._publish_cloud(pts_world, depth_msg.header)

        if self.pub_debug:
            self._publish_debug(depth, seg_mask, xs_v, ys_v, ds_v)

        self.frame_count += 1
        if self.frame_count % 50 == 0:
            self.get_logger().info(
                f'[semantic_cloud] frame={self.frame_count} | '
                f'pts={len(pts_world)} (mask={seg_mask.sum()}px stride={self.stride})'
            )

    # ══════════════════════════════════════════════════════════════════════

    def _quat_to_rot(self, qx, qy, qz, qw) -> np.ndarray:
        return np.array([
            [1 - 2*(qy**2 + qz**2),  2*(qx*qy - qw*qz),  2*(qx*qz + qw*qy)],
            [2*(qx*qy + qw*qz),  1 - 2*(qx**2 + qz**2),  2*(qy*qz - qw*qx)],
            [2*(qx*qz - qw*qy),  2*(qy*qz + qw*qx),  1 - 2*(qx**2 + qy**2)],
        ])

    def _publish_cloud(self, pts: np.ndarray, header):
        data = pts.astype(np.float32).tobytes()
        fields = [
            PointField(name='x', offset=0,  datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4,  datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8,  datatype=PointField.FLOAT32, count=1),
        ]
        cloud = PointCloud2()
        cloud.header.stamp    = header.stamp
        cloud.header.frame_id = self.map_frame
        cloud.height          = 1
        cloud.width           = len(pts)
        cloud.fields          = fields
        cloud.is_bigendian    = False
        cloud.point_step      = 12
        cloud.row_step        = 12 * len(pts)
        cloud.data            = data
        cloud.is_dense        = True
        self.cloud_pub.publish(cloud)

    def _publish_debug(self, depth: np.ndarray, seg_mask: np.ndarray,
                       xs_v: np.ndarray, ys_v: np.ndarray, ds_v: np.ndarray):
        # Fond : depth normalisée en niveaux de gris
        valid_d = (depth > 0.05) & np.isfinite(depth)
        depth_vis = np.zeros_like(depth, dtype=np.uint8)
        if valid_d.any():
            d_min = depth[valid_d].min();  d_max = depth[valid_d].max()
            if d_max > d_min:
                depth_vis[valid_d] = (
                    255.0 * (depth[valid_d] - d_min) / (d_max - d_min)
                ).astype(np.uint8)
        dbg = cv2.cvtColor(depth_vis, cv2.COLOR_GRAY2BGR)

        # Overlay masque sémantique (vert)
        ov = dbg.copy();  ov[seg_mask] = (0, 180, 0)
        dbg = cv2.addWeighted(dbg, 0.5, ov, 0.5, 0)

        # Contour
        contours, _ = cv2.findContours(
            seg_mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(dbg, contours, -1, (0, 255, 0), 1)

        # Points denses colorés par profondeur (bleu=proche → rouge=loin)
        if len(ds_v) > 0:
            d_min_v = ds_v.min();  d_rng = max(ds_v.max() - d_min_v, 0.1)
            ts = np.clip((ds_v - d_min_v) / d_rng, 0.0, 1.0)
            bs = (255 * np.clip(1.0 - 2*ts, 0, 1)).astype(np.uint8)
            gs = (255 * (1.0 - np.abs(2*ts - 1.0))).astype(np.uint8)
            rs = (255 * np.clip(2*ts - 1.0, 0, 1)).astype(np.uint8)
            for x, y, b, g, r in zip(xs_v[::2], ys_v[::2], bs[::2], gs[::2], rs[::2]):
                cv2.circle(dbg, (int(x), int(y)), 2, (int(b), int(g), int(r)), -1)

        cv2.putText(
            dbg,
            f'F{self.frame_count} | pts={len(ds_v)} | mask={seg_mask.sum()}px | s={self.stride}',
            (4, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1
        )
        try:
            out = self.bridge.cv2_to_imgmsg(dbg, encoding='bgr8')
            self.debug_pub.publish(out)
        except Exception as e:
            self.get_logger().error(f'Debug publish: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = SemanticCloudNode()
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
