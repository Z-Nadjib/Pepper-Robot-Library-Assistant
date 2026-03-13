#!/usr/bin/env python3
"""
landmarks_vslam_node.py
────────────────────────
Odométrie visuelle monoculaire par géométrie épipolaire (ORB + Essential Matrix).

Pipeline :
  1. Détection ORB sur l'image masquée (personnes retirées par YOLO)
  2. Matching BFMatcher + ratio test de Lowe
  3. Calcul matrice essentielle E avec RANSAC
  4. Décomposition E → R, t  (t est à ÉCHELLE ARBITRAIRE = unitaire)
  5. Accumulation de la pose dans le repère visuel

Topics :
  Entrée : /camera/masked/image_raw                   (sensor_msgs/Image)
           /pepper_robot/camera/front/camera_info     (sensor_msgs/CameraInfo)
  Sortie : /vslam/pose_raw                            (geometry_msgs/PoseStamped)
           /vslam/debug/matches                       (sensor_msgs/Image)
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from cv_bridge import CvBridge
import cv2
import numpy as np
from scipy.spatial.transform import Rotation


class LandmarksVSLAMNode(Node):

    def __init__(self):
        super().__init__('landmarks_vslam_node')

        self.declare_parameter('input_topic',       '/camera/masked/image_raw')
        self.declare_parameter('camera_info_topic', '/pepper_robot/camera/front/camera_info')
        self.declare_parameter('max_features',      2000)
        self.declare_parameter('min_matches',       20)
        self.declare_parameter('lowe_ratio',        0.75)
        self.declare_parameter('publish_debug',     True)

        input_topic      = self.get_parameter('input_topic').value
        cam_info_topic   = self.get_parameter('camera_info_topic').value
        self.max_features = self.get_parameter('max_features').value
        self.min_matches  = self.get_parameter('min_matches').value
        self.lowe_ratio   = self.get_parameter('lowe_ratio').value
        self.publish_debug = self.get_parameter('publish_debug').value

        # ── Détecteur ORB + Matcher ────────────────────────────────────────
        self.orb     = cv2.ORB_create(nfeatures=self.max_features)
        self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=False)

        # ── Intrinsèques (reçus via camera_info) ──────────────────────────
        self.K = None

        # ── État entre frames ──────────────────────────────────────────────
        self.prev_gray = None
        self.prev_kp   = None
        self.prev_des  = None

        # Pose accumulée (unités arbitraires — échelle inconnue)
        self.R_accum = np.eye(3)
        self.t_accum = np.zeros((3, 1))

        # Trajectoire brute pour RViz (frame odom = connue du TF tree)
        self.raw_trajectory = Path()
        self.raw_trajectory.header.frame_id = 'odom'

        self.frame_count   = 0
        self.skipped_count = 0

        # ── ROS I/O ───────────────────────────────────────────────────────
        self.bridge = CvBridge()

        self.create_subscription(CameraInfo, cam_info_topic, self._cam_info_cb, 1)
        self.create_subscription(Image, input_topic, self._image_cb, 10)

        self.pose_pub = self.create_publisher(PoseStamped, '/vslam/pose_raw', 10)
        self.traj_raw_pub = self.create_publisher(Path, '/vslam/trajectory_raw', 10)

        if self.publish_debug:
            self.debug_pub = self.create_publisher(Image, '/vslam/debug/matches', 5)

        self.get_logger().info(
            f'LandmarksVSLAMNode prêt\n'
            f'  Input         : {input_topic}\n'
            f'  Camera info   : {cam_info_topic}\n'
            f'  Max features  : {self.max_features}\n'
            f'  Min matches   : {self.min_matches}'
        )

    # ══════════════════════════════════════════════════════════════════════
    #  CAMERA INFO
    # ══════════════════════════════════════════════════════════════════════

    def _cam_info_cb(self, msg: CameraInfo):
        if self.K is not None:
            return
        self.K = np.array(msg.k).reshape(3, 3)
        self.get_logger().info(f'Intrinsèques reçus :\n{self.K}')

    # ══════════════════════════════════════════════════════════════════════
    #  TRAITEMENT IMAGE
    # ══════════════════════════════════════════════════════════════════════

    def _image_cb(self, msg: Image):
        if self.K is None:
            return  # Attendre les intrinsèques

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'cv_bridge: {e}')
            return

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        kp, des = self.orb.detectAndCompute(gray, None)

        # Pas assez de keypoints → stocker et attendre
        if des is None or len(kp) < self.min_matches:
            self._update_prev(gray, kp, des)
            self.skipped_count += 1
            return

        if self.prev_des is None or len(self.prev_kp) < self.min_matches:
            self._update_prev(gray, kp, des)
            return

        # ── Matching + ratio test de Lowe ─────────────────────────────────
        raw_matches = self.matcher.knnMatch(self.prev_des, des, k=2)
        good = [m for m, n in raw_matches if m.distance < self.lowe_ratio * n.distance]

        if len(good) < self.min_matches:
            self.get_logger().debug(f'Pas assez de good matches : {len(good)}')
            self._update_prev(gray, kp, des)
            return

        pts1 = np.float32([self.prev_kp[m.queryIdx].pt for m in good])
        pts2 = np.float32([kp[m.trainIdx].pt for m in good])

        # ── Matrice Essentielle (RANSAC) ──────────────────────────────────
        E, mask_E = cv2.findEssentialMat(
            pts1, pts2, self.K,
            method=cv2.RANSAC, prob=0.999, threshold=1.0
        )

        if E is None or E.shape != (3, 3):
            self._update_prev(gray, kp, des)
            return

        # ── Récupération R, t (||t|| = 1 par convention) ──────────────────
        n_inliers, R, t, mask_pose = cv2.recoverPose(E, pts1, pts2, self.K, mask=mask_E)

        if n_inliers < self.min_matches:
            self._update_prev(gray, kp, des)
            return

        # ── Accumulation de la pose ────────────────────────────────────────
        self.t_accum  = self.t_accum + self.R_accum @ t
        self.R_accum  = R @ self.R_accum
        self.frame_count += 1

        # ── Publication ───────────────────────────────────────────────────
        self._publish_pose(msg.header.stamp)

        # ── Debug : visualisation des matches ─────────────────────────────
        if self.publish_debug:
            inliers = [good[i] for i in range(len(good))
                       if mask_pose is not None and mask_pose.ravel()[i]]
            self._publish_debug(gray, kp, good, inliers, msg.header)

        if self.frame_count % 50 == 0:
            tx, ty, tz = (self.t_accum[i, 0] for i in range(3))
            self.get_logger().info(
                f'[vslam] frame={self.frame_count} | '
                f'matches={len(good)} inliers={n_inliers} | '
                f't=({tx:.3f},{ty:.3f},{tz:.3f}) [arb.]'
            )

        self._update_prev(gray, kp, des)

    # ══════════════════════════════════════════════════════════════════════
    #  UTILITAIRES
    # ══════════════════════════════════════════════════════════════════════

    def _update_prev(self, gray, kp, des):
        self.prev_gray = gray
        self.prev_kp   = kp
        self.prev_des  = des

    def _publish_pose(self, stamp):
        rot = Rotation.from_matrix(self.R_accum)
        q   = rot.as_quat()  # [x, y, z, w]

        pose = PoseStamped()
        pose.header.stamp    = stamp
        pose.header.frame_id = 'odom'
        pose.pose.position.x = float(self.t_accum[0])
        pose.pose.position.y = float(self.t_accum[1])
        pose.pose.position.z = float(self.t_accum[2])
        pose.pose.orientation.x = float(q[0])
        pose.pose.orientation.y = float(q[1])
        pose.pose.orientation.z = float(q[2])
        pose.pose.orientation.w = float(q[3])
        self.pose_pub.publish(pose)

        # Trajectoire brute (unités arbitraires) → RViz
        self.raw_trajectory.header.stamp = stamp
        self.raw_trajectory.poses.append(pose)
        self.traj_raw_pub.publish(self.raw_trajectory)

    def _publish_debug(self, gray, kp, good, inliers, header):
        dbg = cv2.drawMatches(
            self.prev_gray, self.prev_kp,
            gray, kp,
            inliers[:60], None,
            flags=cv2.DrawMatchesFlags_NOT_DRAW_SINGLE_POINTS
        )
        cv2.putText(
            dbg,
            f'Good: {len(good)} | Inliers: {len(inliers)} | Frame: {self.frame_count}',
            (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2
        )
        try:
            out = self.bridge.cv2_to_imgmsg(dbg, encoding='bgr8')
            out.header = header
            self.debug_pub.publish(out)
        except Exception as e:
            self.get_logger().error(f'Debug publish: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = LandmarksVSLAMNode()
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
