#!/usr/bin/env python3
"""
scale_estimator_node.py
───────────────────────
Late fusion (loosely-coupled) entre l'odométrie visuelle (unités arbitraires)
et l'odométrie des roues (mètres), via un filtre de Kalman 1D.

Principe (suggestion du prof) :
  - Vision → déplacement d_visual  [unités arbitraires]
  - Roues  → déplacement d_odom    [mètres]
  - Facteur d'échelle instantané : k_inst = d_odom / d_visual
  - Filtre de Kalman : k_kalman → estimation robuste de l'échelle
  - Pose scalée = pose_visuelle × k_kalman

Topics :
  Entrée : /vslam/pose_raw   (geometry_msgs/PoseStamped) ← unités arbitraires
           /odom              (nav_msgs/Odometry)          ← mètres (roues)
  Sortie : /vslam/scale      (std_msgs/Float64)            ← facteur k [m/arb.]
           /vslam/odom        (nav_msgs/Odometry)           ← odométrie en mètres
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64
import tf2_ros
import numpy as np


class ScaleEstimatorNode(Node):

    def __init__(self):
        super().__init__('scale_estimator_node')

        self.declare_parameter('process_noise',     0.001)  # Q : k varie lentement
        self.declare_parameter('measurement_noise', 0.10)   # R : mesure bruitée
        self.declare_parameter('min_displacement',  0.01)   # évite division par ~0
        self.declare_parameter('initial_scale',     1.0)

        Q_val    = self.get_parameter('process_noise').value
        R_val    = self.get_parameter('measurement_noise').value
        self.min_disp = self.get_parameter('min_displacement').value
        k0       = self.get_parameter('initial_scale').value

        # ── Filtre de Kalman 1D : état x = [k] ────────────────────────────
        # Modèle : k(t) = k(t-1) + bruit_process   (F = 1)
        # Mesure : z(t) = k(t) + bruit_mesure       (H = 1)
        self.kf_x = np.array([[k0]])          # état
        self.kf_P = np.array([[1.0]])          # covariance
        self.Q    = np.array([[Q_val]])
        self.R    = np.array([[R_val]])

        # ── Historique pour calculer les déplacements ──────────────────────
        self.prev_visual_pos = None   # np.array [x, y, z] arb.
        self.prev_odom_pos   = None   # np.array [x, y] mètres
        self.latest_odom     = None

        self.update_count = 0

        # ── ROS I/O ───────────────────────────────────────────────────────
        self.create_subscription(Odometry,    '/odom',           self._odom_cb,   10)
        self.create_subscription(PoseStamped, '/vslam/pose_raw', self._visual_cb, 10)

        self.scale_pub   = self.create_publisher(Float64,  '/vslam/scale', 10)
        self.odom_pub    = self.create_publisher(Odometry, '/vslam/odom',  10)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        self.get_logger().info(
            f'ScaleEstimatorNode prêt\n'
            f'  Q (process noise)     : {Q_val}\n'
            f'  R (measurement noise) : {R_val}\n'
            f'  k initial             : {k0}\n'
            f'  /vslam/pose_raw + /odom → /vslam/scale + /vslam/odom'
        )

    # ══════════════════════════════════════════════════════════════════════
    #  CALLBACKS
    # ══════════════════════════════════════════════════════════════════════

    def _odom_cb(self, msg: Odometry):
        self.latest_odom = msg

    def _visual_cb(self, msg: PoseStamped):
        if self.latest_odom is None:
            return

        vp = np.array([
            msg.pose.position.x,
            msg.pose.position.y,
            msg.pose.position.z,
        ])
        op = np.array([
            self.latest_odom.pose.pose.position.x,
            self.latest_odom.pose.pose.position.y,
        ])

        if self.prev_visual_pos is not None and self.prev_odom_pos is not None:
            d_visual = float(np.linalg.norm(vp - self.prev_visual_pos))
            d_odom   = float(np.linalg.norm(op - self.prev_odom_pos))

            # Mise à jour Kalman si déplacements suffisants
            if d_visual > self.min_disp and d_odom > self.min_disp:
                z = np.array([[d_odom / d_visual]])   # mesure instantanée

                # ── Prédiction ────────────────────────────────────────────
                x_pred = self.kf_x                    # F = I
                P_pred = self.kf_P + self.Q

                # ── Correction ────────────────────────────────────────────
                S = P_pred + self.R                   # H = I → innovation cov.
                K = P_pred / S                        # gain de Kalman
                self.kf_x = x_pred + K * (z - x_pred)
                self.kf_P = (1.0 - K) * P_pred

                k = float(self.kf_x[0, 0])

                self._publish_scale(k)
                self._publish_odom(msg, k)

                self.update_count += 1
                if self.update_count % 50 == 0:
                    self.get_logger().info(
                        f'[scale] k_kalman={k:.4f} | '
                        f'k_inst={z[0,0]:.4f} | '
                        f'd_visual={d_visual:.4f} [arb.] | '
                        f'd_odom={d_odom:.4f} [m]'
                    )

        self.prev_visual_pos = vp
        self.prev_odom_pos   = op

    # ══════════════════════════════════════════════════════════════════════
    #  PUBLICATIONS
    # ══════════════════════════════════════════════════════════════════════

    def _publish_scale(self, k: float):
        msg = Float64()
        msg.data = k
        self.scale_pub.publish(msg)

    def _publish_odom(self, visual_pose: PoseStamped, k: float):
        odom = Odometry()
        odom.header.stamp    = visual_pose.header.stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id  = 'base_link'

        odom.pose.pose.position.x = visual_pose.pose.position.x * k
        odom.pose.pose.position.y = visual_pose.pose.position.y * k
        odom.pose.pose.position.z = visual_pose.pose.position.z * k
        odom.pose.pose.orientation = visual_pose.pose.orientation

        cov = k * 0.1
        odom.pose.covariance = [
            cov,  0,   0,   0,   0,   0,
            0,    cov, 0,   0,   0,   0,
            0,    0,   cov, 0,   0,   0,
            0,    0,   0,   0.1, 0,   0,
            0,    0,   0,   0,   0.1, 0,
            0,    0,   0,   0,   0,   0.1,
        ]
        self.odom_pub.publish(odom)

        # Broadcast TF odom → base_link depuis la pose visuelle scalée.
        # Remplace la TF brute des roues dans l'arbre TF → visual_occupancy_map_node
        # et tous les autres nœuds utilisent automatiquement la vision.
        tf_msg = TransformStamped()
        tf_msg.header.stamp    = visual_pose.header.stamp
        tf_msg.header.frame_id = 'odom'
        tf_msg.child_frame_id  = 'base_link'
        tf_msg.transform.translation.x = odom.pose.pose.position.x
        tf_msg.transform.translation.y = odom.pose.pose.position.y
        tf_msg.transform.translation.z = odom.pose.pose.position.z
        tf_msg.transform.rotation      = visual_pose.pose.orientation
        self.tf_broadcaster.sendTransform(tf_msg)


def main(args=None):
    rclpy.init(args=args)
    node = ScaleEstimatorNode()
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
