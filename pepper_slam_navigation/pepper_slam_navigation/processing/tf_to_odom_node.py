#!/usr/bin/env python3
"""
tf_to_odom_node.py
──────────────────
Souscrit directement à /tf, filtre odom→base_link,
et publie nav_msgs/Odometry sur /odom.
Fonctionne avec les frames /odom et /base_link (avec ou sans slash).
Ce Noeud a été créé pour pallier le problème de la non-publication du topic /odom par le bag.
"""

import rclpy
from rclpy.node import Node
from tf2_msgs.msg import TFMessage
from nav_msgs.msg import Odometry


class TfToOdomNode(Node):

    def __init__(self):
        super().__init__('tf_to_odom_node')

        self.declare_parameter('parent_frame', 'odom')
        self.declare_parameter('child_frame',  'base_link')

        # Accepte avec ou sans slash
        pf = self.get_parameter('parent_frame').value
        cf = self.get_parameter('child_frame').value
        self.parent_frame = pf.lstrip('/')
        self.child_frame  = cf.lstrip('/')

        self.prev_tf   = None
        self.prev_time = None

        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)

        self.tf_sub = self.create_subscription(
            TFMessage, '/tf', self.tf_callback, 10)

        self.get_logger().info(
            f'TfToOdomNode prêt\n'
            f'  Filtre : {self.parent_frame} → {self.child_frame}\n'
            f'  Publie : /odom'
        )

    def tf_callback(self, msg: TFMessage):
        for tf in msg.transforms:
            # Accepte avec ou sans slash
            fid = tf.header.frame_id.lstrip('/')
            cid = tf.child_frame_id.lstrip('/')

            if fid == self.parent_frame and cid == self.child_frame:
                self._publish_odom(tf)
                return

    def _publish_odom(self, tf):
        odom = Odometry()
        odom.header.stamp    = tf.header.stamp
        odom.header.frame_id = self.parent_frame
        odom.child_frame_id  = self.child_frame

        # Position
        odom.pose.pose.position.x    = tf.transform.translation.x
        odom.pose.pose.position.y    = tf.transform.translation.y
        odom.pose.pose.position.z    = tf.transform.translation.z
        odom.pose.pose.orientation.x = tf.transform.rotation.x
        odom.pose.pose.orientation.y = tf.transform.rotation.y
        odom.pose.pose.orientation.z = tf.transform.rotation.z
        odom.pose.pose.orientation.w = tf.transform.rotation.w

        odom.pose.covariance = [
            0.01, 0, 0, 0, 0, 0,
            0, 0.01, 0, 0, 0, 0,
            0, 0, 0.01, 0, 0, 0,
            0, 0, 0, 0.01, 0, 0,
            0, 0, 0, 0, 0.01, 0,
            0, 0, 0, 0, 0, 0.01
        ]

        # Vitesses par différentiation
        now = rclpy.time.Time.from_msg(tf.header.stamp)
        if self.prev_tf is not None and self.prev_time is not None:
            dt = (now - self.prev_time).nanoseconds * 1e-9
            if dt > 0.001:
                odom.twist.twist.linear.x = (
                    tf.transform.translation.x -
                    self.prev_tf.transform.translation.x) / dt
                odom.twist.twist.linear.y = (
                    tf.transform.translation.y -
                    self.prev_tf.transform.translation.y) / dt
                dqz = (tf.transform.rotation.z -
                       self.prev_tf.transform.rotation.z)
                dqw = (tf.transform.rotation.w -
                       self.prev_tf.transform.rotation.w)
                odom.twist.twist.angular.z = 2.0 * (
                    dqw * tf.transform.rotation.z -
                    dqz * tf.transform.rotation.w) / dt

        odom.twist.covariance = [
            0.01, 0, 0, 0, 0, 0,
            0, 0.01, 0, 0, 0, 0,
            0, 0, 0.01, 0, 0, 0,
            0, 0, 0, 0.01, 0, 0,
            0, 0, 0, 0, 0.01, 0,
            0, 0, 0, 0, 0, 0.01
        ]

        self.odom_pub.publish(odom)
        self.prev_tf   = tf
        self.prev_time = now


def main(args=None):
    rclpy.init(args=args)
    node = TfToOdomNode()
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