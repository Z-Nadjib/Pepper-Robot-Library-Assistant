#!/usr/bin/env python3
"""
robot_simulator_node.py
───────────────────────
Simulateur de robot unicycle (point fictif) pour tester la navigation
sans robot physique.

Reçoit les commandes /cmd_vel, intègre le modèle cinématique différentiel
à chaque pas de temps, et publie /odom + le TF odom→base_link. Le robot
apparaît ainsi comme un point mobile dans RViz et le navigation_node peut
se localiser normalement via l'odométrie simulée.

Toutes les commandes reçues et la pose courante sont affichées dans le
terminal pour un suivi visuel en temps réel.

Modèle cinématique (unicycle) :
  x(t+dt)   = x(t)   + v·cos(θ)·dt
  y(t+dt)   = y(t)   + v·sin(θ)·dt
  θ(t+dt)   = θ(t)   + w·dt

Topics entrée :
  /cmd_vel   (geometry_msgs/Twist)   — commandes de vitesse

Topics sortie :
  /odom      (nav_msgs/Odometry)     — odométrie simulée
  /tf        (odom → base_link)      — transform pour RViz
"""

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Pose, Quaternion
import tf2_ros


class RobotSimulatorNode(Node):
    """
    Simulateur de robot à entraînement différentiel (unicycle).

    Intègre les commandes /cmd_vel avec un pas de temps fixe pour
    estimer la pose du robot. Publie l'odométrie et le TF correspondants
    pour que les autres noeuds (navigation_node, RViz) voient un robot
    se déplacer normalement.
    """

    def __init__(self):
        super().__init__('robot_simulator_node')

        # ── Paramètres ────────────────────────────────────────────────────
        self.declare_parameter('start_x',   0.0)
        self.declare_parameter('start_y',   0.0)
        self.declare_parameter('start_yaw', 0.0)
        self.declare_parameter('sim_rate',  20.0)   # Hz d'intégration
        self.declare_parameter('verbose',   True)   # print terminal

        self.x   = self.get_parameter('start_x').value
        self.y   = self.get_parameter('start_y').value
        self.yaw = self.get_parameter('start_yaw').value
        sim_rate = self.get_parameter('sim_rate').value
        self.verbose = self.get_parameter('verbose').value

        self.dt  = 1.0 / sim_rate
        self.v   = 0.0   # vitesse linéaire courante
        self.w   = 0.0   # vitesse angulaire courante

        # ── TF broadcaster ────────────────────────────────────────────────
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        # ── Subscriber / Publisher ────────────────────────────────────────
        self.create_subscription(Twist, '/cmd_vel', self._cmd_vel_cb, 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)

        # ── Timer d'intégration ───────────────────────────────────────────
        self.create_timer(self.dt, self._step)

        self.step_count = 0

        self.get_logger().info(
            f'RobotSimulatorNode prêt\n'
            f'  Pose initiale : ({self.x:.2f}, {self.y:.2f}) yaw={math.degrees(self.yaw):.1f}°\n'
            f'  Fréquence     : {sim_rate} Hz\n'
            f'  Verbose       : {self.verbose}\n'
            f'  → Définir la pose initiale dans RViz avec "2D Pose Estimate"\n'
            f'  → Envoyer un goal avec "2D Nav Goal"'
        )

    # ══════════════════════════════════════════════════════════════════════
    #  CALLBACK CMD_VEL
    # ══════════════════════════════════════════════════════════════════════

    def _cmd_vel_cb(self, msg: Twist):
        """Mémorise la dernière commande reçue (appliquée au prochain step)."""
        self.v = msg.linear.x
        self.w = msg.angular.z

    # ══════════════════════════════════════════════════════════════════════
    #  PAS D'INTÉGRATION
    # ══════════════════════════════════════════════════════════════════════

    def _step(self):
        """
        Intègre le modèle unicycle sur dt secondes.

        Met à jour la pose, publie l'odométrie et le TF, et affiche
        les valeurs clés dans le terminal si verbose=True.
        """
        # Intégration cinématique
        self.x   += self.v * math.cos(self.yaw) * self.dt
        self.y   += self.v * math.sin(self.yaw) * self.dt
        self.yaw += self.w * self.dt
        self.yaw  = self._normalize_angle(self.yaw)

        now = self.get_clock().now()

        # Publication TF odom → base_link
        self._publish_tf(now)

        # Publication odométrie
        self._publish_odom(now)

        self.step_count += 1

        # Affichage terminal toutes les 10 steps (~0.5s à 20Hz)
        if self.verbose and self.step_count % 10 == 0:
            v_str = f'{self.v:+.3f}'
            w_str = f'{self.w:+.3f}'
            x_str = f'{self.x:+.3f}'
            y_str = f'{self.y:+.3f}'
            yaw_d = f'{math.degrees(self.yaw):+.1f}'
            moving = '→' if abs(self.v) > 0.001 or abs(self.w) > 0.001 else '·'
            print(
                f'[sim] {moving}  '
                f'cmd_vel: v={v_str} m/s  w={w_str} rad/s  │  '
                f'pose: x={x_str}  y={y_str}  yaw={yaw_d}°',
                flush=True
            )

    # ══════════════════════════════════════════════════════════════════════
    #  PUBLICATIONS
    # ══════════════════════════════════════════════════════════════════════

    def _publish_tf(self, stamp):
        """Broadcast le transform odom → base_link depuis la pose simulée."""
        t = TransformStamped()
        t.header.stamp    = stamp.to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id  = 'base_link'

        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        q = self._yaw_to_quat(self.yaw)
        t.transform.rotation = q
        self.tf_broadcaster.sendTransform(t)

    def _publish_odom(self, stamp):
        """Publie nav_msgs/Odometry depuis la pose simulée."""
        odom = Odometry()
        odom.header.stamp    = stamp.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id  = 'base_link'

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation = self._yaw_to_quat(self.yaw)

        odom.twist.twist.linear.x  = self.v
        odom.twist.twist.angular.z = self.w

        self.odom_pub.publish(odom)

    # ══════════════════════════════════════════════════════════════════════
    #  UTILITAIRES
    # ══════════════════════════════════════════════════════════════════════

    @staticmethod
    def _yaw_to_quat(yaw) -> Quaternion:
        """Convertit un angle yaw en quaternion (rotation autour de Z)."""
        q = Quaternion()
        q.z = math.sin(yaw / 2.0)
        q.w = math.cos(yaw / 2.0)
        return q

    @staticmethod
    def _normalize_angle(a: float) -> float:
        """Ramène un angle dans ]-π, π]."""
        while a >  math.pi: a -= 2 * math.pi
        while a < -math.pi: a += 2 * math.pi
        return a


def main(args=None):
    rclpy.init(args=args)
    node = RobotSimulatorNode()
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
