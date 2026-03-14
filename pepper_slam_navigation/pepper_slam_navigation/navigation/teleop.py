"""
teleop.py
c'est un noeud ROS2 pour la téléopération du robot Pepper à l'aide d'un joystick.
Il écoute les messages de type Joy sur le topic /joy et publie des commandes dans cmd_vel.
il permet de deplacer le robot en avant/arrière et de le faire tourner à gauche/droite.
Les vitesses maximales linéaires et angulaires peuvent être configurées via des paramètres ROS2.
"""

import rclpy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy
from std_msgs.msg import String, Bool
from rclpy.node import Node

# Seuil deadzone sur les axes analogiques (élimine le bruit de centrage)
AXIS_DEADZONE  = 0.05
# Secondes d'inactivité avant de rendre la main à la navigation
TELEOP_TIMEOUT = 0.5

class PepperTeleop(Node):
    """
    La classe PepperTeleop permet de contrôler le robot Pepper via un joystick.
    Elle publie des commandes de vitesse sur le topic /cmd_vel en fonction des entrées du joystick reçues sur le topic /joy.
    """

    def __init__(self):
        """ Create publisher and subscriber """
        super().__init__('pepper_teleop') # Nom du noeud dans ROS
        
        # Paramètres (vitesses max) linéaires et angulaires
        self.declare_parameter('max_lin_vel', 0.35)
        self.declare_parameter('max_ang_vel', 1.0)
        
        self.declare_parameter('teleop_timeout', TELEOP_TIMEOUT)

        # ── Publishers ──────────────────────────────────────────────────
        self.cmd_vel_pub = self.create_publisher(Twist,  '/cmd_vel',              1)
        self.switch_pub  = self.create_publisher(String, '/biblio_switch',         1)
        # Safety mux → True bloque navigation_node sur /cmd_vel
        self.mux_pub     = self.create_publisher(Bool,   '/nav_mux/teleop_active', 1)

        # ── État interne ─────────────────────────────────────────────────
        self.button3_prev     = False
        self.teleop_active    = False
        self._last_input_time = None

        # ── Subscribers + timer ──────────────────────────────────────────
        self.joy_sub = self.create_subscription(Joy, '/joy', self.joy_cb, 1)
        self.create_timer(0.1, self._timeout_check)
        self.get_logger().info('[TELEOP] Safety mux actif — /nav_mux/teleop_active')

    # ────────────────────────────────────────────────────────────────
    def _has_input(self, msg: Joy) -> bool:
        """True si n'importe quel axe ou bouton de la manette est actif."""
        for a in msg.axes:
            if abs(a) > AXIS_DEADZONE:
                return True
        for b in msg.buttons:
            if b != 0:
                return True
        return False

    def _set_mux(self, active: bool):
        """Publie l'état du mux et log les transitions."""
        if active != self.teleop_active:
            self.teleop_active = active
            label = 'TELEOP (nav bloquée)' if active else 'AUTO (nav active)'
            self.get_logger().info(f'[MUX] → {label}')
        out = Bool()
        out.data = active
        self.mux_pub.publish(out)

    def _timeout_check(self):
        """Timer 10 Hz : repasse en AUTO après TELEOP_TIMEOUT s d'inactivité."""
        if not self.teleop_active or self._last_input_time is None:
            return
        elapsed = (self.get_clock().now() - self._last_input_time).nanoseconds * 1e-9
        if elapsed >= self.get_parameter('teleop_timeout').value:
            self._set_mux(False)

    # ────────────────────────────────────────────────────────────────
    def joy_cb(self, msg: Joy):
        """Calculer et publier la commande de twist + gérer le safety mux."""
        max_lin_vel = self.get_parameter('max_lin_vel').value
        max_ang_vel = self.get_parameter('max_ang_vel').value

        # ── Safety Mux ──────────────────────────────────────────────
        if self._has_input(msg):
            self._last_input_time = self.get_clock().now()
            self._set_mux(True)
        else:
            self._set_mux(self.teleop_active)  # maintenir l'état courant

        # ── Mapping Joystick → Twist ─────────────────────────────────
        cmd_vel_msg = Twist()
        cmd_vel_msg.linear.x  = max_lin_vel * msg.axes[1]
        cmd_vel_msg.linear.y  = 0.0
        cmd_vel_msg.linear.z  = 0.0
        cmd_vel_msg.angular.z = max_ang_vel * msg.axes[0]
        cmd_vel_msg.angular.x = 0.0
        cmd_vel_msg.angular.y = 0.0
        self.cmd_vel_pub.publish(cmd_vel_msg)

        # ── Button 3 (Y) — switch signal ────────────────────────────
        button3_curr = msg.buttons[3] == 1
        if button3_curr and not self.button3_prev:
            switch_msg = String()
            switch_msg.data = "switch"
            self.switch_pub.publish(switch_msg)
            self.get_logger().info("[TELEOP] Switch signal sent !")
        self.button3_prev = button3_curr

def main(args=None):
    rclpy.init(args=args)
    pepper_teleop_node = PepperTeleop()
    try:
        rclpy.spin(pepper_teleop_node)
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()

if __name__ == '__main__':
    main()