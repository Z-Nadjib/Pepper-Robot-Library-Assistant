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
from std_msgs.msg import String
from rclpy.node import Node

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
        
        # ---------------------------------- On publie vers /cmd_vel ----------------------------------
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 1)
        # ---------------------------------- On publie vers /biblio_switch ----------------------------------
        self.switch_pub = self.create_publisher(String, '/biblio_switch', 1)
        # To avoid sending multiple messages on one press
        self.button3_prev = False
        
        # S'abonner à /joy ----------------------------------
        self.joy_sub = self.create_subscription(Joy, '/joy', self.joy_cb, 1)

    def joy_cb(self, msg: Joy):
        """Calculer et publier la commande de twist."""
        cmd_vel_msg = Twist()
        
        # ---------------------------------- Récupérer les paramètres actuels ----------------------------------
        max_lin_vel = self.get_parameter('max_lin_vel').value
        max_ang_vel = self.get_parameter('max_ang_vel').value

        # ---------------------------------- Mapping Joystick -> Vitesse ----------------------------------
        '''
        Attention : vérifiez les index de vos axes avec 'ros2 topic echo /joy'
        '''
        # ---------------------------------- Calculer les vitesses linéaires ----------------------------------
        cmd_vel_msg.linear.x = max_lin_vel * msg.axes[1] 
        cmd_vel_msg.linear.y = 0.0 
        cmd_vel_msg.linear.z = 0.0
        # ---------------------------------- Calculer les vitesses angulaires ----------------------------------
        cmd_vel_msg.angular.z = max_ang_vel * msg.axes[0] 
        cmd_vel_msg.angular.x = 0.0
        cmd_vel_msg.angular.y = 0.0
        # ---------------------------------- Publier la commande ----------------------------------
        self.cmd_vel_pub.publish(cmd_vel_msg)
        
        # Button 3 (Y) — send switch signal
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