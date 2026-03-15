"""
Fichier : teleop.py
Paquet  : pepper_biblo (dossier pepper_biblo/)

Description :
    Nœud ROS 2 de téléopération du robot Pepper via un joystick (manette).
    Ce nœud s'abonne aux messages de type sensor_msgs/Joy publiés sur le topic
    /joy par le driver du joystick, puis convertit les entrées des axes en
    commandes de vitesse (geometry_msgs/Twist) publiées sur le topic /cmd_vel.

    Le joystick permet deux types de commande :
        - Déplacement : l'axe vertical (axes[1]) contrôle la vitesse linéaire
          (avant/arrière) et l'axe horizontal (axes[0]) contrôle la vitesse
          angulaire (rotation gauche/droite).
        - Signal de transition : le bouton Y (buttons[3]) envoie un signal
          "switch" sur le topic /biblio_switch, utilisé par le nœud master
          (pepper_biblio_master.py) pour déclencher la phase de confirmation
          visuelle après que le robot a accompagné l'utilisateur au livre 

    le bouton switch est juste fais pour confirmer que le robot est arrivé au localisation du bon livre.

    Les vitesses maximales linéaire et angulaire sont configurables via des
    paramètres ROS 2 ('max_lin_vel' et 'max_ang_vel'), ce qui permet d'ajuster
    la réactivité du robot sans modifier le code.

Topics ROS 2 :
    Souscriptions :
        - /joy (sensor_msgs/Joy) : messages du joystick contenant les axes
          et les boutons.

    Publications :
        - /cmd_vel (geometry_msgs/Twist) : commandes de vitesse envoyées au
          robot pour le déplacement.
        - /biblio_switch (std_msgs/String) : signal "switch" envoyé lors de
          l'appui sur le bouton Y pour déclencher la confirmation visuelle.

Paramètres ROS 2 :
    - max_lin_vel (float, défaut : 0.35) : vitesse linéaire maximale en m/s.
    - max_ang_vel (float, défaut : 1.0)  : vitesse angulaire maximale en rad/s.
"""

import rclpy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy
from std_msgs.msg import String
from rclpy.node import Node

class PepperTeleop(Node):
    """Nœud ROS 2 pour le contrôle du robot Pepper via un joystick."""

    def __init__(self):
        """Initialise le nœud de téléopération.

        Le constructeur effectue les opérations suivantes :
            1. Déclaration des paramètres ROS 2 pour les vitesses maximales.
            2. Création du publisher vers /cmd_vel pour les commandes de vitesse.
            3. Création du publisher vers /biblio_switch pour le signal de
               transition vers la phase de confirmation visuelle.
            4. Souscription au topic /joy pour recevoir les entrées du joystick.
        """
        super().__init__('pepper_teleop')
        
        # Déclaration des paramètres de vitesse maximale, modifiable
        # via la commande 'ros2 param set'
        self.declare_parameter('max_lin_vel', 0.35)
        self.declare_parameter('max_ang_vel', 1.0)
        
        # Publisher pour les commandes de vitesse envoyées au robot
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 1)
        # Publisher pour le signal de transition (bouton Y du joystick)
        self.switch_pub = self.create_publisher(String, '/biblio_switch', 1)
        # Variable d'état pour détecter le front montant du bouton Y et
        # éviter l'envoi de multiples messages lors d'un appui prolongé
        self.button3_prev = False
        
        # Souscription au topic du joystick avec un buffer de 1 message
        self.joy_sub = self.create_subscription(Joy, '/joy', self.joy_cb, 1)

    def joy_cb(self, msg: Joy):
        """Callback appelé à chaque réception d'un message du joystick.

        Cette méthode effectue deux actions :
            1. Conversion des axes du joystick en commande de vitesse Twist
               (linéaire et angulaire), puis publication sur /cmd_vel.
            2. Détection du front montant du bouton Y (buttons[3]) pour
               envoyer un signal "switch" unique sur /biblio_switch.

        Paramètres :
            msg (Joy) : Message du joystick contenant les valeurs des axes
                        (flottants entre -1.0 et 1.0) et l'état des boutons
                        (0 ou 1).
        """
        cmd_vel_msg = Twist()
        
        # Récupération des valeurs actuelles des paramètres de vitesse maximale
        max_lin_vel = self.get_parameter('max_lin_vel').value
        max_ang_vel = self.get_parameter('max_ang_vel').value

        # Conversion des axes du joystick en vitesses
        # Note : les index des axes peuvent varier selon le modèle de manette.
        # Vérifier avec la commande 'ros2 topic echo /joy' si nécessaire.

        # Vitesse linéaire : axes[1] correspond au stick gauche vertical
        # (avant = positif, arrière = négatif)
        cmd_vel_msg.linear.x = max_lin_vel * msg.axes[1] 
        cmd_vel_msg.linear.y = 0.0 
        cmd_vel_msg.linear.z = 0.0
        # Vitesse angulaire : axes[0] correspond au stick gauche horizontal
        # (gauche = positif, droite = négatif)
        cmd_vel_msg.angular.z = max_ang_vel * msg.axes[0] 
        cmd_vel_msg.angular.x = 0.0
        cmd_vel_msg.angular.y = 0.0
        # Publication de la commande de vitesse vers le robot
        self.cmd_vel_pub.publish(cmd_vel_msg)
        
        # Détection du bouton Y (buttons[3]) : le signal 
        # est envoyé une seule fois au moment de l'appui
        button3_curr = msg.buttons[3] == 1
        if button3_curr and not self.button3_prev:
            switch_msg = String()
            switch_msg.data = "switch"
            self.switch_pub.publish(switch_msg)
            self.get_logger().info("[TELEOP] Switch signal sent !")
        self.button3_prev = button3_curr

def main(args=None):
    """Point d'entrée principal du nœud de téléopération.

    Paramètres :
        args : Arguments ROS 2 (optionnels, transmis à rclpy.init).
    """
    rclpy.init(args=args)
    pepper_teleop_node = PepperTeleop()
    try:
        rclpy.spin(pepper_teleop_node)
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()

if __name__ == '__main__':
    main()