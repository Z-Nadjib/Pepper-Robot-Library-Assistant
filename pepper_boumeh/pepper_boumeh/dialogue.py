#!/usr/bin/env python3
"""
Node T5 : Gestion du Dialogue.
Charge un fichier .top et active la conversation.
"""
import rclpy
from rclpy.node import Node
import os

# Pour trouver le chemin du fichier .top automatiquement
from ament_index_python.packages import get_package_share_directory

# Services Pepper
from pepper_driver_ext_msgs2.srv import LoadDialogTopic, ManageDialogTopic, SetAutonomousLifeLevel

class PepperDialog(Node):
    def __init__(self):
        super().__init__('pepper_dialog_node')
        self.topic_name_in_robot = "" # On gardera le nom du topic chargé ici

        # 1. Client pour couper la vie autonome (Indispensable pour le dialogue !)
        self.client_set_life = self.create_client(SetAutonomousLifeLevel, 'set_autonomous_life_level')
        
        # 2. Clients pour le dialogue
        self.client_load = self.create_client(LoadDialogTopic, 'load_dialog_topic')
        self.client_manage = self.create_client(ManageDialogTopic, 'manage_dialog_topic')

        # Attente des services
        self.get_logger().info("Attente des services Pepper...")
        self.client_set_life.wait_for_service()
        self.client_load.wait_for_service()
        self.client_manage.wait_for_service()
        self.get_logger().info("Services connectés !")

    def stop_autonomous_life(self):
        """Force le mode NO_AUTONOMOUS_LIFE."""
        req = SetAutonomousLifeLevel.Request()
        req.level = SetAutonomousLifeLevel.Request().NO_AUTONOMOUS_LIFE
        future = self.client_set_life.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        self.get_logger().info("Vie autonome désactivée.")

    def load_and_activate_topic(self):
        """Lit le fichier .top et l'envoie au robot."""
        # Trouver le chemin du fichier installé par ROS
        pkg_path = get_package_share_directory('pepper_boumeh')
        file_path = os.path.join(pkg_path, 'resource', 'dialogue.top')

        self.get_logger().info(f"Lecture du fichier : {file_path}")
        
        # Lire le contenu du fichier
        with open(file_path, 'r') as f:
            content = f.read()

        # Appel du service de chargement
        req = LoadDialogTopic.Request()
        req.topic_content = content
        req.activate = True # on active direct
        
        future = self.client_load.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        
        response = future.result()
        if response:
            self.topic_name_in_robot = response.topic_name
            self.get_logger().info(f"Dialogue chargé avec succès ! Topic ID : {self.topic_name_in_robot}")
        else:
            self.get_logger().error("Echec du chargement du dialogue.")

    def unload_topic(self):
        """Nettoie la memoire du robot à la fin."""
        if self.topic_name_in_robot:
            self.get_logger().info(f"Nettoyage du topic : {self.topic_name_in_robot}")
            req = ManageDialogTopic.Request()
            req.command = ManageDialogTopic.Request().UNLOAD_TOPIC
            req.topic_name = self.topic_name_in_robot
            
            future = self.client_manage.call_async(req)
            rclpy.spin_until_future_complete(self, future)
            self.get_logger().info("Dialogue déchargé.")

def main(args=None):
    rclpy.init(args=args)
    node = PepperDialog()

    try:
        # 1. On calme le robot
        node.stop_autonomous_life()
        
        # 2. On charge le dialogue
        node.load_and_activate_topic()
        
        # 3. On attend (le robot écoute maintenant)
        print("\n---------------------------------------------------")
        print("   PEPPER VOUS ÉCOUTE ! Dites 'Bonjour' ou 'Test micro'")
        print("   Appuyez sur CTRL+C pour arrêter.")
        print("---------------------------------------------------\n")
        
        # On fait tourner un spin vide juste pour garder le programme ouvert
        import time
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=1.0)

    except KeyboardInterrupt:
        pass
    finally:
        # 4. Nettoyage propre à la sortie
        node.unload_topic()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()