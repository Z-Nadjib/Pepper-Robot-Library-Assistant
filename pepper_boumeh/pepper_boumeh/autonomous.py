"""
autonomous.py
Node T3 : Gestion de l'Autonomous Life pour Pepper.
Permet de changer le niveau de vie autonome (Rest, Wake up, No Autonomous, Full).
"""

import rclpy
from rclpy.node import Node
# Imports des services spécifiques à Pepper
from pepper_driver_ext_msgs2.srv import SetAutonomousLifeLevel
from pepper_driver_ext_msgs2.srv import GetAutonomousLifeLevel

class PepperAutonomousLife(Node):

    def __init__(self):
        super().__init__('pepper_autonomous_life')
        
        # -------------------------------- Clients pour les services ----------------------------------
        # Client pour OBTENIR le niveau (GET)
        self.client_get = self.create_client(GetAutonomousLifeLevel, 'get_autonomous_life_level')
        while not self.client_get.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Service GET non disponible, attente...')
            
        # Client pour MODIFIER le niveau (SET)
        self.client_set = self.create_client(SetAutonomousLifeLevel, 'set_autonomous_life_level')
        while not self.client_set.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Service SET non disponible, attente...')

    def get_level(self):
        """fonction pour obtenir le niveau actuel."""
        #---------------------------------- Appel du service GET ----------------------------------
        request = GetAutonomousLifeLevel.Request()
        future = self.client_get.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        return future.result()

    def set_level(self, target_level):
        """Fonction pour définir un nouveau niveau"""
        #---------------------------------- Appel du service SET ----------------------------------
        request = SetAutonomousLifeLevel.Request()
        request.level = target_level
        
        future = self.client_set.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        return future.result()

def main(args=None):
    rclpy.init(args=args)
    node = PepperAutonomousLife()

    # ---------  Afficher le niveau actuel  ----------
    current = node.get_level()
    node.get_logger().info(f"Niveau actuel : {current}")

    # ---------  Changer le niveau vers NO_AUTONOMOUS_LIFE  ----------
    ''' No Autonomous Life : Le robot n'utilise aucune fonctionnalité autonome. c"est le niveau 2'''
    target = SetAutonomousLifeLevel.Request().NO_AUTONOMOUS_LIFE
    
    #---------------------------------- Changer le niveau ----------------------------------
    node.get_logger().info("Changement vers NO_AUTONOMOUS_LIFE...")
    result = node.set_level(target)
    node.get_logger().info(f"Resultat du changement : {result}")

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()