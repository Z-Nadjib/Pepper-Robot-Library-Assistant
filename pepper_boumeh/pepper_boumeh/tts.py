"""
Node T4 : Pepper Text-To-Speech (TTS).
Fait parler le robot en publiant sur le topic /text_to_speech.
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import String # Import du type de message

class PepperTTS(Node):
    """Classe principale pour le TTS."""

    def __init__(self):
        """Création du publisher."""
        super().__init__('pepper_tts_node')
        
        # Création du publisher vers le topic du driver
        self.tts_pub = self.create_publisher(String, '/text_to_speech', 1)
        self.get_logger().info("Module de parole prêt.")

    def say_text(self, text_to_say):
        """Envoie le message au robot."""
        msg = String()
        msg.data = text_to_say
        self.tts_pub.publish(msg)
        self.get_logger().info(f'Pepper dit : "{text_to_say}"')

def main(args=None):
    rclpy.init(args=args)
    node = PepperTTS()

    # Exemple d'utilisation : On fait parler le robot au démarrage
    phrase = "Bonjour, le noeud de Text to Speech est opérationnel."
    
    # On attend un tout petit peu que la connexion se fasse (bonne pratique)
    import time
    time.sleep(1) 
    
    node.say_text(phrase)

    try:
        # On garde le nœud en vie si on veut lui faire dire d'autres choses plus tard
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()