#!/usr/bin/env python3
"""
Fichier : injecting_test_image_in_rosbag.py
Paquet  : pepper_biblo (dossier utilities/)

Description :
    Script utilitaire ROS 2 permettant de simuler le flux caméra de Pepper en
    publiant une image statique sur le topic caméra du robot. Cet outil est
    conçu pour tester le nœud de vision (pepper_vision.py) lorsque le vrai
    robot Pepper n'est pas disponible.

    L'image fournie en argument est redimensionnée tout en conservant son ratio
    d'aspect, puis centrée sur un fond noir de 640x480 pixels afin de reproduire
    les conditions d'une capture caméra réelle. Le message Image ROS 2 résultant
    est publié en boucle à une fréquence de 5 Hz sur le topic de la caméra
    frontale de Pepper.

Entrées :
    - Chemin vers un fichier image (passé en argument de ligne de commande).
      Exemple : resource/book_covers/lovecraft.jpg

Sorties :
    - Publication continue de messages sensor_msgs/Image sur le topic
      '/pepper_robot/camera/front/camera/image_raw' à 5 Hz.

Utilisation :
    Terminal 1 - lancer le rosbag record

    Terminal 2 - Lancer le nœud de vision :
        ros2 run pepper_biblo pepper_vision

    Terminal 3 - Injecter une image de test :
        python3 utilities/injecting_test_image_in_rosbag.py resource/book_covers/lovecraft.jpg
"""
import sys
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np

class ImageInjector(Node):
    """Nœud ROS 2 qui publie une image statique en boucle sur le topic caméra de Pepper."""

    def __init__(self, image_path):
        """Initialise le nœud d'injection d'image.

        Le constructeur effectue les opérations suivantes :
            1. Chargement de l'image depuis le chemin fourni via OpenCV.
            2. Création d'un fond noir de 640x480 pixels (résolution standard
               de la caméra de Pepper).
            3. Redimensionnement de l'image en conservant le ratio d'aspect,
               pour qu'elle tienne dans un cadre de 300x300 pixels.
            4. Placement de l'image redimensionnée au centre du fond noir.
            5. Configuration d'un timer ROS 2 pour publier l'image à 5 Hz.

        Paramètres :
            image_path (str) : Chemin vers le fichier image à injecter.
        """
        super().__init__('image_injector')
        self.bridge = CvBridge()
        self.publisher_ = self.create_publisher(Image, '/pepper_robot/camera/front/camera/image_raw', 10)
        
        # Chargement de l'image source via OpenCV
        img = cv2.imread(image_path)
        if img is None:
            self.get_logger().error(f"Failed to load image: {image_path}")
            sys.exit(1)
            
        # Création d'un fond noir de 640x480 pixels pour simuler le champ de
        # vision de la caméra frontale de Pepper
        bg = np.zeros((480, 640, 3), dtype=np.uint8)
        
        # Calcul du facteur d'échelle pour que l'image tienne dans un cadre
        # de 300x300 pixels tout en conservant ses proportions d'origine
        h, w = img.shape[:2]
        scale = min(300 / w, 300 / h)
        new_w, new_h = int(w * scale), int(h * scale)
        resized_img = cv2.resize(img, (new_w, new_h))
        
        # Calcul des coordonnées pour centrer l'image sur le fond noir
        top = (480 - new_h) // 2
        left = (640 - new_w) // 2
        
        # Incrustation de l'image redimensionnée au centre du fond
        bg[top:top+new_h, left:left+new_w] = resized_img
        self.cv_image = bg
        
        self.get_logger().info(f"Loaded and scaled image {image_path}. Publishing at 5Hz...")
        
        # Création d'un timer qui appelle timer_callback toutes les 0.2 secondes
        # (soit 5 images par seconde) pour simuler un flux vidéo continu
        self.timer = self.create_timer(0.2, self.timer_callback)

    def timer_callback(self):
        """Callback du timer : convertit et publie l'image sur le topic ROS 2.

        À chaque appel (toutes les 0.2 secondes), cette méthode :
            1. Convertit l'image OpenCV (BGR) en message sensor_msgs/Image
               via le pont cv_bridge.
            2. Attribue un horodatage courant au message pour simuler une
               capture en temps réel.
            3. Publie le message sur le topic caméra de Pepper.
        """
        try:
            # Conversion de l'image OpenCV en message ROS 2 (encodage BGR 8 bits)
            msg = self.bridge.cv2_to_imgmsg(self.cv_image, encoding="bgr8")
            # Attribution de l'horodatage courant pour simuler une capture réelle
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "camera_front_optical_frame"
            
            self.publisher_.publish(msg)
        except Exception as e:
            self.get_logger().error(f"Error publishing image: {e}")

def main(args=None):
    """Point d'entrée principal du script d'injection d'image.

    Cette fonction vérifie que le chemin de l'image a bien été passé en
    argument de ligne de commande, initialise le contexte ROS 2, crée le
    nœud ImageInjector, puis le fait tourner en boucle jusqu'à interruption
    par l'utilisateur (Ctrl+C).

    Paramètres :
        args : Arguments ROS 2 (optionnels, transmis à rclpy.init).
    """
    if len(sys.argv) < 2:
        print("Usage: python3 publish_test_image.py <path_to_image>")
        sys.exit(1)
        
    image_path = sys.argv[1]
    
    rclpy.init(args=args)
    node = ImageInjector(image_path)
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Injection stopped.")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
