"""
Node T6 : Récupération de la Caméra.
S'abonne au flux vidéo de Pepper et l'affiche avec OpenCV.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2

class PepperCameraViewer(Node):
    def __init__(self):
        super().__init__('pepper_camera_viewer')
        self.bridge = CvBridge()
        self.topic_name = "/pepper_robot/camera/front/camera/image_raw"
        self.subscription = self.create_subscription(Image,self.topic_name,self.image_callback,10)
        self.get_logger().info(f"En attente d'images sur {self.topic_name}...")

    def image_callback(self, msg):
        """Fonction appelée à chaque fois qu'une image arrive."""
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            cv2.imshow("Vue de Pepper", cv_image)
            cv2.waitKey(1)

        except Exception as e:
            
            self.get_logger().error(f"Erreur lors de la conversion : {e}")

def main(args=None):
    rclpy.init(args=args)
    node = PepperCameraViewer()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:

        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()