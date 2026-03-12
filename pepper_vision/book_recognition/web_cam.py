import time
import os
import subprocess

import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image as RosImage
from cv_bridge import CvBridge


class PepperBookReco(Node):
    def __init__(self):
        super().__init__("pepper_book_reco")

        # CONNEXION CAMERA PEPPER
        self.topic_name = "/pepper_robot/camera/front/camera/image_raw"

        self.CAPTURE_DURATION = 3.0  # secondes de stabilisation
        self.start_time = time.time()
        self.best_frame = None
        self.capture_done = False

        self.bridge = CvBridge()
        self.last_frame = None

        # Subscriber camera 
        self.subscription = self.create_subscription(
            RosImage,
            self.topic_name,
            self.image_callback,
            10
        )

        self.get_logger().info(f"Subscribing: {self.topic_name}")

        # Timer léger
        self.timer = self.create_timer(0.1, self.process_frame)

    def image_callback(self, msg: RosImage):
        try:
            # Conversion ROS -> OpenCV 
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            self.last_frame = frame
        except Exception as e:
            self.get_logger().error(f"Conversion cv_bridge failed: {e}")

    def process_frame(self):
        if self.last_frame is None or self.capture_done:
            return

        now = time.time()
        elapsed = now - self.start_time

        frame = self.last_frame.copy()

        # Phase 1 : Capture intelligente pendant 3 secondes
        if elapsed < self.CAPTURE_DURATION:
            remaining = self.CAPTURE_DURATION - elapsed

            # On garde la frame la plus nette 
            self.best_frame = frame

            cv2.putText(
                frame,
                f" {remaining:.1f}s",
                (20, 50),
                cv2.FONT_HERSHEY_SIMPLEX,
                1.0,
                (0, 255, 255),
                2,
                cv2.LINE_AA
            )

            cv2.imshow("Pepper Capture", frame)
            cv2.waitKey(1)
            return

        # Phase 2 : Capture finale et inference
        if not self.capture_done:
            self.capture_done = True

            if self.best_frame is None:
                self.get_logger().error("Aucune frame capturee")
                return

            # Sauvegarde image
            save_path = "pepper_capture.jpg"
            cv2.imwrite(save_path, self.best_frame)

            self.get_logger().info(f"Image capturee: {save_path}")

            # Affichage image finale
            display = self.best_frame.copy()
            cv2.putText(
                display,
                "Image capturee - Lancement inference...",
                (20, 50),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.9,
                (0, 255, 0),
                2,
                cv2.LINE_AA
            )
            cv2.imshow("Pepper Capture", display)
            cv2.waitKey(1000)

            # Appel infer.py
            try:
                self.get_logger().info("Lancement infer.py sur l'image...")
                """
                subprocess.run([
                    "python3",
                    "-m",
                    "book_recognition.infer",
                    "pepper_capture.jpg"
                ])
                )"""
                subprocess.run(
                    [
                        "python3",
                        "-m",
                        "book_recognition.infer",
                        save_path
                    ],
                    check=True
                )

            except Exception as e:
                self.get_logger().error(f"Erreur lancement infer.py: {e}")

            self.get_logger().info("Inference terminee. Arret du node.")
            self.destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PepperBookReco()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
