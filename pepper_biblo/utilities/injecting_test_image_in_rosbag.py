#!/usr/bin/env python3
"""
publish_test_image.py
---------------------
A simple tool to inject an image file directly into the Pepper camera topic.
This is used to test the vision node when the real robot is not available.

Usage:
    ros2 run pepper_biblo pepper_vision  (in one terminal)
    python3 utilities/publish_test_image.py resource/book_covers/lovecraft.jpg  (in another)
"""
import sys
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np

class ImageInjector(Node):
    def __init__(self, image_path):
        super().__init__('image_injector')
        self.bridge = CvBridge()
        self.publisher_ = self.create_publisher(Image, '/pepper_robot/camera/front/camera/image_raw', 10)
        
        # Load the image using OpenCV
        img = cv2.imread(image_path)
        if img is None:
            self.get_logger().error(f"Failed to load image: {image_path}")
            sys.exit(1)
            
        # To simulate a real camera looking at a book, we place the book cover
        # in the center of a black 640x480 background. 
        bg = np.zeros((480, 640, 3), dtype=np.uint8)
        
        # Keep aspect ratio and fit within 300x300
        h, w = img.shape[:2]
        scale = min(300 / w, 300 / h)
        new_w, new_h = int(w * scale), int(h * scale)
        resized_img = cv2.resize(img, (new_w, new_h))
        
        # Center coordinates
        top = (480 - new_h) // 2
        left = (640 - new_w) // 2
        
        bg[top:top+new_h, left:left+new_w] = resized_img
        self.cv_image = bg
        
        self.get_logger().info(f"Loaded and scaled image {image_path}. Publishing at 5Hz...")
        
        # We publish the image at 5 FPS to simulate a camera stream
        self.timer = self.create_timer(0.2, self.timer_callback)

    def timer_callback(self):
        try:
            # Convert OpenCV image to ROS 2 Image message
            msg = self.bridge.cv2_to_imgmsg(self.cv_image, encoding="bgr8")
            # Give it a current timestamp
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "camera_front_optical_frame"
            
            self.publisher_.publish(msg)
        except Exception as e:
            self.get_logger().error(f"Error publishing image: {e}")

def main(args=None):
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
