#!/usr/bin/env python3
"""
Node Vision : Caméra Pepper + SIFT = Reconnaissance de Livres.
S'abonne au flux vidéo de Pepper, extrait SIFT, match avec la base de données,
et publie le titre du livre sur le topic '/pepperbiblio_vision_book'.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
import cv2
import numpy as np
import os
from ament_index_python.packages import get_package_share_directory
from rclpy.qos import QoSProfile, DurabilityPolicy, HistoryPolicy

# Minimum good matches to consider the book "recognized"
MIN_MATCH_COUNT = 45

class PepperVisionNode(Node):
    def __init__(self):
        super().__init__('pepper_vision')
        
        self.bridge = CvBridge()
        
        # QoS setup for "latching" the topic. 
        qos_profile = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        
        # Publisher pour envoyer le nom du livre reconnu (Latched)
        self.book_pub = self.create_publisher(String, '/pepperbiblio_vision_book', qos_profile)
        
        # Souscription à la caméra de Pepper (queue buffer de 1 pour ne pas accumuler de retard)
        self.topic_name = "/pepper_robot/camera/front/image_raw"
        self.subscription = self.create_subscription(Image, self.topic_name, self.image_callback, 1)
        
        # Reset vision when operator presses Y
        self.sub_switch = self.create_subscription(
            String, '/biblio_switch', self.on_switch, 10)

        # Chargement de la base de données SIFT
        self.books = self.load_book_database()
        
        if not self.books:
            self.get_logger().error("Aucun descripteur SIFT trouvé. Avez-vous exécuté l'extraction ?")
        else:
            self.get_logger().info(f"Base chargée avec {len(self.books)} livres.")
            
        # Initialisation SIFT
        self.sift = cv2.SIFT_create()
        
        # Initialisation FLANN-based matcher
        FLANN_INDEX_KDTREE = 1
        index_params = dict(algorithm=FLANN_INDEX_KDTREE, trees=5)
        search_params = dict(checks=50)
        self.flann = cv2.FlannBasedMatcher(index_params, search_params)
        
        self.get_logger().info("Pepper Vision Prêt ! En attente d'images de la caméra...")
        
        # Pour éviter de spammer le topic, on ne publie que quand il y a un changement
        self.last_recognized = None
        self.frames_since_last_recognition = 0

    def on_switch(self, msg):
        """Reset last_recognized when operator presses Y."""
        if msg.data == "switch":
            self.last_recognized = None
            self.get_logger().info("[VISION] Reset — prêt pour confirmation.")
    
    def get_image_dimensions(self, image_path: str):
        """Récupère les dimensions d'une image (H, W), y compris AVIF via Pillow."""
        img = cv2.imread(image_path, cv2.IMREAD_GRAYSCALE)
        if img is not None:
            return img.shape[:2]
        
        # Fallback pour AVIF
        try:
            from PIL import Image as PilImage
            try:
                import pillow_avif  # Pour le support AVIF
            except ImportError:
                pass
            pil_img = PilImage.open(image_path).convert('L')
            arr = np.array(pil_img, dtype=np.uint8)
            return arr.shape[:2]
        except Exception as e:
            self.get_logger().warn(f"Impossible de lire les dimensions de l'image {image_path}: {e}")
            return 0, 0

    def load_book_database(self):
        """Loads all book descriptors, keypoints, and cover dimensions from resource."""
        books = {}
        pkg_path = get_package_share_directory('pepper_biblo')
        sift_dir = os.path.join(pkg_path, 'resource', 'sift_descriptors')
        covers_dir = os.path.join(pkg_path, 'resource', 'book_covers')
        
        if not os.path.exists(sift_dir):
            self.get_logger().error(f"Dossier {sift_dir} introuvable.")
            return books
            
        for filename in os.listdir(sift_dir):
            if filename.endswith('_descriptors.npy'):
                stem = filename.replace('_descriptors.npy', '')
                
                kp_path = os.path.join(sift_dir, f"{stem}_keypoints.npy")
                des_path = os.path.join(sift_dir, filename)
                
                if not os.path.exists(kp_path):
                    continue
                    
                kp_array = np.load(kp_path)
                des = np.load(des_path)
                
                # Conversion du format Numpy Array vers cv2.KeyPoint
                keypoints = []
                for row in kp_array:
                    kp = cv2.KeyPoint(
                        x=float(row[0]), y=float(row[1]), size=float(row[2]),
                        angle=float(row[3]), response=float(row[4]),
                        octave=int(row[5]), class_id=int(row[6])
                    )
                    keypoints.append(kp)
                
                # Récupération des dimensions pour l'Homography
                h, w = 0, 0
                if os.path.exists(covers_dir):
                    for f in os.listdir(covers_dir):
                        if f.startswith(stem) and os.path.isfile(os.path.join(covers_dir, f)):
                            img_path = os.path.join(covers_dir, f)
                            h, w = self.get_image_dimensions(img_path)
                            break
                            
                books[stem] = {
                    'keypoints': keypoints,
                    'descriptors': des,
                    'shape': (h, w)
                }
                self.get_logger().info(f" ✓ Livre chargé : '{stem}' ({len(keypoints)} keypoints).")
                
        return books

    def image_callback(self, msg):
        try:
            # Conversion ROS Image -> OpenCV
            frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            self.get_logger().error(f"Erreur cv_bridge : {e}")
            return
            
        gray_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        
        # 1. Detect SIFT features
        scene_kps, scene_des = self.sift.detectAndCompute(gray_frame, None)
        
        best_book = None
        max_good_matches = 0
        best_good_matches_list = []
        
        if scene_des is not None and len(scene_des) > 0:
            # 2. Compare against all known books
            for book_name, book_data in self.books.items():
                book_kps = book_data['keypoints']
                book_des = book_data['descriptors']
                
                if book_des is None or len(book_des) == 0:
                    continue
                    
                try:
                    matches = self.flann.knnMatch(book_des, scene_des, k=2)
                except cv2.error:
                    continue
                    
                # Lowe's Ratio Test strict (0.65)
                good_matches = []
                for m_n in matches:
                    if len(m_n) != 2:
                        continue
                    m, n = m_n
                    if m.distance < 0.65 * n.distance:
                        good_matches.append(m)
                        
                if len(good_matches) > max_good_matches:
                    max_good_matches = len(good_matches)
                    best_book = book_name
                    best_good_matches_list = good_matches
                    
        # 3. Check Homography & Draw Bounding Box
        recognized_now = None
        
        if best_book and max_good_matches >= MIN_MATCH_COUNT:
            book_data = self.books[best_book]
            
            src_pts = np.float32([ book_data['keypoints'][m.queryIdx].pt for m in best_good_matches_list ]).reshape(-1, 1, 2)
            dst_pts = np.float32([ scene_kps[m.trainIdx].pt for m in best_good_matches_list ]).reshape(-1, 1, 2)
            
            H, mask = cv2.findHomography(src_pts, dst_pts, cv2.RANSAC, 5.0)
            
            if H is not None:
                h, w = book_data['shape']
                if h > 0 and w > 0:
                    pts = np.float32([ [0, 0], [0, h - 1], [w - 1, h - 1], [w - 1, 0] ]).reshape(-1, 1, 2)
                    dst = cv2.perspectiveTransform(pts, H)
                    
                    # Vérifier si le polygone a une forme logique (convexe)
                    if cv2.isContourConvex(np.int32(dst)):
                        # Vérifier la taille de l'aire (filtre les faux-positifs minuscules et gigantesques)
                        area = cv2.contourArea(np.int32(dst))
                        frame_area = frame.shape[0] * frame.shape[1]
                        
                        if 5000 < area < (frame_area * 0.9):
                            recognized_now = best_book
                            
                            # Dessiner le polygone vert
                            frame = cv2.polylines(frame, [np.int32(dst)], True, (0, 255, 0), 3, cv2.LINE_AA)
                            
                            top_left = np.int32(dst[0][0])
                            
                            cv2.rectangle(frame, (top_left[0], top_left[1] - 45), (top_left[0] + 300, top_left[1] + 5), (0, 0, 0), -1)
                            cv2.putText(frame, best_book.replace('_', ' ').title(), (top_left[0] + 5, top_left[1] - 20), 
                                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2, cv2.LINE_AA)
                            cv2.putText(frame, f"Matches: {max_good_matches}", (top_left[0] + 5, top_left[1]), 
                                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 0), 1, cv2.LINE_AA)

        # 4. Publish ROS Topic si on reconnait un livre de façon stable
        if recognized_now:
            if recognized_now != self.last_recognized:
                # NOUVEAU LIVRE DÉTECTÉ OU CHANGEMENT DE LIVRE !
                self.get_logger().info(f"[RECONNU] Livre détecté : {recognized_now} ({max_good_matches} matches)")
                
                msg_pub = String()
                msg_pub.data = recognized_now
                self.book_pub.publish(msg_pub)
                
                self.last_recognized = recognized_now

        # Affichage de la fenêtre OpenCV
        cv2.imshow("Vue de Pepper (SIFT Matcher)", frame)
        cv2.waitKey(1)

def main(args=None):
    rclpy.init(args=args)
    node = PepperVisionNode()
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
