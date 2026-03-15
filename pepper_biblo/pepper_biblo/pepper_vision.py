#!/usr/bin/env python3
"""
Fichier : pepper_vision.py
Paquet  : pepper_biblo (dossier pepper_biblo/)

Description :
    Nœud ROS 2 de reconnaissance visuelle de couvertures de livres pour le
    robot Pepper. Ce nœud constitue le système de vision du projet : 
    il s'abonne au flux vidéo de la caméra frontale du robot, analyse
    chaque image reçue pour détecter un livre connu, et publie le titre du
    livre reconnu sur un topic ROS 2. Le nœud master (pepper_biblio_master.py)
    utilise cette information pour la phase de confirmation visuelle.

    Le pipeline de reconnaissance fonctionne comme suit :
        1. Réception d'une image depuis la caméra frontale de Pepper.
        2. Conversion du message ROS 2 en image OpenCV via cv_bridge.
        3. Extraction des keypoints et descripteurs SIFT de l'image courante.
        4. Comparaison avec les descripteurs pré-calculés de chaque livre de
           la base de données (fichiers .npy) à l'aide du matcher FLANN.
        5. Filtrage des correspondances par le test du ratio de Lowe (seuil 0.65).
        6. Vérification géométrique par homographie RANSAC : convexité du
           polygone projeté et vérification de son aire.
        7. Publication du nom du livre reconnu sur le topic ROS 2 dédié.
        8. Affichage d'une fenêtre OpenCV avec l'annotation visuelle.

    Le nœud ne publie le résultat que lorsqu'un nouveau livre est détecté
    (changement par rapport à la dernière reconnaissance), afin d'éviter de
    surcharger le topic avec des messages redondants.

Topics ROS 2 :
    Souscriptions :
        - /pepper_robot/camera/front/image_raw (sensor_msgs/Image) :
          flux vidéo de la caméra frontale de Pepper.
        - /biblio_switch (std_msgs/String) : signal "switch" envoyé par le
          nœud de téléopération, utilisé pour réinitialiser l'état de la
          dernière reconnaissance et permettre une nouvelle confirmation.

    Publications :
        - /pepperbiblio_vision_book (std_msgs/String) : nom du livre reconnu,
          publié avec une politique QoS TRANSIENT_LOCAL (le dernier message
          est conservé pour les souscripteurs qui se connectent après la
          publication).

Constantes :
    - MIN_MATCH_COUNT (int, valeur : 45) : seuil minimal de bonnes
      correspondances SIFT pour considérer qu'un livre est reconnu.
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

# Seuil minimal de bonnes correspondances SIFT pour valider une reconnaissance.
# Cette valeur est volontairement élevée pour minimiser les faux positifs.
MIN_MATCH_COUNT = 45

class PepperVisionNode(Node):
    """Nœud ROS 2 de reconnaissance de couvertures de livres par SIFT."""

    def __init__(self):
        """Initialise le nœud de vision.

        Le constructeur effectue les opérations suivantes :
            1. Configuration du pont cv_bridge pour la conversion des images.
            2. Création du publisher avec QoS TRANSIENT_LOCAL pour le topic
               de résultat de reconnaissance.
            3. Souscription au flux vidéo de la caméra frontale de Pepper.
            4. Souscription au signal de réinitialisation (bouton Y du joystick).
            5. Chargement de la base de données SIFT (keypoints, descripteurs
               et dimensions de chaque couverture de livre).
            6. Initialisation du détecteur SIFT et du matcher FLANN.
            7. Initialisation des variables d'état pour le suivi de la
               reconnaissance (éviter les publications redondantes).
        """
        super().__init__('pepper_vision')
        
        # Pont de conversion entre les messages ROS 2 Image et les images OpenCV
        self.bridge = CvBridge()

        qos_profile = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        
        # Publisher pour le résultat de la reconnaissance visuelle
        self.book_pub = self.create_publisher(String, '/pepperbiblio_vision_book', qos_profile)
        
        # Souscription au flux vidéo de la caméra frontale de Pepper avec un
        # buffer de 1 message pour ne traiter que l'image la plus récente
        # et éviter l'accumulation de retard
        self.topic_name = "/pepper_robot/camera/front/image_raw"
        self.subscription = self.create_subscription(Image, self.topic_name, self.image_callback, 1)
        
        # Souscription au signal de réinitialisation envoyé par le nœud de
        # téléopération lorsque l'opérateur appuie sur le bouton Y
        self.sub_switch = self.create_subscription(
            String, '/biblio_switch', self.on_switch, 10)

        # Chargement de la base de données de descripteurs SIFT depuis les
        # fichiers .npy situés dans le dossier resource/ du paquet 
        self.books = self.load_book_database()
        
        if not self.books:
            self.get_logger().error("Aucun descripteur SIFT trouvé. Avez-vous exécuté l'extraction ?")
        else:
            self.get_logger().info(f"Base chargée avec {len(self.books)} livres.")
            
        # Initialisation du détecteur SIFT pour l'extraction des features
        # des images reçues de la caméra
        self.sift = cv2.SIFT_create()
        
        # Initialisation du matcher FLANN (Fast Library for Approximate Nearest
        # Neighbors) avec l'algorithme KD-Tree (5 arbres) et 50 vérifications.
        # Ce matcher est adapté aux descripteurs SIFT de 128 dimensions.
        FLANN_INDEX_KDTREE = 1
        index_params = dict(algorithm=FLANN_INDEX_KDTREE, trees=5)
        search_params = dict(checks=50)
        self.flann = cv2.FlannBasedMatcher(index_params, search_params)
        
        self.get_logger().info("Pepper Vision Prêt ! En attente d'images de la caméra...")
        
        # Variables d'état pour éviter de publier plusieurs fois le même
        # résultat : on ne publie que lors d'un changement de livre détecté
        self.last_recognized = None
        self.frames_since_last_recognition = 0

    def on_switch(self, msg):
        """Callback de réinitialisation déclenché par le signal du bouton Y.

        Lorsque l'opérateur appuie sur le bouton Y du joystick, le nœud de
        téléopération publie un message "switch" sur /biblio_switch. Cette
        méthode remet à zéro l'état de la dernière reconnaissance, ce qui
        permet au nœud de publier à nouveau un résultat lors de la prochaine
        détection (nécessaire pour la phase de confirmation visuelle).

        Paramètres :
            msg (String) : Message reçu sur le topic /biblio_switch.
        """
        if msg.data == "switch":
            self.last_recognized = None
            self.get_logger().info("[VISION] Reset — prêt pour confirmation.")
    
    def get_image_dimensions(self, image_path: str):
        """Récupère les dimensions (hauteur, largeur) d'une image de couverture.

        Cette méthode tente d'abord de lire l'image avec OpenCV. Si OpenCV
        échoue (cas du format AVIF par exemple), elle utilise Pillow en
        solution de secours. Les dimensions sont nécessaires pour définir les
        coins de la couverture lors du calcul de l'homographie.

        Paramètres :
            image_path (str) : Chemin absolu vers le fichier image.

        Retour :
            tuple : Dimensions de l'image sous la forme (hauteur, largeur).
                    Retourne (0, 0) en cas d'échec de lecture.
        """
        img = cv2.imread(image_path, cv2.IMREAD_GRAYSCALE)
        if img is not None:
            return img.shape[:2]
        
        # Solution de secours via Pillow pour les formats non supportés
        # par OpenCV, notamment le format AVIF
        try:
            from PIL import Image as PilImage
            try:
                import pillow_avif
            except ImportError:
                pass
            pil_img = PilImage.open(image_path).convert('L')
            arr = np.array(pil_img, dtype=np.uint8)
            return arr.shape[:2]
        except Exception as e:
            self.get_logger().warn(f"Impossible de lire les dimensions de l'image {image_path}: {e}")
            return 0, 0

    def load_book_database(self):
        """Charge la base de données de descripteurs SIFT depuis les fichiers .npy.

        Cette méthode parcourt le dossier 'resource/sift_descriptors/' du paquet
        installé et charge, pour chaque livre :
            - Les keypoints (matrice Nx7 reconvertie en objets cv2.KeyPoint).
            - Les descripteurs SIFT (matrice Nx128).
            - Les dimensions de l'image de couverture originale (nécessaires
              pour le calcul de l'homographie).

        Retour :
            dict : Dictionnaire indexé par le nom du livre .
                   Chaque entrée contient :
                       - 'keypoints'   : liste d'objets cv2.KeyPoint
                       - 'descriptors' : matrice NumPy Nx128 (float32)
                       - 'shape'       : tuple (hauteur, largeur) de la couverture
        """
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
                
                # Reconversion de la matrice Nx7 en liste d'objets cv2.KeyPoint :
                # chaque ligne contient [x, y, size, angle, response, octave, class_id]
                keypoints = []
                for row in kp_array:
                    kp = cv2.KeyPoint(
                        x=float(row[0]), y=float(row[1]), size=float(row[2]),
                        angle=float(row[3]), response=float(row[4]),
                        octave=int(row[5]), class_id=int(row[6])
                    )
                    keypoints.append(kp)
                
                # Recherche de l'image de couverture correspondante pour
                # récupérer ses dimensions, nécessaires au calcul de
                # l'homographie (projection du polygone englobant)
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
        """Callback principal de traitement de chaque image reçue de la caméra.

        Cette méthode implémente le pipeline complet de reconnaissance :
            1. Conversion du message ROS 2 Image en image OpenCV (BGR).
            2. Extraction des keypoints et descripteurs SIFT de la scène.
            3. Comparaison FLANN avec chaque livre de la base de données.
            4. Filtrage par le test du ratio de Lowe (seuil 0.65).
            5. Vérification géométrique par homographie RANSAC.
            6. Validation du polygone projeté (convexité et aire).
            7. Publication du résultat si un nouveau livre est détecté.
            8. Affichage de l'image annotée dans une fenêtre OpenCV.

        Paramètres :
            msg (Image) : Message ROS 2 contenant l'image de la caméra
                          frontale de Pepper.
        """
        try:
            # Conversion du message ROS 2 Image en image OpenCV (format BGR)
            frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            self.get_logger().error(f"Erreur cv_bridge : {e}")
            return
            
        # Conversion en niveaux de gris, requis par le détecteur SIFT
        gray_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        
        # Étape 1 — Extraction des keypoints et descripteurs SIFT de l'image
        # courante 
        scene_kps, scene_des = self.sift.detectAndCompute(gray_frame, None)
        
        best_book = None
        max_good_matches = 0
        best_good_matches_list = []
        
        if scene_des is not None and len(scene_des) > 0:
            # Étape 2 — Comparaison avec chaque livre de la base de données
            for book_name, book_data in self.books.items():
                book_kps = book_data['keypoints']
                book_des = book_data['descriptors']
                
                if book_des is None or len(book_des) == 0:
                    continue
                    
                # Recherche des 2 meilleures correspondances (k=2) pour
                # chaque descripteur via le matcher FLANN
                try:
                    matches = self.flann.knnMatch(book_des, scene_des, k=2)
                except cv2.error:
                    continue
                    
                # Application du test du ratio de Lowe avec un seuil strict
                # de 0.65 : seules les correspondances où la meilleure distance
                # est significativement inférieure à la deuxième sont retenues
                good_matches = []
                for m_n in matches:
                    if len(m_n) != 2:
                        continue
                    m, n = m_n
                    if m.distance < 0.65 * n.distance:
                        good_matches.append(m)
                        
                # Conservation du livre ayant le plus de bonnes correspondances
                if len(good_matches) > max_good_matches:
                    max_good_matches = len(good_matches)
                    best_book = book_name
                    best_good_matches_list = good_matches
                    
        # Étape 3 — Vérification géométrique par homographie et annotation
        # visuelle de l'image si la reconnaissance est fiable
        recognized_now = None
        
        if best_book and max_good_matches >= MIN_MATCH_COUNT:
            book_data = self.books[best_book]
            
            # Extraction des coordonnées des points correspondants :
            # src_pts = points dans l'image de couverture (référence)
            # dst_pts = points dans l'image de la caméra (scène)
            src_pts = np.float32([ book_data['keypoints'][m.queryIdx].pt for m in best_good_matches_list ]).reshape(-1, 1, 2)
            dst_pts = np.float32([ scene_kps[m.trainIdx].pt for m in best_good_matches_list ]).reshape(-1, 1, 2)
            
            # Calcul de la matrice d'homographie par RANSAC avec un seuil
            # de reprojection de 5 pixels
            H, mask = cv2.findHomography(src_pts, dst_pts, cv2.RANSAC, 5.0)
            
            if H is not None:
                h, w = book_data['shape']
                if h > 0 and w > 0:
                    # Définition des quatre coins de la couverture originale
                    pts = np.float32([ [0, 0], [0, h - 1], [w - 1, h - 1], [w - 1, 0] ]).reshape(-1, 1, 2)
                    # Projection de ces coins dans l'image caméra
                    dst = cv2.perspectiveTransform(pts, H)
                    
                    # Vérification de la convexité du polygone projeté pour
                    # éliminer les formes aberrantes issues de faux positifs
                    if cv2.isContourConvex(np.int32(dst)):
                        # Filtrage par l'aire : le polygone ne doit être ni
                        # trop petit (artefact) ni trop grand (faux positif
                        # couvrant tout l'écran)
                        area = cv2.contourArea(np.int32(dst))
                        frame_area = frame.shape[0] * frame.shape[1]
                        
                        if 5000 < area < (frame_area * 0.9):
                            recognized_now = best_book
                            
                            # Tracé du polygone englobant en vert autour du
                            # livre détecté dans l'image
                            frame = cv2.polylines(frame, [np.int32(dst)], True, (0, 255, 0), 3, cv2.LINE_AA)
                            
                            # Affichage du titre du livre et du nombre de
                            # correspondances au-dessus du polygone, sur un
                            # rectangle noir pour la lisibilité
                            top_left = np.int32(dst[0][0])
                            
                            cv2.rectangle(frame, (top_left[0], top_left[1] - 45), (top_left[0] + 300, top_left[1] + 5), (0, 0, 0), -1)
                            cv2.putText(frame, best_book.replace('_', ' ').title(), (top_left[0] + 5, top_left[1] - 20), 
                                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2, cv2.LINE_AA)
                            cv2.putText(frame, f"Matches: {max_good_matches}", (top_left[0] + 5, top_left[1]), 
                                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 0), 1, cv2.LINE_AA)

        # Étape 4 — Publication du résultat uniquement si un nouveau livre
        # est détecté (différent du dernier reconnu), afin d'éviter de
        # surcharger le topic avec des messages identiques
        if recognized_now:
            if recognized_now != self.last_recognized:
                self.get_logger().info(f"[RECONNU] Livre détecté : {recognized_now} ({max_good_matches} matches)")
                
                msg_pub = String()
                msg_pub.data = recognized_now
                self.book_pub.publish(msg_pub)
                
                self.last_recognized = recognized_now

        # Affichage de l'image annotée dans une fenêtre OpenCV pour le débogage
        cv2.imshow("Vue de Pepper (SIFT Matcher)", frame)
        cv2.waitKey(1)

def main(args=None):
    """Point d'entrée principal du nœud de vision.

    Initialise le contexte ROS 2, crée le nœud PepperVisionNode et le fait
    tourner en boucle. À l'arrêt (Ctrl+C), les fenêtres OpenCV sont fermées
    et les ressources ROS 2 sont libérées proprement.

    Paramètres :
        args : Arguments ROS 2 (optionnels, transmis à rclpy.init).
    """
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
