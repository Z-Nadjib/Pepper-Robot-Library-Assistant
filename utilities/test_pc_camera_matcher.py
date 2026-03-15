#!/usr/bin/env python3
"""
Fichier : test_pc_camera_matcher.py
Paquet  : pepper_biblo (dossier utilities/)

Description :
    Script de test hors-ligne qui utilise la webcam du PC pour effectuer de la
    reconnaissance de couvertures de livres par correspondance SIFT en temps
    réel. Ce script ne dépend pas de ROS 2 et ne nécessite pas le robot Pepper ,
    il sert à valider le pipeline de reconnaissance visuelle directement sur un
    ordinateur de développement.

    Le processus de reconnaissance suit les étapes suivantes pour chaque image
    capturée par la webcam :
        1. Extraction des keypoints et descripteurs SIFT de l'image courante.
        2. Comparaison avec les descripteurs pré-calculés de chaque livre
           (chargés depuis les fichiers .npy générés par extract_sift_descriptors.py).
        3. Filtrage des correspondances par le test du ratio de Lowe (seuil 0.65).
        4. Vérification géométrique par homographie (RANSAC) et validation de la
           forme du polygone projeté (convexité et aire).
        5. Affichage visuel du résultat : polygone vert autour du livre reconnu
           avec le titre et le nombre de correspondances.

Entrées :
    - Flux vidéo en direct provenant de la webcam du PC (index 0).
    - Fichiers .npy de descripteurs SIFT dans 'resource/sift_descriptors/'.
    - Images de couvertures dans 'resource/book_covers/' (pour les dimensions).

Sorties :
    - Affichage d'une fenêtre OpenCV montrant le flux vidéo avec l'annotation
      visuelle des livres reconnus.

Dépendances internes :
    - utilities.extract_sift_descriptors : fonctions array_to_keypoints() et
      load_image_as_gray() pour la désérialisation des keypoints et le
      chargement des images de couverture.

Utilisation :
    python3 utilities/test_pc_camera_matcher.py
    (Appuyer sur 'q' ou Échap pour quitter la fenêtre caméra.)
"""

import os
import sys
import cv2
import numpy as np

# Ajout de la racine du paquet au chemin d'importation Python afin de
# pouvoir importer le module extract_sift_descriptors depuis utilities/
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PACKAGE_ROOT = os.path.dirname(SCRIPT_DIR)
sys.path.append(PACKAGE_ROOT)

from utilities.extract_sift_descriptors import array_to_keypoints, load_image_as_gray

# Chemins vers les ressources du projet
BOOK_COVERS_DIR = os.path.join(PACKAGE_ROOT, 'resource', 'book_covers')
SIFT_OUTPUT_DIR = os.path.join(PACKAGE_ROOT, 'resource', 'sift_descriptors')

# Seuil minimal de bonnes correspondances pour considérer qu'un livre est
# reconnu. Ce seuil est volontairement strict pour éviter les faux positifs.
MIN_MATCH_COUNT = 45

def load_book_database():
    """Charge la base de données de descripteurs SIFT depuis les fichiers .npy.

    Cette fonction parcourt le dossier 'resource/sift_descriptors/' et charge,
    pour chaque livre, les keypoints (reconvertis en objets cv2.KeyPoint via
    array_to_keypoints()), les descripteurs et les dimensions de l'image de
    couverture originale (nécessaires pour le calcul de l'homographie).

    Retour :
        dict : Dictionnaire indexé par le nom du livre (stem du fichier).
               Chaque entrée contient :
                   - 'keypoints'   : liste d'objets cv2.KeyPoint
                   - 'descriptors' : matrice NumPy Nx128 (float32)
                   - 'shape'       : tuple (hauteur, largeur) de la couverture
    """
    books = {}
    if not os.path.exists(SIFT_OUTPUT_DIR):
        print(f"Error: {SIFT_OUTPUT_DIR} not found.")
        return books

    for filename in os.listdir(SIFT_OUTPUT_DIR):
        if filename.endswith('_descriptors.npy'):
            stem = filename.replace('_descriptors.npy', '')
            
            kp_path = os.path.join(SIFT_OUTPUT_DIR, f"{stem}_keypoints.npy")
            des_path = os.path.join(SIFT_OUTPUT_DIR, filename)
            
            if not os.path.exists(kp_path):
                continue
                
            kp_array = np.load(kp_path)
            des = np.load(des_path)
            keypoints = array_to_keypoints(kp_array)
            
            # Recherche de l'image de couverture correspondante pour récupérer
            # ses dimensions (hauteur, largeur), nécessaires au calcul de
            # l'homographie lors de la projection du polygone englobant
            img_path = None
            for f in os.listdir(BOOK_COVERS_DIR):
                if f.startswith(stem) and os.path.isfile(os.path.join(BOOK_COVERS_DIR, f)):
                    img_path = os.path.join(BOOK_COVERS_DIR, f)
                    break
            
            h, w = 0, 0
            if img_path:
                try:
                    img = load_image_as_gray(img_path)
                    h, w = img.shape[:2]
                except Exception as e:
                    print(f"Warning: could not load {img_path} to get dimensions: {e}")
            
            books[stem] = {
                'keypoints': keypoints,
                'descriptors': des,
                'shape': (h, w)
            }
            print(f"  ✓ Loaded '{stem}': {len(keypoints)} keypoints.")
    return books

def main():
    """Point d'entrée principal du script de test de reconnaissance par webcam.

    Cette fonction orchestre l'ensemble du pipeline de test :
        1. Chargement de la base de données de descripteurs SIFT.
        2. Initialisation du détecteur SIFT et du matcher FLANN.
        3. Ouverture du flux vidéo de la webcam du PC.
        4. Boucle principale de capture et de reconnaissance en temps réel.
        5. Libération des ressources à la fermeture.

    Retour :
        int : Code de retour (0 = succès, 1 = erreur).
    """
    print("=" * 60)
    print("  PC Camera SIFT Matcher Test")
    print("=" * 60)
    
    books = load_book_database()
    if not books:
        print("\n✗ No descriptors found. Please run utilities/extract_sift_descriptors.py first.")
        return 1
        
    # Initialisation du détecteur SIFT pour les images de la webcam
    sift = cv2.SIFT_create()
    
    # Initialisation du matcher FLANN (Fast Library for Approximate Nearest
    # Neighbors). L'algorithme KD-Tree avec 5 arbres est utilisé car il est
    # particulièrement adapté aux descripteurs SIFT (vecteurs de 128 dimensions).
    # Le paramètre 'checks=50' contrôle la précision de la recherche
    # approximative : plus la valeur est élevée, plus la recherche est précise
    # mais lente.
    FLANN_INDEX_KDTREE = 1
    index_params = dict(algorithm=FLANN_INDEX_KDTREE, trees=5)
    search_params = dict(checks=50) 
    flann = cv2.FlannBasedMatcher(index_params, search_params)

    # Ouverture de la webcam du PC (index 0 = caméra par défaut)
    cap = cv2.VideoCapture(0)
    if not cap.isOpened():
        print("\n✗ Error: Could not open webcam.")
        return 1

    print("\n[INFO] Starting camera... Position a book in front of the camera.")
    print("[INFO] Press 'q' or ESC to exit.")

    # --- Boucle principale de capture et de reconnaissance ---
    while True:
        ret, frame = cap.read()
        if not ret:
            print("Failed to grab frame. Exiting.")
            break
            
        # Conversion de l'image capturée en niveaux de gris (requis par SIFT)
        gray_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        
        # Étape 1 — Détection des keypoints et calcul des descripteurs SIFT
        # dans l'image courante de la webcam
        scene_kps, scene_des = sift.detectAndCompute(gray_frame, None)
        
        best_book = None
        max_good_matches = 0
        best_good_matches_list = []
        
        if scene_des is not None and len(scene_des) > 0:
            # Étape 2 — Comparaison avec chaque livre de la base de données
            for book_name, book_data in books.items():
                book_kps = book_data['keypoints']
                book_des = book_data['descriptors']
                
                if book_des is None or len(book_des) == 0:
                    continue
                
                # Recherche des 2 meilleures correspondances pour chaque
                # descripteur via le matcher KNN (k=2)
                try:
                    matches = flann.knnMatch(book_des, scene_des, k=2)
                except cv2.error:
                    continue
                
                # Application du test du ratio de Lowe pour filtrer les
                # correspondances ambiguës. Le seuil de 0.65 est strict :
                # la meilleure correspondance doit être significativement plus
                # proche que la deuxième, ce qui élimine le bruit aléatoire.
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
                    
        # Étape 3 — Vérification géométrique par homographie et affichage
        # du polygone englobant si la reconnaissance est suffisamment fiable
        if best_book and max_good_matches >= MIN_MATCH_COUNT:
            book_data = books[best_book]
            
            # Extraction des coordonnées des points correspondants :
            # src_pts = points dans l'image de couverture (référence)
            # dst_pts = points dans l'image de la webcam (scène)
            src_pts = np.float32([ book_data['keypoints'][m.queryIdx].pt for m in best_good_matches_list ]).reshape(-1, 1, 2)
            dst_pts = np.float32([ scene_kps[m.trainIdx].pt for m in best_good_matches_list ]).reshape(-1, 1, 2)
            
            # Calcul de la matrice d'homographie par RANSAC (seuil de
            # reprojection de 5 pixels) pour déterminer la transformation
            # perspective entre la couverture de référence et la scène
            H, mask = cv2.findHomography(src_pts, dst_pts, cv2.RANSAC, 5.0)
            
            if H is not None:
                h, w = book_data['shape']
                # Définition des quatre coins de l'image de couverture originale
                pts = np.float32([ [0, 0], [0, h - 1], [w - 1, h - 1], [w - 1, 0] ]).reshape(-1, 1, 2)
                
                # Projection des coins dans le repère de l'image caméra via
                # la transformation perspective calculée
                dst = cv2.perspectiveTransform(pts, H)
                
                # Vérification de la convexité du polygone projeté pour
                # éliminer les formes tordues issues de faux positifs
                if cv2.isContourConvex(np.int32(dst)):
                    # Calcul de l'aire du polygone pour éliminer les détections
                    # trop petites (artefacts) ou trop grandes (occupant tout
                    # l'écran, ce qui indiquerait un faux positif)
                    area = cv2.contourArea(np.int32(dst))
                    frame_area = frame.shape[0] * frame.shape[1]
                    
                    if 5000 < area < (frame_area * 0.9):
                        print(f"[RECOGNIZED] Book: {best_book:<20} Matches: {max_good_matches}")
                        # Tracé du polygone englobant en vert autour du livre
                        frame = cv2.polylines(frame, [np.int32(dst)], True, (0, 255, 0), 3, cv2.LINE_AA)
                        
                        # Positionnement du texte au-dessus du coin supérieur
                        # gauche du polygone, sur un rectangle noir pour la
                        # lisibilité
                        top_left = np.int32(dst[0][0])
                        text_bg_start = (top_left[0], top_left[1] - 45)
                        text_bg_end = (top_left[0] + 300, top_left[1] + 5)
                        cv2.rectangle(frame, text_bg_start, text_bg_end, (0, 0, 0), -1)
                        
                        cv2.putText(frame, best_book.replace('_', ' ').title(), (top_left[0] + 5, top_left[1] - 20), 
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2, cv2.LINE_AA)
                        cv2.putText(frame, f"Matches: {max_good_matches}", (top_left[0] + 5, top_left[1]), 
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 0), 1, cv2.LINE_AA)
        
        # Affichage du flux vidéo annoté dans une fenêtre OpenCV
        cv2.imshow("Book Recognition Test (Press 'q' or ESC to quit)", frame)
        
        # Gestion des entrées clavier : 'q' ou Échap pour quitter
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q') or key == 27:
            print("\n[INFO] Exiting...")
            break

    # Libération des ressources : fermeture de la webcam et des fenêtres OpenCV
    cap.release()
    cv2.destroyAllWindows()
    return 0

if __name__ == "__main__":
    sys.exit(main())
