#!/usr/bin/env python3
"""
Fichier : extract_sift_descriptors.py
Paquet  : pepper_biblo (dossier utilities/)

Description :
    Script utilitaire hors-ligne qui pré-calcule les descripteurs SIFT de chaque
    couverture de livre présente dans le dossier 'resource/book_covers/'.
    Les résultats sont sauvegardés sous forme de fichiers NumPy (.npy) dans le
    dossier 'resource/sift_descriptors/', afin d'être chargés ensuite par les
    nœuds de vision (pepper_vision.py, test_pc_camera_matcher.py) pour la
    reconnaissance en temps réel.

Entrées :
    - Images de couvertures situées dans 'resource/book_covers/'
      (formats acceptés : .jpg, .jpeg, .png, .bmp, .tiff, .webp, .avif, etc.)

Sorties (par image, exemple pour 'le_bon_gros_geant.jpg') :
    - sift_descriptors/le_bon_gros_geant_keypoints.npy    → Matrice Nx7 (float64)
      contenant les attributs de chaque keypoint (x, y, taille, angle, réponse,
      octave, identifiant de classe).
    - sift_descriptors/le_bon_gros_geant_descriptors.npy  → Matrice Nx128 (float32)
      contenant les vecteurs descripteurs SIFT correspondants.

Choix techniques :
    - Le format .npy (binaire NumPy) est utilisé à la place de pickle pour des
      raisons de sécurité et de compatibilité inter-plateformes. Ce format ne
      stocke que des tableaux numériques bruts, sans code exécutable, ce qui est
      fiable dans l'environnement Python embarqué de Pepper.
    - Les objets cv2.KeyPoint ne sont pas directement sérialisables ; ils sont
      donc convertis en une matrice numérique Nx7 pour la sauvegarde.

Utilisation :
    python3 utilities/extract_sift_descriptors.py
    (Exécutable depuis n'importe quel répertoire, les chemins sont résolus
    relativement à l'emplacement du script.)
"""

import os
import sys
import numpy as np
import cv2

# --- Importation conditionnelle de Pillow ---
# Pillow n'est utilisé qu'en solution de secours pour les formats d'image
# qu'OpenCV ne peut pas décoder nativement, en particulier le format AVIF.
try:
    from PIL import Image
    HAS_PILLOW = True
    # Activation du support AVIF si le plugin correspondant est installé
    try:
        import pillow_avif  
    except ImportError:
        pass
except ImportError:
    HAS_PILLOW = False


# --- Résolution des chemins du projet ---
# SCRIPT_DIR : répertoire contenant ce script (utilities/)
# PACKAGE_ROOT : racine du paquet pepper_biblo (un niveau au-dessus)
# BOOK_COVERS_DIR : dossier contenant les images de couvertures de livres
# SIFT_OUTPUT_DIR : dossier de destination pour les fichiers .npy générés
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PACKAGE_ROOT = os.path.dirname(SCRIPT_DIR)                      
BOOK_COVERS_DIR = os.path.join(PACKAGE_ROOT, 'resource', 'book_covers')
SIFT_OUTPUT_DIR = os.path.join(PACKAGE_ROOT, 'resource', 'sift_descriptors')

# Ensemble des extensions de fichiers image acceptées par le script
IMAGE_EXTENSIONS = {'.jpg', '.jpeg', '.png', '.bmp', '.tiff', '.tif',
                    '.webp', '.avif', '.pgm', '.ppm'}


def load_image_as_gray(image_path: str) -> np.ndarray:
    """Charge une image depuis le disque et la retourne en niveaux de gris.

    Cette fonction tente d'abord de lire l'image avec OpenCV. Si OpenCV échoue
    (par exemple pour le format AVIF), elle utilise Pillow en solution de
    secours. Si aucune des deux bibliothèques ne parvient à ouvrir le fichier,
    une exception RuntimeError est levée.

    Paramètres :
        image_path (str) : Chemin absolu ou relatif vers le fichier image.

    Retour :
        np.ndarray : Image en niveaux de gris sous forme de matrice NumPy
                     (dtype uint8, dimensions HxW).

    Lève :
        RuntimeError : Si ni OpenCV ni Pillow ne parviennent à lire l'image.
    """
    img = cv2.imread(image_path, cv2.IMREAD_GRAYSCALE)
    if img is not None:
        return img

    # Solution de secours via Pillow pour les formats non supportés par OpenCV
    if HAS_PILLOW:
        try:
            pil_img = Image.open(image_path).convert('L')
            return np.array(pil_img, dtype=np.uint8)
        except Exception as exc:
            raise RuntimeError(
                f"Pillow also failed to open '{image_path}': {exc}"
            ) from exc

    raise RuntimeError(
        f"Cannot open '{image_path}'. OpenCV failed and Pillow is not "
        f"installed. Install it with:  pip install Pillow pillow-avif-plugin"
    )


def keypoints_to_array(keypoints: list) -> np.ndarray:
    """Convertit une liste d'objets cv2.KeyPoint en une matrice NumPy Nx7.

    Les objets cv2.KeyPoint ne sont pas directement sérialisables par NumPy.
    Cette fonction extrait les sept attributs de chaque keypoint et les
    organise dans une matrice numérique pour permettre la sauvegarde en .npy.

    Colonnes de la matrice résultante :
        [0] x          — coordonnée x du point dans l'image
        [1] y          — coordonnée y du point dans l'image
        [2] size       — diamètre de la région caractéristique (échelle)
        [3] angle      — orientation du keypoint en degrés
        [4] response   — force de la réponse du détecteur
        [5] octave     — octave de la pyramide d'images où le point a été détecté
        [6] class_id   — identifiant de classe (non utilisé par SIFT, vaut -1)

    Paramètres :
        keypoints (list) : Liste d'objets cv2.KeyPoint à convertir.

    Retour :
        np.ndarray : Matrice de taille Nx7 en float64. Si la liste est vide,
                     retourne une matrice vide de dimensions (0, 7).
    """
    if not keypoints:
        return np.empty((0, 7), dtype=np.float64)

    rows = []
    for kp in keypoints:
        rows.append([
            kp.pt[0],
            kp.pt[1],
            kp.size,
            kp.angle,
            kp.response,
            float(kp.octave),
            float(kp.class_id),
        ])
    return np.array(rows, dtype=np.float64)


def array_to_keypoints(arr: np.ndarray) -> list:
    """Reconstruit une liste d'objets cv2.KeyPoint à partir d'une matrice Nx7.

    Cette fonction est l'inverse de keypoints_to_array(). Elle est utilisée par
    les nœuds de vision pour recharger les keypoints depuis les fichiers .npy
    et les fournir au matcher FLANN (cv2.FlannBasedMatcher) lors de la
    reconnaissance en temps réel.

    Paramètres :
        arr (np.ndarray) : Matrice Nx7 en float64, où chaque ligne représente
                           un keypoint avec les colonnes [x, y, size, angle,
                           response, octave, class_id].

    Retour :
        list : Liste d'objets cv2.KeyPoint reconstruits.
    """
    keypoints = []
    for row in arr:
        kp = cv2.KeyPoint(
            x=float(row[0]),
            y=float(row[1]),
            size=float(row[2]),
            angle=float(row[3]),
            response=float(row[4]),
            octave=int(row[5]),
            class_id=int(row[6]),
        )
        keypoints.append(kp)
    return keypoints


def extract_and_save(image_path: str, output_dir: str) -> None:
    """Extrait les caractéristiques SIFT d'une image et les sauvegarde en .npy.

    Le processus se déroule en quatre étapes :
        1. Chargement de l'image en niveaux de gris.
        2. Détection des keypoints et calcul des descripteurs SIFT (limité à
           1500 features maximum pour éviter le bruit sur les images très
           texturées ou de grande taille).
        3. Conversion des keypoints en matrice numérique sérialisable.
        4. Sauvegarde des deux fichiers .npy dans le dossier de sortie.

    Fichiers produits pour une image nommée '<nom>.ext' :
        - <nom>_keypoints.npy    → Matrice Nx7 (float64)
        - <nom>_descriptors.npy  → Matrice Nx128 (float32)

    Paramètres :
        image_path (str) : Chemin complet vers l'image de couverture à traiter.
        output_dir (str) : Chemin du dossier où sauvegarder les fichiers .npy.

    Retour :
        None
    """
    stem = os.path.splitext(os.path.basename(image_path))[0]

    # Étape 1 — Chargement de l'image en niveaux de gris
    gray = load_image_as_gray(image_path)
    print(f"  Loaded: {os.path.basename(image_path)}  "
          f"({gray.shape[1]}x{gray.shape[0]} px)")

    # Étape 2 — Détection et calcul des descripteurs SIFT
    # Le nombre de features est plafonné à 1500 pour ne conserver que les
    # keypoints les plus robustes et éviter qu'une image très détaillée ne
    # génère trop de bruit lors du matching.
    sift = cv2.SIFT_create(nfeatures=1500)
    keypoints, descriptors = sift.detectAndCompute(gray, None)

    if descriptors is None:
        print(f"  ⚠  No keypoints found in '{os.path.basename(image_path)}'. "
              "Saving empty arrays.")
        descriptors = np.empty((0, 128), dtype=np.float32)

    # Étape 3 — Conversion des keypoints en matrice NumPy sérialisable
    kp_array = keypoints_to_array(keypoints)

    # Étape 4 — Sauvegarde des fichiers .npy (les descripteurs restent en
    # float32, qui est la précision native de l'algorithme SIFT)
    kp_path = os.path.join(output_dir, f"{stem}_keypoints.npy")
    desc_path = os.path.join(output_dir, f"{stem}_descriptors.npy")

    np.save(kp_path, kp_array)
    np.save(desc_path, descriptors)

    print(f"  ✓ {len(keypoints)} keypoints  →  {os.path.basename(kp_path)}")
    print(f"  ✓ descriptors {descriptors.shape}  →  {os.path.basename(desc_path)}")


def main() -> int:
    """Point d'entrée principal du script d'extraction SIFT.

    Cette fonction orchestre l'ensemble du processus d'extraction :
        1. Vérification de l'existence du dossier de couvertures.
        2. Création du dossier de sortie si nécessaire.
        3. Collecte et tri des fichiers image valides.
        4. Extraction et sauvegarde des descripteurs pour chaque image.

    Retour :
        int : Code de retour (0 = succès, 1 = erreur).
    """
    print("=" * 60)
    print("  SIFT Descriptor Extraction pepper_biblo")
    print("=" * 60)

    # Vérification de l'existence du dossier contenant les couvertures
    if not os.path.isdir(BOOK_COVERS_DIR):
        print(f"\n✗ Book covers directory not found:\n  {BOOK_COVERS_DIR}")
        return 1

    # Création du dossier de sortie s'il n'existe pas encore
    os.makedirs(SIFT_OUTPUT_DIR, exist_ok=True)

    # Collecte des fichiers image dont l'extension est reconnue, triés par
    # ordre alphabétique pour un traitement reproductible
    image_files = sorted([
        f for f in os.listdir(BOOK_COVERS_DIR)
        if os.path.splitext(f)[1].lower() in IMAGE_EXTENSIONS
    ])

    if not image_files:
        print(f"\n✗ No image files found in:\n  {BOOK_COVERS_DIR}")
        return 1

    print(f"\nFound {len(image_files)} image(s) in book_covers/:\n")

    # Traitement séquentiel de chaque image de couverture
    for fname in image_files:
        full_path = os.path.join(BOOK_COVERS_DIR, fname)
        try:
            extract_and_save(full_path, SIFT_OUTPUT_DIR)
        except Exception as exc:
            print(f"  ✗ ERROR processing '{fname}': {exc}")
        print()

    print(f"Descriptors saved to:\n  {SIFT_OUTPUT_DIR}")
    print("=" * 60)
    return 0


if __name__ == '__main__':
    sys.exit(main())
