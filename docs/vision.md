# Reconnaissance Visuelle par SIFT

Le noeud `pepper_vision` est responsable de l'identification en temps reel des couvertures de livres a partir du flux video de la camera frontale de Pepper. Il s'appuie sur une approche classique de **correspondance de features** basee sur SIFT, combinee a une validation geometrique rigoureuse pour eliminer les faux positifs.

## Vue d'Ensemble du Pipeline

Le diagramme suivant illustre le pipeline complet, de la reception d'une image camera jusqu'a la publication du resultat :

```mermaid
flowchart TD
    A["Image camera<br/><small>sensor_msgs/Image</small>"]:::input --> B["Conversion BGR vers<br/>niveaux de gris<br/><small>cv_bridge + cvtColor</small>"]
    B --> C["Extraction SIFT<br/><small>keypoints + descripteurs 128D</small>"]
    C --> D{"Descripteurs<br/>valides ?"}
    D -- Non --> Z["Aucune detection"]:::reject
    D -- Oui --> E["Matching FLANN<br/><small>KD-Tree, k=2, pour chaque livre</small>"]
    E --> F["Test du ratio de Lowe<br/><small>seuil = 0.65</small>"]
    F --> G{"good_matches<br/>&#8805; 45 ?"}
    G -- Non --> Z
    G -- Oui --> H["Homographie RANSAC<br/><small>seuil reprojection = 5.0 px</small>"]
    H --> I{"Matrice H<br/>valide ?"}
    I -- Non --> Z
    I -- Oui --> J["Projection des 4 coins<br/><small>perspectiveTransform</small>"]
    J --> K{"Polygone<br/>convexe ?"}
    K -- Non --> Z
    K -- Oui --> L{"5 000 &lt; aire<br/>&lt; 90% frame ?"}
    L -- Non --> Z
    L -- Oui --> M["LIVRE RECONNU"]:::success
    M --> N{"Nouveau livre ?<br/><small>different du precedent</small>"}
    N -- Oui --> O["Publication sur<br/>/pepperbiblio_vision_book"]:::publish
    N -- Non --> P["Pas de publication<br/><small>deduplication</small>"]:::skip

    classDef input fill:#1565c0,color:#fff,stroke:#42a5f5
    classDef success fill:#2e7d32,color:#fff,stroke:#66bb6a
    classDef reject fill:#c62828,color:#fff,stroke:#ef5350
    classDef publish fill:#6a1b9a,color:#fff,stroke:#ce93d8
    classDef skip fill:#455a64,color:#b0bec5,stroke:#78909c
```

---

## Etape 1 : Extraction des Descripteurs SIFT

**SIFT** (Scale-Invariant Feature Transform) est un algorithme de detection de points d'interet et d'extraction de descripteurs, invariant aux changements d'echelle, de rotation et partiellement aux changements de point de vue.

### Principe

L'algorithme fonctionne en deux etapes principales :

1. **Detection des keypoints** : identification des points d'interet stables a travers les echelles via la **Difference de Gaussiennes** (DoG) :

$$
D(x, y, \sigma) = L(x, y, k\sigma) - L(x, y, \sigma)
$$

ou $L(x, y, \sigma) = G(x, y, \sigma) * I(x, y)$ est le resultat de la convolution de l'image $I$ avec un filtre gaussien d'ecart-type $\sigma$.

2. **Calcul des descripteurs** : pour chaque keypoint, un vecteur de **128 dimensions** est calcule a partir des gradients locaux orientes, rendant le descripteur robuste aux transformations geometriques.

!!! note "Parametres du detecteur"

    | Contexte | Configuration | Raison |
    |----------|--------------|--------|
    | Noeud temps reel (`pepper_vision.py`) | `cv2.SIFT_create()` | Aucune limite -- maximiser les chances de detection |
    | Pre-extraction offline (`extract_sift_descriptors.py`) | `cv2.SIFT_create(nfeatures=1500)` | Limiter a 1500 features pour eviter le bruit |

---

## Etape 2 : Matching FLANN

**FLANN** (Fast Library for Approximate Nearest Neighbors) permet de trouver efficacement les correspondances entre les descripteurs de la scene (image camera) et ceux de chaque livre dans la base de donnees.

Pour chaque descripteur d'un livre de reference, FLANN recherche les **deux plus proches voisins** (k=2) dans l'ensemble des descripteurs de la scene. Cette recherche par paire est necessaire pour le test du ratio de Lowe a l'etape suivante.

!!! info "Configuration FLANN"

    | Parametre | Valeur | Explication |
    |-----------|--------|-------------|
    | Algorithme | KD-Tree (`FLANN_INDEX_KDTREE = 1`) | Structure de recherche adaptee aux vecteurs de haute dimension |
    | Nombre d'arbres | 5 | Compromis entre vitesse de recherche et precision |
    | Verifications | 50 | Nombre de feuilles examinees par recherche |
    | k (kNN) | 2 | Necessaire pour le test du ratio de Lowe |

```python
FLANN_INDEX_KDTREE = 1
index_params = dict(algorithm=FLANN_INDEX_KDTREE, trees=5)
search_params = dict(checks=50)
flann = cv2.FlannBasedMatcher(index_params, search_params)

matches = flann.knnMatch(book_descriptors, scene_descriptors, k=2)
```

---

## Etape 3 : Test du Ratio de Lowe

Le **test du ratio de Lowe** est une methode de filtrage des correspondances proposee par David Lowe dans son article fondateur sur SIFT. Pour chaque paire de correspondances $(m_1, m_2)$ retournee par FLANN, on ne conserve la correspondance que si :

$$
\frac{d(m_1)}{d(m_2)} < 0.65
$$

ou $d(m_i)$ est la distance euclidienne entre les descripteurs. Ce test elimine les correspondances ambigues ou les deux meilleurs candidats ont des distances similaires.

!!! warning "Seuil strict"
    Le seuil de **0.65** utilise dans ce projet est plus strict que la valeur classique de **0.75** recommandee par Lowe. Ce choix delibere reduit significativement les faux positifs, au prix d'un nombre de correspondances valides plus faible. C'est pourquoi le seuil minimal de correspondances (`MIN_MATCH_COUNT = 45`) reste eleve.

```python
good_matches = []
for m, n in matches:
    if m.distance < 0.65 * n.distance:
        good_matches.append(m)
```

---

## Etape 4 : Validation Geometrique et Bounding Box

Meme apres le filtrage par le ratio de Lowe, des faux positifs peuvent subsister. La validation geometrique ajoute trois niveaux de verification supplementaires. De plus, l'homographie permet de **projeter les contours de la couverture** dans l'image camera, generant ainsi une **bounding box** (polygone englobant) autour du livre detecte.

### 4.1 -- Homographie RANSAC et Bounding Box

L'**homographie** est une transformation projective 3x3 qui mappe les points de l'image de reference (couverture du livre) vers les points correspondants dans l'image camera. Le calcul utilise l'algorithme **RANSAC** (Random Sample Consensus) pour etre robuste aux outliers :

```python
H, mask = cv2.findHomography(src_pts, dst_pts, cv2.RANSAC, 5.0)
```

Le seuil de reprojection de **5.0 pixels** signifie qu'un point est considere comme inlier si sa projection par la matrice H est a moins de 5 pixels de sa position reelle dans l'image camera.

Une fois la matrice H calculee, les **quatre coins** de la couverture originale sont projetes dans l'image camera via `cv2.perspectiveTransform`. Le polygone resultant forme la **bounding box** du livre detecte, qui est ensuite tracee en vert sur l'image pour la visualisation en temps reel :

```python
pts = np.float32([[0, 0], [0, h-1], [w-1, h-1], [w-1, 0]]).reshape(-1, 1, 2)
dst = cv2.perspectiveTransform(pts, H)
frame = cv2.polylines(frame, [np.int32(dst)], True, (0, 255, 0), 3, cv2.LINE_AA)
```

### 4.2 -- Verification de Convexite

Avant d'accepter la bounding box comme valide, le polygone projete doit etre **convexe** :

```python
pts = np.float32([[0, 0], [0, h-1], [w-1, h-1], [w-1, 0]]).reshape(-1, 1, 2)
dst = cv2.perspectiveTransform(pts, H)

if cv2.isContourConvex(np.int32(dst)):
    # Detection geometriquement coherente
```

Un polygone non convexe (croise ou tordu) indique generalement une homographie degeneree due a de fausses correspondances.

### 4.3 -- Verification d'Aire

Le dernier filtre verifie que l'aire du polygone projete est dans des bornes raisonnables :

- **Aire minimale** : `5 000 px`$^2$ -- elimine les minuscules artefacts
- **Aire maximale** : `90% de l'aire du frame` -- elimine les faux positifs couvrant tout l'ecran

```python
area = cv2.contourArea(np.int32(dst))
frame_area = frame.shape[0] * frame.shape[1]

if 5000 < area < (frame_area * 0.9):
    recognized_now = best_book
```

---

## Seuils Critiques

!!! warning "Recapitulatif des seuils"

    | Constante | Valeur | Role |
    |-----------|--------|------|
    | `MIN_MATCH_COUNT` | 45 | Minimum de bonnes correspondances SIFT pour valider une detection |
    | Ratio de Lowe | 0.65 | Seuil de filtrage des correspondances ambigues |
    | RANSAC reprojection | 5.0 px | Tolerance geometrique pour l'homographie |
    | Aire minimale | 5 000 px$^2$ | Elimine les artefacts et micro-detections |
    | Aire maximale | 90% du frame | Elimine les faux positifs plein ecran |

---

## Base de Donnees Pre-Calculee

### Strategie de Pre-Calcul

Pour eviter de recalculer les descripteurs SIFT des images de reference a chaque demarrage du noeud, les features sont **pre-extraites une seule fois** via l'utilitaire `extract_sift_descriptors.py` et stockees sous forme de fichiers NumPy binaires (`.npy`).

Au lancement, le noeud `pepper_vision` charge simplement ces fichiers depuis le dossier `resource/sift_descriptors/`, ce qui accelere considerablement le temps de demarrage.

### Structure des Fichiers

```
resource/sift_descriptors/
    le_bon_gros_geant_keypoints.npy       # Matrice Nx7 (float64)
    le_bon_gros_geant_descriptors.npy     # Matrice Nx128 (float32)
    codes_secrets_keypoints.npy
    codes_secrets_descriptors.npy
    lovecraft_keypoints.npy
    lovecraft_descriptors.npy
```

### Serialisation des KeyPoints

Les objets `cv2.KeyPoint` d'OpenCV ne sont pas directement serialisables avec NumPy. Ils sont donc convertis en une **matrice numerique Nx7** ou chaque ligne contient :

| Colonne | Attribut | Type |
|---------|----------|------|
| 0 | `x` | float64 |
| 1 | `y` | float64 |
| 2 | `size` | float64 |
| 3 | `angle` | float64 |
| 4 | `response` | float64 |
| 5 | `octave` | int |
| 6 | `class_id` | int |

La reconversion est effectuee au chargement par une boucle qui reconstruit les objets `cv2.KeyPoint` a partir de chaque ligne de la matrice.

---

## Outils Utilitaires

### `extract_sift_descriptors.py`

Utilitaire offline qui parcourt le dossier `resource/book_covers/`, extrait les descripteurs SIFT de chaque image de couverture (limite a 1500 features) et les sauvegarde en `.npy`.

!!! tip "Formats supportes"
    L'utilitaire supporte les formats standards (JPEG, PNG, BMP, TIFF, WebP) via OpenCV, avec un **fallback Pillow** pour les formats non supportes comme **AVIF**.

```bash
python3 Utility/extract_sift_descriptors.py
```

### `test_pc_camera_matcher.py`

Script standalone qui reproduit le **pipeline complet de reconnaissance** en utilisant la webcam du PC, sans necessiter ROS 2 ni le robot Pepper. Ideal pour tester et valider le systeme de vision en local.

Il utilise exactement les memes parametres que le noeud `pepper_vision` (FLANN, ratio de Lowe 0.65, MIN_MATCH_COUNT = 45, homographie RANSAC, convexite, aire) et importe directement les fonctions de serialisation depuis `extract_sift_descriptors.py`.

```bash
python3 Utility/test_pc_camera_matcher.py
```

### `injecting_test_image_in_rosbag.py`

Noeud ROS 2 qui simule le flux camera de Pepper en publiant une image statique a **5 Hz** sur le topic `/pepper_robot/camera/front/camera/image_raw`. L'image est redimensionnee (300x300 max) et centree sur un fond noir de 640x480 pixels, reproduisant les conditions de la camera reelle.

```bash
python3 Utility/injecting_test_image_in_rosbag.py resource/book_covers/lovecraft.jpg
```

### `speach_testing_in_Choregraphe.py`

Utilitaire de test des dialogues QiChat en mode texte via le SDK **NAOqi** (qi). Il se connecte directement a Pepper (ou a Choregraphe en mode simulation), charge un fichier `.top` et permet de tester le dialogue en tapant les phrases au clavier au lieu de parler au microphone.

```bash
python3 Utility/speach_testing_in_Choregraphe.py
```

!!! note "Independant de ROS 2"
    Ce script utilise l'API NAOqi native et ne necessite pas ROS 2. Il se connecte directement au robot via TCP (par defaut : `10.79.194.202:9559`).

---
