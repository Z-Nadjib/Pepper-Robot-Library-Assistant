# Théorie du V-SLAM

<div class="node-meta">
  <div class="node-meta-item"><strong>Domaine</strong>Vision par ordinateur · Robotique</div>
  <div class="node-meta-item"><strong>Type</strong>SLAM visuel orienté features</div>
  <div class="node-meta-item"><strong>Capteur</strong>Caméra RGB-D (Pepper)</div>
  <div class="node-meta-item"><strong>Approche</strong>ORB + Géométrie épipolaire + Kalman</div>
</div>

---

## 1. Définition

Le **SLAM** (*Simultaneous Localization and Mapping*) est le processus par lequel un robot construit une carte de son environnement tout en estimant sa propre position dans cette carte, sans connaissance préalable de l'un ou de l'autre.

Les deux processus sont couplés : la qualité de la localisation dépend de la carte, et la qualité de la carte dépend de la localisation.

```mermaid
flowchart LR
    S([Capteurs]) --> O[Observations]
    O --> L{Localisation}
    O --> M{Cartographie}
    L <-->|Dépendance mutuelle| M
    M --> C([Carte globale])
    L --> P([Pose du robot])
    style L fill:#7c4dff22,stroke:#7c4dff
    style M fill:#00e5ff22,stroke:#00e5ff
```

### Visuel vs Classique

| Critère | SLAM classique (LiDAR/Roues) | VSLAM (Caméra) |
|--------|------------------------------|-----------------|
| Capteur | LiDAR, encodeurs | Caméra RGB ou RGB-D |
| Coût | Élevé | Faible |
| Densité | Sparse (nuage de points) | Dense possible |
| Échelle | Métrique directe | **Ambiguïté d'échelle** (monoculaire) |
| Robustesse | Bonne en extérieur | Sensible à la lumière |
| Sémantique | Non | Oui (avec deep learning) |

---

## 2. Architecture générale

Un système VSLAM basé sur les features suit invariablement ce schéma :

```mermaid
flowchart TD
    IMG["🎥 Image RGB (t)"]
    PRE["Prétraitement\n(masquage, filtrage)"]
    FD["Détection de features\n(ORB / SIFT / FAST)"]
    FM["Mise en correspondance\n(BFMatcher + ratio test)"]
    GEO["Estimation géométrique\n(Matrice Essentielle)"]
    POSE["Décomposition de pose\n(R, t)"]
    ACC["Accumulation\n(chaîne de poses)"]
    MAP["Carte 3D / 2D"]

    IMG --> PRE --> FD --> FM --> GEO --> POSE --> ACC --> MAP

    style IMG  fill:#1a1a2e,stroke:#7c4dff,color:#fff
    style PRE  fill:#1a1a2e,stroke:#7c4dff,color:#fff
    style FD   fill:#1a1a2e,stroke:#00e5ff,color:#fff
    style FM   fill:#1a1a2e,stroke:#00e5ff,color:#fff
    style GEO  fill:#1a1a2e,stroke:#7c4dff,color:#fff
    style POSE fill:#1a1a2e,stroke:#7c4dff,color:#fff
    style ACC  fill:#1a1a2e,stroke:#00e5ff,color:#fff
    style MAP  fill:#2a0a4a,stroke:#7c4dff,color:#fff
```

---

## 3. Détection de features

### 3.1 Pourquoi des features ?

Plutôt que de traiter chaque pixel (coûteux), on extrait des **points d'intérêt** reproductibles et discriminants : des régions de l'image reconnaissables d'un frame à l'autre malgré les changements de point de vue, d'éclairage, et de rotation.

### 3.2 ORB : FAST + BRIEF

**ORB** (*Oriented FAST and Rotated BRIEF*) combine deux algorithmes :

=== "FAST — Détecteur de coins"

    **FAST** (*Features from Accelerated Segment Test*) détecte les coins en testant un cercle de 16 pixels autour de chaque candidat \(p\) :

    $$
    I(x) > I(p) + \varepsilon \quad \text{ou} \quad I(x) < I(p) - \varepsilon
    \quad \text{pour } n \geq 12 \text{ pixels consécutifs}
    $$

    où \(I(p)\) est l'intensité au point central et \(\varepsilon\) le seuil de contraste.

    ORB ajoute une **orientation** \(\theta\) calculée par le moment d'intensité :

    $$
    m_{pq} = \sum_{x,y} x^p\, y^q\, I(x,y)
    $$

    $$
    \theta = \text{atan2}(m_{01},\, m_{10})
    $$

=== "BRIEF — Descripteur binaire"

    **BRIEF** (*Binary Robust Independent Elementary Features*) encode chaque feature par un vecteur binaire de 256 bits :

    $$
    \tau(p;\, x, y) = \begin{cases} 1 & \text{si } I(p_x) < I(p_y) \\ 0 & \text{sinon} \end{cases}
    $$

    ORB applique une **rotation** de \(\theta\) aux paires de points pour obtenir **rBRIEF**, invariant en rotation.

    La distance entre deux descripteurs est la **distance de Hamming** :

    $$
    d_H(d_1, d_2) = \text{popcount}(d_1 \oplus d_2)
    $$

!!! info "Avantages d'ORB"
    - Temps réel : ~10× plus rapide que SIFT
    - Descripteur binaire : distance de Hamming en O(1) avec `popcount`
    - Invariant rotation + échelle
    - Libre de droits (contrairement à SIFT/SURF)

### 3.3 Mise en correspondance

Après extraction, on associe chaque feature de l'image \(t\) à son meilleur candidat dans l'image \(t-1\) via **BFMatcher** (*Brute-Force Matcher*).

Pour éliminer les faux positifs, on applique le **test du ratio de Lowe** :

$$
\frac{d(m_1)}{d(m_2)} < r_{\text{lowe}} \quad (r_{\text{lowe}} = 0.75)
$$

Un match est valide seulement si la meilleure correspondance est significativement plus proche que la deuxième. Cela élimine les matches ambigus dans les zones texturées similaires.

```
d1 = 45   d2 = 61   →   45/61 = 0.74 < 0.75  ✓  match accepté
d1 = 52   d2 = 55   →   52/55 = 0.95 > 0.75  ✗  match rejeté (ambigu)
```

---

## 4. Géométrie épipolaire

### 4.1 La contrainte épipolaire

Quand une caméra se déplace de la position \(\mathbf{C}_1\) à \(\mathbf{C}_2\), un point 3D \(\mathbf{X}\) se projette en \(\mathbf{x}_1\) et \(\mathbf{x}_2\) dans les deux images. Ces trois entités sont **coplanaires** — elles définissent le **plan épipolaire**.

```
        X (point 3D)
       / \
      /   \
    x1     x2
     \     /
      C1--C2
        b (baseline)
```

La **contrainte épipolaire** impose :

$$
\mathbf{x}_2^T\, \mathbf{E}\, \mathbf{x}_1 = 0
$$

où \(\mathbf{E}\) est la **Matrice Essentielle**.

### 4.2 Matrice Essentielle

La Matrice Essentielle encode le mouvement de la caméra **dans le repère normalisé** (après correction par l'intrinsèque \(K\)) :

$$
\mathbf{E} = \mathbf{t}_\times \cdot \mathbf{R}
$$

où :

- \(\mathbf{R} \in SO(3)\) est la rotation entre les deux frames
- \(\mathbf{t} \in \mathbb{R}^3\) est la translation (direction uniquement, **norme = 1**)
- \(\mathbf{t}_\times\) est la matrice antisymétrique de \(\mathbf{t}\) :

$$
\mathbf{t}_\times = \begin{pmatrix} 0 & -t_z & t_y \\ t_z & 0 & -t_x \\ -t_y & t_x & 0 \end{pmatrix}
$$

!!! warning "Ambiguïté d'échelle"
    La Matrice Essentielle ne peut estimer que la **direction** de \(\mathbf{t}\), pas sa **norme**.
    Le vecteur de translation est normalisé : \(\|\mathbf{t}\| = 1\).
    Cela crée l'**ambiguïté d'échelle**, le problème central du VSLAM monoculaire.

### 4.3 Estimation RANSAC

Les correspondances de features contiennent toujours des **outliers** (faux matches, occultations, points en mouvement). RANSAC (*Random Sample Consensus*) permet une estimation robuste :

```
Pour i = 1..N_iter :
  1. Tirer 5 correspondances aléatoires (minimum pour E)
  2. Calculer E candidate avec les 5 points
  3. Compter les inliers : |x2^T E x1| < ε
  4. Garder E avec le plus grand nombre d'inliers
```

La probabilité que RANSAC trouve la bonne solution :

$$
p = 1 - (1 - w^n)^N
$$

où \(w\) est la fraction d'inliers, \(n = 5\) le minimal set, et \(N\) le nombre d'itérations.

### 4.4 Décomposition M.E

Par **SVD** (*Singular Value Decomposition*) :

$$
\mathbf{E} = \mathbf{U} \begin{pmatrix} 1 & 0 & 0 \\ 0 & 1 & 0 \\ 0 & 0 & 0 \end{pmatrix} \mathbf{V}^T
$$

On extrait **4 solutions possibles** \((R_1, t)\), \((R_1, -t)\), \((R_2, t)\), \((R_2, -t)\) où :

$$
\mathbf{R}_{1,2} = \mathbf{U}\, \mathbf{W}^{\pm 1}\, \mathbf{V}^T \quad,\quad \mathbf{t} = \mathbf{U}_{:,2}
$$

avec \(\mathbf{W} = \begin{pmatrix} 0 & -1 & 0 \\ 1 & 0 & 0 \\ 0 & 0 & 1 \end{pmatrix}\).

La solution physiquement valide est sélectionnée par le **test de chéralité** : les points 3D reconstitués doivent être **devant les deux caméras**.

---

## 5. Accumulation de poses

### 5.1 Intégration trajectoire

À chaque frame \(t\), on obtient la transformation relative \((R_t, t_t)\). La pose globale s'accumule par composition :

$$
\mathbf{T}_t = \mathbf{T}_{t-1} \cdot \Delta\mathbf{T}_t
\quad\text{où}\quad
\mathbf{T} = \begin{pmatrix} \mathbf{R} & \mathbf{t} \\ \mathbf{0} & 1 \end{pmatrix} \in SE(3)
$$

### 5.2 Dérive d'odométrie

L'intégration successive accumule les erreurs. Sans **fermeture de boucle** (*loop closure*), la trajectoire **dérive** :

```mermaid
flowchart LR
    T0["T₀"] -->|"ΔT₁ + ε₁"| T1["T₁"]
    T1 -->|"ΔT₂ + ε₂"| T2["T₂"]
    T2 -->|"ΔT₃ + ε₃"| T3["T₃"]
    T3 -->|"ΔT_n + ε_n"| TN["T_N\n(dérivé)"]
    style TN fill:#ff444422,stroke:#ff4444
```

!!! note "Implémentation dans ce projet"
    Le système actuel n'implémente **pas** de fermeture de boucle. La dérive est compensée par :
    - La fusion avec l'odométrie des roues (voir [Estimation d'échelle](noeuds/scale_estimator.md))
    - La réinitialisation de pose via RViz (`/initialpose`)

---

## 6. Le problème de l'échelle

### 6.1 Ambiguïté fondamentale

Pour une caméra **monoculaire**, une scène deux fois plus grande avec un robot se déplaçant deux fois plus vite produit **exactement la même séquence d'images**. Il est donc impossible de distinguer ces deux situations à partir des seules images.

Formellement, si \((R, t, \mathbf{X}_i)\) est une solution, alors \((R, \lambda t, \lambda \mathbf{X}_i)\) est aussi une solution pour tout \(\lambda > 0\).

### 6.2 Mise à l'échelle

Pour lever cette ambiguïté, on peut utiliser :

| Source | Méthode | Précision |
|--------|---------|-----------|
| Odométrie des roues | Fusion à posteriori (Kalman) | Bonne si peu de glissement |
| Capteur de profondeur (RGB-D) | Mesure directe de \(Z\) | Excellente |
| Objets de taille connue | Calibration scène | Très bonne |
| Deux caméras (stéréo) | Baseline calibrée | Excellente |
| IMU | Intégration d'accélération | Bonne à court terme |

!!! success "Solution retenue dans ce projet"
    On utilise un **filtre de Kalman 1D** fusionnant :

    - \(d_{\text{visual}}\) : déplacement estimé par vision (unités arbitraires)
    - \(d_{\text{odom}}\) : déplacement mesuré par les roues (mètres)

    $$
    k_{\text{inst}} = \frac{d_{\text{odom}}}{d_{\text{visual}}}
    \quad\longrightarrow\quad
    k_{\text{filtered}} = \text{Kalman}(k_{\text{inst}})
    $$

    Voir la page [Estimation d'échelle](noeuds/scale_estimator.md) pour les détails.

---

## 7. Cartographie

### 7.1 Modèle probabiliste

On modélise l'état de chaque cellule \(m_i\) de la grille par sa probabilité d'être occupée \(P(m_i = 1 \mid z_{1:t})\), conditionnellement aux mesures passées.

La mise à jour bayésienne d'une cellule après une observation \(z_t\) :

$$
P(m_i \mid z_{1:t}) = \frac{P(z_t \mid m_i)\, P(m_i \mid z_{1:t-1})}{P(z_t \mid z_{1:t-1})}
$$

### 7.2 Représentation log-odds

Pour éviter les instabilités numériques et accélérer le calcul, on représente chaque cellule par son **log-odds** :

$$
l(m_i) = \log \frac{P(m_i = 1)}{1 - P(m_i = 1)}
$$

La mise à jour devient une **simple addition** :

$$
l_t(m_i) = l_{t-1}(m_i) + \underbrace{l_{\text{occ}}}_{\text{si occupé}} \quad \text{ou} \quad l_{t-1}(m_i) + \underbrace{l_{\text{free}}}_{\text{si libre}}
$$

La probabilité se retrouve par la sigmoïde inverse :

$$
P(m_i = 1) = 1 - \frac{1}{1 + e^{l(m_i)}}
$$

### 7.3 Modèle capteur simplifié

Pour une mesure de profondeur pointant vers la cellule \(m_i\) :

$$
l_{\text{sensor}}(m_i) = \begin{cases}
l_{\text{occ}} > 0 & \text{si } m_i \text{ est la cellule de l'obstacle} \\
l_{\text{free}} < 0 & \text{si } m_i \text{ est entre le capteur et l'obstacle} \\
0 & \text{sinon}
\end{cases}
$$

Les valeurs utilisées dans ce projet :

| Paramètre | Valeur | Signification |
|-----------|--------|---------------|
| \(l_{\text{occ}}\) source sémantique | +2.0 | Fort indice d'occupation |
| \(l_{\text{occ}}\) source RGBD | +1.2 | Indice modéré |
| \(l_{\text{free}}\) | −0.4 | Espace libre (plus prudent) |
| \(l_{\text{min}}\) | −5.0 | Saturation libre |
| \(l_{\text{max}}\) | +5.0 | Saturation occupé |

### 7.4 Ray casting

Pour marquer les cellules libres sur le chemin du capteur jusqu'à l'obstacle, on utilise l'algorithme de **Bresenham** (discrétisation de droite) :

```mermaid
flowchart LR
    C["📷 Caméra\n(cellule origine)"] -->|"l_free"| F1[" "]
    F1 -->|"l_free"| F2[" "]
    F2 -->|"l_free"| F3[" "]
    F3 -->|"l_occ"| OBS["🟥 Obstacle\n(cellule terminale)"]
    style C   fill:#7c4dff22,stroke:#7c4dff
    style OBS fill:#ff444433,stroke:#ff4444
    style F1  fill:#00e5ff11,stroke:#00e5ff44
    style F2  fill:#00e5ff11,stroke:#00e5ff44
    style F3  fill:#00e5ff11,stroke:#00e5ff44
```

---

## 8. Intégration sémantique

### 8.1 Problèmes

L'environnement bibliothèque présente deux sources de défaillance pour l'odométrie visuelle :

- **Personnes en mouvement** : les features extraites sur des humains sont incohérentes entre frames
- **Surfaces peu texturées** : murs lisses, tableaux blancs → très peu de primitives ORB détectables

### 8.2 Approche hybrid

Le prétraitement YOLO résout ces deux problèmes :

```mermaid
flowchart TD
    YOLO["🤖 YOLO v8\n(inférence unique)"]
    YOLO --> P["Personnes détectées\nClasse 0"]
    YOLO --> O["Obstacles détectés\nClasses 56–73"]

    P -->|"Masquage"| MRGB["RGB masqué\n→ ORB ne voit pas les personnes"]
    P -->|"Zéro depth"| MDEPTH["Depth masquée\n→ pas de points 3D parasites"]

    O -->|"Texture synthétique\n(checker + bruit)"| TDEPTH["Depth texturée\n→ ORB trackable sur obstacles"]
    O -->|"Masque binaire"| CLOUD["Nuage sémantique\n→ géométrie précise des objets"]

    style YOLO  fill:#7c4dff33,stroke:#7c4dff
    style MRGB  fill:#1a1a2e,stroke:#00e5ff
    style TDEPTH fill:#1a1a2e,stroke:#00e5ff
    style CLOUD fill:#1a1a2e,stroke:#00e5ff
```

!!! tip "Texture synthétique — intuition"
    Les surfaces planes (tables, bureaux) n'ont pas de texture naturelle.
    On injecte un **patron en damier 8×8 pixels** avec gradient de profondeur et bruit gaussien.
    Cela crée des features ORB **stables** et **géométriquement cohérentes** sur les obstacles.

---

## 9. Résumé mathématique

$$
\underbrace{I_t}_{\text{image RGB}} \xrightarrow{\text{YOLO}} \underbrace{I_t^{\text{masked}}}_{\text{sans personnes}}
\xrightarrow{\text{ORB}} \underbrace{\{kp_i, d_i\}}_{\text{features}}
$$

$$
\xrightarrow{\text{BFMatcher + Lowe}} \underbrace{\mathcal{M}_t}_{\text{correspondances}}
\xrightarrow{\text{RANSAC + E}} \underbrace{(R_t, t_t)}_{\text{pose relative}}
$$

$$
\xrightarrow{\text{SE(3) chain}} \underbrace{\mathbf{T}_t}_{\text{pose globale (arb. scale)}}
\xrightarrow{\text{Kalman scale}} \underbrace{\mathbf{T}_t^{\text{m}}}_{\text{pose en mètres}}
$$

$$
\xrightarrow{\text{depth back-proj + log-odds}} \underbrace{\mathcal{G}_t}_{\text{carte d'occupation 2D}}
$$

---

## Références

- Mur-Artal, R., Montiel, J.M.M., Tardos, J.D. (2015). **ORB-SLAM: A Versatile and Accurate Monocular SLAM System**. *IEEE Trans. Robotics.*
- Rublee, E. et al. (2011). **ORB: An efficient alternative to SIFT or SURF**. *ICCV.*
- Hartley, R., Zisserman, A. (2003). **Multiple View Geometry in Computer Vision**. Cambridge.
- Thrun, S., Burgard, W., Fox, D. (2005). **Probabilistic Robotics**. MIT Press.
- Elfes, A. (1989). **Using Occupancy Grids for Mobile Robot Perception and Navigation**. *IEEE Computer.*
