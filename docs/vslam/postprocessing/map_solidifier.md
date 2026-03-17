# Solidification de carte — `Map_Solidifier.py`

<div class="node-meta">
  <div class="node-meta-item"><strong>Fichier</strong>Utility/PostProcessingMAP/Map_Solidifier.py</div>
  <div class="node-meta-item"><strong>Type</strong>Script CLI (offline)</div>
  <div class="node-meta-item"><strong>Entrée</strong>Carte PGM brute (SLAM ou fusionnée)</div>
  <div class="node-meta-item"><strong>Sorties</strong>Carte propre + carte avec inflation</div>
</div>

---

## Rôle

Les cartes produites par le pipeline V-SLAM contiennent du **bruit** : petits clusters isolés, pixels occupés parasites flottant à l'intérieur des pièces, et murs en pointillés. Ce script nettoie la carte et ajoute un **layer d'inflation** — une zone de coût croissant autour de chaque obstacle — pour que le planificateur A* garde une marge de sécurité par rapport aux murs.

---

## Usage

```bash title="Usage de base"
python3 Utility/PostProcessingMAP/Map_Solidifier.py resource/map/session_.../map.pgm
```

```bash title="Paramètres personnalisés"
python3 Utility/PostProcessingMAP/Map_Solidifier.py carte.pgm \
    --inflate-r 12 \
    --min-size 30 \
    --output result.pgm
```

```bash title="Déploiement direct vers config/"
python3 Utility/PostProcessingMAP/Map_Solidifier.py resource/map/session_.../merged.pgm \
    --to-config pepper_slam_navigation/config/
```

L'option `--to-config` copie automatiquement la carte avec inflation vers `config/navigation_map.pgm` et met à jour le YAML correspondant — prête à être chargée par `navigation_node`.

---

## Paramètres CLI

| Paramètre | Défaut | Description |
|-----------|--------|-------------|
| `paths` | — | Fichier `.pgm` ou dossier contenant des PGMs |
| `--min-size` | `20` px | Taille min d'un cluster obstacle pour être conservé |
| `--close-r` | `2` px | Rayon de fermeture morphologique (lie les points proches) |
| `--inflate-r` | `3` px | Rayon du layer d'inflation (`3 px = 0.15 m` à 5 cm/px) |
| `--output` | auto | Chemin de sortie (défaut : `solid_YYYYMMDD_HHMMSS.pgm`) |
| `--to-config` | — | Dossier vers lequel copier la carte inflated pour la navigation |

---

## Pipeline de traitement

```mermaid
flowchart TD
    PGM["Carte PGM brute\\n(SLAM ou fusionnée)"] --> S1

    S1["[1] Suppression clusters\\n< min_size pixels\\n(scipy.ndimage.label)"]
    S1 --> S2["[2] Fermeture légère\\n(cv2.MORPH_CLOSE, rayon=2)\\nlie les points voisins sans épaissir"]
    S2 --> S3["[3] Nettoyage bruit intérieur\\n(flood-fill depuis les bords)\\nsupprime les obstacles isolés"]
    S3 --> S4["[4] Distance transform L2\\n(cv2.distanceTransform)\\ncalcul de l'éloignement aux obstacles"]
    S4 --> S5["[5] Reconstruction"]

    S5 --> CLEAN["solid.pgm\\n(carte propre, pour map_server)"]
    S5 --> INFLATED["solid_inflated.pgm\\n(avec layer inflation)"]
    S5 --> PREVIEW["solid_preview.png\\n(aperçu coloré)"]

    style CLEAN    fill:#7c4dff22,stroke:#7c4dff
    style INFLATED fill:#7c4dff22,stroke:#7c4dff
    style PREVIEW  fill:#00e5ff22,stroke:#00e5ff
```

---

## Layer d'inflation

L'inflation encode une **zone de coût** autour de chaque obstacle en valeurs de gris intermédiaires dans le PGM. Cela permet au planificateur A* de rester loin des murs sans avoir besoin d'un costmap dédié.

$$
\mathrm{co\hat{u}t}(d) = c_{\min} + \frac{d}{r_{\mathrm{inflate}}} \cdot (c_{\max} - c_{\min})
$$

avec $c_{\min} = 50$ (proche obstacle) et $c_{\max} = 210$ (bord de zone).

| Zone | Valeur PGM | Description |
|------|-----------|-------------|
| Obstacle | `0` | Noir — cellule occupée |
| Inflation proche | `50` | Sombre — dangereux (collé à un mur) |
| Inflation lointaine | `210` | Clair — quasi-libre (bord de la zone) |
| Libre | `254` | Blanc — navigable |
| Inconnu | `205` | Gris moyen — non exploré |

La carte **propre** (`solid.pgm`) est utilisée par `map_server` pour l'affichage dans RViz. La carte **inflated** (`solid_inflated.pgm`) est utilisée par `navigation_node` pour la planification A*.

---

## Visualisation de l'aperçu

Le script génère automatiquement un aperçu coloré PNG côte à côte :

- **Gauche** : carte avec inflation (gradient orange → jaune autour des obstacles, rouge = obstacles, blanc = libre, gris = inconnu)
- **Droite** : carte propre (binaire noir/blanc/gris)

---

## Sorties

```
resource/map/session_.../
├── solid_YYYYMMDD_HHMMSS.pgm          ← carte propre (map_server)
├── solid_YYYYMMDD_HHMMSS_inflated.pgm ← carte avec inflation (navigation)
├── solid_YYYYMMDD_HHMMSS.yaml         ← métadonnées Nav2-compatibles
└── solid_YYYYMMDD_HHMMSS_preview.png  ← aperçu coloré
```

Avec `--to-config config/` :

```
pepper_slam_navigation/config/
├── navigation_map.pgm   ← copie de la carte inflated
└── navigation_map.yaml  ← YAML mis à jour (même résolution/origine)
```

---

## Dépendances

```mermaid
flowchart LR
    SLAM["Pipeline V-SLAM\\nmap.pgm"] --> SOLID
    MERGED["Map_editor.py\\nmerged.pgm"] --> SOLID["Map_Solidifier.py"]
    SOLID -->|"navigation_map.pgm"| NAV["navigation_node\\n(planificateur A*)"]
    style SOLID fill:#7c4dff22,stroke:#7c4dff
```
