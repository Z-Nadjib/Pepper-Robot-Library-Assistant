# Fusion de cartes — `Map_editor.py`

<div class="node-meta">
  <div class="node-meta-item"><strong>Fichier</strong>Utility/PostProcessingMAP/Map_editor.py</div>
  <div class="node-meta-item"><strong>Type</strong>Outil interactif (offline)</div>
  <div class="node-meta-item"><strong>Interface</strong>OpenCV GUI</div>
  <div class="node-meta-item"><strong>Sortie</strong>Carte fusionnée PGM + YAML</div>
</div>

---

## Rôle

Outil de post-traitement interactif pour **fusionner deux cartes PGM** issues de sessions de cartographie différentes. Lorsque le robot a exploré le même espace en plusieurs sessions (avec dérive odométrique entre les sessions), cet outil permet de recaler les deux cartes manuellement et de les fusionner en une seule carte cohérente.

---

## Usage

```bash
python3 Utility/PostProcessingMAP/Map_editor.py
```

L'outil ouvre deux fenêtres OpenCV côte à côte — une pour chaque carte — et guide l'utilisateur à travers les étapes de correspondance et de fusion.

---

## Pipeline interactif

```mermaid
flowchart TD
    LOAD["Chargement\\ncarte_A.pgm + carte_B.pgm"] --> CLICK["Sélection de points\\ncorrespondants (clic)"]
    CLICK --> MATCH["≥ 3 paires de points"]
    MATCH --> EST["estimateAffinePartial2D\\n(LMEDS — robuste aux outliers)"]
    EST --> WARP["Warp de la carte B\\nvers le repère de A"]
    WARP --> MERGE["Fusion pixel-wise\\nmin(A, B) sur zones occupées"]
    MERGE --> PAINT["Mode Paint (optionnel)\\nSélection de zones à effacer"]
    PAINT --> DRAW["Mode Draw (optionnel)\\nAjout d'obstacles manuels"]
    DRAW --> SAVE["Sauvegarde\\nmerged_YYYYMMDD_HHMMSS.pgm + .yaml"]

    style SAVE fill:#7c4dff22,stroke:#7c4dff
```

---

## Modes interactifs

### Mode correspondance

L'utilisateur clique sur des points **identifiables dans les deux cartes** (coins de mur, jonctions de couloirs) pour définir des paires de correspondance.

| Action | Effet |
|--------|-------|
| Clic sur carte A | Pose un point source (rouge) |
| Clic sur carte B | Pose le point correspondant (vert) |
| `r` | Supprime la dernière paire |
| `c` | Lance l'estimation de la transformation |

!!! warning "Nombre minimum de paires"
    Au moins **3 paires de points** sont nécessaires pour estimer la transformation rigide. Plus il y en a, plus le recalage sera robuste.

---

### Mode Paint

Après la fusion, des artefacts peuvent subsister (murs fantômes, obstacles mal recalés). Le mode paint permet de les effacer.

| Action | Effet |
|--------|-------|
| `p` | Active le mode paint |
| Clic + glisser | Sélectionne une zone rectangulaire |
| `Espace` | Efface la zone sélectionnée (remise à inconnu) |

---

### Mode Draw

Permet d'ajouter manuellement des obstacles qui n'auraient pas été capturés lors de la cartographie.

| Action | Effet |
|--------|-------|
| `d` | Active le mode draw |
| Clic + glisser | Trace un segment obstacle (noir) |
| `z` | Annule le dernier tracé |

---

## Transformation rigide estimée

L'outil utilise `cv2.estimateAffinePartial2D` avec l'estimateur **LMEDS** (Least Median of Squares) — plus robuste aux mauvaises correspondances que RANSAC sur des petits ensembles de points :

$$
\begin{pmatrix} x' \\ y' \end{pmatrix} = s \cdot \begin{pmatrix} \cos\theta & -\sin\theta \\ \sin\theta & \cos\theta \end{pmatrix} \begin{pmatrix} x \\ y \end{pmatrix} + \begin{pmatrix} t_x \\ t_y \end{pmatrix}
$$

La transformation est une **similitude 2D** (rotation + translation + facteur d'échelle uniforme) — adaptée au recalage de cartes issues du même capteur.

---

## Fusion des cartes

Une fois la carte B transformée dans le repère de A, la fusion est réalisée pixel par pixel :

| Pixel A | Pixel B | Résultat |
|---------|---------|----------|
| Occupé (0) | quelconque | Occupé |
| quelconque | Occupé (0) | Occupé |
| Libre (254) | Libre (254) | Libre |
| Inconnu (205) | Inconnu (205) | Inconnu |
| Libre | Inconnu | Libre |

---

## Visualisation

![Résultat de la fusion de cartes](../../assets/images/repair.png){ style="display: block; margin: 0 auto; width: 85%;" }

---

## Sorties

```
resource/map/session_.../
├── merged_YYYYMMDD_HHMMSS.pgm    ← carte fusionnée
└── merged_YYYYMMDD_HHMMSS.yaml   ← métadonnées Nav2-compatibles
```

Le YAML généré est compatible avec `map_server` de Nav2 et `Map_Solidifier.py`.

---

## Dépendances

```mermaid
flowchart LR
    SA["Session A\\nmap.pgm"] --> ED["Map_editor.py"]
    SB["Session B\\nmap.pgm"] --> ED
    ED --> MERGED["merged.pgm"]
    MERGED --> SOLID["Map_Solidifier.py\\n(nettoyage + inflation)"]
    style ED fill:#7c4dff22,stroke:#7c4dff
    style SOLID fill:#00e5ff22,stroke:#00e5ff
```
