#!/usr/bin/env python3
"""
map_solidify.py
───────────────
Solidifie les obstacles d'une carte PGM SLAM et ajoute un layer d'inflation.

• Points noirs   → obstacles durs (liés aux voisins proches sans épaissir)
• Zones blanches → espace libre navigable
• Layer inflation → gradient de coût autour de chaque obstacle

Étapes :
  1. Suppression micro-clusters de bruit         (--min-size, défaut: 20)
  2. Fermeture légère pour lier les points proches (--close-r,  défaut: 2)
  3. Nettoyage bruit intérieur (flood-fill)
  4. Layer d'inflation distance-based             (--inflate-r, défaut: 8)
  5. Reconstruction : occupé / inflation / libre / inconnu

Usage :
  python3 scripts/map_solidify.py resource/map/session_.../merged_.pgm
  python3 scripts/map_solidify.py carte.pgm --inflate-r 12 --output result.pgm

Sorties (dans le même dossier que la carte source) :
  solid_YYYYMMDD_HHMMSS.pgm        ← carte propre SANS inflation (pour map_server)
  solid_YYYYMMDD_HHMMSS_inflated.pgm ← carte AVEC layer inflation
  solid_YYYYMMDD_HHMMSS_preview.png  ← aperçu coloré
"""

import os
import sys
import glob
import argparse
import datetime

import cv2
import numpy as np
from scipy import ndimage
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OCC_THRESH   = 10
FREE_THRESH  = 245
PGM_OCCUPIED = 0
PGM_FREE     = 254
PGM_UNKNOWN  = 205

# Valeurs grises pour la zone d'inflation dans le PGM
INFLATE_NEAR = 50    # pixel collé à un obstacle (sombre)
INFLATE_FAR  = 210   # pixel au bord de la zone d'inflation (quasi-libre)


# ══════════════════════════════════════════════════════════════════════════════
#  I/O
# ══════════════════════════════════════════════════════════════════════════════

def load_pgm(path: str) -> np.ndarray:
    img = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
    if img is not None:
        return img
    with open(path, 'rb') as f:
        magic = f.readline().decode().strip()
        if magic != 'P5':
            raise ValueError(f'Format non supporté : {magic}')
        while True:
            line = f.readline().decode().strip()
            if not line.startswith('#'):
                break
        w, h = map(int, line.split())
        f.readline()
        return np.frombuffer(f.read(), dtype=np.uint8).reshape(h, w)


def save_pgm(img: np.ndarray, path: str):
    h, w = img.shape
    with open(path, 'wb') as f:
        f.write(f'P5\n{w} {h}\n255\n'.encode())
        f.write(img.tobytes())


def load_yaml_meta(pgm_path: str):
    yaml_path = pgm_path.replace('.pgm', '.yaml')
    res, ox, oy = 0.05, -10.0, -10.0
    if not os.path.isfile(yaml_path):
        return res, ox, oy
    with open(yaml_path) as f:
        for line in f:
            if 'resolution' in line:
                try:
                    res = float(line.split(':')[1].strip())
                except Exception:
                    pass
            if 'origin' in line:
                try:
                    vals = [float(v.strip('[] '))
                            for v in line.split(':')[1].split(',')]
                    ox, oy = vals[0], vals[1]
                except Exception:
                    pass
    return res, ox, oy


# ══════════════════════════════════════════════════════════════════════════════
#  ÉTAPES DE TRAITEMENT
# ══════════════════════════════════════════════════════════════════════════════

def remove_small_clusters(occ: np.ndarray, min_size: int) -> np.ndarray:
    """Supprime les îlots de bruit dont la taille < min_size pixels."""
    labeled, n = ndimage.label(occ)
    if n == 0:
        return occ
    sizes = ndimage.sum(occ, labeled, range(1, n + 1))
    keep  = [i + 1 for i, s in enumerate(sizes) if s >= min_size]
    return np.isin(labeled, keep).astype(bool)


def light_close(occ: np.ndarray, radius: int) -> np.ndarray:
    """Fermeture légère : comble les micro-lacunes entre points voisins.
    Rayon petit → lie les proches sans créer de murs épais.
    """
    if radius <= 0:
        return occ
    k = cv2.getStructuringElement(
        cv2.MORPH_ELLIPSE, (radius * 2 + 1, radius * 2 + 1)
    )
    closed = cv2.morphologyEx(occ.astype(np.uint8) * 255, cv2.MORPH_CLOSE, k)
    return closed > 0


def _flood_exterior(occ: np.ndarray) -> np.ndarray:
    """Retourne True pour les pixels accessibles depuis le bord de l'image
    (extérieur de la salle). Les obstacles font barrière.
    """
    h, w = occ.shape
    flood = np.where(occ, np.uint8(0), np.uint8(255))
    fmask = np.zeros((h + 2, w + 2), dtype=np.uint8)
    for x in range(w):
        for y in (0, h - 1):
            if flood[y, x] == 255:
                cv2.floodFill(flood, fmask, (x, y), 128)
    for y in range(h):
        for x in (0, w - 1):
            if flood[y, x] == 255:
                cv2.floodFill(flood, fmask, (x, y), 128)
    return flood == 128


def remove_interior_noise(occ: np.ndarray) -> np.ndarray:
    """Supprime les points occupés qui flottent à l'intérieur (flood-fill)."""
    exterior = _flood_exterior(occ)
    noise    = int((occ & ~exterior).sum())
    cleaned  = occ & exterior
    if cleaned.sum() < occ.sum() * 0.3:
        print('     ⚠  Flood fill trop agressif (salle fermée?) — étape ignorée')
        return occ
    print(f'     {noise} pixels de bruit intérieur supprimés')
    return cleaned


def compute_inflation(occ: np.ndarray) -> np.ndarray:
    """Retourne la carte de distance L2 depuis chaque obstacle.
    distance[y, x] = distance en pixels jusqu'à l'obstacle le plus proche.
    """
    inv  = (~occ).astype(np.uint8) * 255   # 0 = obstacle, 255 = libre
    dist = cv2.distanceTransform(inv, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
    return dist   # float32


# ══════════════════════════════════════════════════════════════════════════════
#  RECONSTRUCTION
# ══════════════════════════════════════════════════════════════════════════════

def rebuild_clean(orig: np.ndarray, occ_clean: np.ndarray) -> np.ndarray:
    """Carte propre sans inflation (pour map_server ROS).
    Conserve les zones libres/inconnues de la carte originale,
    remplace les obstacles par le masque nettoyé.
    """
    result = orig.copy()
    # Efface les anciens obstacles (remis à inconnu)
    result[orig <= OCC_THRESH] = PGM_UNKNOWN
    # Applique les obstacles nettoyés
    result[occ_clean] = PGM_OCCUPIED
    return result


def rebuild_inflated(orig: np.ndarray, occ_clean: np.ndarray,
                     dist: np.ndarray, inflate_r: int) -> np.ndarray:
    """Carte avec layer d'inflation encodé en valeurs grises.
    Gradient INFLATE_NEAR (proche) → INFLATE_FAR (bord zone) dans les zones libres.
    """
    result = rebuild_clean(orig, occ_clean)

    if inflate_r > 0 and dist is not None:
        # Inflation uniquement dans les pixels libres (blancs)
        inflate_zone = (result == PGM_FREE) & (dist > 0) & (dist <= inflate_r)
        t    = np.clip(dist / inflate_r, 0.0, 1.0)
        cost = (INFLATE_NEAR + t * (INFLATE_FAR - INFLATE_NEAR)).astype(np.uint8)
        result[inflate_zone] = cost[inflate_zone]

    return result


# ══════════════════════════════════════════════════════════════════════════════
#  PIPELINE
# ══════════════════════════════════════════════════════════════════════════════

def process(pgm_path: str, min_size: int, close_r: int, inflate_r: int):
    print(f'\n  Carte : {os.path.basename(pgm_path)}')
    orig = load_pgm(pgm_path)
    h, w = orig.shape
    occ  = orig <= OCC_THRESH
    print(f'  Taille : {w}×{h}  |  {int(occ.sum())} px occupés initialement')

    # 1. Suppression bruit (petits clusters isolés)
    print(f'  [1] Suppression clusters < {min_size} px ...')
    occ = remove_small_clusters(occ, min_size)
    print(f'     → {int(occ.sum())} px restants')

    # 2. Fermeture légère (lie les points voisins)
    if close_r > 0:
        print(f'  [2] Fermeture légère (rayon={close_r}) pour lier les points proches ...')
        before = int(occ.sum())
        occ = light_close(occ, close_r)
        print(f'     → {int(occ.sum())} px (+{int(occ.sum()) - before} liaisons)')

    # 3. Nettoyage bruit intérieur
    print(f'  [3] Nettoyage bruit intérieur (flood-fill) ...')
    occ = remove_interior_noise(occ)
    print(f'     → {int(occ.sum())} px obstacles finaux')

    # 4. Distance transform pour inflation
    dist = None
    if inflate_r > 0:
        print(f'  [4] Calcul layer inflation (rayon={inflate_r} px = {inflate_r * 0.05:.2f} m) ...')
        dist = compute_inflation(occ)

    # 5. Reconstruction
    print(f'  [5] Reconstruction des cartes ...')
    clean    = rebuild_clean(orig, occ)
    inflated = rebuild_inflated(orig, occ, dist, inflate_r)

    n_occ = int((clean == PGM_OCCUPIED).sum())
    n_fre = int((clean == PGM_FREE).sum())
    n_inf = int(((inflated > PGM_OCCUPIED) & (inflated < PGM_FREE)).sum()) if inflate_r > 0 else 0
    print(f'     → obstacles:{n_occ}  libres:{n_fre}  inflation:{n_inf}')

    return clean, inflated, occ


# ══════════════════════════════════════════════════════════════════════════════
#  SAUVEGARDE
# ══════════════════════════════════════════════════════════════════════════════

def save_results(clean: np.ndarray, inflated: np.ndarray,
                 src_path: str, inflate_r: int, output: str | None,
                 to_config: str | None = None):
    if output:
        base_dir = os.path.dirname(output) or '.'
        stem     = os.path.splitext(os.path.basename(output))[0]
    else:
        base_dir = os.path.dirname(src_path) or '.'
        ts       = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        stem     = f'solid_{ts}'

    out_clean    = os.path.join(base_dir, f'{stem}.pgm')
    out_inflated = os.path.join(base_dir, f'{stem}_inflated.pgm')
    out_yaml     = os.path.join(base_dir, f'{stem}.yaml')
    out_png      = os.path.join(base_dir, f'{stem}_preview.png')

    res, ox, oy = load_yaml_meta(src_path)
    save_pgm(clean, out_clean)
    save_pgm(inflated, out_inflated)

    yaml_content = (
        f'image: {stem}.pgm\n'
        f'resolution: {res}\n'
        f'origin: [{ox}, {oy}, 0.0]\n'
        f'negate: 0\n'
        f'occupied_thresh: 0.65\n'
        f'free_thresh: 0.196\n'
    )
    with open(out_yaml, 'w') as f:
        f.write(yaml_content)

    # ── Copie automatique vers config/ (--to-config) ──────────────────────────
    if to_config:
        import shutil
        config_pgm  = os.path.join(to_config, 'navigation_map.pgm')
        config_yaml = os.path.join(to_config, 'navigation_map.yaml')
        shutil.copy2(out_inflated, config_pgm)
        nav_yaml = (
            f'image: navigation_map.pgm\n'
            f'resolution: {res}\n'
            f'origin: [{ox}, {oy}, 0.0]\n'
            f'negate: 0\n'
            f'occupied_thresh: 0.65\n'
            f'free_thresh: 0.196\n'
        )
        with open(config_yaml, 'w') as f:
            f.write(nav_yaml)
        print(f'\n  ✓ Carte navigation mise à jour :')
        print(f'    {config_pgm}')
        print(f'    {config_yaml}')
        print(f'    origin=({ox}, {oy})  resolution={res}m/px')

    # ── Aperçu coloré ────────────────────────────────────────────────────────
    rgb_inf = _colorize_inflated(inflated, inflate_r)
    rgb_cln = _colorize_clean(clean)

    fig, axes = plt.subplots(1, 2, figsize=(18, 8))
    axes[0].imshow(rgb_inf)
    axes[0].set_title(f'Carte avec inflation (rayon={inflate_r}px)', fontsize=11)
    axes[0].axis('off')
    axes[1].imshow(rgb_cln)
    axes[1].set_title('Carte propre (pour map_server)', fontsize=11)
    axes[1].axis('off')

    plt.suptitle(os.path.basename(src_path), fontsize=9)
    plt.tight_layout()
    plt.savefig(out_png, dpi=150, bbox_inches='tight')
    plt.close()

    print(f'\n  ✓ Résultats session :')
    print(f'    {out_clean}')
    print(f'    {out_inflated}')
    print(f'    {out_yaml}')
    print(f'    {out_png}')


def _colorize_inflated(inflated: np.ndarray, inflate_r: int) -> np.ndarray:
    """Colorisation : rouge=obstacles, gradient orange→jaune=inflation, blanc=libre, gris=inconnu."""
    h, w = inflated.shape
    rgb = np.full((h, w, 3), 170, dtype=np.uint8)   # inconnu = gris

    # Libre
    rgb[inflated == PGM_FREE] = [245, 245, 245]

    # Inflation (gradient orange/jaune)
    if inflate_r > 0:
        inf_mask = (inflated > PGM_OCCUPIED) & (inflated < PGM_UNKNOWN)
        vals = inflated[inf_mask].astype(float)
        t    = np.clip((vals - INFLATE_NEAR) / max(INFLATE_FAR - INFLATE_NEAR, 1), 0, 1)
        # proche obstacle = orange vif, loin = jaune pâle
        rgb[inf_mask, 0] = 255                                              # R constant
        rgb[inf_mask, 1] = (120 + t * 120).astype(np.uint8)                # G monte
        rgb[inf_mask, 2] = (t * 80).astype(np.uint8)                       # B quasi nul

    # Obstacles
    rgb[inflated == PGM_OCCUPIED] = [20, 20, 20]
    return rgb


def _colorize_clean(clean: np.ndarray) -> np.ndarray:
    rgb = np.full((*clean.shape, 3), 170, dtype=np.uint8)
    rgb[clean == PGM_FREE]     = [245, 245, 245]
    rgb[clean == PGM_OCCUPIED] = [20, 20, 20]
    return rgb


# ══════════════════════════════════════════════════════════════════════════════
#  SÉLECTION FICHIER
# ══════════════════════════════════════════════════════════════════════════════

def pick_pgm(paths: list) -> str | None:
    files = []
    for p in paths:
        if os.path.isdir(p):
            found = sorted(glob.glob(os.path.join(p, '*.pgm')))
            found = [f for f in found
                     if not os.path.basename(f).startswith('solid_')]
            files.extend(found)
        elif os.path.isfile(p) and p.endswith('.pgm'):
            files.append(p)
    if not files:
        return None
    return max(files, key=lambda f: int((load_pgm(f) <= OCC_THRESH).sum()))


# ══════════════════════════════════════════════════════════════════════════════
#  MAIN
# ══════════════════════════════════════════════════════════════════════════════

def main():
    parser = argparse.ArgumentParser(
        description='Solidifie les obstacles et ajoute un layer d\'inflation.'
    )
    parser.add_argument('paths', nargs='+', help='Fichier .pgm ou dossier')
    parser.add_argument('--min-size',  type=int, default=20,
                        help='Taille min cluster gardé en px (défaut: 20)')
    parser.add_argument('--close-r',   type=int, default=2,
                        help='Rayon fermeture légère en px  (défaut: 2, 0=désactivé)')
    parser.add_argument('--inflate-r', type=int, default=3,
                        help='Rayon layer inflation en px   (défaut: 3 = 0.15 m @ 5cm/px)')
    parser.add_argument('--output',    default=None,
                        help='Chemin sortie .pgm (défaut: solid_YYYYMMDD_HHMMSS.pgm)')
    parser.add_argument('--to-config', default=None, metavar='DIR',
                        help='Copie la carte inflated vers DIR/navigation_map.pgm '
                             'et met à jour DIR/navigation_map.yaml '
                             '(ex: --to-config config/)')
    args = parser.parse_args()

    pgm = pick_pgm(args.paths)
    if pgm is None:
        print('Aucun fichier PGM trouvé.')
        sys.exit(1)

    clean, inflated, _ = process(pgm, args.min_size, args.close_r, args.inflate_r)
    save_results(clean, inflated, pgm, args.inflate_r, args.output,
                 to_config=args.to_config)


if __name__ == '__main__':
    main()
