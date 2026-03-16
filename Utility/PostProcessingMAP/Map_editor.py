#!/usr/bin/env python3
"""
map_merge_interactive.py
─────────────────────────
Outil interactif OpenCV pour fusionner deux cartes PGM
en marquant manuellement des points de correspondance.

Usage :
  python3 scripts/map_merge_interactive.py base.pgm addition.pgm
  python3 scripts/map_merge_interactive.py session/          # prend les 2 dernières

Interface :
  Fenêtre côte-à-côte [MAP GAUCHE (base) | MAP DROITE (ajout)]
  ─ Clic gauche MAP GAUCHE  → ajoute un point sur la base
  ─ Clic gauche MAP DROITE  → ajoute le point correspondant
  ─ Clic droit sur une carte → supprime le dernier point de ce côté

Touches :
  A  → Calculer l'alignement + prévisualiser le résultat
  S  → Sauvegarder la carte fusionnée
  R  → Annuler la dernière paire complète
  X  → Effacer toutes les correspondances
  C  → Basculer mode PEINTURE (sélectionner les zones à transporter)
  E  → Effacer le masque de peinture
  P  → Basculer mode DESSIN (dessiner des obstacles sur la MAP GAUCHE)
  D  → Effacer les obstacles dessinés
  +  → Augmenter la taille du pinceau
  -  → Réduire la taille du pinceau
  Q / Échap → Quitter

Mode PEINTURE (touche C) :
  ─ Clic gauche / Glisser sur MAP DROITE → peindre une zone
  ─ Clic droit  / Glisser sur MAP DROITE → effacer une zone peinte
  Seules les zones peintes seront transportées lors de [A].
  Sans zone peinte → toute la map droite est utilisée.

Mode DESSIN (touche P) :
  ─ Clic gauche / Glisser sur MAP GAUCHE → dessiner des obstacles
  ─ Clic droit  / Glisser sur MAP GAUCHE → effacer des obstacles dessinés
  Les obstacles dessinés s'ajoutent à la carte de base lors de [A].

Dépendances : numpy, opencv-python
"""

import os
import sys
import glob
import datetime
import argparse

# ── Forcer le backend X11/xcb pour OpenCV (compatible Xwayland sur Gnome/Wayland) ──
os.environ['QT_QPA_PLATFORM'] = 'xcb'

import cv2
import numpy as np


# ══════════════════════════════════════════════════════════════════════════════
#  CONSTANTES
# ══════════════════════════════════════════════════════════════════════════════

SCALE      = 1.5    # facteur zoom pour l'affichage (400px → 600px)
STATUS_H   = 36     # hauteur barre de statut (px)
HEADER_H   = 28     # hauteur titre de chaque carte (px)

PGM_OCCUPIED = 0
PGM_FREE     = 254
PGM_UNKNOWN  = 205
OCC_THRESH   = 10
FREE_THRESH  = 245

# Palette de couleurs pour les paires de correspondance
PAIR_COLORS = [
    (0,   80, 255),   # rouge-orangé
    (0,  200,  50),   # vert vif
    (255, 80,   0),   # bleu
    (0,  220, 220),   # jaune
    (200,  0, 200),   # magenta
    (0,  165, 255),   # orange
    (255,  0, 120),   # rose-bleu
    (100, 255,  50),  # lime
    (200, 200,   0),  # cyan sombre
    (50,  50,  255),  # rouge pur
]


# ══════════════════════════════════════════════════════════════════════════════
#  I/O PGM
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


def load_yaml_meta(pgm_path: str) -> tuple:
    """Retourne (resolution, origin_x, origin_y) depuis le YAML associé."""
    yaml_path = pgm_path.replace('.pgm', '.yaml')
    resolution, ox, oy = 0.05, -10.0, -10.0
    if not os.path.isfile(yaml_path):
        return resolution, ox, oy
    with open(yaml_path) as f:
        for line in f:
            if 'resolution' in line:
                try:
                    resolution = float(line.split(':')[1].strip())
                except Exception:
                    pass
            if 'origin' in line:
                try:
                    vals = [float(v.strip('[] '))
                            for v in line.split(':')[1].split(',')]
                    ox, oy = vals[0], vals[1]
                except Exception:
                    pass
    return resolution, ox, oy


# ══════════════════════════════════════════════════════════════════════════════
#  APPLICATION INTERACTIVE
# ══════════════════════════════════════════════════════════════════════════════

class MapMergeApp:

    def __init__(self, left_path: str, right_path: str):
        self.left_path  = left_path
        self.right_path = right_path

        # ── Chargement ────────────────────────────────────────────────────
        self.left_orig  = load_pgm(left_path)
        self.right_orig = load_pgm(right_path)

        # Uniformiser les tailles
        h, w = self.left_orig.shape
        if self.right_orig.shape != (h, w):
            self.right_orig = cv2.resize(
                self.right_orig, (w, h), interpolation=cv2.INTER_NEAREST
            )

        self.map_h = h
        self.map_w = w
        self.dh    = int(h * SCALE)   # display height
        self.dw    = int(w * SCALE)   # display width per map

        # ── État des correspondances ───────────────────────────────────────
        # left_pts[i] correspond à right_pts[i]
        self.left_pts  = []   # list of (mx, my) en coordonnées MAP
        self.right_pts = []   # list of (mx, my) en coordonnées MAP

        # ── Résultat ──────────────────────────────────────────────────────
        self.result_map = None

        # ── Mode peinture (C) — sélection de zones sur MAP DROITE ────────
        self.paint_mode   = False
        self.paint_mask   = np.zeros((h, w), dtype=np.uint8)
        self.brush_radius = 15   # rayon en pixels map (ajustable +/-)
        self.mouse_pos    = None  # position courante de la souris

        # ── Mode dessin Photoshop (P) — obstacles sur MAP GAUCHE ──────────
        self.draw_mode    = False
        self.draw_layer   = np.full((h, w), PGM_UNKNOWN, dtype=np.uint8)

        # ── Fenêtre OpenCV ────────────────────────────────────────────────
        self.WIN        = 'Map Merge Interactif'
        self.WIN_RESULT = 'Résultat — aperçu'
        cv2.namedWindow(self.WIN, cv2.WINDOW_AUTOSIZE)
        cv2.setMouseCallback(self.WIN, self._on_mouse)

        self._print_instructions()

    # ══════════════════════════════════════════════════════════════════════
    #  INSTRUCTIONS TERMINAL
    # ══════════════════════════════════════════════════════════════════════

    def _print_instructions(self):
        sep = '─' * 62
        print(f'\n{sep}')
        print('  MAP MERGE INTERACTIF')
        print(sep)
        print(f'  BASE    : {os.path.basename(self.left_path)}')
        print(f'  AJOUT   : {os.path.basename(self.right_path)}')
        print(sep)
        print('  CORRESPONDANCES (mode normal) :')
        print('    1. Clic G sur un point remarquable de la MAP GAUCHE')
        print('    2. Clic G sur le MÊME endroit dans la MAP DROITE')
        print('    → Les deux points forment une paire (même couleur + n°)')
        print()
        print('  TOUCHES :')
        print('    A → Aligner et prévisualiser la fusion')
        print('    S → Sauvegarder la carte fusionnée')
        print('    R → Annuler la dernière paire complète')
        print('    X → Effacer toutes les correspondances')
        print()
        print('  MODE PEINTURE (touche C) :')
        print('    C → Basculer mode peinture ON/OFF')
        print('    Glisser clic G sur MAP DROITE → peindre une zone')
        print('    Glisser clic D sur MAP DROITE → effacer une zone peinte')
        print('    E → Effacer tout le masque peint')
        print('    → Seules les zones peintes seront transportées lors de [A]')
        print('    → Sans peinture : toute la MAP DROITE est utilisée')
        print()
        print('  MODE DESSIN (touche P) :')
        print('    P → Basculer mode dessin ON/OFF')
        print('    Glisser clic G sur MAP GAUCHE → dessiner obstacles (points noirs)')
        print('    Glisser clic D sur MAP GAUCHE → effacer des obstacles dessinés')
        print('    D → Effacer tous les obstacles dessinés')
        print('    + / - → Augmenter / réduire la taille du pinceau')
        print()
        print('    Q / Échap → Quitter')
        print(sep)
        print('\n  → Commencez par cliquer sur la MAP GAUCHE\n')

    # ══════════════════════════════════════════════════════════════════════
    #  GESTION DE LA SOURIS
    # ══════════════════════════════════════════════════════════════════════

    def _to_map(self, x: int, y: int) -> tuple:
        """Convertit les coordonnées d'affichage → coordonnées map."""
        mx = int(max(0, min(x / SCALE, self.map_w - 1)))
        my = int(max(0, min(y / SCALE, self.map_h - 1)))
        return mx, my

    def _on_mouse(self, event, x, y, flags, _param):
        # Mémoriser la position pour afficher le curseur pinceau
        self.mouse_pos = (x, y)

        # Ignorer les clics dans la barre de statut (en bas)
        if y >= self.dh + HEADER_H:
            return

        # Déterminer sur quelle carte on a cliqué
        if x < self.dw:
            side    = 'left'
            local_x = x
        else:
            side    = 'right'
            local_x = x - self.dw

        mx, my = self._to_map(local_x, y - HEADER_H)

        # ── Mode dessin (P) ─────────────────────────────────────────────
        if self.draw_mode:
            if side == 'left':
                if event in (cv2.EVENT_LBUTTONDOWN, cv2.EVENT_MOUSEMOVE) \
                        and (flags & cv2.EVENT_FLAG_LBUTTON or
                             event == cv2.EVENT_LBUTTONDOWN):
                    self._draw_obstacle(mx, my, erase=False)
                elif event in (cv2.EVENT_RBUTTONDOWN, cv2.EVENT_MOUSEMOVE) \
                        and (flags & cv2.EVENT_FLAG_RBUTTON or
                             event == cv2.EVENT_RBUTTONDOWN):
                    self._draw_obstacle(mx, my, erase=True)
            return

        # ── Mode peinture (C) ────────────────────────────────────────────
        if self.paint_mode:
            if side == 'right':
                if event in (cv2.EVENT_LBUTTONDOWN, cv2.EVENT_MOUSEMOVE) \
                        and (flags & cv2.EVENT_FLAG_LBUTTON or
                             event == cv2.EVENT_LBUTTONDOWN):
                    self._paint(mx, my, erase=False)
                elif event in (cv2.EVENT_RBUTTONDOWN, cv2.EVENT_MOUSEMOVE) \
                        and (flags & cv2.EVENT_FLAG_RBUTTON or
                             event == cv2.EVENT_RBUTTONDOWN):
                    self._paint(mx, my, erase=True)
            return

        # ── Mode normal ──────────────────────────────────────────────────
        if event == cv2.EVENT_LBUTTONDOWN:
            self._add_point(side, mx, my)
        elif event == cv2.EVENT_RBUTTONDOWN:
            self._remove_last(side)

    def _add_point(self, side: str, mx: int, my: int):
        if side == 'left':
            self.left_pts.append((mx, my))
            n = len(self.left_pts)
            print(f'  ● Point {n} [BASE]   pixel ({mx:3d}, {my:3d})'
                  + ('' if len(self.right_pts) < n
                     else f'  → paire {n} complète!'))
            if len(self.right_pts) < n:
                print(f'     → cliquez maintenant le même endroit sur la MAP DROITE')
        else:
            self.right_pts.append((mx, my))
            n = len(self.right_pts)
            print(f'  ● Point {n} [AJOUT]  pixel ({mx:3d}, {my:3d})'
                  + ('' if len(self.left_pts) < n
                     else f'  → paire {n} complète!'))
            if len(self.left_pts) < n:
                print(f'     → cliquez maintenant le même endroit sur la MAP GAUCHE')

        n_pairs = min(len(self.left_pts), len(self.right_pts))
        if n_pairs >= 2:
            print(f'     [{n_pairs} paires disponibles] → [A] pour aligner\n')

    def _remove_last(self, side: str):
        if side == 'left' and self.left_pts:
            pt = self.left_pts.pop()
            print(f'  ✗ Dernier point BASE retiré : {pt}')
        elif side == 'right' and self.right_pts:
            pt = self.right_pts.pop()
            print(f'  ✗ Dernier point AJOUT retiré : {pt}')

    def _paint(self, mx: int, my: int, erase: bool):
        """Peint ou efface un cercle sur le masque de la MAP DROITE."""
        color = 0 if erase else 255
        cv2.circle(self.paint_mask, (mx, my), self.brush_radius, color, -1)

    def _draw_obstacle(self, mx: int, my: int, erase: bool):
        """Dessine ou efface des obstacles sur la couche de dessin MAP GAUCHE.

        Erase → remet les pixels à PGM_UNKNOWN (gris).
        Draw  → place des pixels occupés (noirs) avec une densité aléatoire
                pour imiter l'aspect naturel d'un nuage de points de scan.
        """
        if erase:
            cv2.circle(self.draw_layer, (mx, my), self.brush_radius, int(PGM_UNKNOWN), -1)
        else:
            # Masque du cercle de pinceau
            tmp = np.zeros((self.map_h, self.map_w), dtype=np.uint8)
            cv2.circle(tmp, (mx, my), self.brush_radius, 255, -1)
            ys, xs = np.where(tmp > 0)
            if len(ys) > 0:
                # Échantillonnage aléatoire à ~70 % → aspect scan naturel
                n = len(ys)
                idx = np.random.default_rng().choice(n, size=max(1, int(n * 0.40)),
                                                     replace=False)
                self.draw_layer[ys[idx], xs[idx]] = PGM_OCCUPIED

    # ══════════════════════════════════════════════════════════════════════
    #  CONSTRUCTION DE L'AFFICHAGE
    # ══════════════════════════════════════════════════════════════════════

    @staticmethod
    def _pgm_to_bgr(img: np.ndarray) -> np.ndarray:
        bgr = np.full((*img.shape, 3), 190, dtype=np.uint8)
        bgr[img <= OCC_THRESH]  = [30,  30,  30]
        bgr[img >= FREE_THRESH] = [245, 245, 245]
        return bgr

    def _draw_points(self, canvas, pts, paired_count):
        """Dessine les points sur canvas (déjà mis à l'échelle SCALE)."""
        for i, (mx, my) in enumerate(pts):
            dx = int(mx * SCALE)
            dy = int(my * SCALE)
            color = PAIR_COLORS[i % len(PAIR_COLORS)]
            is_paired = i < paired_count
            thickness = -1 if is_paired else 2
            cv2.circle(canvas, (dx, dy), 9, color, thickness)
            cv2.circle(canvas, (dx, dy), 9, (255, 255, 255), 1)
            cv2.putText(canvas, str(i + 1),
                        (dx + 11, dy - 6),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)

    def _build_display(self) -> np.ndarray:
        n_pairs = min(len(self.left_pts), len(self.right_pts))

        # ── Images de base ────────────────────────────────────────────────
        # Composite draw_layer sur left_orig avant conversion BGR
        left_composite = self.left_orig.copy()
        has_drawn = (self.draw_layer <= OCC_THRESH).any()
        if has_drawn:
            left_composite[self.draw_layer <= OCC_THRESH] = PGM_OCCUPIED

        left_bgr  = self._pgm_to_bgr(left_composite)
        right_bgr = self._pgm_to_bgr(self.right_orig)

        left_disp  = cv2.resize(left_bgr,  (self.dw, self.dh), interpolation=cv2.INTER_NEAREST)
        right_disp = cv2.resize(right_bgr, (self.dw, self.dh), interpolation=cv2.INTER_NEAREST)

        # ── Overlay obstacles dessinés (rouge en mode dessin) ─────────────
        if has_drawn and self.draw_mode:
            draw_disp = cv2.resize(self.draw_layer, (self.dw, self.dh),
                                   interpolation=cv2.INTER_NEAREST)
            left_disp[draw_disp <= OCC_THRESH] = [0, 0, 210]   # rouge = obstacle dessiné

        # ── Overlay masque de peinture sur MAP DROITE ─────────────────────
        if self.paint_mask.any():
            mask_disp = cv2.resize(
                self.paint_mask, (self.dw, self.dh), interpolation=cv2.INTER_NEAREST
            )
            paint_overlay = right_disp.copy()
            paint_overlay[mask_disp > 0] = [200, 80, 0]   # bleu-cyan
            right_disp = cv2.addWeighted(right_disp, 0.45, paint_overlay, 0.55, 0)

        # ── Points ────────────────────────────────────────────────────────
        self._draw_points(left_disp,  self.left_pts,  n_pairs)
        self._draw_points(right_disp, self.right_pts, n_pairs)

        # ── Lignes reliant les paires (sur image combinée) ────────────────
        combined_map = np.hstack([left_disp, right_disp])
        for i in range(n_pairs):
            color = PAIR_COLORS[i % len(PAIR_COLORS)]
            lx = int(self.left_pts[i][0]  * SCALE)
            ly = int(self.left_pts[i][1]  * SCALE)
            rx = int(self.right_pts[i][0] * SCALE) + self.dw
            ry = int(self.right_pts[i][1] * SCALE)
            cv2.line(combined_map, (lx, ly), (rx, ry), color, 1, cv2.LINE_AA)

        # Ligne séparatrice centrale
        combined_map[:, self.dw - 1 : self.dw + 1] = [120, 120, 120]

        # ── Curseur pinceau (mode peinture ou dessin) ─────────────────────
        if self.mouse_pos is not None and (self.paint_mode or self.draw_mode):
            mx_s, my_s = self.mouse_pos
            r_disp = max(1, int(self.brush_radius * SCALE))
            if self.paint_mode and mx_s >= self.dw and HEADER_H <= my_s < self.dh + HEADER_H:
                lx = mx_s - self.dw
                cv2.circle(combined_map, (self.dw + lx, my_s - HEADER_H),
                           r_disp, (0, 220, 255), 1, cv2.LINE_AA)
            elif self.draw_mode and mx_s < self.dw and HEADER_H <= my_s < self.dh + HEADER_H:
                cv2.circle(combined_map, (mx_s, my_s - HEADER_H),
                           r_disp, (0, 100, 255), 1, cv2.LINE_AA)

        # ── En-têtes ──────────────────────────────────────────────────────
        header = np.zeros((HEADER_H, self.dw * 2, 3), dtype=np.uint8)
        nl = len(self.left_pts)
        nr = len(self.right_pts)

        # En-tête gauche
        if self.draw_mode:
            header[:, :self.dw] = [0, 50, 60]   # fond sarcelle = mode dessin
            n_drawn = int((self.draw_layer <= OCC_THRESH).sum())
            left_label  = f'MAP GAUCHE — MODE DESSIN  pinceau={self.brush_radius}px  {n_drawn}px'
            left_color  = (0, 230, 200)
        else:
            header[:, :self.dw] = [50, 40, 40]
            left_label = f'MAP GAUCHE — BASE  ({nl} pt{"s" if nl != 1 else ""})'
            left_color = (200, 180, 180)

        # En-tête droite
        if self.paint_mode:
            header[:, self.dw:] = [0, 55, 80]
            pct = 100.0 * self.paint_mask.astype(bool).sum() / self.paint_mask.size
            right_label = (f'MAP DROITE — MODE PEINTURE  '
                           f'pinceau={self.brush_radius}px  peint={pct:.1f}%')
            right_color = (0, 255, 200)
        else:
            header[:, self.dw:] = [40, 40, 60]
            right_label = f'MAP DROITE — AJOUT  ({nr} pt{"s" if nr != 1 else ""})'
            right_color = (180, 180, 210)

        cv2.putText(header, left_label,
                    (8, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.52, left_color, 1)
        cv2.putText(header, right_label,
                    (self.dw + 8, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.52, right_color, 1)

        # ── Barre de statut ───────────────────────────────────────────────
        status = np.zeros((STATUS_H, self.dw * 2, 3), dtype=np.uint8)
        if self.draw_mode:
            n_drawn = int((self.draw_layer <= OCC_THRESH).sum())
            msg1 = f'MODE DESSIN  |  clic G=obstacle  clic D=effacer  |  {n_drawn} pts dessinés'
            msg2 = '[P] Quitter dessin  [D] Tout effacer  [+/-] Taille  [A] Aligner  [Q] Quitter'
            c1, c2 = (0, 230, 200), (0, 180, 150)
        elif self.paint_mode:
            n_painted_cells = int(self.paint_mask.astype(bool).sum())
            msg1 = (f'MODE PEINTURE  |  clic G=peindre  clic D=effacer  '
                    f'|  {n_painted_cells} px peints')
            msg2 = '[C] Quitter peinture  [E] Effacer masque  [+/-] Taille  [A] Aligner  [Q] Quitter'
            c1, c2 = (0, 230, 180), (0, 180, 140)
        elif n_pairs == 0:
            msg1 = 'Cliquez sur MAP GAUCHE pour ajouter le 1er point'
            msg2 = '[C] Peinture  [P] Dessiner obstacles  [Q] Quitter'
            c1, c2 = (200, 220, 200), (160, 160, 160)
        elif n_pairs == 1:
            msg1 = '1 paire  |  Ajoutez au moins 1 paire de plus'
            msg2 = '[R] Annuler  [X] Effacer  [C] Peinture  [P] Dessin  [Q] Quitter'
            c1, c2 = (200, 220, 200), (160, 160, 160)
        else:
            msg1 = f'{n_pairs} paires prêtes'
            msg2 = '[A] Aligner  [S] Sauvegarder  [R] Annuler  [X] Effacer  [C] Peinture  [P] Dessin  [Q]'
            c1, c2 = (200, 220, 200), (160, 160, 160)

        cv2.putText(status, msg1, (8, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.48, c1, 1)
        if msg2:
            cv2.putText(status, msg2, (8, 29), cv2.FONT_HERSHEY_SIMPLEX, 0.42, c2, 1)

        return np.vstack([header, combined_map, status])

    # ══════════════════════════════════════════════════════════════════════
    #  CALCUL DU TRANSFORM
    # ══════════════════════════════════════════════════════════════════════

    def _compute_warp(self) -> np.ndarray | None:
        n = min(len(self.left_pts), len(self.right_pts))
        if n < 1:
            print('  ✗ Aucune correspondance.')
            return None

        src = np.float32(self.right_pts[:n])   # points sur carte DROITE
        dst = np.float32(self.left_pts[:n])    # points correspondants sur GAUCHE

        if n == 1:
            # Translation pure
            dx, dy = dst[0, 0] - src[0, 0], dst[0, 1] - src[0, 1]
            M = np.float32([[1, 0, dx], [0, 1, dy]])
            print(f'  Transform : translation ({dx:+.1f}, {dy:+.1f}) px')
            return M

        # Rigid : rotation + translation (pas de scale)
        M, inliers = cv2.estimateAffinePartial2D(src, dst, method=cv2.LMEDS)

        if M is None:
            # Fallback exact sur 2 points
            M = self._rigid_2pts(src[:2], dst[:2])

        if M is not None:
            dx, dy = M[0, 2], M[1, 2]
            theta  = float(np.degrees(np.arctan2(M[1, 0], M[0, 0])))
            scale  = float(np.sqrt(M[0, 0] ** 2 + M[1, 0] ** 2))
            n_in   = int(inliers.sum()) if inliers is not None else n
            print(f'  Transform ({n_in}/{n} inliers) : '
                  f't=({dx:+.1f}, {dy:+.1f}) px | θ={theta:+.1f}° | scale={scale:.3f}')
        return M

    @staticmethod
    def _rigid_2pts(src: np.ndarray, dst: np.ndarray) -> np.ndarray:
        """Transform rigide exact calculé depuis exactement 2 paires."""
        dp = src[1] - src[0]
        dq = dst[1] - dst[0]
        angle = np.arctan2(dq[1], dq[0]) - np.arctan2(dp[1], dp[0])
        c, s  = np.cos(angle), np.sin(angle)
        R     = np.array([[c, -s], [s, c]])
        t     = dst[0] - R @ src[0]
        return np.float32([[c, -s, t[0]], [s, c, t[1]]])

    # ══════════════════════════════════════════════════════════════════════
    #  ALIGNEMENT + FUSION
    # ══════════════════════════════════════════════════════════════════════

    def _apply_alignment(self):
        M = self._compute_warp()
        if M is None:
            return

        h, w = self.map_h, self.map_w

        right_warped = cv2.warpAffine(
            self.right_orig, M, (w, h),
            flags=cv2.INTER_NEAREST,
            borderMode=cv2.BORDER_CONSTANT,
            borderValue=int(PGM_UNKNOWN)
        )

        # ── Application du masque de peinture ─────────────────────────────
        use_paint = self.paint_mask.any()
        if use_paint:
            mask_warped = cv2.warpAffine(
                self.paint_mask, M, (w, h),
                flags=cv2.INTER_NEAREST,
                borderMode=cv2.BORDER_CONSTANT,
                borderValue=0
            )
            # Hors zone peinte → on ignore la contribution de la MAP DROITE
            right_for_merge = right_warped.copy()
            right_for_merge[mask_warped == 0] = int(PGM_UNKNOWN)
            print(f'  Masque peinture : {int(mask_warped.astype(bool).sum())} px actifs après warp')
        else:
            right_for_merge = right_warped

        # ── Fusion : copie directe des pixels noirs ───────────────────────
        # Partir de la carte GAUCHE + couche de dessin
        result = self.left_orig.copy()
        if (self.draw_layer <= OCC_THRESH).any():
            result[self.draw_layer <= OCC_THRESH] = PGM_OCCUPIED

        # Ajouter les pixels occupés (noirs) de la carte DROITE warpée
        result[right_for_merge <= OCC_THRESH] = PGM_OCCUPIED

        # Ajouter les pixels libres (blancs) de la carte DROITE là où left est inconnu
        result[(right_for_merge >= FREE_THRESH) & (result == PGM_UNKNOWN)] = PGM_FREE

        self.result_map = result

        # ── Aperçu ────────────────────────────────────────────────────────
        # Afficher à la même résolution que les cartes d'entrée (SCALE × original)
        res_bgr  = self._pgm_to_bgr(result)
        res_disp = cv2.resize(res_bgr, (self.dw, self.dh),
                              interpolation=cv2.INTER_NEAREST)
        n_occ  = int((result <= OCC_THRESH).sum())
        n_free = int((result >= FREE_THRESH).sum())
        cv2.putText(res_disp,
                    f'RÉSULTAT — occ:{n_occ}  libre:{n_free}',
                    (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 200), 1)
        cv2.putText(res_disp,
                    '[S] Sauvegarder  |  [A] Réaligner  |  [Q] Quitter',
                    (10, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (200, 200, 200), 1)

        cv2.namedWindow(self.WIN_RESULT, cv2.WINDOW_AUTOSIZE)
        cv2.imshow(self.WIN_RESULT, res_disp)
        print(f'  ✓ Aperçu affiché — {n_occ} cellules occupées')
        print('  → [S] pour sauvegarder | retouchez les points puis [A] si besoin\n')

    # ══════════════════════════════════════════════════════════════════════
    #  SAUVEGARDE
    # ══════════════════════════════════════════════════════════════════════

    def _save_result(self):
        if self.result_map is None:
            print('  ✗ Lancez d\'abord [A] pour générer le résultat.')
            return

        base_dir   = os.path.dirname(self.left_path) or '.'
        ts         = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        stem       = f'merged_manual_{ts}'
        out_pgm    = os.path.join(base_dir, f'{stem}.pgm')
        out_yaml   = os.path.join(base_dir, f'{stem}.yaml')

        resolution, ox, oy = load_yaml_meta(self.left_path)

        save_pgm(self.result_map, out_pgm)
        with open(out_yaml, 'w') as f:
            f.write(
                f'image: {stem}.pgm\n'
                f'resolution: {resolution}\n'
                f'origin: [{ox}, {oy}, 0.0]\n'
                f'negate: 0\n'
                f'occupied_thresh: 0.65\n'
                f'free_thresh: 0.196\n'
            )

        print(f'\n  ✓ Sauvegardé :')
        print(f'    {out_pgm}')
        print(f'    {out_yaml}\n')

    # ══════════════════════════════════════════════════════════════════════
    #  BOUCLE PRINCIPALE
    # ══════════════════════════════════════════════════════════════════════

    def run(self):
        print('  Fenêtre ouverte — cliquez sur les cartes pour ajouter des repères.\n')
        while True:
            frame = self._build_display()
            cv2.imshow(self.WIN, frame)
            key = cv2.waitKey(30) & 0xFF

            if key in (ord('q'), 27):               # Q ou Échap
                break
            elif key == ord('a'):
                print('\n  [A] — Calcul de l\'alignement...')
                self._apply_alignment()
            elif key == ord('s'):
                print('\n  [S] — Sauvegarde...')
                self._save_result()
            elif key == ord('r'):
                n = min(len(self.left_pts), len(self.right_pts))
                if n > 0:
                    self.left_pts.pop(n - 1)
                    self.right_pts.pop(n - 1)
                    print(f'  [R] Paire {n} supprimée')
                elif self.left_pts:
                    self.left_pts.pop()
                    print('  [R] Dernier point BASE retiré')
                elif self.right_pts:
                    self.right_pts.pop()
                    print('  [R] Dernier point AJOUT retiré')
            elif key == ord('x'):
                self.left_pts.clear()
                self.right_pts.clear()
                self.result_map = None
                print('  [X] Toutes les correspondances effacées')
            elif key == ord('c'):
                self.paint_mode = not self.paint_mode
                if self.paint_mode:
                    self.draw_mode = False
                state = 'ON — glissez sur MAP DROITE pour peindre' if self.paint_mode else 'OFF'
                print(f'  [C] Mode peinture : {state}')
            elif key == ord('e'):
                self.paint_mask[:] = 0
                print('  [E] Masque de peinture effacé')
            elif key == ord('p'):
                self.draw_mode = not self.draw_mode
                if self.draw_mode:
                    self.paint_mode = False
                state = 'ON — glissez sur MAP GAUCHE pour dessiner des obstacles' if self.draw_mode else 'OFF'
                print(f'  [P] Mode dessin : {state}')
            elif key == ord('d'):
                self.draw_layer[:] = PGM_UNKNOWN
                print('  [D] Couche de dessin effacée')
            elif key in (ord('+'), ord('=')):
                self.brush_radius = min(60, self.brush_radius + 3)
                print(f'  [+] Pinceau : {self.brush_radius} px')
            elif key == ord('-'):
                self.brush_radius = max(3, self.brush_radius - 3)
                print(f'  [-] Pinceau : {self.brush_radius} px')

        cv2.destroyAllWindows()


# ══════════════════════════════════════════════════════════════════════════════
#  SÉLECTION DES FICHIERS
# ══════════════════════════════════════════════════════════════════════════════

def pick_files(paths: list) -> tuple:
    files = []
    for p in paths:
        if os.path.isdir(p):
            found = sorted(glob.glob(os.path.join(p, '*.pgm')))
            # Exclure les cartes générées automatiquement
            found = [f for f in found
                     if not os.path.basename(f).startswith('merged_')
                     and not os.path.basename(f).startswith('clean_')]
            files.extend(found)
        elif os.path.isfile(p) and p.endswith('.pgm'):
            files.append(p)

    if len(files) == 0:
        return None, None
    if len(files) == 1:
        return files[0], files[0]
    if len(files) == 2:
        return files[0], files[1]

    # Plus de 2 : prendre les 2 dernières (les plus complètes)
    return files[-2], files[-1]


# ══════════════════════════════════════════════════════════════════════════════
#  MAIN
# ══════════════════════════════════════════════════════════════════════════════

def main():
    parser = argparse.ArgumentParser(
        description='Fusion interactive de 2 cartes PGM avec repères manuels.'
    )
    parser.add_argument('paths', nargs='+',
                        help='2 fichiers .pgm  OU  1 dossier (prend les 2 dernières cartes)')
    args = parser.parse_args()

    left, right = pick_files(args.paths)

    if left is None:
        print('Aucun fichier PGM trouvé.')
        sys.exit(1)

    if len(args.paths) >= 2 and all(os.path.isfile(p) for p in args.paths[:2]):
        left, right = args.paths[0], args.paths[1]

    print(f'\n  Base  : {os.path.basename(left)}')
    print(f'  Ajout : {os.path.basename(right)}')

    app = MapMergeApp(left, right)
    app.run()


if __name__ == '__main__':
    main()
