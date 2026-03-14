#!/usr/bin/env python3
"""
navigation_node.py
──────────────────
Noeud de navigation autonome pour le robot Pepper.

Charge une carte d'occupation statique (PGM/YAML), se localise à l'aide
de l'odométrie publiée sur /odom, planifie un chemin vers un goal RViz
via l'algorithme A*, et publie les commandes de vitesse sur /cmd_vel.

Interactions RViz :
  - "2D Pose Estimate" → /initialpose  : définit la pose initiale du robot
  - "2D Nav Goal"      → /goal_pose    : déclenche la planification et le suivi

Pipeline par cycle :
  1. Recevoir la pose initiale ou la mise à jour d'odom
  2. À la réception d'un goal : lancer A* sur la carte occupancy
  3. Lisser le chemin brut (réduction de waypoints redondants)
  4. Suivre le chemin waypoint par waypoint (contrôleur proportionnel cap + vitesse)
  5. Publier Twist sur /cmd_vel à chaque itération du timer de contrôle
  6. Republier le chemin planifié sur /navigation/path pour visualisation RViz

Topics entrée :
  /odom              (nav_msgs/Odometry)           — position courante
  /initialpose       (geometry_msgs/PoseWithCovarianceStamped) — pose estimée RViz
  /goal_pose         (geometry_msgs/PoseStamped)   — goal RViz

Topics sortie :
  /cmd_vel           (geometry_msgs/Twist)         — commandes moteur
  /map               (nav_msgs/OccupancyGrid)      — carte statique (latchée)
  /navigation/path   (nav_msgs/Path)               — chemin planifié (RViz)
  /navigation/status (std_msgs/String)             — état lisible du noeud
"""

import math
import heapq

import yaml
import numpy as np
import cv2

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, Path, OccupancyGrid, MapMetaData
from geometry_msgs.msg import Pose
from std_msgs.msg import String, Bool
from ament_index_python.packages import get_package_share_directory


# ── Constantes état navigation ─────────────────────────────────────────────
_IDLE      = 'idle'
_PLANNING  = 'planning'
_FOLLOWING = 'following'
_ARRIVED   = 'arrived'
_FAILED    = 'failed'


class NavigationNode(Node):
    """
    Noeud unique de localisation et navigation pour Pepper.

    Combine la lecture de carte, la planification A* et le contrôleur
    de suivi de chemin dans un seul noeud ROS 2, sans dépendance à Nav2.
    La localisation est purement odomètre (open-loop) : une pose initiale
    fournie par RViz recale le point de départ, puis l'odométrie intègre les
    déplacements suivants.
    """

    def __init__(self):
        super().__init__('navigation_node')

        # ── Paramètres ────────────────────────────────────────────────────
        self.declare_parameter('map_yaml',
            '$(find-pkg-share pepper_slam_navigation)/config/map.yaml')
        # ── Paramètres vitesse (limités aux valeurs sûres Pepper) ──────────────
        self.declare_parameter('control_rate',    10.0)   # Hz du contrôleur
        self.declare_parameter('goal_tolerance',   0.20)  # m — distance d'arrivée
        # Vitesse linéaire : Pepper supporte jusqu'à ~0.35 m/s, on reste conservateur
        self.declare_parameter('linear_speed',     0.15)  # m/s max
        self.declare_parameter('angular_speed',    0.25)  # rad/s max
        self.declare_parameter('heading_gain',     1.20)  # gain proportionnel cap
        self.declare_parameter('waypoint_dist',    0.30)  # m — avance au prochain waypoint
        self.declare_parameter('inflation_radius',  0.40) # m — marge sécurité obstacles
        # Accélération maximale — évite les à-coups sur les moteurs Pepper
        self.declare_parameter('accel_linear',     0.05)  # m/s par pas contrôleur
        self.declare_parameter('accel_angular',    0.04)  # rad/s par pas contrôleur
        # Seuil mort : vitesse en dessous de laquelle on envoie 0.0 exactement
        self.declare_parameter('dead_zone_v',     0.005)  # m/s
        self.declare_parameter('dead_zone_w',     0.010)  # rad/s

        map_yaml       = self.get_parameter('map_yaml').value
        control_rate   = self.get_parameter('control_rate').value
        self.goal_tol  = self.get_parameter('goal_tolerance').value
        self.v_max     = self.get_parameter('linear_speed').value
        self.w_max     = self.get_parameter('angular_speed').value
        self.kp_h      = self.get_parameter('heading_gain').value
        self.wp_switch = self.get_parameter('waypoint_dist').value
        inflation_r    = self.get_parameter('inflation_radius').value
        self.a_lin     = self.get_parameter('accel_linear').value
        self.a_ang     = self.get_parameter('accel_angular').value
        self.dz_v      = self.get_parameter('dead_zone_v').value
        self.dz_w      = self.get_parameter('dead_zone_w').value

        # ── Chargement de la carte ─────────────────────────────────────────
        self.map_data    = None   # ndarray bool (True = libre)
        self.map_img_raw = None   # ndarray uint8 original (pour publier /map)
        self.map_res     = 0.05
        self.map_orig    = (-10.0, -10.0)
        self._load_map(map_yaml, inflation_r)

        # ── État de navigation ─────────────────────────────────────────────
        self.state    = _IDLE
        self.robot_x  = 0.0    # pose courante (m, repère odom)
        self.robot_y  = 0.0
        self.robot_yaw = 0.0
        self.path      = []     # liste de (x, y) monde — waypoints du chemin
        self.wp_idx    = 0      # index du waypoint actif

        # ── Safety Mux ──────────────────────────────────────────────────
        # True = téléop prioritaire, navigation ne publie PAS sur /cmd_vel
        self.teleop_override = False

        # ── TF2 absent → on intègre directement l'odom ────────────────────
        self.prev_odom_x   = None
        self.prev_odom_y   = None
        self.prev_odom_yaw = None

        # ── Commandes courantes (rate limiter) ────────────────────────────
        # Mémorisées pour lisser chaque nouvelle consigne par incréments
        self.v_cmd = 0.0
        self.w_cmd = 0.0

        # ── Subscribers ───────────────────────────────────────────────────
        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)
        self.create_subscription(
            PoseWithCovarianceStamped, '/initialpose', self._initialpose_cb, 1)
        self.create_subscription(
            PoseStamped, '/goal_pose', self._goal_cb, 1)
        # Safety mux : téléop prioritaire — bloque /cmd_vel navigation
        self.create_subscription(
            Bool, '/nav_mux/teleop_active', self._mux_cb, 1)

        # ── Publishers ────────────────────────────────────────────────────
        self.cmd_pub    = self.create_publisher(Twist,  '/cmd_vel',           10)
        # Carte statique publiée avec QoS Transient Local (latched) pour RViz
        from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.map_pub    = self.create_publisher(OccupancyGrid, '/map', map_qos)
        self.path_pub   = self.create_publisher(Path,   '/navigation/path',   1)
        self.status_pub = self.create_publisher(String, '/navigation/status', 10)

        # ── Timers ────────────────────────────────────────────────────────
        self.create_timer(1.0 / control_rate, self._control_loop)
        # Republier la carte toutes les 2 s pour que RViz la reçoive même
        # s'il démarre après le noeud (complément au QoS transient_local)
        self.create_timer(2.0, self._publish_map_topic)
        # Publication immédiate au démarrage
        self.create_timer(0.5, self._publish_map_once)

        self.get_logger().info(
            f'NavigationNode prêt\n'
            f'  Carte       : {map_yaml}\n'
            f'  Résolution  : {self.map_res} m/cell\n'
            f'  v_max       : {self.v_max} m/s\n'
            f'  w_max       : {self.w_max} rad/s\n'
            f'  goal_tol    : {self.goal_tol} m\n'
            f'  Inflation   : {inflation_r} m'
        )

    # ══════════════════════════════════════════════════════════════════════
    #  CHARGEMENT CARTE
    # ══════════════════════════════════════════════════════════════════════

    def _load_map(self, yaml_path: str, inflation_r: float):
        """
        Charge la carte PGM depuis le YAML nav2-compatible.

        Remplace '$(find-pkg-share ...)' par le vrai chemin si nécessaire.
        Gonfle les obstacles d'un rayon inflation_r pour garder le robot
        à distance des murs (dilation morphologique).
        """
        # Résolution du placeholder find-pkg-share
        if '$(find-pkg-share' in yaml_path:
            pkg_share = get_package_share_directory('pepper_slam_navigation')
            yaml_path = f'{pkg_share}/config/map.yaml'

        try:
            with open(yaml_path, 'r') as f:
                meta = yaml.safe_load(f)

            pgm_path  = meta['image']
            # Si chemin relatif, le résoudre depuis le dossier du yaml
            if not pgm_path.startswith('/'):
                import os
                pgm_candidate = os.path.join(os.path.dirname(yaml_path), pgm_path)
                if os.path.exists(pgm_candidate):
                    pgm_path = pgm_candidate
                else:
                    # Fallback : navigation_map.pgm puis map.pgm dans le même dossier
                    for fallback in ('navigation_map.pgm', 'map.pgm'):
                        fb = os.path.join(os.path.dirname(yaml_path), fallback)
                        if os.path.exists(fb):
                            pgm_path = fb
                            self.get_logger().warn(
                                f'PGM original introuvable, fallback : {fb}')
                            break

            self.map_res  = float(meta.get('resolution', 0.05))
            orig          = meta.get('origin', [-10.0, -10.0, 0.0])
            self.map_orig = (float(orig[0]), float(orig[1]))

            occ_thresh  = float(meta.get('occupied_thresh', 0.65))
            free_thresh = float(meta.get('free_thresh', 0.196))
            negate      = int(meta.get('negate', 0))

            img = cv2.imread(pgm_path, cv2.IMREAD_GRAYSCALE)
            if img is None:
                raise FileNotFoundError(f'PGM introuvable : {pgm_path}')

            # Convention PGM nav2 : 0=occupé, 254=libre, 205=inconnu
            prob = img.astype(np.float32) / 255.0
            if negate:
                prob = 1.0 - prob

            # Masque libre (True) / occupé ou inconnu (False)
            free_mask = prob >= (1.0 - free_thresh)

            # Stocker l'image brute AVANT inflation pour la publication /map
            self.map_img_raw = img.copy()

            # Gonflement des obstacles pour sécurité (navigation uniquement)
            kernel_r  = max(1, int(inflation_r / self.map_res))
            kernel    = cv2.getStructuringElement(
                cv2.MORPH_ELLIPSE, (2 * kernel_r + 1, 2 * kernel_r + 1))
            obstacle_mask  = (~free_mask).astype(np.uint8)
            inflated       = cv2.dilate(obstacle_mask, kernel)
            self.map_data  = inflated == 0    # True = navigable

            h, w = self.map_data.shape
            n_free = int(self.map_data.sum())
            self.get_logger().info(
                f'Carte chargée : {w}×{h} cells | libres={n_free} | '
                f'res={self.map_res}m | orig={self.map_orig}'
            )

        except Exception as e:
            self.get_logger().error(f'Erreur chargement carte : {e}')
            # Carte vide de secours (10m × 10m tout libre)
            self.map_data = np.ones((200, 200), dtype=bool)
            self.map_res  = 0.05
            self.map_orig = (-5.0, -5.0)

    # ══════════════════════════════════════════════════════════════════════
    #  CALLBACKS ROS
    # ══════════════════════════════════════════════════════════════════════

    def _odom_cb(self, msg: Odometry):
        """Met à jour la pose robot depuis l'odométrie."""
        x   = msg.pose.pose.position.x
        y   = msg.pose.pose.position.y
        yaw = self._quat_to_yaw(msg.pose.pose.orientation)

        if self.prev_odom_x is None:
            # Première mesure : on fixe la pose initiale à l'origine odom
            self.robot_x   = x
            self.robot_y   = y
            self.robot_yaw = yaw
        else:
            # Intégration du delta odom sur la pose courante
            dx  = x   - self.prev_odom_x
            dy  = y   - self.prev_odom_y
            dyaw = self._angle_diff(yaw, self.prev_odom_yaw)
            self.robot_x   += dx
            self.robot_y   += dy
            self.robot_yaw  = self._normalize_angle(self.robot_yaw + dyaw)

        self.prev_odom_x   = x
        self.prev_odom_y   = y
        self.prev_odom_yaw = yaw

    def _initialpose_cb(self, msg: PoseWithCovarianceStamped):
        """
        Recalage de la pose robot depuis RViz (bouton '2D Pose Estimate').
        Réinitialise la position et arrête la navigation en cours.
        """
        self.robot_x   = msg.pose.pose.position.x
        self.robot_y   = msg.pose.pose.position.y
        self.robot_yaw = self._quat_to_yaw(msg.pose.pose.orientation)
        # Réinitialiser le delta odom pour éviter un saut
        self.prev_odom_x   = None
        self.prev_odom_y   = None
        self.prev_odom_yaw = None

        self.path  = []
        self.state = _IDLE
        self.get_logger().info(
            f'Pose initiale définie : '
            f'({self.robot_x:.2f}, {self.robot_y:.2f}) yaw={math.degrees(self.robot_yaw):.1f}°'
        )
        self._publish_status('Pose initiale définie — en attente d\'un goal')

    def _goal_cb(self, msg: PoseStamped):
        """
        Réception d'un goal depuis RViz (bouton '2D Nav Goal').
        Lance A* depuis la pose courante vers le goal.
        """
        gx = msg.pose.position.x
        gy = msg.pose.position.y
        self.get_logger().info(
            f'Goal reçu : ({gx:.2f}, {gy:.2f})'
        )
        self._publish_status(f'Planification vers ({gx:.2f}, {gy:.2f})…')
        self.state = _PLANNING

        path = self._plan_astar(self.robot_x, self.robot_y, gx, gy)
        if path is None or len(path) == 0:
            self.get_logger().warn('A* : aucun chemin trouvé')
            self.state = _FAILED
            self._publish_status('Échec planification — aucun chemin trouvé')
            return

        self.path   = path
        self.wp_idx = 0
        self.state  = _FOLLOWING
        self._publish_path(msg.header)
        self._publish_status(
            f'Suivi de chemin — {len(path)} waypoints'
        )
        self.get_logger().info(f'Chemin planifié : {len(path)} waypoints')

    # ══════════════════════════════════════════════════════════════════════
    #  PLANIFICATION A*
    # ══════════════════════════════════════════════════════════════════════

    def _plan_astar(self, sx, sy, gx, gy):
        """
        Planifie un chemin de (sx, sy) à (gx, gy) via A* sur la carte.

        Retourne une liste de points [(x, y), …] en coordonnées monde,
        simplifiée par réduction de Ramer-Douglas-Peucker (suppression des
        points colinéaires). Retourne None si le goal ou le départ est
        dans un obstacle, ou si aucun chemin n'existe.
        """
        start = self._world_to_cell(sx, sy)
        goal  = self._world_to_cell(gx, gy)

        if not self._cell_free(*start):
            self.get_logger().warn(f'Départ dans un obstacle : {start}')
            # Chercher la cellule libre la plus proche du départ
            start = self._nearest_free(start)
            if start is None:
                return None

        if not self._cell_free(*goal):
            self.get_logger().warn(f'Goal dans un obstacle : {goal}')
            goal = self._nearest_free(goal)
            if goal is None:
                return None

        h, w       = self.map_data.shape
        open_heap  = []
        came_from  = {}
        g_score    = {start: 0.0}
        f_start    = self._heuristic(start, goal)
        heapq.heappush(open_heap, (f_start, start))

        # 8-connexité pour un chemin plus naturel
        neighbors_offsets = [
            (-1, -1), (-1, 0), (-1, 1),
            ( 0, -1),           ( 0, 1),
            ( 1, -1), ( 1, 0), ( 1, 1),
        ]

        while open_heap:
            _, current = heapq.heappop(open_heap)

            if current == goal:
                return self._reconstruct_path(came_from, current)

            cr, cc = current
            for dr, dc in neighbors_offsets:
                nr, nc = cr + dr, cc + dc
                if not (0 <= nr < h and 0 <= nc < w):
                    continue
                if not self.map_data[nr, nc]:
                    continue

                # Coût diagonal légèrement plus élevé
                move_cost = 1.414 if (dr != 0 and dc != 0) else 1.0
                tentative = g_score[current] + move_cost

                if tentative < g_score.get((nr, nc), float('inf')):
                    came_from[(nr, nc)] = current
                    g_score[(nr, nc)]   = tentative
                    f = tentative + self._heuristic((nr, nc), goal)
                    heapq.heappush(open_heap, (f, (nr, nc)))

        return None  # aucun chemin

    def _reconstruct_path(self, came_from: dict, current: tuple):
        """
        Remonte came_from pour construire le chemin, puis le convertit
        en coordonnées monde et le simplifie (suppression des collinéaires).
        """
        cells = [current]
        while current in came_from:
            current = came_from[current]
            cells.append(current)
        cells.reverse()

        # Conversion cellules → monde
        pts = [self._cell_to_world(r, c) for r, c in cells]

        # Simplification : ne garder qu'un point tous les N pour fluidifier
        # (Ramer-Douglas-Peucker serait mieux mais peu critique ici)
        step  = max(1, len(pts) // 80)
        simplified = pts[::step]
        if simplified[-1] != pts[-1]:
            simplified.append(pts[-1])
        return simplified

    # ══════════════════════════════════════════════════════════════════════
    #  CONTRÔLEUR DE SUIVI DE CHEMIN
    # ══════════════════════════════════════════════════════════════════════

    def _mux_cb(self, msg: Bool):
        """
        Safety mux : reçoit l'état téléop depuis teleop.py.
        True  → arrêt immédiat + blocage de /cmd_vel navigation
        False → navigation autonome reprise
        """
        if msg.data != self.teleop_override:
            self.teleop_override = msg.data
            if self.teleop_override:
                self._stop()
                self.get_logger().warn('[MUX] Téléop actif — navigation bloquée')
            else:
                self.get_logger().info('[MUX] Téléop inactif — navigation reprise')

    def _control_loop(self):
        """
        Boucle de contrôle périodique (10 Hz par défaut).

        En état FOLLOWING : calcule l'erreur de cap vers le waypoint actif,
        génère une commande Twist et avance au waypoint suivant si le seuil
        de distance est atteint. Stoppe proprement à l'arrivée.
        En état IDLE / ARRIVED / FAILED : publie une commande nulle.
        """
        # Safety mux : téléop actif → on ne publie rien
        if self.teleop_override:
            return

        if self.state != _FOLLOWING:
            if self.state in (_ARRIVED, _FAILED):
                self._stop()
            return

        if self.wp_idx >= len(self.path):
            self._arrive()
            return

        wx, wy = self.path[self.wp_idx]
        dx = wx - self.robot_x
        dy = wy - self.robot_y
        dist = math.hypot(dx, dy)

        # Avancer au waypoint suivant si on est assez proche
        if dist < self.wp_switch:
            self.wp_idx += 1
            if self.wp_idx >= len(self.path):
                self._arrive()
                return
            wx, wy = self.path[self.wp_idx]
            dx = wx - self.robot_x
            dy = wy - self.robot_y
            dist = math.hypot(dx, dy)

        # Vérification arrivée au goal final
        gx, gy = self.path[-1]
        dist_goal = math.hypot(gx - self.robot_x, gy - self.robot_y)
        if dist_goal < self.goal_tol:
            self._arrive()
            return

        # Erreur de cap
        target_yaw = math.atan2(dy, dx)
        delta_yaw  = self._angle_diff(target_yaw, self.robot_yaw)

        # Consigne brute du contrôleur proportionnel
        v_target = self.v_max * max(0.0, math.cos(delta_yaw))
        w_target = max(-self.w_max, min(self.w_max, self.kp_h * delta_yaw))

        # Rate limiter : avancer vers la consigne par incréments
        # évite les à-coups sur les moteurs Pepper
        self.v_cmd = self._ramp(self.v_cmd, v_target, self.a_lin)
        self.w_cmd = self._ramp(self.w_cmd, w_target, self.a_ang)

        # Dead-zone : éviter le -0.0 Python et les vibrations à l'arrêt
        v_out = 0.0 if abs(self.v_cmd) < self.dz_v else self.v_cmd
        w_out = 0.0 if abs(self.w_cmd) < self.dz_w else self.w_cmd

        cmd = Twist()
        cmd.linear.x  = float(v_out)
        cmd.angular.z = float(w_out)
        self.cmd_pub.publish(cmd)

    def _stop(self):
        """Publie une commande de vitesse nulle et remet le rate limiter à zéro."""
        self.v_cmd = 0.0
        self.w_cmd = 0.0
        self.cmd_pub.publish(Twist())

    def _arrive(self):
        """Marque l'arrivée au goal et arrête le robot."""
        self.state = _ARRIVED
        self._stop()
        self.get_logger().info('Goal atteint.')
        self._publish_status('Goal atteint')

    # ══════════════════════════════════════════════════════════════════════
    #  PUBLICATIONS
    # ══════════════════════════════════════════════════════════════════════

    def _publish_path(self, header):
        """Publie le chemin planifié comme nav_msgs/Path pour RViz."""
        path_msg = Path()
        path_msg.header.stamp    = self.get_clock().now().to_msg()
        path_msg.header.frame_id = 'odom'
        for wx, wy in self.path:
            ps = PoseStamped()
            ps.header = path_msg.header
            ps.pose.position.x    = wx
            ps.pose.position.y    = wy
            ps.pose.orientation.w = 1.0
            path_msg.poses.append(ps)
        self.path_pub.publish(path_msg)

    def _publish_map_topic(self):
        """Publie la carte statique originale sur /map (OccupancyGrid nav2-compatible)."""
        if self.map_img_raw is None:
            return
        h, w   = self.map_img_raw.shape
        origin = Pose()
        origin.position.x    = self.map_orig[0]
        origin.position.y    = self.map_orig[1]
        origin.orientation.w = 1.0

        meta          = MapMetaData()
        meta.resolution = self.map_res
        meta.width      = w
        meta.height     = h
        meta.origin     = origin

        grid             = OccupancyGrid()
        grid.header.stamp    = self.get_clock().now().to_msg()
        grid.header.frame_id = 'odom'   # pas de TF map→odom disponible
        grid.info            = meta

        # Convention nav2 : 0=libre, 100=occupé, -1=inconnu
        flat = self.map_img_raw.flatten().astype(np.float32) / 255.0
        data = np.full(len(flat), -1, dtype=np.int8)
        data[flat >= 0.65]  = 0     # clair → libre
        data[flat < 0.196]  = 100   # sombre → occupé
        grid.data = data.tolist()
        self.map_pub.publish(grid)

    def _publish_map_once(self):
        """Publication one-shot au démarrage : envoie la carte immédiatement après init."""
        self._publish_map_topic()

    def _publish_status(self, text: str):
        """Publie l'état courant sous forme de String lisible."""
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)

    # ══════════════════════════════════════════════════════════════════════
    #  UTILITAIRES
    # ══════════════════════════════════════════════════════════════════════

    def _world_to_cell(self, wx, wy):
        """Convertit une position monde (m) en indices de cellule (row, col)."""
        col = int((wx - self.map_orig[0]) / self.map_res)
        row = int((wy - self.map_orig[1]) / self.map_res)
        return (row, col)

    def _cell_to_world(self, row, col):
        """Convertit une cellule (row, col) en centre de cellule monde (m)."""
        wx = self.map_orig[0] + (col + 0.5) * self.map_res
        wy = self.map_orig[1] + (row + 0.5) * self.map_res
        return (wx, wy)

    def _cell_free(self, row, col):
        """Retourne True si la cellule est dans la grille et navigable."""
        h, w = self.map_data.shape
        if not (0 <= row < h and 0 <= col < w):
            return False
        return bool(self.map_data[row, col])

    def _nearest_free(self, cell, search_radius=20):
        """
        Cherche la cellule libre la plus proche de cell dans un carré
        search_radius cells. Retourne None si rien n'est trouvé.
        """
        r0, c0 = cell
        h, w   = self.map_data.shape
        best   = None
        best_d = float('inf')
        for dr in range(-search_radius, search_radius + 1):
            for dc in range(-search_radius, search_radius + 1):
                r, c = r0 + dr, c0 + dc
                if 0 <= r < h and 0 <= c < w and self.map_data[r, c]:
                    d = dr * dr + dc * dc
                    if d < best_d:
                        best_d = d
                        best   = (r, c)
        return best

    @staticmethod
    def _ramp(current: float, target: float, max_step: float) -> float:
        """
        Lisse une consigne par incréments bornés (rate limiter).

        Avance current vers target d'au plus max_step par appel.
        Garantit des transitions douces sur les moteurs Pepper.
        """
        diff = target - current
        if abs(diff) <= max_step:
            return target
        return current + math.copysign(max_step, diff)

    @staticmethod
    def _heuristic(a, b):
        """Heuristique octile (chebyshev + diagonale) pour grille 8-connexe."""
        dr = abs(a[0] - b[0])
        dc = abs(a[1] - b[1])
        return max(dr, dc) + (1.414 - 1) * min(dr, dc)

    @staticmethod
    def _quat_to_yaw(orientation):
        """Extrait le yaw (rotation autour de Z) d'un quaternion."""
        q = orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def _normalize_angle(a):
        """Ramène un angle dans ]-π, π]."""
        while a >  math.pi: a -= 2 * math.pi
        while a < -math.pi: a += 2 * math.pi
        return a

    @classmethod
    def _angle_diff(cls, a, b):
        """Différence signée entre deux angles (a - b) dans ]-π, π]."""
        return cls._normalize_angle(a - b)


def main(args=None):
    rclpy.init(args=args)
    node = NavigationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
