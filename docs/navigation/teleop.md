# Téléopération — `teleop`

<div class="node-meta">
  <div class="node-meta-item"><strong>Fichier</strong>navigation/teleop.py</div>
  <div class="node-meta-item"><strong>Entry point</strong>pepper_teleop</div>
  <div class="node-meta-item"><strong>Entrée</strong>Joystick (/joy)</div>
  <div class="node-meta-item"><strong>Rôle</strong>Téléop + safety mux</div>
</div>

---

## Rôle

Nœud de téléopération manuelle du robot Pepper via un joystick. En plus du mapping direct des axes joystick vers `/cmd_vel`, il implémente un **safety mux** : dès qu'une entrée joystick est détectée, la navigation autonome est **bloquée immédiatement**, et reprend automatiquement après une période d'inactivité.

---

## Topics

=== "Souscriptions"

    | Topic | Type | Description |
    |-------|------|-------------|
    | `/joy` | `sensor_msgs/Joy` | Entrées joystick brutes |

=== "Publications"

    | Topic | Type | Description |
    |-------|------|-------------|
    | `/cmd_vel` | `geometry_msgs/Twist` | Commandes moteur |
    | `/nav_mux/teleop_active` | `std_msgs/Bool` | État du safety mux |
    | `/biblio_switch` | `std_msgs/String` | Signal de switch (bouton Y) |

---

## Paramètres

| Paramètre | Défaut | Description |
|-----------|--------|-------------|
| `max_lin_vel` | `0.35` m/s | Vitesse linéaire maximale |
| `max_ang_vel` | `1.0` rad/s | Vitesse angulaire maximale |
| `teleop_timeout` | `0.5` s | Délai avant retour en mode AUTO |

---

## Mapping joystick

| Axe joystick | Commande publiée |
|-------------|-----------------|
| `axes[1]` (stick gauche vertical) | `linear.x = max_lin_vel × axes[1]` |
| `axes[0]` (stick gauche horizontal) | `angular.z = max_ang_vel × axes[0]` |

Une **deadzone** de ±0.05 élimine le bruit de centrage des sticks analogiques.

---

## Safety Mux

```mermaid
flowchart TD
    JOY["/joy message reçu"] --> CHECK{"axes ou boutons\\n> deadzone ?"}
    CHECK -->|"oui"| SETMUX["_set_mux(True)\\nPublie True sur /nav_mux/teleop_active\\nNavigation bloquée"]
    CHECK -->|"non"| MAINTAIN["Maintient l'état courant"]

    TIMER["Timer 10 Hz\\n_timeout_check()"] --> ELAPSED{"elapsed >\\nteleop_timeout ?"}
    ELAPSED -->|"oui + téléop actif"| RELEASE["_set_mux(False)\\nNavigation reprend"]
    ELAPSED -->|"non"| NOP["rien"]

    SETMUX -->|"/nav_mux/teleop_active = True"| NAV["navigation_node\\n→ s'arrête immédiatement"]
    RELEASE -->|"/nav_mux/teleop_active = False"| NAV2["navigation_node\\n→ reprend le chemin"]

    style NAV  fill:#ff444422,stroke:#ff4444
    style NAV2 fill:#7c4dff22,stroke:#7c4dff
```

---

## Bouton Y — signal switch

Le bouton 3 (bouton **Y** sur manette Xbox/PS) envoie un signal `"switch"` sur `/biblio_switch` à chaque **front montant** (appui, pas maintien). Ce signal **simule l'atteinte d'un objectif de navigation** : il indique au reste du système PepperBiblio que le robot est arrivé à destination et que Pepper peut reprendre son interaction — continuer sa discussion avec l'usager.

```
bouton Y pressé → /biblio_switch : "switch"  →  Pepper reprend la discussion
```

---

## Transitions du mux

| Événement | État mux | Navigation |
|-----------|----------|------------|
| Stick/bouton actif | `True` | Bloquée |
| Inactivité > 0.5 s | `False` | Reprise |
| Démarrage nœud | `False` | Active |

!!! tip "Reprise douce"
    Quand la navigation reprend après la téléop, `navigation_node` continue au waypoint en cours — il ne replanie pas depuis zéro.
