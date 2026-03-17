# Navigation autonome

## Vue d'ensemble

Le module de navigation implémente un pipeline complet de **navigation autonome** pour le robot Pepper, sans dépendance à Nav2. À partir d'une carte statique produite par le pipeline V-SLAM, le robot planifie un chemin et le suit de manière autonome, tout en permettant une prise de contrôle manuelle à tout moment via joystick.

!!! warning "Validation partielle — simulateur uniquement"
    Cette partie n'a **pas été testée sur le robot physique Pepper**. Le code a été validé uniquement en simulation : le planificateur A* et le contrôleur de suivi fonctionnent correctement avec `robot_simulator_node` dans RViz. L'efficacité sur le robot réel reste à confirmer.

![Architecture de navigation](../assets/images/navigation.png){ style="display: block; margin: 0 auto; width: 85%;" }

---

## Architecture

```mermaid
flowchart TD
    MAP["Carte PGM\\n(Map_Solidifier)"] --> NAV["navigation_node\\nA* + contrôleur"]
    ODOM["/odom"] --> NAV
    RVIZ["RViz\\n2D Pose / 2D Goal"] --> NAV
    NAV -->|"/cmd_vel"| MUX{"Safety Mux\\n/nav_mux/teleop_active"}
    TELEOP["teleop\\n(joystick)"] -->|"/cmd_vel"| MUX
    TELEOP -->|"True = priorité"| MUX
    MUX --> ROBOT["Pepper\\n/cmd_vel"]
    SIM["robot_simulator_node\\n(tests sans robot)"] -.->|"/odom + TF"| NAV

    style NAV    fill:#7c4dff22,stroke:#7c4dff
    style TELEOP fill:#00e5ff22,stroke:#00e5ff
    style MUX    fill:#ff444422,stroke:#ff4444
```

---

## Noeuds

| Nœud | Rôle |
|------|------|
| [`navigation_node`](navigation_node.md) | Planification A* + suivi de chemin proportionnel |
| [`robot_simulator_node`](simulator.md) | Simulateur unicycle pour tests hors robot |
| [`teleop`](teleop.md) | Téléopération joystick + safety mux |

---

## Flux de navigation typique

1. Lancer `navigation_node` avec la carte produite par `Map_Solidifier`
2. Dans RViz, utiliser **2D Pose Estimate** pour indiquer la position initiale du robot
3. Utiliser **2D Nav Goal** pour envoyer une destination
4. Le nœud planifie via A* et suit le chemin waypoint par waypoint
5. À tout moment, le joystick reprend la main — la navigation reprend automatiquement après 0.5 s d'inactivité
