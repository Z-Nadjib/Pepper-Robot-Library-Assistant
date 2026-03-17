# TF → Odométrie — `tf_to_odom_node`

<div class="node-meta">
  <div class="node-meta-item"><strong>Fichier</strong>processing/tf_to_odom_node.py</div>
  <div class="node-meta-item"><strong>Entry point</strong>tf_to_odom_node</div>
  <div class="node-meta-item"><strong>Rôle</strong>Conversion TF → /odom</div>
  <div class="node-meta-item"><strong>Contexte</strong>Compatibilité rosbags NAOqi</div>
</div>

---

## Rôle

Les rosbags enregistrés depuis le robot Pepper publient l'odométrie sous forme de **transformations TF** (`odom → base_link`) mais n'exposent pas le topic `/odom` standard.

Ce nœud extrait ces transformations et les convertit en `nav_msgs/Odometry` pour alimenter le reste du pipeline.

!!! warning "Problème constaté lors de l'enregistrement"
    Le topic `/odom` existait bien sur le robot, mais les rosbags l'enregistraient **vide** — aucune donnée dedans, sans raison apparente. La cause exacte reste inconnue. Ce nœud a été développé comme contournement en reconstruisant l'odométrie depuis le TF.

    **M. Francis COLAS est au courant de ce problème.**

---

## Topics

=== "Souscriptions"

    | Topic | Type | Description |
    |-------|------|-------------|
    | `/tf` | `tf2_msgs/TFMessage` | Arbre de transformations |

=== "Publications"

    | Topic | Type | Description |
    |-------|------|-------------|
    | `/odom` | `nav_msgs/Odometry` | Odométrie reconstruite |

---

## Paramètres

| Paramètre | Défaut | Description |
|-----------|--------|-------------|
| `parent_frame` | `odom` | Frame parent dans le TF |
| `child_frame` | `base_link` | Frame enfant dans le TF |

---

## Algorithme

```mermaid
flowchart TD
    TF["/tf stream"] --> FILTER["Filtrer:\nodom → base_link uniquement"]
    FILTER --> EXTRACT["Extraire\nposition + quaternion"]
    EXTRACT --> DIFF["Différentiation\nv = Δpos / Δt\nω = Δyaw / Δt"]
    DIFF --> PUB["/odom\n(pose + twist + covariance)"]
    style PUB fill:#7c4dff22,stroke:#7c4dff
```

La vitesse est estimée par différenciation numérique entre deux transformations consécutives :

$$
\mathbf{v}_t = \frac{\mathbf{p}_t - \mathbf{p}_{t-1}}{\Delta t}, \qquad \omega_t = \frac{\theta_t - \theta_{t-1}}{\Delta t}
$$

---

## Dépendances

```mermaid
flowchart LR
    BAG["Rosbag\n(NAOqi)"] -->|"/tf (odom→base_link)"| TF2O["tf_to_odom_node"]
    TF2O -->|"/odom"| SCALE["scale_estimator_node"]
    style TF2O fill:#7c4dff22,stroke:#7c4dff
```
