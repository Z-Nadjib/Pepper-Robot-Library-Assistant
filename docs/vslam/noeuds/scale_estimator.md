# Estimation d'échelle — `scale_estimator_node`

<div class="node-meta">
  <div class="node-meta-item"><strong>Fichier</strong>vslam_boumeh/scale_estimator_node.py</div>
  <div class="node-meta-item"><strong>Entry point</strong>scale_estimator_node</div>
  <div class="node-meta-item"><strong>Algorithme</strong>Filtre de Kalman 1D</div>
  <div class="node-meta-item"><strong>Sortie</strong>Odométrie métrique</div>
</div>

!!! success "Remerciements"
    Merci à **M. Francis COLAS** pour le petit hint sur la VO et le filtre de Kalman — même si le conseil est arrivé un peu tard (notre faute), il a quand même bien servi.

---

## Rôle

Ce nœud résout l'**ambiguïté d'échelle** du VSLAM monoculaire en fusionnant la vision (unités arbitraires) avec l'odométrie des roues (mètres) via un **filtre de Kalman 1D** qui estime le facteur d'échelle \(k\).

---

## Topics

=== "Souscriptions"

    | Topic | Type | Description |
    |-------|------|-------------|
    | `/vslam/pose_raw` | `geometry_msgs/PoseStamped` | Pose visuelle non mise à l'échelle |
    | `/odom` | `nav_msgs/Odometry` | Odométrie roues en mètres |

=== "Publications"

    | Topic | Type | Description |
    |-------|------|-------------|
    | `/vslam/odom` | `nav_msgs/Odometry` | Odométrie mise à l'échelle (mètres) |
    | `/vslam/scale` | `std_msgs/Float64` | Facteur d'échelle estimé \(k\) |
    | TF `odom → base_link` | Transform | Remplace le TF des roues |

---

## Paramètres

| Paramètre | Défaut | Description |
|-----------|--------|-------------|
| `process_noise` | `0.001` | Bruit de processus Kalman \(Q\) — lissage de \(k\) |
| `measurement_noise` | `0.1` | Bruit de mesure Kalman \(R\) — incertitude de \(k_{\text{inst}}\) |
| `min_displacement` | `0.01` m | Déplacement min pour mettre à jour (évite la division par zéro) |
| `initial_scale` | `1.0` | Valeur initiale de \(k\) |

---

## Filtre de Kalman 1D

### État et modèle

L'état est le **facteur d'échelle** \(k\) (scalaire) :

$$
k_t = k_{t-1} + w_t \quad w_t \sim \mathcal{N}(0, Q)
$$

La mesure est le ratio des déplacements instantanés :

$$
z_t = k_t^{\text{inst}} = \frac{\|\Delta\mathbf{p}_{\text{odom}}\|}{\|\Delta\mathbf{p}_{\text{visual}}\|} + v_t \quad v_t \sim \mathcal{N}(0, R)
$$

### Équations du filtre

**Prédiction :**

$$
\hat{k}_t^- = \hat{k}_{t-1}, \qquad P_t^- = P_{t-1} + Q
$$

**Mise à jour :**

$$
K_t = \frac{P_t^-}{P_t^- + R}
\qquad \hat{k}_t = \hat{k}_t^- + K_t\,(z_t - \hat{k}_t^-)
\qquad P_t = (1 - K_t)\,P_t^-
$$

Le gain de Kalman \(K_t \in [0, 1]\) pondère la mesure instantanée (bruitée) vs l'estimation courante.

### Conversion de la pose

$$
\mathbf{t}_{\text{metric}} = k_{\text{filtered}} \cdot \mathbf{t}_{\text{visual}}
$$

```mermaid
flowchart LR
    VIS["Vision\nd_visual\n(arb. units)"] --> RATIO["k_inst =\nd_odom / d_visual"]
    ODO["Roues\nd_odom (m)"] --> RATIO
    RATIO --> KF["Filtre de Kalman\n→ k_filtered"]
    VIS --> MUL["✕ k_filtered"]
    KF --> MUL
    MUL --> OUT["/vslam/odom\n(mètres réels)"]
    style KF fill:#7c4dff22,stroke:#7c4dff
    style OUT fill:#00e5ff22,stroke:#00e5ff
```

---

## Dépendances

```mermaid
flowchart LR
    LM["landmarks_vslam_node"] -->|"/vslam/pose_raw"| SC["scale_estimator_node"]
    TF2O["tf_to_odom_node"] -->|"/odom"| SC
    SC -->|"/vslam/odom"| MAP["visual_occupancy_map_node"]
    style SC fill:#7c4dff22,stroke:#7c4dff
```
