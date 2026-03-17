# Architecture Systeme 

Le systeme PepperBiblio repose sur une architecture **ROS 2** composee de trois noeuds interconnectes, communiquant entre eux par des topics et avec le robot Pepper via des services exposes par le driver `pepper_driver_ext_msgs2`. Un **noeud master** orchestre l'ensemble du scenario a travers une machine a etats a quatre phases.

## Vue d'Ensemble

![Architecture globale du systeme PepperBiblio](assets/images/ARHCI_GLOB.png){ loading=lazy }

!!! info "Fichier de lancement"
    L'ensemble du systeme est demarre par un unique fichier de lancement ROS 2 :

    ```bash
    ros2 launch pepper_biblo biblio_launch.xml
    ```

## Composants du Systeme

### Launcher (`biblio_launch.xml`)

Le fichier de lancement orchestre le demarrage simultane des trois noeuds du systeme :

```xml
<!-- Noeud 1 -- Teleoperation du robot via le joystick -->
<node pkg="pepper_biblo" exec="pepper_teleop" output="screen"/>   <!-- (1)! -->

<!-- Noeud 2 -- Reconnaissance visuelle SIFT des couvertures de livres -->
<node pkg="pepper_biblo" exec="pepper_vision" output="screen"/>   <!-- (2)! -->

<!-- Noeud 3 -- Orchestration du dialogue et de la logique du scenario -->
<node pkg="pepper_biblo" exec="pepper_biblio_master" output="screen"/> <!-- (3)! -->
```

1. Convertit les entrees du joystick en commandes de deplacement et signaux de transition
2. Analyse le flux camera pour identifier les couvertures de livres par SIFT
3. Gere la machine a etats du scenario, les dialogues QiChat et les recherches Q&A

---



### Noeud Teleop Control (`pepper_teleop`)

<div class="node-meta">
<div class="node-meta-item"><strong>Nom ROS</strong>pepper_teleop</div>
<div class="node-meta-item"><strong>Fichier</strong>teleop.py</div>
<div class="node-meta-item"><strong>Entree</strong>/joy (sensor_msgs/Joy)</div>
<div class="node-meta-item"><strong>Sorties</strong>/cmd_vel, /biblio_switch</div>
</div>

Ce noeud traduit les entrees d'un joystick en commandes de deplacement pour le robot. Il remplit deux fonctions :

**Deplacement** : l'axe vertical du stick gauche (`axes[1]`) controle la vitesse lineaire et l'axe horizontal (`axes[0]`) controle la vitesse angulaire. Les vitesses sont mises a l'echelle par des parametres configurables :

| Parametre | Defaut | Unite |
|-----------|--------|-------|
| `max_lin_vel` | 0.35 | m/s |
| `max_ang_vel` | 1.0 | rad/s |

**Signal de transition** : le bouton Y (`buttons[3]`) du joystick envoie un message `"switch"` sur le topic `/biblio_switch`. Ce signal indique que le robot est arrive a l'emplacement du livre. Une detection de **front montant** empeche l'envoi de signaux multiples lors d'un appui prolonge.

---

### Noeud SIFT Book Vision (`pepper_vision`)

<div class="node-meta">
<div class="node-meta-item"><strong>Nom ROS</strong>pepper_vision</div>
<div class="node-meta-item"><strong>Fichier</strong>pepper_vision.py</div>
<div class="node-meta-item"><strong>Entree</strong>/pepper_robot/camera/front/image_raw</div>
<div class="node-meta-item"><strong>Sortie</strong>/pepperbiblio_vision_book</div>
</div>

Ce noeud realise la **reconnaissance de couvertures de livres en temps reel** a partir du flux video de la camera frontale de Pepper. Le pipeline de traitement est detaille dans la section [Vision par SIFT](vision.md). En resume :

1. Chaque image est convertie en niveaux de gris
2. Les descripteurs SIFT sont extraits et compares a une base de donnees pre-calculee via FLANN
3. Les correspondances sont filtrees par le test du ratio de Lowe (seuil 0.65)
4. Une validation geometrique par homographie RANSAC confirme la detection
5. Le nom du livre est publie sur `/pepperbiblio_vision_book` uniquement lors d'une **nouvelle** detection


---

### Noeud Communication / Dialog Master (`pepper_biblio_master`)

<div class="node-meta">
<div class="node-meta-item"><strong>Nom ROS</strong>pepper_biblio_master</div>
<div class="node-meta-item"><strong>Fichier</strong>pepper_biblio_master.py</div>
<div class="node-meta-item"><strong>Role</strong>Orchestrateur central</div>
<div class="node-meta-item"><strong>Services</strong>5 clients</div>
</div>

C'est le **coeur du systeme**. Ce noeud orchestre l'ensemble du scenario en gerant :

- Le **chargement et la gestion des dialogues** QiChat (3 fichiers `.top`)
- Les **transitions de phase** en reaction aux evenements recus sur les topics
- Les **ponts de donnees** (`data streams`) entre la memoire de Pepper et les topics ROS 2
- La **recherche de reponses** dans la base de donnees JSON pour le module Q&A
- L'**injection de variables** dans ALMemory pour piloter le comportement des dialogues

Le detail complet du scenario est presente dans la section [Dialogues et Scenarios](dialogues.md).

---

### SLAM / Navigation

!!! warning "Module non integre"
    Les modules SLAM et Navigation ont ete developpes separement mais n'ont pas pu etre integres dans l'architecture globale par manque de temps. En consequence, la navigation du robot repose actuellement sur la **teleoperation par joystick** (noeud `pepper_teleop`) en remplacement de la navigation autonome. Pour plus de details sur le travail realise sur le SLAM et la navigation autonome, consultez les pages [Visual SLAM](vslam/theorie.md) et [Navigation](navigation/index.md).

---

## Topics ROS 2

| Topic | Type de message | Emetteur | Recepteur(s) | Description |
|-------|----------------|----------|--------------|-------------|
| `/joy` | `sensor_msgs/Joy` | Driver joystick | `pepper_teleop` | Entrees brutes du joystick (axes + boutons) |
| `/cmd_vel` | `geometry_msgs/Twist` | `pepper_teleop` | Pepper Driver | Commandes de vitesse lineaire et angulaire |
| `/biblio_switch` | `std_msgs/String` | `pepper_teleop` | `pepper_biblio_master`, `pepper_vision` | Signal d'arrivee a l'emplacement du livre |
| `/pepper_robot/camera/front/image_raw` | `sensor_msgs/Image` | Pepper Driver | `pepper_vision` | Flux video de la camera frontale |
| `/book_chosen_topic` | `std_msgs/String` | Data Stream | `pepper_biblio_master` | Nom du livre choisi via le dialogue |
| `/book_query_topic` | `std_msgs/String` | Data Stream | `pepper_biblio_master` | Type de question posee par l'utilisateur |
| `/pepperbiblio_vision_book` | `std_msgs/String` | `pepper_vision` | `pepper_biblio_master` | Nom du livre reconnu par la vision |

## Services ROS 2

| Service | Type | Client | Description |
|---------|------|--------|-------------|
| `set_autonomous_life_level` | `SetAutonomousLifeLevel` | `pepper_biblio_master` | Desactivation de la vie autonome du robot |
| `load_dialog_topic` | `LoadDialogTopic` | `pepper_biblio_master` | Chargement d'un fichier de dialogue `.top` |
| `manage_dialog_topic` | `ManageDialogTopic` | `pepper_biblio_master` | Activation / desactivation / dechargement de dialogues |
| `manage_data_stream` | `ManageDataStream` | `pepper_biblio_master` | Creation d'un pont memoire ALMemory vers topic ROS 2 |
| `set_memory_string` | `SetMemoryString` | `pepper_biblio_master` | Ecriture d'une variable dans la memoire de Pepper |

## Flux de Donnees Global

Le diagramme suivant synthetise les flux de donnees entre tous les composants du systeme :

```mermaid
flowchart LR
    JOY["Joystick<br/><small>/joy</small>"]:::hw --> TEL["pepper_teleop"]:::node
    TEL -->|"/cmd_vel<br/>(Twist)"| DRV["Pepper<br/>Driver / API"]:::driver
    TEL -->|"/biblio_switch<br/>(String)"| MAS["pepper_biblio<br/>_master"]:::master
    TEL -->|"/biblio_switch"| VIS["pepper_vision"]:::node
    DRV -->|"/camera/front/<br/>image_raw"| VIS
    VIS -->|"/pepperbiblio<br/>_vision_book"| MAS
    DRV <-->|"Services<br/>(dialog, memory)"| MAS
    DRV -->|"/book_chosen_topic"| MAS
    DRV -->|"/book_query_topic"| MAS

    classDef hw fill:#455a64,color:#fff,stroke:#cfd8dc
    classDef node fill:#4527a0,color:#fff,stroke:#b39ddb
    classDef master fill:#6a1b9a,color:#fff,stroke:#ce93d8
    classDef driver fill:#00695c,color:#fff,stroke:#80cbc4
    classDef future fill:#37474f,color:#90a4ae,stroke:#546e7a,stroke-dasharray: 5 5
```

## Variables Memoire Pepper (ALMemory)

Les variables memoire constituent le pont entre les dialogues QiChat et la logique ROS 2 :

| Variable | Direction | Phase | Role |
|----------|-----------|-------|------|
| `$pepperbiblio_current_book` | Dialog :material-arrow-right: ROS | Accueil | Nom du livre choisi par l'utilisateur |
| `$pepperbiblio_query` | Dialog :material-arrow-right: ROS | Q&A | Type de question (auteur, resume, date, personnages) |
| `$pepperbiblio_answer` | ROS :material-arrow-right: Dialog | Q&A | Reponse injectee par le master depuis le JSON |
| `pepperbiblio_confirm_start` | ROS :material-arrow-right: Dialog | Confirmation | Declenche la demande de presentation du livre |
| `pepperbiblio_confirm_ok` | ROS :material-arrow-right: Dialog | Confirmation | Signale que le bon livre a ete reconnu |
| `pepperbiblio_confirm_error` | ROS :material-arrow-right: Dialog | Confirmation | Signale que le mauvais livre a ete presente |
| `pepperbiblio_start` | ROS :material-arrow-right: Dialog | Q&A | Declenche la premiere question |
| `$pepperbiblio_ask` | Dialog :material-arrow-right: ROS | Q&A | L'utilisateur souhaite poser une question |
| `$pepperbiblio_autre` | Dialog :material-arrow-right: ROS | Q&A | Relance la boucle "autre question ?" |
| `pepperbiblio_error` | ROS :material-arrow-right: Dialog | Q&A | Information non disponible dans la base |

!!! note "Convention de nommage"
    Les variables prefixees par `$` dans les fichiers QiChat sont ecrites directement par le dialogue. Les variables sans `$` sont declenchees par des evenements (`e:`) cote QiChat et ecrites par le noeud master via `set_memory_string`.
