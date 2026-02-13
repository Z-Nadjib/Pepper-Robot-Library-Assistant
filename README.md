# Package : Pepper Boumeh (Téléopération, Vie Autonome & TTS)

Ce package ROS 2 contient les nœuds développés pour les tâches **T2 (Téléopération Joystick)**, **T3 (Gestion de la Vie Autonome)** et **T4 (Synthèse Vocale)** du projet "Docteurs Pepper".

**Branche de travail :** `boumeh_pepper`
**Auteurs :** Zahaf Boualem Nadjib / Rabiai Mehdi Ayoub

---

## 📋 Pré-requis

Avant de commencer, assurez-vous d'avoir :

1. **ROS 2** (Jazzy/Humble) installé.
2. Un **Joystick/Manette** branché en USB.
3. Le package des messages Pepper : `pepper_driver_ext_msgs2`.
4. L'accès au robot Pepper (réel) avec ses drivers lancés.

---

## 🛠️ Installation et Compilation

Voici la procédure complète pour récupérer le projet et le compiler, en partant de zéro.

### 1. Récupérer le code (Git Clone)

```bash
# Clonez le dépôt (si ce n'est pas déjà fait)
git clone git@gitlab.inria.fr:ia2vr/projets-si/2025-2026/docteurs-pepper.git

# Entrez dans le dossier
cd docteurs-pepper

# BASKULEZ SUR LA BRANCHE DU BINOME (Important !)
git checkout boumeh_pepper
```

### 2. Configurer le Workspace ROS 2

Nous utilisons un lien symbolique pour ne pas dupliquer le code.

```bash
# Allez dans le dossier source de votre workspace ROS
cd ~/ros2_ws/src

# Créez le lien vers le package (ajustez le chemin si besoin)
ln -s ~/docteurs-pepper/pepper_boumeh .
```

### 3. Installer les dépendances et Compiler

```bash
# Revenez à la racine du workspace
cd ~/ros2_ws

# Installez les dépendances manquantes (joy, messages, etc.)
rosdep install -i --from-path src --rosdistro jazzy -y

# Compilez le package
colcon build --packages-select pepper_boumeh --symlink-install

# Sourcez l'environnement (A FAIRE DANS CHAQUE TERMINAL)
source install/setup.bash
```

---

## 🚀 Utilisation (Workflow)

Pour une session de travail type, suivez cet ordre :

### Étape 0 : Lancer les Drivers Pepper

*(Sur un autre terminal ou via le simulateur)*. Sans cela, les nœuds ne pourront pas parler au robot.

### Étape 1 : Désactiver la vie autonome (T3)

Par défaut, Pepper bouge tout seul. Ce nœud le force à se calmer pour qu'il obéisse au joystick.

```bash
ros2 run pepper_boumeh autonomous
```

* **Comportement attendu :** Le script affiche le niveau actuel, change le niveau vers `NO_AUTONOMOUS_LIFE`, affiche le résultat, puis **se ferme automatiquement**.

### Étape 2 : Faire parler Pepper (T4)

Pour tester la synthèse vocale, lancez ce nœud. Le robot prononcera la phrase configurée dans le script.

```bash
ros2 run pepper_boumeh tts
```

* **Comportement attendu :** Le robot prononce la phrase de test ( "Bonjour, le noeud de Text to Speech est opérationnel.").

### Étape 3 : Lancer la Téléopération (T2)

Ce fichier de lancement démarre le driver du joystick (`joy_node`) et notre nœud de contrôle (`teleop`).

```bash
ros2 launch pepper_boumeh teleop.launch.xml
```

* **Paramètres optionnels :** Vous pouvez changer la vitesse max au lancement.
```bash
ros2 launch pepper_boumeh teleop.launch.xml max_lin_vel:=0.15 max_ang_vel:=0.25
```


* **Contrôles (Manette standard) :**
* **Axe Vertical Gauche (1) :** Avancer / Reculer.
* **Axe Horizontal Gauche (0) :** Tourner sur place (Gauche/Droite).
* *(Note : Vérifiez vos axes avec `ros2 topic echo /joy` si le robot ne réagit pas comme prévu).*



---

## 📦 Détails des Nœuds

### 1. Nœud de Téléopération (`teleop`)

* **Fichier source :** `pepper_boumeh/teleop.py`
* **Description :** Convertit les messages `sensor_msgs/Joy` en commandes de vitesse `geometry_msgs/Twist`.
* **Topics :**
* Subscribes to: `/joy`
* Publishes to: `/cmd_vel`


* **Paramètres :**
* `max_lin_vel` (default: 0.35 m/s)
* `max_ang_vel` (default: 1.0 rad/s)



### 2. Nœud Autonomous Life (`autonomous`)

* **Fichier source :** `pepper_boumeh/autonomous.py`
* **Description :** Utilise les services ROS pour configurer le comportement de base du robot.
* **Services utilisés :**
* `/get_autonomous_life_level`
* `/set_autonomous_life_level`


* **Cible :** Configure le robot sur le mode `NO_AUTONOMOUS_LIFE` (ID: 2).

### 3. Nœud de Synthèse Vocale (`t4_tts`)

* **Fichier source :** `pepper_boumeh/tts.py`
* **Description :** Envoie des chaînes de caractères au driver TTS pour faire parler le robot.
* **Topics :**
* Publishes to: `/text_to_speech` (`std_msgs/String`)



---

## ❓ Dépannage

**Erreur : `Package 'pepper_boumeh' not found**`

> Vous avez oublié de sourcer votre terminal. Tapez `source ~/ros2_ws/install/setup.bash`.

**Erreur : `Service not available, waiting...` (Nœud T3)**

> Les drivers du robot ne sont pas lancés ou l'IP du robot est mal configurée. Le nœud attend indéfiniment que le robot réponde.

**Le robot ne bouge pas avec le joystick**

> 1. Vérifiez que la fenêtre du terminal `ros2 launch` est active.
> 2. Vérifiez que le bouton "Deadman" (souvent LB ou RB) n'est pas nécessaire sur votre config joystick.
> 3. Vérifiez les axes en lançant `ros2 topic echo /joy` dans un autre terminal.
> 
> 

**Le robot ne parle pas (T4)**

> Vérifiez que le topic existe avec `ros2 topic list`. Assurez-vous que le volume du robot n'est pas à 0.