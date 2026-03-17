# PepperBiblio -- Robot Assistant Bibliothecaire

<div class="pipeline-container" markdown>

Le projet **PepperBiblio** met en oeuvre un cas d'usage complet de **robot assistant bibliothecaire** sur le robot **Pepper** (SoftBank Robotics), pilote par **ROS 2**. Le robot accueille les visiteurs d'une bibliotheque, les guide vers le livre recherche, confirme visuellement la couverture du livre par reconnaissance d'image, puis repond a leurs questions.

</div>

## Objectif du Projet

!!! abstract "En bref"
    Concevoir et deployer un systeme robotique interactif dans lequel Pepper joue le role d'un bibliothecaire autonome capable de :

    - Comprendre une demande vocale en francais
    - Guider physiquement l'utilisateur vers un livre
    - Confirmer le livre par vision par ordinateur (SIFT)
    - Repondre aux questions sur le livre (auteur, resume, date, personnages)

Ce projet a ete realise dans un cadre universitaire et s'appuie sur une architecture ROS 2 modulaire composee de trois noeuds communicants via des topics et services.

## Fonctionnalites Principales

<div class="node-meta" markdown>
<div class="node-meta-item" markdown>
**:material-microphone: Dialogue naturel**

Interaction vocale en francais via le moteur QiChat de Pepper. Trois fichiers de dialogue gerent l'accueil, la confirmation visuelle et les questions-reponses.
</div>
<div class="node-meta-item" markdown>
**:material-eye: Reconnaissance visuelle**

Detection et identification de couvertures de livres en temps reel par correspondance de descripteurs SIFT, matching FLANN et validation par homographie RANSAC.
</div>
<div class="node-meta-item" markdown>
**:material-help-circle: Questions-Reponses**

Systeme de Q&A structure permettant a l'utilisateur de poser des questions sur le livre confirme. Les reponses sont extraites d'une base de donnees JSON.
</div>
</div>

## Architecture Globale

L'ensemble du systeme est orchestre par un **noeud master** qui gere une machine a etats a 4 phases. Voici l'architecture complete, Pour plus de détails sur l'architecture, consultez la page : [Architecture Systeme](architecture.md)

![Architecture globale du systeme PepperBiblio](assets/images/ARHCI_GLOB.png){ loading=lazy }

!!! tip "Lancement du systeme"
    Le systeme complet se lance en une seule commande :

    ```bash
    ros2 launch pepper_biblo biblio_launch.xml
    ```

    Cette commande demarre les trois noeuds : `pepper_teleop`, `pepper_vision` et `pepper_biblio_master`.

## Catalogue de Livres

Le systeme reconnait et renseigne actuellement trois ouvrages :

| Livre | Auteur | Date | Genre |
|-------|--------|------|-------|
| **Le Bon Gros Geant** | Roald Dahl | 1982 | Roman jeunesse |
| **L'Univers des Codes Secrets** | Herve Lehning | 2012 | Documentaire |
| **Les Montagnes de la Demence** | H.P. Lovecraft | 1936 | Horreur / Science-fiction |

Chaque livre dispose de descripteurs SIFT pre-calcules pour la reconnaissance visuelle et d'une fiche complete (auteur, resume, date de publication, personnages) pour le module de questions-reponses.

## Scenario d'Interaction

Le deroulement complet d'une interaction suit quatre phases :

```mermaid
stateDiagram-v2
    [*] --> Accueil : Lancement
    Accueil --> Navigation : Livre choisi
    Navigation --> Confirmation : Bouton Y (arrivee)
    Confirmation --> Confirmation : Mauvais livre
    Confirmation --> QuestionsReponses : Bon livre confirme
    QuestionsReponses --> QuestionsReponses : Autre question
    QuestionsReponses --> [*] : Fin
```

1. **Accueil** -- Pepper salue l'utilisateur et identifie le livre recherche par dialogue vocal
2. **Navigation** -- L'operateur guide le robot jusqu'a l'etagere via le joystick
3. **Confirmation visuelle** -- La camera de Pepper analyse la couverture presentee par l'utilisateur
4. **Questions-Reponses** -- L'utilisateur pose des questions sur le livre confirme

## Sections de la Documentation

| Section | Description |
|---------|-------------|
| [Architecture Systeme](architecture.md) | Composants, noeuds ROS 2, topics, services et flux de donnees |
| [Dialogues et Scenarios](dialogues.md) | Detail des 4 phases, fichiers QiChat et diagrammes de sequence |
| [Vision par SIFT](vision.md) | Pipeline complet de reconnaissance visuelle et outils utilitaires |
| [Visual SLAM](vslam/theorie.md) | Theorie du V-SLAM, pipeline ORB, noeuds ROS et post-traitement des cartes |
| [Navigation](navigation/index.md) | Navigation autonome A*, simulateur cinematique et teleoperation |

## Stack Technique

| Composant | Technologie |
|-----------|-------------|
| Middleware robotique | ROS 2 (rclpy) |
| Robot | Pepper (SoftBank Robotics) |
| Driver Pepper | `pepper_driver_ext_msgs2` |
| Vision par ordinateur | OpenCV (SIFT, FLANN, Homographie) |
| Dialogue | QiChat (moteur natif Pepper) |
| Conversion image | cv_bridge |
| Base de donnees livres | JSON |
| Langage | Python 3 |
