#! /usr/bin/env python
# -*- encoding: UTF-8 -*-
"""
Fichier : speach_testing_in_Choregraphe.py

Description :
    Script utilitaire de test du dialogue QiChat directement sur le robot
    Pepper (simulateur Choregraphe) via le SDK NAOqi (qi). Ce script
    permet de tester les fichiers de dialogue .top en mode texte sans micro :
    l'utilisateur tape ses phrases dans le terminal, et le robot répond
    vocalement (via ALTextToSpeech) tout en affichant les réponses dans le
    terminal.

    Ce script utilise l'API NAOqi native (Python 2 / qi) et non pas ROS 2.
    Il se connecte directement au robot (au simulateur) via une session
    TCP. Il est donc indépendant de l'architecture ROS 2 du projet et sert
    uniquement pour le développement et le débogage des dialogues.

    Fonctionnement :
        1. Connexion au robot Pepper via une session qi (TCP).
        2. Configuration de la langue du dialogue et de la synthèse vocale
           en français.
        3. Chargement et activation du fichier de dialogue .top spécifié.
        4. Souscription aux réponses du dialogue via ALMemory
           (événement 'Dialog/LastAnswer') pour les afficher dans le terminal.
        5. Boucle interactive : l'utilisateur saisit du texte, celui-ci est
           injecté dans le moteur de dialogue via ALDialog.forceInput(), et
           la réponse du robot est affichée et prononcée.

Entrées :
    - Fichier de dialogue .top (par défaut : library_welcome.top).
    - Saisie clavier de l'utilisateur dans le terminal.

Sorties :
    - Réponses du robot affichées dans le terminal.
    - Synthèse vocale sur le robot.

Configuration :
    - IP_PEPPER   : adresse IP du robot ou du simulateur Choregraphe.
    - PORT_PEPPER : port NAOqi (par défaut 9559).
    - TOPIC_FILE  : chemin vers le fichier .top à charger.

Utilisation :
    python speach_testing_in_Choregraphe.py
    (Taper 'quit' ou Ctrl+C pour arrêter.)
"""

import qi
import time
import sys
import os

# Adresse IP et port du robot Pepper ou du simulateur Choregraphe
IP_PEPPER = "10.79.194.202"
PORT_PEPPER = 9559
# Chemin vers le fichier de dialogue QiChat à tester, résolu relativement
# à l'emplacement de ce script
TOPIC_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "library_welcome.top")


def load_topic_file(path):
    """Lit et retourne le contenu textuel d'un fichier de dialogue QiChat (.top).

    Paramètres :
        path (str) : Chemin absolu vers le fichier .top.

    Retour :
        str : Contenu du fichier de dialogue.
    """
    with open(path, "r") as f:
        return f.read()


class DialogPrinter(object):
    """Observateur des réponses du dialogue QiChat via ALMemory.

    Cette classe s'abonne à l'événement mémoire 'Dialog/LastAnswer' de Pepper.
    Chaque fois que le moteur de dialogue génère une réponse, celle-ci est
    automatiquement affichée dans le terminal grâce au callback on_answer().
    """

    def __init__(self, session):
        """Initialise l'observateur en s'abonnant à l'événement mémoire.

        Paramètres :
            session (qi.Session) : Session NAOqi connectée au robot.
        """
        memory = session.service("ALMemory")
        self.subscriber = memory.subscriber("Dialog/LastAnswer")
        self.subscriber.signal.connect(self.on_answer)

    def on_answer(self, value):
        """Callback appelé à chaque nouvelle réponse du moteur de dialogue.

        Paramètres :
            value (str) : Texte de la réponse générée par le dialogue QiChat.
        """
        if value:
            print("\nPepper :", value)


def main():
    """Point d'entrée principal du script de test de dialogue.

    Cette fonction orchestre l'ensemble du test :
        1. Connexion au robot via une session qi.
        2. Configuration du dialogue et de la synthèse vocale en français.
        3. Chargement et activation du fichier de dialogue .top.
        4. Mise en place de l'observateur de réponses (DialogPrinter).
        5. Boucle interactive de saisie utilisateur / réponse robot.
        6. Nettoyage des ressources à l'arrêt.
    """
    session = qi.Session()

    # Connexion TCP au robot Pepper ou au simulateur Choregraphe
    try:
        session.connect("tcp://{}:{}".format(IP_PEPPER, PORT_PEPPER))
        print("[OK] Connecte a Pepper : {}:{}".format(IP_PEPPER, PORT_PEPPER))
    except RuntimeError as e:
        print("[ERREUR] Impossible de se connecter : {}".format(e))
        sys.exit(1)

    # Récupération des services NAOqi nécessaires
    ALDialog = session.service("ALDialog")
    tts = session.service("ALTextToSpeech")

    # Configuration de la langue en français pour le dialogue et la voix
    ALDialog.setLanguage("French")
    tts.setLanguage("French")

    # Chargement du fichier de dialogue .top dans le moteur ALDialog
    print("[INFO] Lecture du topic :", TOPIC_FILE)
    topic_content = load_topic_file(TOPIC_FILE)

    # Activation du topic et souscription au moteur de dialogue
    topic_name = ALDialog.loadTopicContent(topic_content)
    ALDialog.activateTopic(topic_name)
    ALDialog.subscribe("test_dialogue")

    # Mise en place de l'observateur pour afficher les réponses dans le terminal
    printer = DialogPrinter(session)

    print("[OK] Topic actif.")
    print("=" * 50)
    print("Tapez votre message -> Pepper repond et parle.")
    print("Tapez 'quit' pour arreter.")
    print("=" * 50)

    # Boucle interactive : l'utilisateur saisit du texte, celui-ci est
    # injecté dans le moteur de dialogue via forceInput()
    try:
        while True:
            user_input = input("\nVous : ").strip()

            if user_input.lower() == "quit":
                break

            if not user_input:
                continue

            print("[ENVOI] -> '{}'".format(user_input))

            # Injection du texte dans le moteur de dialogue comme si
            # l'utilisateur l'avait prononcé au micro
            ALDialog.forceInput(user_input)

            # Pause d'1 seconde pour laisser le temps au robot de traiter
            # la commande et de générer la réponse
            time.sleep(1)

    except KeyboardInterrupt:
        print("\n[INFO] Interruption clavier.")

    finally:
        # Nettoyage : désabonnement, désactivation et déchargement du topic
        ALDialog.unsubscribe("test_dialogue")
        ALDialog.deactivateTopic(topic_name)
        ALDialog.unloadTopic(topic_name)

        print("[OK] Dialogue arrete.")


if __name__ == "__main__":
    main()