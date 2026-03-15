#!/usr/bin/env python3
"""
Fichier : pepper_biblio_master.py
Paquet  : pepper_biblo (dossier pepper_biblo/)

Description :
    Nœud ROS 2 principal (« master ») du projet Pepper Biblio. Ce nœud
    orchestre l'ensemble du scénario d'interaction entre le robot Pepper et
    l'utilisateur dans un contexte de bibliothèque. Il gère la machine à
    états complète du dialogue, depuis l'accueil initial jusqu'aux questions-
    réponses sur un livre, en passant par la confirmation visuelle.

    Le scénario se déroule en quatre phases :
        Phase 1 — Accueil : le robot salue l'utilisateur et lui demande quel
            livre il recherche. Le dialogue QiChat (library_welcome.top) gère
            la reconnaissance vocale et enregistre le nom du livre choisi dans
            la mémoire de Pepper.
        Phase 2 — Navigation : l'opérateur guide le robot via le joystick
            (nœud teleop) jusqu'à l'emplacement du livre. Quand le robot est
            arrivé, l'opérateur appuie sur le bouton Y du joystick.
        Phase 3 — Confirmation visuelle : le robot demande à l'utilisateur de
            montrer le livre. Le nœud de vision (pepper_vision.py)
            analyse l'image et confirme (ou non) qu'il s'agit du bon livre si 
            il le reconnait pas le livre le robot demande à l'utilisateur de 
            presenter le bon livre car le livre current n'est pas le bon livre.
        Phase 4 — Questions-réponses : le dialogue QiChat (library_qa.top)
            permet à l'utilisateur de poser des questions sur le livre (auteur,
            résumé, date de publication, personnages). Ce nœud master cherche
            les réponses dans le fichier JSON et les injecte dans la mémoire
            de Pepper pour que le robot les énonce.

Services ROS 2 utilisés (clients) :
    - set_autonomous_life_level : désactivation de la vie autonome de Pepper.
    - load_dialog_topic : chargement des fichiers de dialogue QiChat (.top).
    - manage_dialog_topic : activation / désactivation / déchargement des
      topics de dialogue.
    - manage_data_stream : pont entre les variables mémoire de Pepper et les
      topics ROS 2 (permet de recevoir les choix de l'utilisateur sous forme
      de messages ROS 2).
    - set_memory_string : écriture dans la mémoire de Pepper (pour injecter
      les réponses Q&A ou déclencher des événements dans le dialogue QiChat).

Topics ROS 2 :
    Souscriptions :
        - /book_chosen_topic (std_msgs/String) : nom du livre choisi par
          l'utilisateur via le dialogue d'accueil.
        - /book_query_topic (std_msgs/String) : type de question posée par
          l'utilisateur (auteur, résumé, date, personnages).
        - /biblio_switch (std_msgs/String) : signal "switch" envoyé par le
          joystick quand le robot est arrivé à l'emplacement du livre.
        - /pepperbiblio_vision_book (std_msgs/String) : résultat de la
          reconnaissance visuelle (nom du livre détecté par la caméra).

Ressources :
    - resource/books_dataset.json : base de données contenant les informations
      sur chaque livre (titre, auteur, résumé, date, personnages).
    - resource/library_welcome.top : dialogue QiChat de la phase d'accueil.
    - resource/library_qa.top : dialogue QiChat de la phase Q&A.
    - resource/library_confirm.top : dialogue QiChat de la phase de confirmation.
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import os
import json

from ament_index_python.packages import get_package_share_directory

from pepper_driver_ext_msgs2.srv import (
    LoadDialogTopic,
    ManageDialogTopic,
    SetAutonomousLifeLevel,
    ManageDataStream,
    SetMemoryString
)

class PepperBiblioMaster(Node):
    """Nœud master ROS 2 orchestrant le dialogue et la logique du scénario bibliothèque."""

    def __init__(self):
        """Initialise le nœud master et configure l'ensemble du système.

        Le constructeur effectue les opérations suivantes :
            1. Initialisation des variables d'état (identifiants des topics
               de dialogue, livre courant, attente de la vision).
            2. Chargement de la base de données JSON contenant les
               informations sur les livres.
            3. Création des clients de services pour communiquer avec le
               driver Pepper (dialogue, mémoire, vie autonome, data streams).
            4. Attente de la disponibilité de chaque service.
            5. Configuration des data streams pour recevoir les variables
               mémoire de Pepper sous forme de topics ROS 2.
            6. Création des souscriptions aux topics nécessaires.
        """
        super().__init__('pepper_biblio_master')

        # --- Variables d'état du scénario ---
        # Identifiants des topics de dialogue QiChat chargés sur Pepper
        self.intro_topic_id = ""
        self.qa_topic_id = ""
        self.confirm_topic_id = ""
        # Nom du livre actuellement sélectionné par l'utilisateur
        self.current_book = ""
        # Indicateur d'attente du résultat de la vision pour la confirmation
        self.waiting_for_vision = False

        # --- Chargement de la base de données des livres ---
        # Le fichier JSON contient, pour chaque livre, les réponses aux
        # questions possibles (auteur, résumé, date de publication, personnages)
        pkg_path = get_package_share_directory('pepper_biblo')
        json_path = os.path.join(pkg_path, 'resource', 'books_dataset.json')

        try:
            with open(json_path, 'r', encoding='utf-8') as f:
                self.books_data = json.load(f)
            self.get_logger().info("[OK] Dataset JSON chargé.")
        except Exception as e:
            self.get_logger().error(f"Erreur JSON : {e}")
            self.books_data = {}

        # --- Création des clients de services ROS 2 ---
        # Chaque client correspond à un service exposé par le driver Pepper
        self.client_set_life = self.create_client(SetAutonomousLifeLevel, 'set_autonomous_life_level')
        self.client_load = self.create_client(LoadDialogTopic, 'load_dialog_topic')
        self.client_manage = self.create_client(ManageDialogTopic, 'manage_dialog_topic')
        self.client_data_stream = self.create_client(ManageDataStream, 'manage_data_stream')
        self.client_set_memory = self.create_client(SetMemoryString, 'set_memory_string')

        # Attente bloquante de la disponibilité de chaque service avant de
        # poursuivre l'initialisation
        self.get_logger().info("Attente des services Pepper...")
        self.client_set_life.wait_for_service()
        self.client_load.wait_for_service()
        self.client_manage.wait_for_service()
        self.client_data_stream.wait_for_service()
        self.client_set_memory.wait_for_service()
        self.get_logger().info("Services connectés !")

        # --- Configuration des data streams ---
        # Les data streams créent un pont entre les variables mémoire de Pepper
        # et des topics ROS 2. Lorsque le dialogue QiChat modifie une variable
        # mémoire (ex: $pepperbiblio_current_book), la valeur est automatiquement
        # publiée sur le topic ROS 2 correspondant.
        self.start_data_stream('pepperbiblio_current_book', 'book_chosen_topic')
        self.start_data_stream('pepperbiblio_query', 'book_query_topic')

        # --- Souscriptions aux topics ROS 2 ---
        self.sub_book = self.create_subscription(String, '/book_chosen_topic', self.on_book_chosen, 10)
        self.sub_query = self.create_subscription(String, '/book_query_topic', self.on_query_asked, 10)
        self.sub_switch = self.create_subscription(String, '/biblio_switch', self.on_switch_received, 10)
        self.sub_vision = self.create_subscription(String, '/pepperbiblio_vision_book', self.on_vision_result, 10)

    def stop_autonomous_life(self):
        """Désactive la vie autonome du robot Pepper. """
        req = SetAutonomousLifeLevel.Request()
        req.level = SetAutonomousLifeLevel.Request.NO_AUTONOMOUS_LIFE
        future = self.client_set_life.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        self.get_logger().info("Vie autonome désactivée.")

    def start_data_stream(self, memory_var, ros_topic_name):
        """Configure un data stream entre une variable mémoire de Pepper et un topic ROS 2.

        Un data stream surveille une variable dans la mémoire interne de Pepper
        (ALMemory) et publie automatiquement sa valeur sur un topic ROS 2
        chaque fois qu'elle change. Cela permet de recevoir côté ROS 2 les
        informations envoyées par l'utilisateur via le dialogue QiChat.

        Paramètres :
            memory_var (str)      : Nom de la variable dans la mémoire de Pepper
                                    (ex: 'pepperbiblio_current_book').
            ros_topic_name (str)  : Nom du topic ROS 2 sur lequel publier la
                                    valeur (ex: 'book_chosen_topic').
        """
        req = ManageDataStream.Request()
        req.command = ManageDataStream.Request.START
        req.key = memory_var
        req.topic_name = ros_topic_name
        req.type = ManageDataStream.Request.STRING
        future = self.client_data_stream.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        self.get_logger().info(f"Stream OK : {memory_var} -> /{ros_topic_name}")

    def load_topics(self):
        """Charge les topics de dialogue QiChat sur Pepper.

        Cette méthode charge deux fichiers de dialogue :
            - library_welcome.top (accueil) : activé immédiatement pour que
              le robot puisse interagir dès le départ.
            - library_qa.top (questions-réponses) : chargé mais non activé,
              il sera activé plus tard lors du passage en mode Q&A.
        """
        pkg_path = get_package_share_directory('pepper_biblo')
        intro_path = os.path.join(pkg_path, 'resource', 'library_welcome.top')
        qa_path = os.path.join(pkg_path, 'resource', 'library_qa.top')

        # Chargement et activation immédiate du dialogue d'accueil
        with open(intro_path, 'r') as f:
            req_intro = LoadDialogTopic.Request()
            req_intro.topic_content = f.read()
            req_intro.activate = True
            fut_intro = self.client_load.call_async(req_intro)
            rclpy.spin_until_future_complete(self, fut_intro)
            self.intro_topic_id = fut_intro.result().topic_name

        # Chargement du dialogue Q&A sans activation (mis en attente)
        with open(qa_path, 'r') as f:
            req_qa = LoadDialogTopic.Request()
            req_qa.topic_content = f.read()
            req_qa.activate = False
            fut_qa = self.client_load.call_async(req_qa)
            rclpy.spin_until_future_complete(self, fut_qa)
            self.qa_topic_id = fut_qa.result().topic_name

        self.get_logger().info(f"Accueil chargé: {self.intro_topic_id}")
        self.get_logger().info(f"Q&A chargé: {self.qa_topic_id}")

    def load_confirm_topic(self):
        """Charge et active le topic de dialogue de confirmation visuelle.

        Ce dialogue est chargé dynamiquement au moment où le robot arrive à
        l'emplacement du livre (après réception du signal "switch"). Il demande
        à l'utilisateur de montrer la couverture du livre pour que la caméra
        puisse la vérifier.
        """
        pkg_path = get_package_share_directory('pepper_biblo')
        confirm_path = os.path.join(pkg_path, 'resource', 'library_confirm.top')

        with open(confirm_path, 'r') as f:
            req = LoadDialogTopic.Request()
            req.topic_content = f.read()
            req.activate = True
            fut = self.client_load.call_async(req)
            fut.add_done_callback(self.on_confirm_topic_loaded)

    def on_confirm_topic_loaded(self, future):
        """Callback appelé lorsque le topic de confirmation est chargé avec succès.

        Si le chargement a réussi, cette méthode déclenche la première phrase
        du dialogue de confirmation en écrivant dans la variable mémoire
        'pepperbiblio_confirm_start'. Le dialogue QiChat réagit à cet événement
        et demande à l'utilisateur de montrer la couverture.
        
        Paramètres :
            future (Future) : Résultat de l'appel asynchrone au service
                              load_dialog_topic.
        """
        result = future.result()
        if result:
            self.confirm_topic_id = result.topic_name
            self.get_logger().info(f"[CONFIRM] Topic chargé: {self.confirm_topic_id}")

            # Déclenchement du dialogue de confirmation via la mémoire de Pepper
            req_start = SetMemoryString.Request()
            req_start.key = "pepperbiblio_confirm_start"
            req_start.value = "1"
            self.client_set_memory.call_async(req_start)
        else:
            self.get_logger().error("[CONFIRM] Echec du chargement — annulation.")
            self.waiting_for_vision = False

    def switch_to_qa_mode(self):
        """Effectue la transition vers le mode questions-réponses.

        Cette méthode réalise trois opérations :
            1. Désactivation du topic d'accueil (s'il est encore actif).
            2. Désactivation du topic de confirmation visuelle.
            3. Activation du topic Q&A et déclenchement de la première question
               via l'écriture de la variable 'pepperbiblio_start' en mémoire.
        """

        # Désactivation du dialogue d'accueil
        if self.intro_topic_id:
            req_intro_deact = ManageDialogTopic.Request()
            req_intro_deact.command = ManageDialogTopic.Request.DEACTIVATE_TOPIC
            req_intro_deact.topic_name = self.intro_topic_id
            self.client_manage.call_async(req_intro_deact)

        # Désactivation du dialogue de confirmation
        if self.confirm_topic_id:
            req_deact = ManageDialogTopic.Request()
            req_deact.command = ManageDialogTopic.Request.DEACTIVATE_TOPIC
            req_deact.topic_name = self.confirm_topic_id
            self.client_manage.call_async(req_deact)

        # Activation du dialogue Q&A
        req_act = ManageDialogTopic.Request()
        req_act.command = ManageDialogTopic.Request.ACTIVATE_TOPIC
        req_act.topic_name = self.qa_topic_id
        self.client_manage.call_async(req_act)

        # Déclenchement de la première question du dialogue Q&A en écrivant
        # dans la variable mémoire surveillée par le fichier .top
        req_start = SetMemoryString.Request()
        req_start.key = "pepperbiblio_start"
        req_start.value = "1"
        self.client_set_memory.call_async(req_start)
        self.get_logger().info("[QA] Mode questions activé.")

    def on_book_chosen(self, msg):
        """Callback appelé lorsque l'utilisateur choisit un livre via le dialogue.

        Le nom du livre est enregistré dans la variable d'état self.current_book.
        Aucune transition de phase n'est déclenchée ici : le passage à la phase
        suivante se fait uniquement via le signal "switch" du joystick.

        Paramètres :
            msg (String) : Message contenant le nom du livre choisi.
        """
        self.current_book = msg.data
        self.get_logger().info(f"[BOOK CHOSEN] Livre enregistré : {self.current_book}")

    def on_switch_received(self, msg):
        """Callback appelé lorsque l'opérateur appuie sur le bouton Y du joystick.

        Ce signal indique que le robot est arrivé à l'emplacement du livre.
        Si un livre a été préalablement sélectionné, cette méthode déclenche
        la phase de confirmation visuelle en chargeant le dialogue correspondant
        et en activant l'attente du résultat de la vision.

        Paramètres :
            msg (String) : Message reçu sur le topic /biblio_switch.
        """
        if msg.data != "switch":
            return
        if not self.current_book:
            self.get_logger().warn("[SWITCH] Aucun livre sélectionné, signal ignoré.")
            return

        self.get_logger().info(f"[SWITCH] Signal reçu — confirmation pour : {self.current_book}")
        self.waiting_for_vision = True
        self.load_confirm_topic()

    def on_vision_result(self, msg):
        """Callback appelé lorsque le nœud de vision reconnaît un livre.

        Cette méthode compare le livre détecté par la caméra avec le livre
        attendu (celui choisi par l'utilisateur). Deux cas possibles :
            - Correspondance : la confirmation est validée, le robot annonce
              le succès via la mémoire et un timer de 3 secondes est lancé
              avant de passer en mode Q&A (pour laisser le temps au robot
              de finir sa phrase).
            - Non-correspondance : le robot signale l'erreur et reste en
              attente d'une nouvelle présentation de la couverture.

        Paramètres :
            msg (String) : Message contenant le nom du livre reconnu par
                           la vision.
        """
        if not self.waiting_for_vision:
            return

        vision_book = msg.data
        self.get_logger().info(f"[VISION] Vu: {vision_book} | Attendu: {self.current_book}")

        if vision_book == self.current_book:
            self.get_logger().info("[VISION] Correspondance ! Passage en mode Q&A.")
            self.waiting_for_vision = False

            # Écriture dans la mémoire pour déclencher la phrase de
            # confirmation positive dans le dialogue QiChat
            req_ok = SetMemoryString.Request()
            req_ok.key = "pepperbiblio_confirm_ok"
            req_ok.value = "1"
            self.client_set_memory.call_async(req_ok)

            # Timer de 3 secondes pour laisser le robot finir sa phrase
            # de confirmation avant de basculer vers le mode Q&A
            self.confirm_timer = self.create_timer(3.0, self.delayed_qa_switch)
        else:
            self.get_logger().warn(f"[VISION] Mauvais livre : {vision_book}")
            # Écriture dans la mémoire pour déclencher la phrase d'erreur
            # dans le dialogue QiChat
            req_err = SetMemoryString.Request()
            req_err.key = "pepperbiblio_confirm_error"
            req_err.value = "1"
            self.client_set_memory.call_async(req_err)
            # L'attente de la vision reste active : le prochain résultat
            # de la caméra sera de nouveau vérifié

    def delayed_qa_switch(self):
        """Callback du timer : effectue la transition vers le mode Q&A.

        Ce callback est déclenché 3 secondes après la confirmation visuelle
        réussie, afin de laisser au robot le temps de prononcer sa phrase
        de confirmation avant d'activer le dialogue de questions-réponses.
        """
        self.confirm_timer.cancel()
        self.switch_to_qa_mode()

    def on_query_asked(self, msg):
        """Callback appelé lorsque l'utilisateur pose une question sur le livre.

        Cette méthode recherche la réponse dans la base de données JSON à
        partir du livre courant et du type de question (auteur, résumé, date
        de publication, personnages). Si la réponse est trouvée, elle est
        injectée dans la mémoire de Pepper via la variable 'pepperbiblio_answer',
        ce qui déclenche la lecture de la réponse par le dialogue QiChat. Si
        l'information n'est pas disponible, la variable 'pepperbiblio_error'
        est activée pour que le robot annonce qu'il ne possède pas cette donnée.

        Paramètres :
            msg (String) : Message contenant le type de question posée
                           (ex: 'auteur', 'resume', 'date_de_publication').
        """
        query = msg.data
        self.get_logger().info(f"[QUESTION] Livre: {self.current_book}, Info: {query}")

        req_ans = SetMemoryString.Request()

        # Recherche de la réponse dans le JSON : vérification que le livre
        # ET le type de question existent dans la base de données
        if self.current_book in self.books_data and query in self.books_data[self.current_book]:
            req_ans.key = "pepperbiblio_answer"
            req_ans.value = self.books_data[self.current_book][query]
        else:
            req_ans.key = "pepperbiblio_error"
            req_ans.value = "1"

        self.client_set_memory.call_async(req_ans)

    def cleanup(self):
        """Nettoie les ressources en déchargeant tous les topics de dialogue.

        Cette méthode est appelée à l'arrêt du nœud (Ctrl+C). Elle décharge
        proprement chaque topic QiChat chargé sur Pepper (accueil, Q&A,
        confirmation) afin de libérer la mémoire du robot.
        """
        for topic_id in [self.intro_topic_id, self.qa_topic_id, self.confirm_topic_id]:
            if topic_id:
                req = ManageDialogTopic.Request()
                req.command = ManageDialogTopic.Request.UNLOAD_TOPIC
                req.topic_name = topic_id
                self.client_manage.call_async(req)
        self.get_logger().info("Mémoire nettoyée.")

def main(args=None):
    """Point d'entrée principal du nœud master.

    Cette fonction initialise le système complet dans l'ordre suivant :
        1. Initialisation du contexte ROS 2.
        2. Création du nœud PepperBiblioMaster.
        3. Désactivation de la vie autonome de Pepper.
        4. Chargement des dialogues QiChat.
        5. Lancement de la boucle d'événements ROS 2.
    À l'arrêt, les topics de dialogue sont déchargés et les ressources
    ROS 2 sont libérées proprement.

    Paramètres :
        args : Arguments ROS 2 (optionnels, transmis à rclpy.init).
    """
    rclpy.init(args=args)
    node = PepperBiblioMaster()

    try:
        node.stop_autonomous_life()
        node.load_topics()

        print("\n" + "="*50, flush=True)
        print("   🤖 PEPPER BIBLIO EST PRÊT ET ÉCOUTE !", flush=True)
        print("   Dites 'Bonjour' au vrai robot.", flush=True)
        print("   Appuyez sur CTRL+C pour arrêter.", flush=True)
        print("="*50 + "\n", flush=True)

        rclpy.spin(node)

    except KeyboardInterrupt:
        pass
    finally:
        node.cleanup()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()