#!/usr/bin/env python3
"""
 Gestion Complète du Dialogue Bibliothèque.
Gère l'accueil, la sélection du livre, la confirmation visuelle, et le Q&A.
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
    def __init__(self):
        super().__init__('pepper_biblio_master')

        # Variables d'état
        self.intro_topic_id = ""
        self.qa_topic_id = ""
        self.confirm_topic_id = ""
        self.current_book = ""
        self.waiting_for_vision = False

        # 1. Charger la base de données JSON
        pkg_path = get_package_share_directory('pepper_biblo')
        json_path = os.path.join(pkg_path, 'resource', 'books_dataset.json')

        try:
            with open(json_path, 'r', encoding='utf-8') as f:
                self.books_data = json.load(f)
            self.get_logger().info("[OK] Dataset JSON chargé.")
        except Exception as e:
            self.get_logger().error(f"Erreur JSON : {e}")
            self.books_data = {}

        # 2. Création des clients de services
        self.client_set_life = self.create_client(SetAutonomousLifeLevel, 'set_autonomous_life_level')
        self.client_load = self.create_client(LoadDialogTopic, 'load_dialog_topic')
        self.client_manage = self.create_client(ManageDialogTopic, 'manage_dialog_topic')
        self.client_data_stream = self.create_client(ManageDataStream, 'manage_data_stream')
        self.client_set_memory = self.create_client(SetMemoryString, 'set_memory_string')

        self.get_logger().info("Attente des services Pepper...")
        self.client_set_life.wait_for_service()
        self.client_load.wait_for_service()
        self.client_manage.wait_for_service()
        self.client_data_stream.wait_for_service()
        self.client_set_memory.wait_for_service()
        self.get_logger().info("Services connectés !")

        # 3. Demander au robot de publier ses variables sur des topics ROS
        self.start_data_stream('pepperbiblio_current_book', 'book_chosen_topic')
        self.start_data_stream('pepperbiblio_query', 'book_query_topic')

        # 4. Subscriptions
        self.sub_book = self.create_subscription(String, '/book_chosen_topic', self.on_book_chosen, 10)
        self.sub_query = self.create_subscription(String, '/book_query_topic', self.on_query_asked, 10)
        self.sub_switch = self.create_subscription(String, '/biblio_switch', self.on_switch_received, 10)
        self.sub_vision = self.create_subscription(String, '/pepperbiblio_vision_book', self.on_vision_result, 10)

    def stop_autonomous_life(self):
        req = SetAutonomousLifeLevel.Request()
        req.level = SetAutonomousLifeLevel.Request.NO_AUTONOMOUS_LIFE
        future = self.client_set_life.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        self.get_logger().info("Vie autonome désactivée.")

    def start_data_stream(self, memory_var, ros_topic_name):
        req = ManageDataStream.Request()
        req.command = ManageDataStream.Request.START
        req.key = memory_var
        req.topic_name = ros_topic_name
        req.type = ManageDataStream.Request.STRING
        future = self.client_data_stream.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        self.get_logger().info(f"Stream OK : {memory_var} -> /{ros_topic_name}")

    def load_topics(self):
        """Charge intro et QA. Active intro, garde QA en attente."""
        pkg_path = get_package_share_directory('pepper_biblo')
        intro_path = os.path.join(pkg_path, 'resource', 'library_welcome.top')
        qa_path = os.path.join(pkg_path, 'resource', 'library_qa.top')

        # Charger Accueil (Activé immédiatement)
        with open(intro_path, 'r') as f:
            req_intro = LoadDialogTopic.Request()
            req_intro.topic_content = f.read()
            req_intro.activate = True
            fut_intro = self.client_load.call_async(req_intro)
            rclpy.spin_until_future_complete(self, fut_intro)
            self.intro_topic_id = fut_intro.result().topic_name

        # Charger Q&A (Non activé)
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
        """Charge le topic de confirmation """
        pkg_path = get_package_share_directory('pepper_biblo')
        confirm_path = os.path.join(pkg_path, 'resource', 'library_confirm.top')

        with open(confirm_path, 'r') as f:
            req = LoadDialogTopic.Request()
            req.topic_content = f.read()
            req.activate = True
            fut = self.client_load.call_async(req)
            fut.add_done_callback(self.on_confirm_topic_loaded)

    def on_confirm_topic_loaded(self, future):
        """Appelé quand le topic confirm est chargé  déclenche la première phrase."""
        result = future.result()
        if result:
            self.confirm_topic_id = result.topic_name
            self.get_logger().info(f"[CONFIRM] Topic chargé: {self.confirm_topic_id}")

            req_start = SetMemoryString.Request()
            req_start.key = "pepperbiblio_confirm_start"
            req_start.value = "1"
            self.client_set_memory.call_async(req_start)
        else:
            self.get_logger().error("[CONFIRM] Echec du chargement — annulation.")
            self.waiting_for_vision = False

    def switch_to_qa_mode(self):

        """Désactive intro et confirm, active QA."""

        if self.intro_topic_id:
            req_intro_deact = ManageDialogTopic.Request()
            req_intro_deact.command = ManageDialogTopic.Request.DEACTIVATE_TOPIC
            req_intro_deact.topic_name = self.intro_topic_id
            self.client_manage.call_async(req_intro_deact)

        if self.confirm_topic_id:
            req_deact = ManageDialogTopic.Request()
            req_deact.command = ManageDialogTopic.Request.DEACTIVATE_TOPIC
            req_deact.topic_name = self.confirm_topic_id
            self.client_manage.call_async(req_deact)

        req_act = ManageDialogTopic.Request()
        req_act.command = ManageDialogTopic.Request.ACTIVATE_TOPIC
        req_act.topic_name = self.qa_topic_id
        self.client_manage.call_async(req_act)

        req_start = SetMemoryString.Request()
        req_start.key = "pepperbiblio_start"
        req_start.value = "1"
        self.client_set_memory.call_async(req_start)
        self.get_logger().info("[QA] Mode questions activé.")

    def on_book_chosen(self, msg):
        """Sauvegarde le livre choisi. Aucun switch ici."""
        self.current_book = msg.data
        self.get_logger().info(f"[BOOK CHOSEN] Livre enregistré : {self.current_book}")

    def on_switch_received(self, msg):
        """Appelé quand l'opérateur appuie sur Y."""
        if msg.data != "switch":
            return
        if not self.current_book:
            self.get_logger().warn("[SWITCH] Aucun livre sélectionné, signal ignoré.")
            return

        self.get_logger().info(f"[SWITCH] Signal reçu — confirmation pour : {self.current_book}")
        self.waiting_for_vision = True
        self.load_confirm_topic()

    def on_vision_result(self, msg):
        """Appelé quand la vision reconnaît un livre."""
        if not self.waiting_for_vision:
            return

        vision_book = msg.data
        self.get_logger().info(f"[VISION] Vu: {vision_book} | Attendu: {self.current_book}")

        if vision_book == self.current_book:
            self.get_logger().info("[VISION] Correspondance ! Passage en mode Q&A.")
            self.waiting_for_vision = False

            req_ok = SetMemoryString.Request()
            req_ok.key = "pepperbiblio_confirm_ok"
            req_ok.value = "1"
            self.client_set_memory.call_async(req_ok)

            self.confirm_timer = self.create_timer(3.0, self.delayed_qa_switch)
        else:
            self.get_logger().warn(f"[VISION] Mauvais livre : {vision_book}")
            req_err = SetMemoryString.Request()
            req_err.key = "pepperbiblio_confirm_error"
            req_err.value = "1"
            self.client_set_memory.call_async(req_err)
            # waiting_for_vision stays True  next vision result will be checked again

    def delayed_qa_switch(self):
        """Switch vers QA après que le robot a fini de parler."""
        self.confirm_timer.cancel()
        self.switch_to_qa_mode()

    def on_query_asked(self, msg):
        """Callback quand l'utilisateur demande auteur, résumé, etc."""
        query = msg.data
        self.get_logger().info(f"[QUESTION] Livre: {self.current_book}, Info: {query}")

        req_ans = SetMemoryString.Request()

        if self.current_book in self.books_data and query in self.books_data[self.current_book]:
            req_ans.key = "pepperbiblio_answer"
            req_ans.value = self.books_data[self.current_book][query]
        else:
            req_ans.key = "pepperbiblio_error"
            req_ans.value = "1"

        self.client_set_memory.call_async(req_ans)

    def cleanup(self):
        for topic_id in [self.intro_topic_id, self.qa_topic_id, self.confirm_topic_id]:
            if topic_id:
                req = ManageDialogTopic.Request()
                req.command = ManageDialogTopic.Request.UNLOAD_TOPIC
                req.topic_name = topic_id
                self.client_manage.call_async(req)
        self.get_logger().info("Mémoire nettoyée.")

def main(args=None):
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