#!/usr/bin/env python3
# Nœud RPI : mode Tracking
# Lit la position de la couleur (/tracking/centroid) et envoie un ordre de
# déplacement sur /command/move (String).
# L'image est divisée en 5 bandes verticales égales (x_norm va de -1 à +1) :
#
#   -1     -0.6     -0.2      0.2      0.6      +1
#    |  l   |   q    |   f    |   e    |   r   |
#
#   f = avancer, q / e = avancer en tournant à gauche / à droite,
#   l / r = tourner sur place à gauche / à droite, s = stop (cible perdue ou proche).
#
# Corrections par petites impulsions (à cause du retard caméra -> robot) :
#   cible sur le côté -> on tourne seulement pendant duree_impulsion,
#   puis on attend duree_attente (tout droit après q/e, arrêt après l/r)
#   pour que l'image se mette à jour, et on décide à nouveau avec la nouvelle position.
# Il n'agit que si le mode choisi dans l'IHM est 2 (/command/mode = 2).

import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, Int32, String

MODE_TRACKING = 2


class Suivi(Node):
    def __init__(self):
        super().__init__('rpi_suivi')

        self.mode = 0
        self.zone_morte = 0.2      # |x_norm| en dessous : cible centrée -> avancer (bande du milieu)
        self.zone_virage = 0.6     # |x_norm| au-dessus : cible au bord -> tourner sur place
        self.aire_stop = 4000      # aire (pixels) au-dessus : cible assez proche -> stop (à régler)
        self.dernier = None

        self.duree_impulsion = 0.15   # secondes de virage à chaque correction (à régler)
        self.duree_attente = 0.30     # secondes sans virage après chaque correction (à régler)
        self.ordre_impulsion = 'f'
        self.ordre_attente = 'f'
        self.fin_impulsion = 0.0      # instant où la correction se termine
        self.fin_attente = 0.0        # instant où on peut décider à nouveau

        self.sub_mode = self.create_subscription(
            Int32, '/command/mode', self.on_mode, 10)
        self.sub_centre = self.create_subscription(
            Float32MultiArray, '/tracking/centroid', self.on_centre, 10)
        self.sub_aire = self.create_subscription(
            Int32, '/tracking/aire_stop', self.on_aire_stop, 10)
        self.pub_move = self.create_publisher(String, '/command/move', 10)

        self.get_logger().info('Suivi démarré (agit seulement en mode 2)')

    def on_aire_stop(self, msg):
        # réglé depuis l'IHM (slider / bouton "Capturer la distance d'arrêt")
        if msg.data != self.aire_stop:
            self.aire_stop = msg.data
            self.get_logger().info("aire_stop = %d" % self.aire_stop)

    def on_mode(self, msg):
        self.mode = msg.data
        self.get_logger().info('Mode = %d' % self.mode)
        if self.mode != MODE_TRACKING:
            self.dernier = None
            self.fin_impulsion = 0.0      # on oublie la correction en cours
            self.fin_attente = 0.0

    def envoyer(self, ordre):
        msg = String()
        msg.data = ordre
        self.pub_move.publish(msg)
        if ordre != self.dernier:
            self.get_logger().info('ordre -> %s' % ordre)
            self.dernier = ordre

    def choisir_ordre(self, x_norm):
        # bande de l'image où se trouve la cible -> ordre
        if x_norm < -self.zone_virage:
            return 'l'                        # cible tout à gauche : tourner sur place à gauche
        elif x_norm < -self.zone_morte:
            return 'q'                        # cible un peu à gauche : avancer en tournant à gauche
        elif x_norm > self.zone_virage:
            return 'r'                        # cible tout à droite : tourner sur place à droite
        elif x_norm > self.zone_morte:
            return 'e'                        # cible un peu à droite : avancer en tournant à droite
        else:
            return 'f'                        # cible au centre : avancer

    def on_centre(self, msg):
        if self.mode != MODE_TRACKING:
            return
        trouve, cx, cy, x_norm, aire = msg.data
        maintenant = time.monotonic()

        # Sécurité d'abord : cible perdue ou trop proche -> stop et on oublie la correction en cours
        if trouve < 0.5 or aire > self.aire_stop:
            self.fin_impulsion = 0.0
            self.fin_attente = 0.0
            self.envoyer('s')
            return

        # 1. Correction en cours : on continue de tourner jusqu'à la fin de l'impulsion
        if maintenant < self.fin_impulsion:
            self.envoyer(self.ordre_impulsion)
            return

        # 2. Attente : on ne tourne plus, on laisse le temps à l'image de se mettre à jour
        if maintenant < self.fin_attente:
            self.envoyer(self.ordre_attente)
            return

        # 3. Nouvelle décision avec la position actuelle de la cible
        ordre = self.choisir_ordre(x_norm)
        if ordre != 'f':
            # on lance une petite correction
            self.ordre_impulsion = ordre
            if ordre in ('q', 'e'):
                self.ordre_attente = 'f'      # après un virage en avançant : tout droit
            else:
                self.ordre_attente = 's'      # après un virage sur place : arrêt
            self.fin_impulsion = maintenant + self.duree_impulsion
            self.fin_attente = self.fin_impulsion + self.duree_attente
        self.envoyer(ordre)


def main(args=None):
    rclpy.init(args=args)
    noeud = Suivi()
    try:
        rclpy.spin(noeud)
    except KeyboardInterrupt:
        pass
    finally:
        noeud.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
