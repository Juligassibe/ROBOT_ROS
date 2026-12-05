#! /usr/bin/python3

import rclpy
from rclpy.node import Node

from std_msgs.msg import String, Int32
from std_msgs.msg import Float32
from std_msgs.msg import UInt8
from std_msgs.msg import UInt8MultiArray
from std_msgs.msg import Float32MultiArray
from std_msgs.msg import Int32MultiArray

import sys
from PyQt5 import QtCore
from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import QApplication, QMainWindow, QWidget, QLabel, QLineEdit,  QPushButton, QVBoxLayout, QGridLayout, QRadioButton, QSlider, QGroupBox, QHBoxLayout, QSpinBox
from sensor_msgs.msg import Image, CompressedImage
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from PyQt5.QtGui import QPixmap, QImage, QColor, QPainter, QPen
import math

########################################################################
class MainWindow(QMainWindow):
	
    def __init__(self, parent=None):
        super(MainWindow, self).__init__(parent)

        # Elements de l'IHM
        # (pas de taille minimale fixe : la fenêtre s'adapte à son contenu)
        self.setWindowTitle("IHM Robot")
         
        # Commande au clavier : touches de déplacement actuellement enfoncées (la dernière = la plus récente)
        self.touches = []
        # Touche -> direction. Marche en QWERTY (W A S D) et en AZERTY (Z Q S D).
        self.directions_touches = {QtCore.Qt.Key_W: 'avant',  QtCore.Qt.Key_Z: 'avant',    # W ou Z : avancer
                                   QtCore.Qt.Key_S: 'arriere',                             # S : reculer
                                   QtCore.Qt.Key_A: 'gauche', QtCore.Qt.Key_Q: 'gauche',   # A ou Q : gauche
                                   QtCore.Qt.Key_D: 'droite'}                              # D : droite
        # Une seule direction -> ordre d'une lettre
        self.ordres_simples = {'avant': 'f', 'arriere': 'b', 'gauche': 'l', 'droite': 'r'}
        # Deux directions en même temps = virage en avançant ou en reculant (le robot tourne sur un rayon)
        # (une seule lettre par ordre : plus simple à lire en C sur la STM32)
        self.ordres_diagonaux = {('avant', 'gauche'): 'q',     # avancer + gauche
                                 ('avant', 'droite'): 'e',     # avancer + droite
                                 ('arriere', 'gauche'): 'z',   # reculer + gauche
                                 ('arriere', 'droite'): 'x'}   # reculer + droite

        self.btn = QPushButton(self)
        self.btn.setText('AVANCER')
        self.btn.pressed.connect(self.onPushSend)    # bouton maintenu : avancer
        self.btn.released.connect(self.onPushStop)   # bouton relâché : stop  # Action associée à l'appui sur le bouton ( signal )
        
        self.btn2 = QPushButton(self)
        self.btn2.setText('RECULER')
        self.btn2.pressed.connect(self.onPushReculer)  # bouton maintenu : reculer
        self.btn2.released.connect(self.onPushStop)    # bouton relâché : stop # Action associée à l'appui sur le bouton ( signal )

        self.btn3 = QPushButton(self)
        self.btn3.setText('GAUCHE')
        self.btn3.pressed.connect(self.onPushGauche)  # bouton maintenu : gauche
        self.btn3.released.connect(self.onPushStop)   # bouton relâché : stop  # Action associée à l'appui sur le bouton ( signal )
        
        self.btn4 = QPushButton(self)
        self.btn4.setText('DROITE')
        self.btn4.pressed.connect(self.onPushDroite)  # bouton maintenu : droite
        self.btn4.released.connect(self.onPushStop)   # bouton relâché : stop # Action associée à l'appui sur le bouton ( signal )

        self.btn5 = QPushButton(self)
        self.btn5.setText('STOP')
        self.btn5.clicked.connect(self.onPushStopSecurite) # Action associée à l'appui sur le bouton ( signal )
        self.btn5.setStyleSheet("background-color: red; color:white; font-weight: bold;") # Action associée à l'appui sur le bouton ( signal )

        # Boutons des coins = virages (le robot avance ou recule en tournant sur un rayon)
        self.btn_av_g = QPushButton('↖')
        self.btn_av_g.setToolTip('Avancer en tournant à gauche (W/Z + A/Q)')
        self.btn_av_g.pressed.connect(lambda: self.publierOrdre('q'))   # bouton maintenu : avant-gauche
        self.btn_av_g.released.connect(self.onPushStop)                  # bouton relâché : stop

        self.btn_av_d = QPushButton('↗')
        self.btn_av_d.setToolTip('Avancer en tournant à droite (W/Z + D)')
        self.btn_av_d.pressed.connect(lambda: self.publierOrdre('e'))   # bouton maintenu : avant-droite
        self.btn_av_d.released.connect(self.onPushStop)

        self.btn_ar_g = QPushButton('↙')
        self.btn_ar_g.setToolTip('Reculer en tournant à gauche (S + A/Q)')
        self.btn_ar_g.pressed.connect(lambda: self.publierOrdre('z'))   # bouton maintenu : arrière-gauche
        self.btn_ar_g.released.connect(self.onPushStop)

        self.btn_ar_d = QPushButton('↘')
        self.btn_ar_d.setToolTip('Reculer en tournant à droite (S + D)')
        self.btn_ar_d.pressed.connect(lambda: self.publierOrdre('x'))   # bouton maintenu : arrière-droite
        self.btn_ar_d.released.connect(self.onPushStop)

        # Les boutons ne prennent pas le focus : sinon la barre d'espace appuierait sur le dernier bouton cliqué
        for b in (self.btn, self.btn2, self.btn3, self.btn4, self.btn5,
                  self.btn_av_g, self.btn_av_d, self.btn_ar_g, self.btn_ar_d):
            b.setFocusPolicy(QtCore.Qt.NoFocus)

		
        # Disposition des Elements

        self.radio_manuel = QRadioButton('MODE MANUEL')
        self.radio_aleatoire = QRadioButton('MODE ALÉATOIRE')
        self.radio_tracking = QRadioButton('MODE TRACKING')
        
        self.radio_manuel.setChecked(True)
        self.radio_manuel.clicked.connect(self.onModeManuel)
        self.radio_aleatoire.clicked.connect(self.onModeAleatoire)
        self.radio_tracking.clicked.connect(self.onModeTracking)

        self.slider_vitesse = QSlider(QtCore.Qt.Horizontal)
        self.slider_vitesse.setMinimum(0)
        self.slider_vitesse.setMaximum(250)     # consigne de vitesse des roues : 0 à 250 tr/min
        self.slider_vitesse.setValue(50)
        self.label_vitesse = QLabel('Vitesse : 50 tr/min')
        self.slider_vitesse.valueChanged.connect(self.onVitesseChange)

        self.label_rpm_left = QLabel('Roue gauche\n-- tr/min')
        self.label_rpm_right = QLabel('Roue droite\n-- tr/min')
        self.rpm_gauche = None          # dernières vitesses des roues (tr/min)
        self.rpm_droite = None
        self.perimetre_roue = 0.32      # périmètre de la roue en mètres (mesuré : 32 cm)
        self.label_vitesse_lin = QLabel('ROBOT\n-- m/s\n-- km/h')
        # Obstacles : 2 capteurs avant (dans les coins, en diagonale) + 1 capteur arrière
        self.label_obst_avant_g = QLabel('Obstacle\navant gauche\n--')
        self.label_obst_avant_d = QLabel('Obstacle\navant droit\n--')
        self.label_obst_back = QLabel('Obstacle arrière\n--')

        # Seuils de freinage des 3 capteurs (valeur brute de l'ADC 12 bits : 0 à 4095)
        # Envoyés ensemble sur /command/obstacle_threshold quand on clique sur le bouton
        self.spin_seuil_arriere = QSpinBox()
        self.spin_seuil_avant_g = QSpinBox()
        self.spin_seuil_avant_d = QSpinBox()
        for spin in (self.spin_seuil_avant_g, self.spin_seuil_arriere, self.spin_seuil_avant_d):
            spin.setRange(0, 4095)
            spin.setAlignment(QtCore.Qt.AlignCenter)
        # valeurs de départ (réglées avec le robot)
        self.spin_seuil_avant_g.setValue(1500)
        self.spin_seuil_arriere.setValue(200)
        self.spin_seuil_avant_d.setValue(1500)
        self.btn_seuils = QPushButton('Envoyer les seuils')
        self.btn_seuils.clicked.connect(self.onBtnSeuils)

        self.label_camera = QLabel('Caméra : en attente ...', self)
        self.label_camera.setMinimumSize(320, 240)
        self.label_camera.setStyleSheet("background-color: black; color: white;")
        self.label_camera.setAlignment(QtCore.Qt.AlignCenter)
        self.label_camera.setScaledContents(True)

        self.label_camera_traitee = QLabel('Image traitée : en attente ...', self)
        self.label_camera_traitee.setMinimumSize(320, 240)
        self.label_camera_traitee.setStyleSheet("background-color: black; color: white;")
        self.label_camera_traitee.setAlignment(QtCore.Qt.AlignCenter)
        self.label_camera_traitee.setScaledContents(True)

        # Réglage HSV : (nom, valeur max, valeur par défaut) ; même ordre que le message
        self.hsv_params = [('H min', 179, 40), ('S min', 255, 80), ('V min', 255, 80),
                           ('H max', 179, 80), ('S max', 255, 255), ('V max', 255, 255)]
        self.hsv_sliders = []
        self.hsv_labels = []
        for nom, maxi, defaut in self.hsv_params:
            s = QSlider(QtCore.Qt.Horizontal)
            s.setMinimum(0)
            s.setMaximum(maxi)
            s.setValue(defaut)
            s.valueChanged.connect(self.onHsvChange)
            self.hsv_sliders.append(s)
            self.hsv_labels.append(QLabel('%s : %d' % (nom, defaut)))

        # Aperçu des couleurs acceptées par le réglage HSV actuel
        self.label_apercu = QLabel('Couleurs acceptées', self)
        self.label_apercu.setMinimumHeight(40)
        self.label_apercu.setScaledContents(True)

        # Bouton : mesure la couleur au centre de l'image et règle les sliders HSV dessus
        self.derniere_image = None
        self.calibration = False       # True : le carré est affiché, on attend la capture
        self.btn_couleur = QPushButton('Calibrer la couleur', self)
        self.btn_couleur.clicked.connect(self.onBtnCouleur)
        self.btn_couleur.setFocusPolicy(QtCore.Qt.NoFocus)

        # Réglage de l'aire d'arrêt du suivi : taille (en pixels) de la cible à partir de laquelle le robot s'arrête
        self.historique_aire = []      # dernières aires mesurées (on en fait la moyenne à la capture)
        self.label_aire_actuelle = QLabel('Aire actuelle de la cible : -- px')
        self.label_aire_stop = QLabel("Aire d'arrêt : 4000 px")
        self.slider_aire_stop = QSlider(QtCore.Qt.Horizontal)
        self.slider_aire_stop.setMinimum(100)
        self.slider_aire_stop.setMaximum(30000)
        self.slider_aire_stop.setSingleStep(100)
        self.slider_aire_stop.setPageStep(1000)
        self.slider_aire_stop.setValue(4000)                        # même valeur par défaut que suivi.py
        self.slider_aire_stop.valueChanged.connect(self.onAireStopChange)
        self.btn_aire = QPushButton("Capturer la distance d'arrêt", self)
        self.btn_aire.clicked.connect(self.onBtnAire)
        self.btn_aire.setFocusPolicy(QtCore.Qt.NoFocus)

        # ---------- Disposition : un cadre (QGroupBox) par thème ----------
        widget = QWidget()
        self.setCentralWidget(widget)

        # 1) MOUVEMENT : croix de boutons, mode, vitesse de consigne
        g_mouv = QGroupBox('Mouvement')
        l_mouv = QGridLayout(g_mouv)
        l_mouv.addWidget(self.btn_av_g, 0, 0)     # coin haut-gauche
        l_mouv.addWidget(self.btn, 0, 1)
        l_mouv.addWidget(self.btn_av_d, 0, 2)     # coin haut-droit
        l_mouv.addWidget(self.btn3, 1, 0)
        l_mouv.addWidget(self.btn5, 1, 1)
        l_mouv.addWidget(self.btn4, 1, 2)
        l_mouv.addWidget(self.btn_ar_g, 2, 0)     # coin bas-gauche
        l_mouv.addWidget(self.btn2, 2, 1)
        l_mouv.addWidget(self.btn_ar_d, 2, 2)     # coin bas-droit
        l_mouv.addWidget(self.radio_manuel, 3, 0, 1, 3)
        l_mouv.addWidget(self.radio_aleatoire, 4, 0, 1, 3)
        l_mouv.addWidget(self.radio_tracking, 5, 0, 1, 3)
        l_mouv.addWidget(self.label_vitesse, 6, 0, 1, 3)
        l_mouv.addWidget(self.slider_vitesse, 7, 0, 1, 3)

        # 2) CAPTEURS : schéma du robot vu de dessus
        #    obstacles avant dans les coins du haut, obstacle arrière en bas, roue gauche à gauche, roue droite à droite
        for lab in (self.label_obst_avant_g, self.label_obst_avant_d, self.label_obst_back, self.label_rpm_left,
                    self.label_rpm_right, self.label_vitesse_lin):
            lab.setAlignment(QtCore.Qt.AlignCenter)
            lab.setMinimumSize(160, 62)      # 3 lignes de texte
        self.label_vitesse_lin.setStyleSheet("border: 2px solid gray; font-weight: bold;")   # le "corps" du robot
        g_capt = QGroupBox('Capteurs')
        l_capt = QGridLayout(g_capt)
        l_capt.addWidget(self.label_obst_avant_g, 0, 0)   # coin avant gauche
        l_capt.addWidget(self.label_obst_avant_d, 0, 2)   # coin avant droit
        l_capt.addWidget(self.label_rpm_left, 1, 0)
        l_capt.addWidget(self.label_vitesse_lin, 1, 1)
        l_capt.addWidget(self.label_rpm_right, 1, 2)
        l_capt.addWidget(self.label_obst_back, 2, 1)
        l_capt.addWidget(QLabel('Seuils de freinage (valeur brute 0 à 4095) :'), 3, 0, 1, 3)
        l_capt.addWidget(QLabel('avant gauche', alignment=QtCore.Qt.AlignCenter), 4, 0)
        l_capt.addWidget(QLabel('arrière', alignment=QtCore.Qt.AlignCenter), 4, 1)
        l_capt.addWidget(QLabel('avant droit', alignment=QtCore.Qt.AlignCenter), 4, 2)
        l_capt.addWidget(self.spin_seuil_avant_g, 5, 0)
        l_capt.addWidget(self.spin_seuil_arriere, 5, 1)
        l_capt.addWidget(self.spin_seuil_avant_d, 5, 2)
        l_capt.addWidget(self.btn_seuils, 6, 0, 1, 3)

        colonne_gauche = QVBoxLayout()
        colonne_gauche.addWidget(g_mouv)
        colonne_gauche.addWidget(g_capt)
        colonne_gauche.addStretch()

        # 3) TRAITEMENT D'IMAGE : caméra brute et image traitée côte à côte
        g_image = QGroupBox("Traitement d'image")
        l_image = QGridLayout(g_image)
        l_image.addWidget(QLabel('Image caméra'), 0, 0)
        l_image.addWidget(QLabel('Image traitée (masque + barycentre)'), 0, 1)
        l_image.addWidget(self.label_camera, 1, 0)
        l_image.addWidget(self.label_camera_traitee, 1, 1)

        # 4) COULEUR : réglage HSV
        g_hsv = QGroupBox('Couleur de la cible (HSV)')
        l_hsv = QGridLayout(g_hsv)
        for i in range(6):
            l_hsv.addWidget(self.hsv_labels[i], i, 0)
            l_hsv.addWidget(self.hsv_sliders[i], i, 1)
        l_hsv.addWidget(self.label_apercu, 6, 0, 1, 2)
        l_hsv.addWidget(self.btn_couleur, 7, 0, 1, 2)

        # 5) SUIVI : distance d'arrêt
        g_suivi = QGroupBox("Suivi de la cible (distance d'arrêt)")
        l_suivi = QVBoxLayout(g_suivi)
        l_suivi.addWidget(self.label_aire_actuelle)
        l_suivi.addWidget(self.label_aire_stop)
        l_suivi.addWidget(self.slider_aire_stop)
        l_suivi.addWidget(self.btn_aire)
        l_suivi.addStretch()

        ligne_basse = QHBoxLayout()
        ligne_basse.addWidget(g_hsv)
        ligne_basse.addWidget(g_suivi)

        colonne_droite = QVBoxLayout()
        colonne_droite.addWidget(g_image)
        colonne_droite.addLayout(ligne_basse)

        principal = QHBoxLayout(widget)
        principal.addLayout(colonne_gauche)
        principal.addLayout(colonne_droite)
        self.majApercu()

        # ROS2
        rclpy.init(args=None) 
        self.node = Node('py_ihm_node')
        self.publisher_ = self.node.create_publisher(String, '/command/move', 10)
        self.publisher_mode = self.node.create_publisher(Int32, '/command/mode', 10)
        self.publisher_speed = self.node.create_publisher(Int32, '/command/speed', 10)
        self.publisher_hsv = self.node.create_publisher(UInt8MultiArray, '/camera/hsv_range', 10)
        self.publisher_aire_stop = self.node.create_publisher(Int32, '/tracking/aire_stop', 10)
        self.publisher_seuils = self.node.create_publisher(Int32MultiArray, '/command/obstacle_threshold', 10)
        self.subscription_centroid = self.node.create_subscription(Float32MultiArray, '/tracking/centroid', self.onCentroid, 10)

        self.subscription_rpm = self.node.create_subscription(Int32, '/sensor/rpm_left', self.onRpmLeft, 10)
        self.subscription_rpm = self.node.create_subscription(Int32, '/sensor/rpm_right', self.onRpmRight, 10)
        self.subscription_obstacle = self.node.create_subscription(Int32, '/sensor/obstacle', self.onObstacle, 10)
        
        qos_camera = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)
        self.subscription_camera = self.node.create_subscription(CompressedImage, '/camera/src_frame/compressed', self.onCamera, qos_camera)
        self.subscription_camera_traitee = self.node.create_subscription(CompressedImage, '/camera/processed_frame/compressed', self.onCameraTraitee, qos_camera)
        
              
        self.timer = QTimer()
        self.timer.timeout.connect(self.onTimerTick)   
        self.timer.start(5)

        # Renvoie le réglage HSV chaque seconde : le nœud tracking le retrouve
        # même s'il démarre après l'IHM ou si un message s'est perdu
        self.timer_hsv = QTimer()
        self.timer_hsv.timeout.connect(self.publierHsv)
        self.timer_hsv.start(1000)      
  
    # Boutons et clavier de direction : ils passent tous par publierOrdre
    def onPushSend(self):
        self.publierOrdre('f')

    def onPushReculer(self):
        self.publierOrdre('b')

    def onPushGauche(self):
        self.publierOrdre('l')

    def onPushDroite(self):
        self.publierOrdre('r')

    def onPushStop(self):
        self.publierOrdre('s')

    def publierOrdre(self, lettres):
        # Les ordres de direction ne sont envoyés qu'en mode MANUEL :
        # en mode aléatoire ou tracking, c'est la STM32 ou le RPI qui commande le robot,
        # et un ordre de l'IHM le ferait bouger un instant avant d'être écrasé.
        # (Le bouton STOP / barre d'espace repasse d'abord en manuel, donc il marche toujours.)
        if not self.radio_manuel.isChecked():
            print('Ordre "%s" ignoré : pas en mode manuel' % lettres)
            return
        msg = String()
        msg.data = lettres
        self.publisher_.publish(msg)
        print('Publishing: "%s"' % msg.data)

    def envoyerOrdreClavier(self):
        # Regarde les touches enfoncées et envoie l'ordre qui correspond.
        # self.touches est rangée de la plus ancienne à la plus récente : la dernière trouvée gagne.
        avant_arriere = None           # 'avant' ou 'arriere'
        gauche_droite = None           # 'gauche' ou 'droite'
        for touche in self.touches:
            direction = self.directions_touches[touche]
            if direction in ('avant', 'arriere'):
                avant_arriere = direction
            else:
                gauche_droite = direction
        if avant_arriere is not None and gauche_droite is not None:   # deux touches : virage (q, e, z, x)
            self.publierOrdre(self.ordres_diagonaux[(avant_arriere, gauche_droite)])
        elif avant_arriere is not None:                               # une seule touche : f ou b
            self.publierOrdre(self.ordres_simples[avant_arriere])
        elif gauche_droite is not None:                               # une seule touche : l ou r
            self.publierOrdre(self.ordres_simples[gauche_droite])
        else:                                                         # plus aucune touche : stop
            self.onPushStop()

    def onPushStopSecurite(self):
        # Bouton STOP / barre d'espace = arrêt de sécurité :
        # si on est en mode aléatoire ou tracking, on repasse d'abord en manuel (mode 0),
        # puis on envoie stop, pour que le robot reste immobile et qu'aucun mode automatique ne le relance.
        if not self.radio_manuel.isChecked():
            self.radio_manuel.setChecked(True)   # coche le mode manuel dans l'IHM
            self.onModeManuel()                  # publie le mode 0 sur /command/mode
        self.onPushStop()                        # publie 's' sur /command/move

    def keyPressEvent(self, event):
        if event.isAutoRepeat():           # ignorer les répétitions automatiques de la touche maintenue
            return
        touche = event.key()
        if touche == QtCore.Qt.Key_Space:  # barre d'espace = stop d'urgence
            self.touches = []
            self.onPushStopSecurite()
        elif touche in self.directions_touches:
            if touche in self.touches:
                self.touches.remove(touche)
            self.touches.append(touche)
            self.envoyerOrdreClavier()     # une touche ou deux touches (virage)

    def keyReleaseEvent(self, event):
        if event.isAutoRepeat():           # Qt envoie de faux "relâchements" pendant la répétition
            return
        touche = event.key()
        if touche in self.touches:
            self.touches.remove(touche)
            self.envoyerOrdreClavier()     # reprend l'ordre de la touche restante, ou stop s'il n'y en a plus

    def changeEvent(self, event):
        # si la fenêtre perd le focus avec des touches enfoncées, on arrête le robot par sécurité
        if event.type() == QtCore.QEvent.ActivationChange and not self.isActiveWindow() and self.touches:
            self.touches = []
            self.onPushStop()
        super().changeEvent(event)

    def onModeManuel(self):
        msg = Int32()
        msg.data = 0
        self.publisher_mode.publish(msg)
        print('mode : MANUEL')
    
    def onModeAleatoire(self):
        msg = Int32()
        msg.data = 1
        self.publisher_mode.publish(msg)
        print('mode : ALEATOIRE')

    def onModeTracking(self):
        msg = Int32()
        msg.data = 2
        self.publisher_mode.publish(msg)
        print('mode : TRACKING')

    def onVitesseChange(self, valeur):
        self.label_vitesse.setText('Vitesse : %d tr/min' % valeur)
        msg = Int32()
        msg.data = valeur
        self.publisher_speed.publish(msg)

    def onRpmLeft(self, msg):
        self.label_rpm_left.setText('Roue gauche\n%d tr/min' % msg.data)
        self.rpm_gauche = msg.data
        self.majVitesseLineaire()

    def onRpmRight(self, msg):
        self.label_rpm_right.setText('Roue droite\n%d tr/min' % msg.data)
        self.rpm_droite = msg.data
        self.majVitesseLineaire()

    def majVitesseLineaire(self):
        # v (m/s) = moyenne des tr/min x périmètre (m) / 60 ; km/h = m/s x 3,6
        if self.rpm_gauche is None or self.rpm_droite is None:
            return                      # il faut avoir reçu les deux roues
        moyenne = (self.rpm_gauche + self.rpm_droite) / 2.0
        v_ms = moyenne * self.perimetre_roue / 60.0
        self.label_vitesse_lin.setText('ROBOT\n%.2f m/s\n%.1f km/h' % (v_ms, v_ms * 3.6))

    def onBtnSeuils(self):
        # Les 3 seuils dans un seul message, dans le même ordre que les bits de /sensor/obstacle :
        #   [0] arrière, [1] avant gauche, [2] avant droit
        msg = Int32MultiArray()
        msg.data = [self.spin_seuil_arriere.value(),
                    self.spin_seuil_avant_g.value(),
                    self.spin_seuil_avant_d.value()]
        self.publisher_seuils.publish(msg)
        print('Seuils envoyés (arrière, avant gauche, avant droit) :', list(msg.data))

    def onObstacle(self, msg):
        # Un seul nombre, 3 bits (un par capteur) :
        #   bit 0 (valeur 1) = obstacle arrière
        #   bit 1 (valeur 2) = obstacle avant gauche
        #   bit 2 (valeur 4) = obstacle avant droit
        # exemple : 5 = 1 + 4 = obstacle arrière ET avant droit
        bits = msg.data
        self.afficherObstacle(self.label_obst_back,    'Obstacle arrière',         bits & 1)
        self.afficherObstacle(self.label_obst_avant_g, 'Obstacle\navant gauche', bits & 2)
        self.afficherObstacle(self.label_obst_avant_d, 'Obstacle\navant droit',  bits & 4)

    def afficherObstacle(self, label, nom, present):
        if present:
            label.setText(nom + '\nOUI')
            label.setStyleSheet("background-color: red; color: white; font-weight: bold;")
        else:
            label.setText(nom + '\nNON')
            label.setStyleSheet("background-color: green; color: white;")

    def onCamera(self, msg):
        image = QImage.fromData(bytes(msg.data), 'JPG')   # l'image arrive compressée en JPEG
        if image.isNull():                                  # JPEG abîmé : on ignore cette image
            return
        # copie indépendante en RGB32 : sert à mesurer la couleur et à dessiner le carré
        image = image.convertToFormat(QImage.Format_RGB32)
        self.derniere_image = image.copy()
        largeur, hauteur = image.width(), image.height()
        t = max(4, min(largeur, hauteur) // 8)             # demi-côté de la zone mesurée
        if self.calibration:                               # carré visible seulement pendant la calibration
            peintre = QPainter(image)
            peintre.setPen(QPen(QColor(255, 255, 255), 2))
            peintre.drawRect(largeur // 2 - t, hauteur // 2 - t, 2 * t, 2 * t)
            peintre.end()
        self.label_camera.setPixmap(QPixmap.fromImage(image))

    def onBtnCouleur(self):
        if not self.calibration:
            # 1er appui : on affiche le carré
            self.calibration = True
            self.btn_couleur.setText('Capturer la couleur')
        elif self.onPrendreCouleur():
            # 2e appui : couleur mesurée, on cache le carré
            self.calibration = False
            self.btn_couleur.setText('Calibrer la couleur')

    def onPrendreCouleur(self):
        img = self.derniere_image
        if img is None:
            self.btn_couleur.setText("Pas encore d'image de la caméra")
            return False
        t = max(4, min(img.width(), img.height()) // 8)
        cx = img.width() // 2
        cy = img.height() // 2
        sx = 0.0
        sy = 0.0
        saturations = []
        valeurs = []
        for x in range(cx - t, cx + t):
            for y in range(cy - t, cy + t):
                h, s, v, a = img.pixelColor(x, y).getHsv()
                if h < 0 or s < 40 or v < 40:      # gris, blanc ou noir : pas de teinte utile
                    continue
                angle = math.radians(h)             # moyenne circulaire (le rouge est à cheval sur 0)
                sx += math.cos(angle)
                sy += math.sin(angle)
                saturations.append(s)
                valeurs.append(v)
        if len(saturations) < 10:
            self.btn_couleur.setText('Couleur trop grise : réessayer (Capturer la couleur)')
            return False
        saturations.sort()
        valeurs.sort()
        s_med = saturations[len(saturations) // 2]
        v_med = valeurs[len(valeurs) // 2]
        h_cv = int((math.degrees(math.atan2(sy, sx)) % 360) / 2)    # OpenCV : H de 0 à 179
        tol = 12
        nouveaux = [(h_cv - tol) % 180, max(40, s_med - 80), max(40, v_med - 80),
                    (h_cv + tol) % 180, 255, 255]
        for slider, val in zip(self.hsv_sliders, nouveaux):
            slider.blockSignals(True)
            slider.setValue(val)
            slider.blockSignals(False)
        self.onHsvChange(0)
        return True

    def onCameraTraitee(self, msg):
        image = QImage.fromData(bytes(msg.data), 'JPG')   # image traitée, compressée en JPEG
        if image.isNull():
            return
        self.label_camera_traitee.setPixmap(QPixmap.fromImage(image))

    def majApercu(self):
        # Image 180 x 30 : en x, le tonus H de H min à H max ;
        # en y, on passe de (S max, V max) en haut à (S min, V min) en bas.
        h_min, s_min, v_min, h_max, s_max, v_max = [s.value() for s in self.hsv_sliders]
        h1 = h_min
        h2 = h_max if h_max >= h_min else h_max + 180   # H min > H max : la teinte fait le tour (rouge)
        largeur = 180
        hauteur = 30
        image = QImage(largeur, hauteur, QImage.Format_RGB32)
        for x in range(largeur):
            h = (h1 + (h2 - h1) * x / (largeur - 1)) % 180
            for y in range(hauteur):
                t = y / (hauteur - 1)
                s = s_max + (s_min - s_max) * t
                v = v_max + (v_min - v_max) * t
                image.setPixelColor(x, y, QColor.fromHsv(int(2 * h) % 360, int(s), int(v)))
        self.label_apercu.setPixmap(QPixmap.fromImage(image))

    def onHsvChange(self, valeur):
        valeurs = [s.value() for s in self.hsv_sliders]
        for i in range(6):
            self.hsv_labels[i].setText('%s : %d' % (self.hsv_params[i][0], valeurs[i]))
        self.majApercu()
        self.publierHsv()

    def publierHsv(self):
        msg = UInt8MultiArray()
        msg.data = [s.value() for s in self.hsv_sliders]
        self.publisher_hsv.publish(msg)
        self.publierAireStop()          # même rythme (1 s) : suivi.py retrouve le réglage s'il redémarre

    def onCentroid(self, msg):
        trouve, cx, cy, x_norm, aire = msg.data
        if trouve < 0.5:
            self.historique_aire = []
            self.label_aire_actuelle.setText('Aire actuelle de la cible : -- px (cible non trouvée)')
            return
        self.historique_aire.append(int(aire))
        self.historique_aire = self.historique_aire[-10:]       # on garde les 10 dernières mesures
        self.label_aire_actuelle.setText('Aire actuelle de la cible : %d px' % aire)

    def onAireStopChange(self, valeur):
        self.label_aire_stop.setText("Aire d'arrêt : %d px" % valeur)
        self.publierAireStop()

    def publierAireStop(self):
        msg = Int32()
        msg.data = self.slider_aire_stop.value()
        self.publisher_aire_stop.publish(msg)

    def onBtnAire(self):
        # La cible doit être placée à la distance où l'on veut que le robot s'arrête
        if not self.historique_aire:
            self.btn_aire.setText("Cible non trouvée : réessayer")
            return
        moyenne = sum(self.historique_aire) // len(self.historique_aire)
        self.btn_aire.setText("Capturer la distance d'arrêt")
        self.slider_aire_stop.setValue(max(100, min(30000, moyenne)))   # déclenche onAireStopChange

    def onTimerTick(self):  
        rclpy.spin_once(self.node,executor=None, timeout_sec=0.01)
               
########################################################################
def main(args=None):
 
    app = QApplication(sys.argv)
    window = MainWindow()
    window.show()

    sys.exit(app.exec())

if __name__ == '__main__':
    main()
########################################################################
   
