#!/usr/bin/env python3
# Nœud RPI : traitement d'image, barycentre d'une couleur (seuillage HSV)
#
# Entrées  : /camera/src_frame     (Image, BGR)
#            /camera/hsv_range     (UInt8MultiArray : H_bas, S_bas, V_bas, H_haut, S_haut, V_haut)
# Sorties  : /tracking/centroid    (Float32MultiArray : trouve, cx, cy, x_norm, aire)
#            /camera/processed_frame/compressed (CompressedImage JPEG, masque + barycentre, pour l'IHM)

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, CompressedImage
from std_msgs.msg import Float32MultiArray, UInt8MultiArray


class Tracking(Node):
    def __init__(self):
        super().__init__('rpi_tracking')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # Plage HSV par défaut : vert (H de 0 à 179 sous OpenCV)
        self.hsv_bas = np.array([40, 80, 80], dtype=np.uint8)
        self.hsv_haut = np.array([80, 255, 255], dtype=np.uint8)

        self.aire_min = 30        # pixels minimum pour dire "couleur trouvée"
        self.decimation = 1       # 1 = on publie toutes les images traitées (JPEG léger)
        self.qualite_jpeg = 80    # 0-100 : plus bas = plus léger
        self.n = 0
        self.noyau = np.ones((3, 3), np.uint8)

        self.sub_img = self.create_subscription(
            Image, '/camera/src_frame', self.on_image, qos)
        self.sub_hsv = self.create_subscription(
            UInt8MultiArray, '/camera/hsv_range', self.on_hsv, 10)
        self.pub_centre = self.create_publisher(
            Float32MultiArray, '/tracking/centroid', 10)
        self.pub_img = self.create_publisher(
            CompressedImage, '/camera/processed_frame/compressed', qos)

        self.get_logger().info('Tracking démarré (HSV vert par défaut)')

    def on_hsv(self, msg):
        d = list(msg.data)
        if len(d) != 6:
            self.get_logger().warning('hsv_range : il faut 6 valeurs')
            return
        bas = np.array(d[0:3], dtype=np.uint8)
        haut = np.array(d[3:6], dtype=np.uint8)
        if np.array_equal(bas, self.hsv_bas) and np.array_equal(haut, self.hsv_haut):
            return    # l'IHM renvoie le réglage chaque seconde : rien à faire s'il n'a pas changé
        self.hsv_bas = bas
        self.hsv_haut = haut
        self.get_logger().info('HSV bas=%s haut=%s' % (d[0:3], d[3:6]))

    def on_image(self, msg):
        h, w = msg.height, msg.width
        # Les octets sont en BGR (même si le message dit rgb8) : on les lit tels quels
        brut = np.frombuffer(msg.data, dtype=np.uint8).reshape(h, msg.step)
        frame = brut[:, :w * 3].reshape(h, w, 3)

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        if self.hsv_bas[0] <= self.hsv_haut[0]:
            masque = cv2.inRange(hsv, self.hsv_bas, self.hsv_haut)
        else:
            # H_bas > H_haut : la teinte "fait le tour" (rouge) -> [H_bas..179] + [0..H_haut]
            m1 = cv2.inRange(hsv, self.hsv_bas,
                             np.array([179, self.hsv_haut[1], self.hsv_haut[2]], dtype=np.uint8))
            m2 = cv2.inRange(hsv, np.array([0, self.hsv_bas[1], self.hsv_bas[2]], dtype=np.uint8),
                             self.hsv_haut)
            masque = cv2.bitwise_or(m1, m2)
        masque = cv2.morphologyEx(masque, cv2.MORPH_OPEN, self.noyau)

        m = cv2.moments(masque, binaryImage=True)
        aire = m['m00']
        trouve = aire >= self.aire_min

        out = Float32MultiArray()
        if trouve:
            cx = m['m10'] / aire
            cy = m['m01'] / aire
            x_norm = (cx - w / 2.0) / (w / 2.0)   # -1 = gauche, 0 = centre, +1 = droite
            out.data = [1.0, float(cx), float(cy), float(x_norm), float(aire)]
        else:
            out.data = [0.0, 0.0, 0.0, 0.0, float(aire)]
        self.pub_centre.publish(out)

        self.n += 1
        if self.n % 10 == 0:
            self.get_logger().info('trouve=%d cx=%.0f cy=%.0f aire=%d' % (
                trouve, out.data[1], out.data[2], aire))

        # Image traitée (pour l'IHM) : couleur gardée, reste noir, croix sur le barycentre
        if self.n % self.decimation == 0:
            img = cv2.bitwise_and(frame, frame, mask=masque)
            if trouve:
                cv2.drawMarker(img, (int(cx), int(cy)), (0, 0, 255),
                               cv2.MARKER_CROSS, 20, 2)
            ok, jpeg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, self.qualite_jpeg])
            if ok:
                res = CompressedImage()
                res.header = msg.header
                res.format = 'jpeg'
                res.data = jpeg.tobytes()
                self.pub_img.publish(res)


def main(args=None):
    rclpy.init(args=args)
    noeud = Tracking()
    try:
        rclpy.spin(noeud)
    except KeyboardInterrupt:
        pass
    finally:
        noeud.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
