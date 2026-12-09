# Topics ROS2

`ROS_DOMAIN_ID` = numéro du robot. Tous les messages sont des types standard (`std_msgs`, `sensor_msgs`).

## Commandes vers la STM32

| Topic | Type | Publié par | Valeurs |
|---|---|---|---|
| `/command/move` | `std_msgs/String` | IHM (mode manuel), `suivi.py` (mode tracking) | Une lettre (voir ci-dessous) |
| `/command/mode` | `std_msgs/Int32` | IHM | `0` manuel, `1` aléatoire, `2` tracking |
| `/command/speed` | `std_msgs/Int32` | IHM | Consigne de vitesse des roues, `0` à `250` tr/min |
| `/command/obstacle_threshold` | `std_msgs/Int32MultiArray` | IHM | `[arrière, avant gauche, avant droit]`, `0` à `4095` (défaut `200, 1500, 1500`) |

Lettres de `/command/move` :

| Lettre | Mouvement | Lettre | Mouvement |
|---|---|---|---|
| `f` | avancer | `q` | avancer en tournant à gauche |
| `b` | reculer | `e` | avancer en tournant à droite |
| `l` | tourner sur place à gauche | `z` | reculer en tournant à gauche |
| `r` | tourner sur place à droite | `x` | reculer en tournant à droite |
| `s` | arrêt | | |

## Capteurs publiés par la STM32

| Topic | Type | Valeurs |
|---|---|---|
| `/sensor/rpm_left` | `std_msgs/Int32` | Vitesse de la roue gauche (tr/min) |
| `/sensor/rpm_right` | `std_msgs/Int32` | Vitesse de la roue droite (tr/min) |
| `/sensor/obstacle` | `std_msgs/Int32` | 3 bits : `1` arrière, `2` avant gauche, `4` avant droit (ex. `6` = les deux avant) |

L'IHM calcule la vitesse du robot à partir des deux roues (périmètre de roue 0,32 m) :
`v (m/s) = moyenne(rpm_left, rpm_right) × 0,32 / 60`, puis `km/h = m/s × 3,6`.

## Caméra et tracking (RPI ↔ PC)

| Topic | Type | Publié par → lu par | Contenu |
|---|---|---|---|
| `/camera/src_frame` | `sensor_msgs/Image` | `send_camera.py` → `tracking.py` | Image brute BGR (reste sur le RPI) |
| `/camera/src_frame/compressed` | `sensor_msgs/CompressedImage` | `send_camera.py` → IHM | Image JPEG (qualité 80) |
| `/camera/processed_frame/compressed` | `sensor_msgs/CompressedImage` | `tracking.py` → IHM | Masque de la couleur + barycentre, en JPEG |
| `/camera/hsv_range` | `std_msgs/UInt8MultiArray` | IHM → `tracking.py` | `[H bas, S bas, V bas, H haut, S haut, V haut]` ; si H bas > H haut, deux plages (rouge) |
| `/tracking/centroid` | `std_msgs/Float32MultiArray` | `tracking.py` → `suivi.py`, IHM | `[trouvé, cx, cy, x_norm, aire]`, `x_norm` de -1 (gauche) à +1 (droite) |
| `/tracking/aire_stop` | `std_msgs/Int32` | IHM → `suivi.py` | Aire (pixels) à partir de laquelle la cible est assez proche : arrêt |

L'IHM republie `/camera/hsv_range` et `/tracking/aire_stop` chaque seconde : un nœud qui redémarre retrouve
le réglage sans action de l'utilisateur.

## Nœuds

| Nœud | Carte | Programme |
|---|---|---|
| `py_ihm_node` | PC | `ihm_pc/.../py_ihm.py` |
| `rpi_node` | RPI | `rpi/send_camera.py` |
| `rpi_tracking` | RPI | `rpi/tracking.py` |
| `rpi_suivi` | RPI | `rpi/suivi.py` |
| `STM32_Node` | STM32 | `base_robot/Core/Src/main.c` (via `micro_ros_agent` sur le RPI) |
