# IHM (PC)

Interface PyQt5 du robot, sous forme de paquet ROS2 Python (`py_ihm`, nœud `py_ihm_node`).

Code principal : [`pyqt_ihm_ros2_ws/src/py_ihm/py_ihm/py_ihm.py`](pyqt_ihm_ros2_ws/src/py_ihm/py_ihm/py_ihm.py)

## Fonctions

| Zone | Contenu |
|---|---|
| **Mouvement** | Croix de boutons (avant, arrière, gauche, droite, STOP) et 4 diagonales ; choix du mode (manuel / aléatoire / tracking) ; vitesse 0-250 tr/min |
| **Capteurs** | Vitesse de chaque roue (tr/min) et du robot (m/s, km/h) ; voyants d'obstacle avant gauche, avant droit, arrière ; seuils des capteurs envoyés à la STM32 |
| **Traitement d'image** | Image de la caméra et image traitée (masque + barycentre) |
| **Couleur de la cible (HSV)** | 6 curseurs HSV ; bouton de calibration qui mesure la couleur de l'objet placé au centre de l'image |
| **Suivi de la cible** | Aire d'arrêt du suivi, réglable à la main ou capturée à la distance voulue |

### Clavier

| Touche (QWERTY / AZERTY) | Action |
|---|---|
| `W` / `Z` | avancer |
| `S` | reculer |
| `A` / `Q` | tourner à gauche |
| `D` | tourner à droite |
| deux touches ensemble | virage (ex. avancer + gauche) |
| `Espace` | arrêt d'urgence : repasse en mode manuel et envoie `s` |

Les ordres de déplacement ne sont envoyés qu'en **mode manuel**, pour ne pas gêner la STM32 (aléatoire) ou le RPI
(tracking). Le bouton STOP et la barre d'espace marchent dans tous les modes.

## Installation

Prérequis : ROS2 Humble, `python3-pyqt5`.

```bash
cd ihm_pc/pyqt_ihm_ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

## Lancement

Avec le script (retient le numéro du robot dans `~/numero_robot`) :

```bash
./lancer_ihm.sh 10      # robot N°10
./lancer_ihm.sh         # reprend le dernier numéro
```

Si ROS2 n'est pas installé sur la machine, le script se relance dans un conteneur `distrobox` nommé `ros`
(Ubuntu 22.04 avec ROS2 Humble).

À la main :

```bash
cd ihm_pc/pyqt_ihm_ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=10
ros2 run py_ihm ihm_ros2
```
