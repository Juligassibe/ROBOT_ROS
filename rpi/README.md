# Raspberry Pi

| Fichier | Nœud | Rôle |
|---|---|---|
| [`send_camera.py`](send_camera.py) | `rpi_node` | Lit la caméra USB et publie chaque image brute (pour le tracking) et en JPEG (pour l'IHM) |
| [`tracking.py`](tracking.py) | `rpi_tracking` | Seuillage HSV, calcul du barycentre et de l'aire de la couleur, image traitée pour l'IHM |
| [`suivi.py`](suivi.py) | `rpi_suivi` | En mode tracking (`mode = 2`), transforme la position de la cible en ordres `/command/move` |
| [`demarrer_robot.sh`](demarrer_robot.sh) | — | Lance l'agent micro-ROS, la caméra, le tracking et le suivi (logs dans `~/logs/`) |
| [`robot.service`](robot.service) | — | Service systemd qui lance `demarrer_robot.sh` au démarrage du RPI |

## Suivi de la cible

`suivi.py` découpe l'image en 5 bandes verticales selon `x_norm` (-1 à gauche, +1 à droite) :

```
 -1      -0.6     -0.2      0.2      0.6      +1
  |   l   |   q    |   f    |   e    |   r    |
```

À cause du retard caméra → robot, les corrections se font par **impulsions** : virage pendant 0,15 s, puis
0,30 s tout droit (après `q`/`e`) ou à l'arrêt (après `l`/`r`) pour laisser l'image se mettre à jour, puis
nouvelle décision. Le robot s'arrête (`s`) si la cible est perdue ou si son aire dépasse l'aire d'arrêt
(`/tracking/aire_stop`, réglée depuis l'IHM).

## Installation sur le RPI

Le RPI n'a pas accès à Internet : copier les fichiers depuis le PC avec `scp`.

```bash
# depuis le PC
scp rpi/tracking.py rpi/suivi.py rpi/demarrer_robot.sh rpi/robot.service rpi@<ip_du_rpi>:~
scp rpi/send_camera.py rpi@<ip_du_rpi>:~/py_send_camera_ws/src/py_send_camera/py_send_camera/
```

`send_camera.py` remplace le fichier du même nom dans le paquet `py_send_camera` fourni pour le projet
(recompiler avec `colcon build` dans `~/py_send_camera_ws`). L'agent micro-ROS est attendu dans `~/microros_ws`.

```bash
# sur le RPI
echo 10 > ~/numero_robot          # numéro du robot = ROS_DOMAIN_ID
sudo cp ~/robot.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now robot
```

Pour que les terminaux SSH utilisent le même domaine, ajouter à la fin de `~/.bashrc` :

```bash
export ROS_DOMAIN_ID=$(cat ~/numero_robot)
```

## Utilisation

| Commande | Effet |
|---|---|
| `systemctl status robot` | État du service |
| `sudo systemctl restart robot` | Relancer tous les programmes (ex. après un changement de numéro de robot) |
| `sudo systemctl stop robot` | Tout arrêter |
| `bash ~/demarrer_robot.sh` | Lancement à la main (service arrêté), Ctrl+C pour tout arrêter |
| `tail -f ~/logs/tracking.txt` | Suivre les messages d'un programme |

Si la caméra est déjà utilisée (`Device '/dev/video0' is busy`), un autre émetteur tourne déjà :
`sudo systemctl stop robot` ou `pkill -f send_camera`.
