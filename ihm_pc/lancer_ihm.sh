#!/bin/bash
# Lance l'IHM du robot en une seule commande.
#   ./lancer_ihm.sh 10    -> robot N°10 (le numéro est retenu pour la prochaine fois)
#   ./lancer_ihm.sh       -> reprend le dernier numéro utilisé
# Le numéro est gardé dans ~/numero_robot (même principe que sur le RPI).

# 1. Si ROS2 n'est pas là (on est sur Fedora), on se relance dans le conteneur "ros"
if [ ! -d /opt/ros/humble ]; then
    exec distrobox enter ros -- bash "$(realpath "$0")" "$@"
fi

# 2. Numéro du robot = ROS_DOMAIN_ID
if [ -n "$1" ]; then
    echo "$1" > ~/numero_robot              # nouveau numéro donné : on le retient
fi
if [ ! -f ~/numero_robot ]; then
    echo "ERREUR : numéro du robot inconnu. Lancer par exemple : ./lancer_ihm.sh 10"
    exit 1
fi
export ROS_DOMAIN_ID=$(cat ~/numero_robot)
echo "Robot N°$ROS_DOMAIN_ID (ROS_DOMAIN_ID=$ROS_DOMAIN_ID)"

# 3. Charger ROS2 puis le workspace de l'IHM (dossier à côté de ce script)
DOSSIER=$(dirname "$(realpath "$0")")
source /opt/ros/humble/setup.bash
cd "$DOSSIER/pyqt_ihm_ros2_ws" || exit 1
source install/setup.bash

# 4. Ouvrir l'IHM
ros2 run py_ihm ihm_ros2
