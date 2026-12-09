#!/bin/bash
# Lance tous les programmes du robot sur le RPI (agent micro-ROS, caméra, tracking, suivi).
# Utilisation : bash ~/demarrer_robot.sh      Arrêt : Ctrl+C (arrête les 4 programmes)
# Les messages de chaque programme vont dans ~/logs/

# ROS_DOMAIN_ID = numéro du robot utilisé (la carte SD change de robot selon les jours).
# Il est écrit dans ~/numero_robot  (pour le changer : echo 10 > ~/numero_robot)
if [ ! -f ~/numero_robot ]; then
    echo "ERREUR : fichier ~/numero_robot absent. Le créer avec : echo <numéro du robot> > ~/numero_robot"
    exit 1
fi
export ROS_DOMAIN_ID=$(cat ~/numero_robot)
echo "Robot N°$ROS_DOMAIN_ID (ROS_DOMAIN_ID=$ROS_DOMAIN_ID)"
export PYTHONUNBUFFERED=1       # écrire les logs tout de suite, sans attendre
source /opt/ros/humble/setup.bash

mkdir -p ~/logs

# Ctrl+C ou fin du script : arrêter aussi tous les programmes lancés ici
trap "trap - SIGTERM && kill -- -$$" SIGINT SIGTERM EXIT

# 1. Agent micro-ROS (pont avec la STM32 par le câble série)
pkill -9 micro_ros_agent
cd ~/microros_ws && source install/setup.bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200 > ~/logs/agent.txt 2>&1 &

# 2. Émetteur de la caméra
cd ~/py_send_camera_ws && source install/setup.bash
ros2 run py_send_camera send_camera > ~/logs/camera.txt 2>&1 &

# 3. Détection de la couleur et 4. ordres de suivi
cd ~
python3 tracking.py > ~/logs/tracking.txt 2>&1 &
python3 suivi.py > ~/logs/suivi.txt 2>&1 &

echo "Robot démarré. Logs dans ~/logs/. Ctrl+C pour tout arrêter."
wait
