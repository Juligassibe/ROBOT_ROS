# ROBOT_ROS — Robot mobile ROS2 (ENIB, S7)

Robot mobile à deux roues piloté sous **ROS2 Humble**, réparti sur trois cartes :

| Carte | Rôle | Dossier |
|---|---|---|
| **STM32F411RE** (FreeRTOS + micro-ROS) | Asservissement PI des moteurs, capteurs d'obstacles, mode aléatoire | [`base_robot/`](base_robot/) |
| **Raspberry Pi 4** | Caméra, détection de couleur (HSV), suivi de cible, pont micro-ROS vers la STM32 | [`rpi/`](rpi/) |
| **PC** | IHM PyQt5 : commande manuelle, affichage des capteurs et de la caméra, réglage du tracking | [`ihm_pc/`](ihm_pc/) |

## Architecture

```mermaid
flowchart LR
    subgraph PC
        IHM[py_ihm_node<br/>IHM PyQt5]
    end
    subgraph RPI[Raspberry Pi]
        CAM[rpi_node<br/>caméra]
        TRK[rpi_tracking<br/>seuillage HSV]
        SUI[rpi_suivi<br/>ordres de suivi]
        AG[micro_ros_agent]
    end
    subgraph STM32
        FW[STM32_Node<br/>firmware]
    end

    CAM -- src_frame --> TRK
    CAM -- src_frame/compressed --> IHM
    TRK -- processed_frame/compressed --> IHM
    TRK -- tracking/centroid --> SUI
    TRK -- tracking/centroid --> IHM
    IHM -- hsv_range --> TRK
    IHM -- aire_stop --> SUI
    IHM -- "move, mode, speed, obstacle_threshold" --> FW
    SUI -- move --> FW
    FW -- "rpm_left, rpm_right, obstacle" --> IHM
    AG <-. "série (USB)" .-> FW
```

La liste complète des topics (types, valeurs, sens) est dans [`docs/topics.md`](docs/topics.md).

## Modes de fonctionnement

Choisis dans l'IHM et publiés sur `/command/mode` :

| Mode | Valeur | Qui décide des déplacements |
|---|---|---|
| Manuel | `0` | L'utilisateur (boutons ou clavier de l'IHM) |
| Aléatoire | `1` | La STM32 (évitement d'obstacles) |
| Tracking | `2` | Le RPI (`suivi.py`), d'après la position de la couleur vue par la caméra |

## Démarrage rapide

1. **RPI** : le service `robot` lance au démarrage l'agent micro-ROS, la caméra, le tracking et le suivi
   (voir [`rpi/README.md`](rpi/README.md)). Attendre environ 1 minute.
2. **STM32** : alimenter la carte une fois l'agent micro-ROS prêt.
3. **PC** : lancer l'IHM avec le numéro du robot (voir [`ihm_pc/README.md`](ihm_pc/README.md)) :
   ```bash
   ./ihm_pc/lancer_ihm.sh 10
   ```

`ROS_DOMAIN_ID` = **numéro du robot** utilisé (1 à 12). Il doit être le même sur les trois cartes.

## Réseau

- Wi-Fi de la salle E021 (`192.168.50.x`) ou câble Ethernet direct (RPI en `192.168.0.2`, PC en `192.168.0.x`).
- Les images envoyées au PC sont compressées en JPEG (`CompressedImage`, environ 15 fois plus léger que l'image
  brute) : le flux reste fluide en Wi-Fi.
