# Contrôleur de Robot Mobile STM32 & micro-ROS

Firmware temps réel basé sur **FreeRTOS** pour carte **STM32F411RE**, implémentant l'asservissement en vitesse de deux moteurs à courant continu, l'acquisition de capteurs de distance (IR et ToF) et la communication avec une IHM sur PC via **micro-ROS**.

---

## 1. Configuration des périphériques

Le projet repose sur FreeRTOS et utilise les périphériques suivants :

- **PWM moteurs (`TIM3`)** : deux canaux (`CH1` sur `PA6` pour le moteur gauche, `CH2` sur `PC7` pour le moteur droit) configurés à une fréquence de **50 kHz**.
- **Timers encodeurs (`TIM1` et `TIM2`)** : configurés en mode encodeur quadratique (`TI12`, 1250 CPR soit 5000 impulsions/tour) :
  - `TIM1` (`PA8`, `PA9`) pour la roue gauche, avec signal d'index sur interruption externe (`PB10`).
  - `TIM2` (`PA0`, `PA1`) pour la roue droite, avec signal d'index sur interruption externe (`PC0`).

- **UART avec DMA (`USART1` et `USART2`)** :
  - `USART1` (`PB6` TX / `PA10` RX, `115200 bauds`, 8N1) associé au **DMA** (`DMA2_Stream2` en mode circulaire pour RX, `DMA2_Stream7` en mode normal pour TX) comme lien série pour le transport personnalisé **micro-ROS** (`dma_transport.c`, buffer RX de 2048 octets).
  - `USART2` (`PA2` TX / `PA3` RX, `115200 bauds`) également équipé du DMA (`DMA1_Stream5` / `DMA1_Stream6`) pour l'affichage de traces de débogage (`printf`) et des tests locaux.
- **ADC (`ADC1`)** : conversion 12 bits par scrutation sur deux canaux (`ADC_CHANNEL_4` sur `PA4` et `ADC_CHANNEL_8` sur `PB0`) pour la lecture des deux capteurs infrarouges avant.
- **I2C (`I2C1`)** : configuré en Fast Mode (**400 kHz**, `PB8` SCL / `PB9` SDA) pour le capteur laser **VL53L0X** et l'afficheur **Grove LCD 16×2**. L'accès concurrent au bus est protégé par le sémaphore binaire FreeRTOS `hsI2C`.

---

## 2. Communication avec micro-ROS

La tâche `microros_task` s'exécute toutes les **50 ms**, initialise le transport UART+DMA sur `USART1` et crée le nœud **`STM32_Node`** (avec `ROS_DOMAIN_ID = 6`).

### Topics publiés (STM32 $\rightarrow$ IHM PC)

| Topic               | Type ROS 2           | Description                                                                                               |
|:------------------- |:-------------------- |:--------------------------------------------------------------------------------------------------------- |
| `/sensor/rpm_left`  | `std_msgs/msg/Int32` | Vitesse mesurée du moteur gauche (RPM).                                                                   |
| `/sensor/rpm_right` | `std_msgs/msg/Int32` | Vitesse mesurée du moteur droit (RPM).                                                                    |
| `/sensor/obstacle`  | `std_msgs/msg/Int32` | Masque de bits des obstacles détectés (`bit 0` : arrière, `bit 1` : avant gauche, `bit 2` : avant droit). |

### Topics souscrits (IHM PC $\rightarrow$ STM32)

| Topic                         | Type ROS 2                     | Description                                                                                                                                 |
|:----------------------------- |:------------------------------ |:------------------------------------------------------------------------------------------------------------------------------------------- |
| `/command/speed`              | `std_msgs/msg/Int32`           | Consigne de vitesse maximale (mise à l'échelle par le rapport de réduction `R = 11.32`).                                                    |
| `/command/move`               | `std_msgs/msg/String`          | Commande de direction : `f` (avant), `b` (arrière), `l`/`r` (rotation sur place), `q`/`e`/`z`/`x` (virages avec ratio `0.25`), `s` (arrêt). |
| `/command/mode`               | `std_msgs/msg/Int32`           | Mode de fonctionnement : `0` (`MANUEL`), `1` (`RANDOM`), `2` (`TRACKING`). Notifie l'écran LCD via `hsMode`.                                |
| `/command/obstacle_threshold` | `std_msgs/msg/Int32MultiArray` | Seuils d'arrêt `[vl_back, ir_left, ir_right]` (valeurs par défaut : `[800, 800, 250]`).                                                     |

---

## 3. Acquisition des capteurs

Trois tâches FreeRTOS dédiées assurent la lecture des capteurs et l'affichage local :

- **Capteurs infrarouges (`task_captIR`, période 20 ms)** : lit les deux voies de `ADC1` (gauche et droite), applique un filtre passe-bas IIR ($\alpha = 0.05$) pour réduire le bruit de mesure, puis met à jour les drapeaux d'obstacle avant avec une hystérésis (`IR_HIST = 50`).
- **Capteur ToF VL53L0X (`task_vl53`, période 20 ms)** : acquiert la distance arrière en millimètres via `I2C1` (sous protection de `hsI2C`) et met à jour l'état d'obstacle arrière avec hystérésis (`VL53_HIST = 5`).
- **Afficheur LCD (`task_EcranLCD`)** : en attente sur le sémaphore `hsMode`, actualise l'affichage du mode actif (`Manuel`, `Random`, `Tracking`) sur l'écran I2C à chaque changement.

---

## 4. Contrôle des moteurs

La boucle d'asservissement est exécutée dans la tâche prioritaire `task_controle` avec une période d'échantillonnage stricte de **$T_s = 5\text{ ms}$** :

1. **Mesure de vitesse** : lecture de la variation de position des encodeurs sur `TIM1` et `TIM2` (avec gestion du débordement de compteur) et conversion en **RPM** (`quadEncoder_GetSpeedL` / `quadEncoder_GetSpeedR`).
2. **Filtrage anti-collision et gestion des modes (`apply_collision_filter`)** :
   - **Mode `MANUEL` / `TRACKING`** : applique les consignes reçues de l'IHM, tout en annulant les déplacements vers l'avant si un capteur IR signale un obstacle, ou vers l'arrière si le VL53L0X détecte un obstacle (les rotations sur place restent autorisées).
   - **Mode `RANDOM`** : une machine à états (`RAND_FORWARD`, `RAND_BACKWARD`, `RAND_TURN`) génère des trajectoires autonomes avec évitement d'obstacles.
3. **Régulateurs PI numériques** : chaque roue dispose de son propre régulateur Proportionnel-Intégral:
   - Discrétisation par méthode trapézoïdale avec $T_s = 5\text{ ms}$.
   - Saturation de la tension de commande à $\pm V_{CC}$ ($\pm 24\text{ V}$) accompagnée d'un mécanisme **anti-windup**.
4. **Génération de la PWM** : la tension de commande dans $[-24\text{ V}, +24\text{ V}]$ est convertie en rapport cyclique dans $[-100, +100]$, puis décalée sur $[0, 200]$.
