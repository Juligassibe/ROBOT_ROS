# ROBOT_ROS — Notas del proyecto y avances de control

## 1. Objetivo del proyecto
Desarrollar el firmware de control de un robot móvil diferencial sobre **STM32F411RE** con **FreeRTOS** y **micro-ROS** (`base_robot`):
- **Control de velocidad en lazo cerrado** para 2 motores de CC (izquierdo y derecho) mediante PWM (`TIM3`) y encoders en cuadratura de 1250 CPR (`TIM1` y `TIM2`).
- **Comunicación con ROS 2** vía micro-ROS sobre `USART1` (DMA) bajo el nodo `STM32_Node` (`ROS_DOMAIN_ID = 0`):
  - Suscripción a `/command/move` (`std_msgs/String`) para recibir consignas de velocidad.
  - Publicación en `/sensor/dist_back` (`std_msgs/String`) y futura integración de sensores (VL53L0X / IR).
- **Modo de pruebas actual:** recepción temporal de consignas por `USART2` (DMA + `HAL_UARTEx_RxEventCallback`) mientras se valida el lazo de control antes de conectar el callback de ROS.

---

## 2. Arquitectura actual (FreeRTOS y Hardware)

### Tareas y prioridades
- **`task_controle`** ([Core/Src/freertos.c](Core/Src/freertos.c)) — **Prioridad `26`**, periodo fijo de **`5 ms`** (`TS_MS = 5`):
  - Sincronizada con `vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(TS_MS))` para mantener un muestreo determinista de `5 ms` coherente con `TS = 0.005f` y `TE_ms = 5` en `quadEncoder.c`.
  - Muestrea `speedL` y `speedR`, ejecuta el controlador PI para cada rueda, convierte la tensión `[-24 V, +24 V]` a ciclo de trabajo `[-100, 100]` y aplica `[0, 200]` (`100` = motor en reposo).
- **`microros_task`** ([Core/Src/main.c](Core/Src/main.c)) — **Prioridad `24`**:
  - Prioridad inferior a `task_controle` para que el executor de micro-ROS o esperas de transporte nunca retrasen ni introduzcan jitter en el lazo de 5 ms.
  - Actualmente espera mensajes en la cola `qh` enviados desde la ISR de `USART2` (`xQueueSendFromISR` + `portYIELD_FROM_ISR`) y actualiza `cons_speedL` y `cons_speedR`.

### Mapeo hardware verificado
- **PWM (`TIM3` a 50 kHz, rango `[0, 200]`, reposo en `100`)** ([Core/Src/motorCommand.c](Core/Src/motorCommand.c)):
  - `TIM_CHANNEL_1` (`PA6`) $\to$ `motorLeft_SetDuty()`
  - `TIM_CHANNEL_2` (`PC7`) $\to$ `motorRight_SetDuty()`
  - *(Nota: los comentarios en `motorCommand_Init` dicen lo contrario, pero se verificó en hardware que las funciones actúan sobre el motor correcto).*
- **Encoders y pulsos índice** ([Core/Src/quadEncoder.c](Core/Src/quadEncoder.c), [Core/Src/drv_gpio.c](Core/Src/drv_gpio.c)):
  - **Motor Izquierdo:** `TIM2` (`PA0/PA1`), índice en `PC0` (`GPIO_PIN_0` $\to$ `quadEncoder_CallbackIndexL()`).
  - **Motor Derecho:** `TIM1` (`PA8/PA9`), índice en `PB10` (`GPIO_PIN_10` $\to$ `quadEncoder_CallbackIndexR()`).
  - **Coherencia de signo:** `duty` en `[0, 100)` produce velocidad negativa; `duty` en `(100, 200]` produce velocidad positiva.
  - **`FIND_MOTOR_INIT_POS = 1`** en [Core/Src/main.c](Core/Src/main.c) para buscar el índice inicial de ambos motores al arrancar y alinear los contadores.

---

## 3. Controlador PI
Implementado en `pi_controller(controller_t *controlleur)` ([Core/Src/freertos.c](Core/Src/freertos.c)):
- **Diseño:** Controlador **PI** (sin término derivativo) diseñado por ubicación de polos para un sistema de 2.º orden críticamente amortiguado con tiempo de establecimiento $t_s = 100\text{ ms}$.
- **Discretización:** Integración trapezoidal (Tustin) con anti-windup condicional (bloquea la integración cuando la salida supera `±VCC` y el incremento `delta` empuja en el sentido de la saturación) y saturación final en `[-VCC, VCC]` (`VCC = 24.0f`).
- **Conversión de unidades:**
  - Las constantes base están calculadas para error en $\text{rad/s}$ (`KP_RAD = 0.325104f` en $\text{V/(rad/s)}$, `KI_RAD = 11.75542f` en $\text{V/rad}$).
  - Como `quadEncoder_GetSpeedL/R()` devuelve velocidad en **RPM** y `TS` está en **segundos**, **ambas** constantes se escalan por $\frac{2\pi}{60}$:
    ```c
    .KP = KP_RAD * TWO_PI / 60.0f,
    .KI = KI_RAD * TWO_PI / 60.0f
    ```

---

## 4. Problemas detectados y resueltos en esta sesión
1. **Truncamiento del duty a `0`:** `100 * (int32_t)(cons_tension / VCC)` truncaba cualquier tensión `< 24 V` a `0`, convirtiendo el PI en un relé `{-100, 0, +100}`. Corregido a `(int32_t)(100.0f * cons_tension / VCC)` con saturación a `[-100, 100]`.
2. **Periodo de muestreo no determinista:** el control dependía del bucle de `microros_task` (`rclc_executor_spin_some` + `vTaskDelay`), variando $T_s$ respecto a los `5 ms` asumidos por el PI y `quadEncoder.c`. Corregido unificando el control en `task_controle` con prioridad `26` y `vTaskDelayUntil`.
3. **Encoders e índices cruzados:** `TIM1` y `TIM2` estaban intercambiados respecto a izquierda/derecha, y tras corregirlos en `quadEncoder.c`, sus interrupciones de índice (`GPIO_PIN_0` / `GPIO_PIN_10`) seguían cruzadas en `drv_gpio.c` (lo que impedía terminar `FIND_MOTOR_INIT_POS`). Ambos quedaron alineados y verificados en signo.
4. **Error de escala `60x` en `KI`:** `KI = KI_RAD * TWO_PI` omitía dividir entre `60.0f` (al mezclar `e` en `RPM` con `TS` en segundos), dejando el integrador 60 veces más agresivo y provocando inestabilidad/saturación incluso con consigna `0`. Corregido a `KI_RAD * TWO_PI / 60.0f`, logrando un control estable.

---

## 5. Próximos pasos
1. **Integrar consignas por ROS:** Implementar el parseo del mensaje en `subscription_callback` ([Core/Src/main.c](Core/Src/main.c)) leyendo `msg->data.data` para actualizar `cons_speedL` y `cons_speedR`, y reactivar `rclc_executor_spin_some(&executor, ...)` en `microros_task` en lugar de bloquear en `qh` (`USART2`).
2. **Seguridad al compartir consignas entre tareas:** Declarar `cons_speedL` y `cons_speedR` como `volatile int16_t` (en [Core/Inc/main.h](Core/Inc/main.h) y [Core/Src/freertos.c](Core/Src/freertos.c)) o pasarlas mediante `xQueueOverwrite` + `xQueuePeek(..., 0)`.
3. **Endurecimiento menor (opcional):**
   - Asegurar terminación nula en `RX_BUF` en [Core/Src/drv_uart.c](Core/Src/drv_uart.c) e incluir `<stdlib.h>` para `strtof` si se mantiene el modo UART2.
   - Añadir clamp `[0, 200]` dentro de `motorLeft_SetDuty()` / `motorRight_SetDuty()` en [Core/Src/motorCommand.c](Core/Src/motorCommand.c).
   - Limpiar `xSemaphore` en `main.c` / `main.h` si ya no se utiliza.
