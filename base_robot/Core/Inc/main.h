/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2022 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

void init_tasks(void);

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define B1_Pin GPIO_PIN_13
#define B1_GPIO_Port GPIOC
#define USART_TX_Pin GPIO_PIN_2
#define USART_TX_GPIO_Port GPIOA
#define USART_RX_Pin GPIO_PIN_3
#define USART_RX_GPIO_Port GPIOA
#define LD2_Pin GPIO_PIN_5
#define LD2_GPIO_Port GPIOA
#define TMS_Pin GPIO_PIN_13
#define TMS_GPIO_Port GPIOA
#define TCK_Pin GPIO_PIN_14
#define TCK_GPIO_Port GPIOA
#define SWO_Pin GPIO_PIN_3
#define SWO_GPIO_Port GPIOB
// AJOUTE
#define TEST_GPIO_Port GPIOB
#define TEST_Pin GPIO_PIN_4
/* USER CODE BEGIN Private defines */



#include "stdio.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"



#include "systemclock.h"
#include "drv_uart.h"
#include "drv_gpio.h"
#include "drv_i2c.h"

#include "cmsis_os.h"

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <uxr/client/transport.h>
#include <rmw_microxrcedds_c/config.h>
#include <rmw_microros/rmw_microros.h>

#include <std_msgs/msg/int32.h>
#include <std_msgs/msg/int32_multi_array.h>
#include <std_msgs/msg/string.h>
#include <std_msgs/msg/header.h>

#define R 11.32f				// Relation de transmition du moteur
#define TURNING_RATIO 0.25f		// Scaling pour la vitesse de la roue interieur
#define IR_HIST		50
#define VL53_HIST   5

typedef enum {
	MANUEL = 0,
	RANDOM,
	TRACKING
} modes_e;

typedef enum {
	DIR_STOP = 's',
	DIR_FORWARD = 'f',
	DIR_BACKWARD = 'b',
	DIR_LEFT = 'l',
	DIR_RIGHT = 'r',
	DIR_FORRIGHT = 'e',
	DIR_FORLEFT = 'q',
	DIR_BACKLEFT = 'z',
	DIR_BACKRIGHT = 'x'
} move_dir_e;

typedef enum {
	COLISION_ARRIERE = (1 << 0),
	COLISION_GAUCHE = (1 << 1),
	COLISION_DROITE = (1 << 2)
} colisions_e;

typedef struct AMessage {
	char command;
	int data;
} message_t;

extern QueueHandle_t qh;
extern QueueHandle_t hqDistance;
extern SemaphoreHandle_t hsI2C;
extern SemaphoreHandle_t hsMode;
extern volatile int16_t speedL;
extern volatile int16_t speedR;
extern volatile int16_t cons_speedL;
extern volatile int16_t cons_speedR;
extern volatile modes_e mode;
extern int32_t cmd_max_speed;
extern volatile move_dir_e cmd_dir;
extern volatile int stop_distances[3];
extern volatile int32_t obstacles;

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
