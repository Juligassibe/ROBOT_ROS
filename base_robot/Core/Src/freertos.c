/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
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

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "quadEncoder.h"
#include "motorCommand.h"
#include "captDistIR.h"
#include "VL53L0X.h"
#include "groveLCD.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

typedef struct controller {
	float KP;
	float KI;
	int32_t erreur;
	int32_t prev_erreur;
	float integral;
} controller_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define VCC 		24.0f 		// Tension alimentation hacheur = 24V
#define KP_RAD   	0.325104f   // Constante proportionale
#define KI_RAD   	11.75542f   // Constante integrale
#define TS   		0.005f      // Periode d'echantillonage: 5 ms
#define TS_MS 		5
#define TWO_PI  	2.0f*3.14159274f
#define ALPHA_IIR	0.05f
#define RANDOM_DEFAULT_SPEED 150

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

volatile int16_t speedL = 0;
volatile int16_t speedR = 0;
volatile int16_t cons_speedL = 0;
volatile int16_t cons_speedR = 0;
// Element 0 IR gauche, element 1 IR droite
int distancesIR[2] = {0};
uint16_t distanceVL53 = 0;
volatile int stop_distances[3] = {1500, 1500, 200};
volatile modes_e mode = MANUEL;
volatile int32_t obstacles = 0;

/* USER CODE END Variables */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

static void task_pwm(void *pvParameters);
static void task_sample_w(void *pvParameters);
static void task_controle(void *pvParameters);
static void task_captIR(void *pvParameters);
static void task_vl53(void *pvParameters);
static void task_EcranLCD(void *pvParameters);
static void apply_collision_filter(int16_t *speedL_cmd, int16_t *speedR_cmd);
//static void task_controleR(void *pvParameters);

/* USER CODE END FunctionPrototypes */

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

void init_tasks(void) {
	//xTaskCreate(task_pwm, ( const portCHAR * ) "task_pwm", 256 /* stack size */, NULL,  23, NULL);
	//xTaskCreate(task_sample_w, ( const portCHAR * ) "task_speed", 256 /* stack size */, NULL,  20, NULL);
	BaseType_t ret = xTaskCreate(task_controle, ( const portCHAR * ) "Controle", 192 /* stack size */, NULL,  26, NULL);

	if (ret != pdPASS) {
		printf("Error tache controle: %ld\r\n", ret);
	}

	ret = xTaskCreate(task_captIR, ( const portCHAR * ) "Capteur IR", 128 /* stack size */, NULL,  21, NULL);

	if (ret != pdPASS) {
		printf("Error tache IR: %ld\r\n", ret);
	}

	ret = xTaskCreate(task_vl53, ( const portCHAR * ) "Capteur VL53", 192 /* stack size */, NULL,  21, NULL);

	if (ret != pdPASS) {
		printf("Error tache VL53: %ld\r\n", ret);
	}
	ret = xTaskCreate(task_EcranLCD, ( const portCHAR * ) "Ecran", 192 /* stack size */, NULL,  20, NULL);

	if (ret != pdPASS) {
		printf("Error tache ecran: %ld\r\n", ret);
	}
}

static void task_pwm(void *pvParameters) {
	int16_t duty = 0;
	message_t received = {0};

	while (1) {
		//xQueueReceive(qh, &received, portMAX_DELAY);

		duty = received.data;

		if (received.command == 'L'  || received.command == 'l') {
			motorLeft_SetDuty(duty+100);
		} else if (received.command == 'R' || received.command == 'r') {
			motorRight_SetDuty(duty+100);
		}
	}
}

static void task_sample_w(void *pvParameters) {
	while (1) {
		speedL = quadEncoder_GetSpeedL();
		speedR = quadEncoder_GetSpeedR();

		// PONER EN 5ms PARA SAMPLEAR
		vTaskDelay(pdMS_TO_TICKS(5));
	}
}

static inline float saturar(float x, float lo, float hi) {
    return (x > hi) ? hi : ((x < lo) ? lo : x);
}

float pi_controller(controller_t *controlleur) {
    const float e      = (float)controlleur->erreur;
    const float e_prev = (float)controlleur->prev_erreur;

    const float delta = controlleur->KI * TS * 0.5f * (e + e_prev);

    const float u_sin_sat = (controlleur->KP * e) + controlleur->integral + delta;

    const uint8_t sat_alta = (u_sin_sat >  VCC) && (delta > 0.0f);
    const uint8_t sat_baja = (u_sin_sat < -VCC) && (delta < 0.0f);

    if (!sat_alta && !sat_baja) {
    	controlleur->integral += delta;
    }

    controlleur->integral = saturar(controlleur->integral, -VCC, VCC);

    return saturar((controlleur->KP * e) + controlleur->integral, -VCC, VCC);
}

void task_controle(void *pvParameters) {
	controller_t controlleurL = {
		.KP = KP_RAD * TWO_PI / 60.0f,
		.KI = KI_RAD * TWO_PI / 60.0f
	};

	controller_t controlleurR = {
		.KP = KP_RAD * TWO_PI / 60.0f,
		.KI = KI_RAD * TWO_PI / 60.0f
	};

	int16_t safe_consL = cons_speedL;
	int16_t safe_consR = cons_speedR;
	float cons_tensionL = 0.0f;
	float cons_tensionR = 0.0f;
	int32_t dutyL = 0;
	int32_t dutyR = 0;

	TickType_t xLastWakeTime = xTaskGetTickCount();
	const TickType_t xPeriod = pdMS_TO_TICKS(TS_MS);

	while (1) {
		HAL_GPIO_TogglePin(TEST_GPIO_Port, TEST_Pin);
		// Sampling de la vitesse
		speedL = quadEncoder_GetSpeedL();
		speedR = quadEncoder_GetSpeedR();

		apply_collision_filter(&safe_consL, &safe_consR);

		// Boucle de controle donne consigne de tension
		controlleurL.erreur = safe_consL - speedL;
		controlleurR.erreur = safe_consR - speedR;

		cons_tensionL = pi_controller(&controlleurL);
		cons_tensionR = pi_controller(&controlleurR);

		// Conversion de consigne de tension en duty [-100, 100]
		dutyL = (int32_t)(100.0f * cons_tensionL / VCC);

		if (dutyL < -100) {
			dutyL = -100;
		} else if (dutyL > 100) {
			dutyL = 100;
		}

		dutyR = (int32_t)(100.0f * cons_tensionR / VCC);

		if (dutyR < -100) {
			dutyR = -100;
		} else if (dutyR > 100) {
			dutyR = 100;
		}

		// Set de duty valeurs entre [0, 200]
		motorLeft_SetDuty(dutyL+100);
		motorRight_SetDuty(dutyR+100);

		controlleurL.prev_erreur = controlleurL.erreur;
		controlleurR.prev_erreur = controlleurR.erreur;

		vTaskDelayUntil(&xLastWakeTime, xPeriod);
	}
}

void task_captIR(void *pvParameters) {
	int distancesRaw[2] = {0};

	TickType_t xLastWakeTime = xTaskGetTickCount();
	const TickType_t xPeriod = pdMS_TO_TICKS(20);

	message_t msg_tx = {0};

	static const colisions_e ir_flags[2] = { COLISION_GAUCHE, COLISION_DROITE };
	static const char ir_cmds_on[2]      = { 'L', 'R' };
	static const char ir_cmds_off[2]     = { 'l', 'r' };

	while (1) {
		captDistIR_Get(distancesRaw);

		distancesIR[0] = distancesIR[0] + ALPHA_IIR * (distancesRaw[0] - distancesIR[0]);
		distancesIR[1] = distancesIR[1] + ALPHA_IIR * (distancesRaw[1] - distancesIR[1]);

		// Verification d'obstacle avec histeresis sans muter le seuil de base stop_distances[]
		for (int i = 0; i < 2; i++) {
			int thresh = stop_distances[i];
			if (distancesIR[i] > thresh && !(obstacles & ir_flags[i])) {
				obstacles |= ir_flags[i];
				msg_tx.command = ir_cmds_on[i];
				xQueueSend(hqDistance, &msg_tx, 100);
			} else if (distancesIR[i] < (thresh - IR_HIST) && (obstacles & ir_flags[i])) {
				obstacles &= ~ir_flags[i];
				msg_tx.command = ir_cmds_off[i];
				xQueueSend(hqDistance, &msg_tx, 100);
			}
		}

		vTaskDelayUntil(&xLastWakeTime, xPeriod);
	}
}

void task_vl53(void *pvParameters) {
	TickType_t xLastWakeTime = xTaskGetTickCount();
	const TickType_t xPeriod = pdMS_TO_TICKS(20);

	message_t msg_tx = {0};

	while (1) {
		// Attendre liberation de bus I2C
		xSemaphoreTake(hsI2C, portMAX_DELAY);

		distanceVL53 = VL53L0X_readRangeContinuousMillimeters();

		// Liberation de bus I2C
		xSemaphoreGive(hsI2C);

		int thresh_back = stop_distances[2];

		if (distanceVL53 < thresh_back && !(obstacles & COLISION_ARRIERE)) {
			obstacles |= COLISION_ARRIERE;
			msg_tx.command = 'A';
			xQueueSend(hqDistance, &msg_tx, 100);
		} else if (distanceVL53 > (thresh_back + VL53_HIST) && (obstacles & COLISION_ARRIERE)) {
			obstacles &= ~COLISION_ARRIERE;
			msg_tx.command = 'a';
			xQueueSend(hqDistance, &msg_tx, 100);
		}

		vTaskDelayUntil(&xLastWakeTime, xPeriod);
	}
}

char* getModeString(modes_e mode) {
	switch (mode) {
		case MANUEL:
			return "Manuel  ";
		case RANDOM:
			return "Random  ";
		case TRACKING:
			return "Tracking";
		default:
			return "None";
	}
}

void writeMode(const char *mode) {
	groveLCD_setCursor(0,0);
	groveLCD_term_printf(mode);
}

void task_EcranLCD(void *pvParameters) {
	char *aEcrire;

	aEcrire = getModeString(mode);
	xSemaphoreTake(hsI2C, portMAX_DELAY);
	writeMode(aEcrire);
	xSemaphoreGive(hsI2C);
	while (1) {
		// Attendre actualisation de mode
		xSemaphoreTake(hsMode, portMAX_DELAY);
		// Attendre liberation de bus I2C
		xSemaphoreTake(hsI2C, portMAX_DELAY);

		aEcrire = getModeString(mode);
		writeMode(aEcrire);

		// Liberation de bus I2C
		xSemaphoreGive(hsI2C);
	}
}

typedef enum {
	RAND_FORWARD = 0,
	RAND_BACKWARD,
	RAND_TURN
} random_state_e;

static uint32_t rand_next(void) {
	static uint32_t rng_state = 0;
	if (rng_state == 0) {
		rng_state = (uint32_t)xTaskGetTickCount() ^ 0xA5A55A5Au;
		if (rng_state == 0) {
			rng_state = 1u;
		}
	}
	rng_state ^= rng_state << 13;
	rng_state ^= rng_state >> 17;
	rng_state ^= rng_state << 5;
	return rng_state;
}

static uint16_t ms_to_ctrl_ticks(uint32_t min_ms, uint32_t span_ms) {
	uint32_t ms = min_ms + (span_ms > 0u ? (rand_next() % (span_ms + 1u)) : 0u);
	return (uint16_t)(ms / TS_MS);
}

static void apply_random_navigation(int16_t *speedL_cmd, int16_t *speedR_cmd, uint8_t reset) {
	static random_state_e state = RAND_FORWARD;
	static uint16_t state_ticks = 0;
	static int8_t turn_dir = 1; // +1: giro a la derecha, -1: giro a la izquierda

	if (reset) {
		state = RAND_FORWARD;
		state_ticks = 0;
		return;
	}

	const int16_t base_speed = (cmd_max_speed > 0) ? (int16_t)cmd_max_speed : RANDOM_DEFAULT_SPEED;
	const uint8_t left_blocked  = (obstacles & COLISION_GAUCHE) != 0;
	const uint8_t right_blocked = (obstacles & COLISION_DROITE) != 0;
	const uint8_t front_blocked = left_blocked || right_blocked;
	const uint8_t back_blocked  = (obstacles & COLISION_ARRIERE) != 0;

	switch (state) {
		case RAND_FORWARD:
			if (front_blocked) {
				if (left_blocked && !right_blocked) {
					turn_dir = 1;
				} else if (right_blocked && !left_blocked) {
					turn_dir = -1;
				} else {
					turn_dir = (rand_next() & 1u) ? 1 : -1;
				}

				if (left_blocked && right_blocked && !back_blocked) {
					state = RAND_BACKWARD;
					state_ticks = ms_to_ctrl_ticks(350u, 0u);
					*speedL_cmd = (int16_t)(-base_speed);
					*speedR_cmd = (int16_t)(-base_speed);
				} else {
					state = RAND_TURN;
					state_ticks = ms_to_ctrl_ticks(400u, 400u);
					*speedL_cmd = (int16_t)(turn_dir * base_speed);
					*speedR_cmd = (int16_t)(-turn_dir * base_speed);
				}
			} else {
				if (state_ticks == 0) {
					state_ticks = ms_to_ctrl_ticks(2000u, 2000u);
				}
				state_ticks--;
				if (state_ticks == 0) {
					turn_dir = (rand_next() & 1u) ? 1 : -1;
					state = RAND_TURN;
					state_ticks = ms_to_ctrl_ticks(250u, 350u);
					*speedL_cmd = (int16_t)(turn_dir * base_speed);
					*speedR_cmd = (int16_t)(-turn_dir * base_speed);
				} else {
					*speedL_cmd = base_speed;
					*speedR_cmd = base_speed;
				}
			}
			break;

		case RAND_BACKWARD:
			if (back_blocked || state_ticks == 0) {
				state = RAND_TURN;
				state_ticks = ms_to_ctrl_ticks(450u, 450u);
				*speedL_cmd = (int16_t)(turn_dir * base_speed);
				*speedR_cmd = (int16_t)(-turn_dir * base_speed);
			} else {
				state_ticks--;
				*speedL_cmd = (int16_t)(-base_speed);
				*speedR_cmd = (int16_t)(-base_speed);
			}
			break;

		case RAND_TURN:
		default:
			if (state_ticks > 0) {
				state_ticks--;
				*speedL_cmd = (int16_t)(turn_dir * base_speed);
				*speedR_cmd = (int16_t)(-turn_dir * base_speed);
			} else if (front_blocked) {
				*speedL_cmd = (int16_t)(turn_dir * base_speed);
				*speedR_cmd = (int16_t)(-turn_dir * base_speed);
			} else {
				state = RAND_FORWARD;
				state_ticks = ms_to_ctrl_ticks(2000u, 2000u);
				*speedL_cmd = base_speed;
				*speedR_cmd = base_speed;
			}
			break;
	}
}

static void apply_collision_filter(int16_t *speedL_cmd, int16_t *speedR_cmd) {
	if (mode == RANDOM) {
		apply_random_navigation(speedL_cmd, speedR_cmd, 0u);
		return;
	}

	// Reset de mouvements random quand on n'est pas au mode RANDOM pour ne pas reprendre un mouvement anterieur
	apply_random_navigation(speedL_cmd, speedR_cmd, 1u);

    *speedL_cmd = cons_speedL;
    *speedR_cmd = cons_speedR;

    const uint8_t front_blocked = (obstacles & (COLISION_GAUCHE | COLISION_DROITE)) != 0;
    const uint8_t back_blocked  = (obstacles & COLISION_ARRIERE) != 0;

	switch (cmd_dir) {
		case DIR_FORWARD:
		case DIR_FORLEFT:
		case DIR_FORRIGHT:
			if (front_blocked) {
					*speedL_cmd = 0;
					*speedR_cmd = 0;
			}
			break;

		case DIR_BACKWARD:
		case DIR_BACKLEFT:
		case DIR_BACKRIGHT:
			if (back_blocked) {
				*speedL_cmd = 0;
				*speedR_cmd = 0;
			}
			break;

		case DIR_LEFT:
		case DIR_RIGHT:
			break;

		case DIR_STOP:
		default:
			*speedL_cmd = 0;
			*speedR_cmd = 0;
			break;
	}
}


/* USER CODE END Application */

