#include "main.h"
#include "motorCommand.h"
#include "quadEncoder.h"
#include "captDistIR.h"
#include "VL53L0X.h"
#include "groveLCD.h"

#define ARRAY_LEN 100
#define SAMPLING_PERIOD_ms 5
#define FIND_MOTOR_INIT_POS 1

//################################################
#define EX1 1
#define EX2 2
#define EX3 3
#define EX4 4

#define SYNCHRO_EX EX4
//################################################
//################################################
// PARAMETRE A MODIFIER EN FONCTION DU N° ROBOT
#define ROS_DOMAIN_ID 10
//################################################
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;
extern DMA_HandleTypeDef hdma_usart1_rx;
extern DMA_HandleTypeDef hdma_usart1_tx;
extern DMA_HandleTypeDef hdma_usart2_rx;
extern DMA_HandleTypeDef hdma_usart2_tx;

extern I2C_HandleTypeDef hi2c1;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 3000 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

// Déclaration des objets synchronisants !! Ne pas oublier de les créer
SemaphoreHandle_t hsI2C = NULL;
SemaphoreHandle_t hsMode = NULL;
QueueHandle_t qh = NULL;
QueueHandle_t hqDistance = NULL;

void SystemClock_Config(void);
void microros_task(void *argument);

int Left_first_index_reached = 0;
int Right_first_index_reached = 0;

//========================================================================
#if SYNCHRO_EX == EX1

int tab_speed[100];

static void task_A(void *pvParameters)
{
int speed=0;
static int i = 0;

	for (;;)
	{
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, 1);

		mes_vl53 = VL53L0X_readRangeContinuousMillimeters();

		motorLeft_SetDuty(150);
		speed = quadEncoder_GetSpeedL();

		if (i < 100)
		{
		tab_speed[i]= speed;
		i++;
		}

		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, 0);
		vTaskDelay(5);
	}
}

static void task_B(void *pvParameters)
{
int i=0;

for (;;)
	{
		i++;
		vTaskDelay(1);
	}
}
//========================================================
#elif SYNCHRO_EX == EX2

static void task_C( void *pvParameters )
{
	for (;;)
	{
		 printf("TASK C \n\r");
		xSemaphoreTake( xSemaphore, portMAX_DELAY );
	}
}

static void task_D( void *pvParameters )
{
	for (;;)
	{
		 printf("TASK D \n\r");
		xSemaphoreGive( xSemaphore );
	}
}

//========================================================
#elif SYNCHRO_EX == EX3

static void task_E( void *pvParameters )
{
	struct AMessage pxMessage;
	pxMessage.command='a';
	pxMessage.data=10;
	vTaskDelay(1000);
	for (;;)
	{
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, 1);
	    printf("TASK E \r\n");
		xQueueSend( qh, ( void * ) &pxMessage,  portMAX_DELAY );
		xSemaphoreTake( xSemaphore, portMAX_DELAY );

		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, 0);
		vTaskDelay(SAMPLING_PERIOD_ms);
	}
}

static void task_F(void *pvParameters)
{
	struct AMessage pxRxedMessage;

	for (;;)
	{
		xQueueReceive( qh,  &( pxRxedMessage ) , portMAX_DELAY );
		 printf("TASK F \r\n");
		xSemaphoreGive( xSemaphore );
	}
}
#endif

//=========================================================================
int main(void)
{
  int ret=0;

  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_I2C1_Init();

  motorCommand_Init();
  quadEncoder_Init();
  captDistIR_Init();

  uart_receive_dma(&huart2);

  HAL_Delay(500);

  // Affichage via UART2 sur Terminal série $ minicom -D /dev/ttyACM0
  printf("hello\r\n"); // REM : ne pas oublier le \n

  VL53L0X_init();

  ret = VL53L0X_validateInterface();
  if(ret ==0)
  {
	  printf("VL53L0X OK\r\n");
  }
  else
  {
	  printf("!! PROBLEME VL53L0X !!\r\n");
  }
  VL53L0X_startContinuous(0);

  int a, b;
  groveLCD_begin(16,2,0); // !! cette fonction prend du temps
  HAL_Delay(100);
  groveLCD_setCursor(0,0);
  //groveLCD_display();
  /*a=5; b=2;

  groveLCD_term_printf("%d+%d=%d",a,b,a+b);
  groveLCD_setCursor(0,0);
  groveLCD_term_printf("GAUCHE");
  groveLCD_setCursor(0,1);
  groveLCD_term_printf("DESSOUS");
  groveLCD_setCursor(8, 0);
  groveLCD_term_printf("DROIT");
  groveLCD_setCursor(8, 1);
  groveLCD_term_printf("DESSOUS");
*/

  HAL_Delay(50);

#if FIND_MOTOR_INIT_POS

  int16_t speed=0;
// RECHERCHE DE LA POSITION INITIALE ( 1er signal 'index' du capteur )
// Evite une erreur pour une mesure de vitesse 
	Left_first_index_reached = 0;
	 while( Left_first_index_reached != 1 )
	 {
		motorLeft_SetDuty(130);
		HAL_Delay(SAMPLING_PERIOD_ms);
		speed = quadEncoder_GetSpeedL();
	 }

	Right_first_index_reached = 0;
	 while( Right_first_index_reached != 1 )
	 {
		motorRight_SetDuty(130);
		HAL_Delay(SAMPLING_PERIOD_ms);
		speed = quadEncoder_GetSpeedR();
	 }

	 motorLeft_SetDuty(100);
	 motorRight_SetDuty(100);
	 HAL_Delay(200);

	 speed = quadEncoder_GetSpeedL();
	 speed = quadEncoder_GetSpeedR();
#endif

  osKernelInitialize();

  xTaskCreate( microros_task, ( const portCHAR * ) "microros_task", 3000 /* stack size */, NULL,  24, NULL );
#if SYNCHRO_EX == EX1
	xTaskCreate( task_A, ( const portCHAR * ) "task A", 128 /* stack size */, NULL, 26, NULL );
	xTaskCreate( task_B, ( const portCHAR * ) "task B", 128 /* stack size */, NULL, 25, NULL );
#elif SYNCHRO_EX == EX2
	xTaskCreate( task_C, ( signed portCHAR * ) "task C", 128 /* stack size */, NULL, 28, NULL );
	xTaskCreate( task_D, ( signed portCHAR * ) "task D", 128 /* stack size */, NULL, 27, NULL );
#elif SYNCHRO_EX == EX3
	xTaskCreate( task_E, ( signed portCHAR * ) "task E", 128 /* stack size */, NULL, 30, NULL );
	xTaskCreate( task_F, ( signed portCHAR * ) "task F", 128 /* stack size */, NULL, 29, NULL );
#endif

	vSemaphoreCreateBinary(hsI2C);

	vSemaphoreCreateBinary(hsMode);
	xSemaphoreTake(hsMode, portMAX_DELAY);

	qh = xQueueCreate( 1, sizeof( struct AMessage ) );
	// Elements a consomer dans tache de controle du moteurs, comportement en fontion de mode
	hqDistance = xQueueCreate(5, sizeof(struct AMessage));

	init_tasks();

  osKernelStart();

  while (1)
  {}

}
//=========================================================================
bool cubemx_transport_open(struct uxrCustomTransport * transport);
bool cubemx_transport_close(struct uxrCustomTransport * transport);
size_t cubemx_transport_write(struct uxrCustomTransport* transport, const uint8_t * buf, size_t len, uint8_t * err);
size_t cubemx_transport_read(struct uxrCustomTransport* transport, uint8_t* buf, size_t len, int timeout, uint8_t* err);

void * microros_allocate(size_t size, void * state);
void microros_deallocate(void * pointer, void * state);
void * microros_reallocate(void * pointer, size_t size, void * state);
void * microros_zero_allocate(size_t number_of_elements, size_t size_of_element, void * state);

static int32_t cmd_max_speed = 0;
volatile move_dir_e cmd_dir = DIR_STOP;

static void update_wheel_setpoints(void)
{
  switch (cmd_dir) {
	case DIR_FORWARD:
	  cons_speedL = (int16_t)cmd_max_speed;
	  cons_speedR = (int16_t)cmd_max_speed;
	  break;
	case DIR_BACKWARD:
	  cons_speedL = (int16_t)(-cmd_max_speed);
	  cons_speedR = (int16_t)(-cmd_max_speed);
	  break;
	case DIR_LEFT:
	  cons_speedL = (int16_t)(-cmd_max_speed);
	  cons_speedR = (int16_t)cmd_max_speed;
	  break;
	case DIR_RIGHT:
	  cons_speedL = (int16_t)cmd_max_speed;
	  cons_speedR = (int16_t)(-cmd_max_speed);
	  break;
	case DIR_FORRIGHT:
	  cons_speedL = (int16_t)cmd_max_speed;
	  cons_speedR = (int16_t)(cmd_max_speed * TURNING_RATIO);
	  break;
	case DIR_FORLEFT:
		  cons_speedL = (int16_t)(cmd_max_speed * TURNING_RATIO);
		  cons_speedR = (int16_t)cmd_max_speed;
		  break;
	case DIR_BACKLEFT:
		  cons_speedL = (int16_t)(-cmd_max_speed * TURNING_RATIO);
		  cons_speedR = (int16_t)(-cmd_max_speed);
		  break;
	case DIR_BACKRIGHT:
		  cons_speedL = (int16_t)(-cmd_max_speed);
		  cons_speedR = (int16_t)(-cmd_max_speed * TURNING_RATIO);
		  break;
	case DIR_STOP:
	default:
	  cons_speedL = 0;
	  cons_speedR = 0;
	  break;
  }
}

void speed_callback(const void * msgin)
{
  const std_msgs__msg__Int32 * msg = (const std_msgs__msg__Int32 *)msgin;
  cmd_max_speed = (int32_t)(msg->data * R);
  update_wheel_setpoints();
}

void move_callback(const void * msgin)
{
  const std_msgs__msg__String * msg = (const std_msgs__msg__String *)msgin;
  const char * s = msg->data.data;

  switch (*s) {
	  case 'f':
		  cmd_dir = DIR_FORWARD;
		  break;

	  case 'b':
	  		  cmd_dir = DIR_BACKWARD;
	  		  break;

	  case 'l':
	  		  cmd_dir = DIR_LEFT;
	  		  break;

	  case 'r':
	  		  cmd_dir = DIR_RIGHT;
	  		  break;

	  case 'q':
	  		  cmd_dir = DIR_FORLEFT;
	  		  break;

	  case 'e':
	  		  cmd_dir = DIR_FORRIGHT;
	  		  break;

	  case 'z':
	  		  cmd_dir = DIR_BACKLEFT;
	  		  break;

	  case 'x':
	  		  cmd_dir = DIR_BACKRIGHT;
	  		  break;

	  case 's':
	  default:
		  cmd_dir = DIR_STOP;
		  break;

  }
  update_wheel_setpoints();
}

void mode_callback(const void * msgin)
{
  const std_msgs__msg__Int32 * msg = (const std_msgs__msg__Int32 *)msgin;
  if (msg->data >= MANUEL && msg->data <= TRACKING) {
	mode = (modes_e)msg->data;
	xSemaphoreGive(hsMode);
  }
}

void stop_dist_callback(const void * msgin)
{
  const std_msgs__msg__Int32MultiArray * msg = (const std_msgs__msg__Int32MultiArray *)msgin;

  if (msg->data.data != NULL && msg->data.size >= 3) {
	int32_t vl_back = msg->data.data[0];
	int32_t ir_l    = msg->data.data[1];
	int32_t ir_r    = msg->data.data[2];

	if (ir_l >= IR_HIST && ir_l <= 4095 &&
		ir_r >= IR_HIST && ir_r <= 4095 &&
		vl_back >= 0 && vl_back <= 2000) {
	  taskENTER_CRITICAL();
	  stop_distances[0] = (int)ir_l;
	  stop_distances[1] = (int)ir_r;
	  stop_distances[2] = (int)vl_back;
	  taskEXIT_CRITICAL();
	}
  }
}

void microros_task(void *argument)
{
  rmw_uros_set_custom_transport( true, (void *) &huart1, cubemx_transport_open,  cubemx_transport_close,  cubemx_transport_write, cubemx_transport_read);

  rcl_allocator_t freeRTOS_allocator = rcutils_get_zero_initialized_allocator();
  freeRTOS_allocator.allocate = microros_allocate;
  freeRTOS_allocator.deallocate = microros_deallocate;
  freeRTOS_allocator.reallocate = microros_reallocate;
  freeRTOS_allocator.zero_allocate =  microros_zero_allocate;

  if (!rcutils_set_default_allocator(&freeRTOS_allocator)) {
      printf("Error on default allocators (line %d)\n", __LINE__);
  }

  // micro-ROS app
  rclc_support_t support;
  rcl_allocator_t allocator;
  allocator = rcl_get_default_allocator();

  // create node
  rcl_node_t node;
  rcl_node_options_t node_ops = rcl_node_get_default_options();
  rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
  rcl_init_options_init(&init_options, allocator);
  rcl_init_options_set_domain_id(&init_options, ROS_DOMAIN_ID);

  rclc_support_init_with_options(&support, 0, NULL, &init_options, &allocator);
  rclc_node_init_default(&node, "STM32_Node","", &support);

  // create publisher
  rcl_publisher_t pub_speedL = rcl_get_zero_initialized_publisher();
  rcl_publisher_t pub_speedR = rcl_get_zero_initialized_publisher();
  rcl_publisher_t pub_obstacle = rcl_get_zero_initialized_publisher();

  std_msgs__msg__Int32 speedL_msg = {0};
  std_msgs__msg__Int32 speedR_msg = {0};
  std_msgs__msg__Int32 obstacle_msg = {0};
  rclc_publisher_init_default(&pub_speedL, &node,
	ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32), "/sensor/rpm_left");
  rclc_publisher_init_default(&pub_speedR, &node,
	ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32), "/sensor/rpm_right");
  rclc_publisher_init_default(&pub_obstacle, &node,
	ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32), "/sensor/obstacle");

  // create subscriber
  rcl_subscription_t sub_speed     = rcl_get_zero_initialized_subscription();
  rcl_subscription_t sub_move      = rcl_get_zero_initialized_subscription();
  rcl_subscription_t sub_mode      = rcl_get_zero_initialized_subscription();
  rcl_subscription_t sub_stop_dist = rcl_get_zero_initialized_subscription();
  std_msgs__msg__Int32 speed_cmd_msg              = {0};
  std_msgs__msg__String move_cmd_msg              = {0};
  std_msgs__msg__Int32 mode_cmd_msg               = {0};
  std_msgs__msg__Int32MultiArray stop_dist_cmd_msg = {0};

  move_cmd_msg.data.data = (char *)malloc(ARRAY_LEN * sizeof(char));
  move_cmd_msg.data.size = 0;
  move_cmd_msg.data.capacity = ARRAY_LEN;

  stop_dist_cmd_msg.data.data = (int32_t *)malloc(3 * sizeof(int32_t));
  stop_dist_cmd_msg.data.size = 0;
  stop_dist_cmd_msg.data.capacity = (stop_dist_cmd_msg.data.data != NULL) ? 3 : 0;

  rcl_ret_t rc = rclc_subscription_init_default(&sub_speed, &node,
	ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32), "/command/speed");

  if (rc != RCL_RET_OK) {
	printf("Error sub_speed: %d\r\n", (int)rc);
  }

  vTaskDelay(pdMS_TO_TICKS(1));

  rc = rclc_subscription_init_default(&sub_move, &node,
	ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "/command/move");

  if (rc != RCL_RET_OK) {
  	printf("Error sub_move: %d\r\n", (int)rc);
  }

  vTaskDelay(pdMS_TO_TICKS(1));

  rc = rclc_subscription_init_default(&sub_mode, &node,
	ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32), "/command/mode");

  if (rc != RCL_RET_OK) {
  	printf("Error sub_node: %d\r\n", (int)rc);
  }

  vTaskDelay(pdMS_TO_TICKS(1));

  rc = rclc_subscription_init_default(&sub_stop_dist, &node,
	ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray), "/command/obstacle_threshold");

  if (rc != RCL_RET_OK) {
	printf("Error sub_stop_dist: %d\r\n", (int)rc);
  }

  vTaskDelay(pdMS_TO_TICKS(1));

  // Add subscription to the executor
  rclc_executor_t executor;
  rclc_executor_init(&executor, &support.context, 4, &allocator); // ! 'NUMBER OF HANDLES' A MODIFIER EN FONCTION DU NOMBRE DE TOPICS
  rclc_executor_add_subscription(&executor, &sub_speed,     &speed_cmd_msg,     &speed_callback,     ON_NEW_DATA);
  rclc_executor_add_subscription(&executor, &sub_move,      &move_cmd_msg,      &move_callback,      ON_NEW_DATA);
  rclc_executor_add_subscription(&executor, &sub_mode,      &mode_cmd_msg,      &mode_callback,      ON_NEW_DATA);
  rclc_executor_add_subscription(&executor, &sub_stop_dist, &stop_dist_cmd_msg, &stop_dist_callback, ON_NEW_DATA);

  printf("\r\nMicroROS ready\r\n");

  for(;;)
  {
	  //printf("uRos\r\n");
	  // Decomenter pour uriliser avec UART
	  //xQueueReceive(qh, &msg_rx, portMAX_DELAY);

	  speedL_msg.data = (int32_t)speedL;
	  speedR_msg.data = (int32_t)speedR;
	  obstacle_msg.data = obstacles;

	  rcl_publish(&pub_speedL, &speedL_msg, NULL);
	  rcl_publish(&pub_speedR, &speedR_msg, NULL);
	  rcl_publish(&pub_obstacle, &obstacle_msg, NULL);

	  // Decomenter pour utilisation avec ROS
	  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
	  vTaskDelay(pdMS_TO_TICKS(50));
  }
}
//=========================================================================
/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM1 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM4)
  {
    HAL_IncTick();
  }
}
//=========================================================================
void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {}
}
//=========================================================================
#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
