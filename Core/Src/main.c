/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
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
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <ctype.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
  GPIO_TypeDef *dir_port;
  uint16_t dir_pin;
  uint8_t dir_inverted;
  GPIO_TypeDef *en_port;
  uint16_t en_pin;
  uint32_t pwm_channel;
} MotorConfig_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define PWM_PERIOD_TICKS             399U
#define UART_RX_LINE_SIZE            32U
#define UART_RX_IDLE_TIMEOUT_MS      120U
#define DEFAULT_SPEED_PERCENT        40U
#define MOTOR_RAMP_UPDATE_MS         20U
#define MOTOR_RAMP_STEP_PERCENT      2
#define RAMP_DEBUG_LOG_MS            100U

#define MOTOR_ENABLE_ACTIVE_STATE    GPIO_PIN_RESET
#define MOTOR_ENABLE_INACTIVE_STATE  GPIO_PIN_SET
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim3;
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
static const MotorConfig_t motor_left = {
    .dir_port = M1_DIR_GPIO_Port,
    .dir_pin = M1_DIR_Pin,
    .dir_inverted = 0U,
    .en_port = M1_EN_N_GPIO_Port,
    .en_pin = M1_EN_N_Pin,
    .pwm_channel = TIM_CHANNEL_1};

static const MotorConfig_t motor_right = {
    .dir_port = M2_DIR_GPIO_Port,
    .dir_pin = M2_DIR_Pin,
    .dir_inverted = 1U,
    .en_port = M2_EN_N_GPIO_Port,
    .en_pin = M2_EN_N_Pin,
    .pwm_channel = TIM_CHANNEL_2};

static uint8_t default_speed_percent = DEFAULT_SPEED_PERCENT;
static int16_t target_left_percent = 0;
static int16_t target_right_percent = 0;
static int16_t current_left_percent = 0;
static int16_t current_right_percent = 0;
static uint32_t ramp_last_tick = 0U;
static uint32_t ramp_debug_last_tick = 0U;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);
/* USER CODE BEGIN PFP */
static void BT_Send(const char *text);
static void BT_Sendf(const char *fmt, ...);
static void DBG_Send(const char *text);
static void DBG_Sendf(const char *fmt, ...);
static void BT_PrintHelp(void);
static uint8_t ClampPercent(int32_t value);
static int16_t ClampSignedPercent(int32_t value);
static int16_t RampStepToTarget(int16_t current, int16_t target, uint8_t step);
static void Motor_ApplyPercent(const MotorConfig_t *motor, int16_t signed_percent);
static void Motion_SetTarget(const MotorConfig_t *motor, int16_t signed_percent);
static void Motion_SetTargets(int16_t left_signed_percent, int16_t right_signed_percent);
static void Motion_Service(void);
static void Motor_StopAll(void);
static void DriveByCommand(char cmd, uint8_t speed_percent);
static void Process_Command(char *line);
static void BT_Service(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void BT_Send(const char *text)
{
  HAL_UART_Transmit(&huart1, (uint8_t *)text, (uint16_t)strlen(text), HAL_MAX_DELAY);
}

static void BT_Sendf(const char *fmt, ...)
{
  char buffer[96];
  va_list args;

  va_start(args, fmt);
  vsnprintf(buffer, sizeof(buffer), fmt, args);
  va_end(args);

  BT_Send(buffer);
}

static void DBG_Send(const char *text)
{
  HAL_UART_Transmit(&huart2, (uint8_t *)text, (uint16_t)strlen(text), HAL_MAX_DELAY);
}

static void DBG_Sendf(const char *fmt, ...)
{
  char buffer[96];
  va_list args;

  va_start(args, fmt);
  vsnprintf(buffer, sizeof(buffer), fmt, args);
  va_end(args);

  DBG_Send(buffer);
}

static void BT_PrintHelp(void)
{
  BT_Send("Commands:\r\n");
  BT_Send("  F [0~100]   : Forward (both motors)\r\n");
  BT_Send("  B [0~100]   : Backward (both motors)\r\n");
  BT_Send("  L [0~100]   : Rotate left\r\n");
  BT_Send("  R [0~100]   : Rotate right\r\n");
  BT_Send("  S or STOP   : Stop both motors\r\n");
  BT_Send("  M1 [-100~100] : Left motor percent (+/- dir)\r\n");
  BT_Send("  M2 [-100~100] : Right motor percent (+/- dir)\r\n");
  BT_Send("  BOTH [-100~100] : Both motor percent (+/- dir)\r\n");
  BT_Send("  SPD [0~100] : Default speed for F/B/L/R\r\n");
  BT_Send("  Note: Soft start/stop ramp is enabled\r\n");
}

static uint8_t ClampPercent(int32_t value)
{
  if (value < 0)
  {
    return 0U;
  }
  if (value > 100)
  {
    return 100U;
  }
  return (uint8_t)value;
}

static int16_t ClampSignedPercent(int32_t value)
{
  if (value < -100)
  {
    return -100;
  }
  if (value > 100)
  {
    return 100;
  }
  return (int16_t)value;
}

static int16_t RampStepToTarget(int16_t current, int16_t target, uint8_t step)
{
  if (current < target)
  {
    current += (int16_t)step;
    if (current > target)
    {
      current = target;
    }
  }
  else if (current > target)
  {
    current -= (int16_t)step;
    if (current < target)
    {
      current = target;
    }
  }
  return current;
}

static void Motor_ApplyPercent(const MotorConfig_t *motor, int16_t signed_percent)
{
  uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim3);
  uint32_t abs_percent;
  uint32_t compare;
  GPIO_PinState dir_state;

  signed_percent = ClampSignedPercent(signed_percent);

  if (signed_percent == 0)
  {
    __HAL_TIM_SET_COMPARE(&htim3, motor->pwm_channel, 0U);
    HAL_GPIO_WritePin(motor->en_port, motor->en_pin, MOTOR_ENABLE_INACTIVE_STATE);
    return;
  }

  if (signed_percent > 0)
  {
    dir_state = GPIO_PIN_SET;
    abs_percent = (uint32_t)signed_percent;
  }
  else
  {
    dir_state = GPIO_PIN_RESET;
    abs_percent = (uint32_t)(-signed_percent);
  }

  if (motor->dir_inverted != 0U)
  {
    dir_state = (dir_state == GPIO_PIN_SET) ? GPIO_PIN_RESET : GPIO_PIN_SET;
  }
  HAL_GPIO_WritePin(motor->dir_port, motor->dir_pin, dir_state);

  compare = (abs_percent * (period + 1U)) / 100U;
  if (compare > period)
  {
    compare = period;
  }

  __HAL_TIM_SET_COMPARE(&htim3, motor->pwm_channel, compare);
  HAL_GPIO_WritePin(motor->en_port, motor->en_pin, MOTOR_ENABLE_ACTIVE_STATE);
}

static void Motion_SetTarget(const MotorConfig_t *motor, int16_t signed_percent)
{
  signed_percent = ClampSignedPercent(signed_percent);

  if (motor == &motor_left)
  {
    target_left_percent = signed_percent;
  }
  else if (motor == &motor_right)
  {
    target_right_percent = signed_percent;
  }

  DBG_Sendf("[TARGET] L=%d R=%d\r\n", (int)target_left_percent, (int)target_right_percent);
}

static void Motion_SetTargets(int16_t left_signed_percent, int16_t right_signed_percent)
{
  target_left_percent = ClampSignedPercent(left_signed_percent);
  target_right_percent = ClampSignedPercent(right_signed_percent);
  DBG_Sendf("[TARGET] L=%d R=%d\r\n", (int)target_left_percent, (int)target_right_percent);
}

static void Motion_Service(void)
{
  uint32_t now = HAL_GetTick();
  int16_t next_left;
  int16_t next_right;
  uint8_t changed = 0U;

  if ((now - ramp_last_tick) < MOTOR_RAMP_UPDATE_MS)
  {
    return;
  }
  ramp_last_tick = now;

  next_left = RampStepToTarget(current_left_percent, target_left_percent, MOTOR_RAMP_STEP_PERCENT);
  next_right = RampStepToTarget(current_right_percent, target_right_percent, MOTOR_RAMP_STEP_PERCENT);

  if (next_left != current_left_percent)
  {
    current_left_percent = next_left;
    Motor_ApplyPercent(&motor_left, current_left_percent);
    changed = 1U;
  }

  if (next_right != current_right_percent)
  {
    current_right_percent = next_right;
    Motor_ApplyPercent(&motor_right, current_right_percent);
    changed = 1U;
  }

  if ((changed != 0U) && ((now - ramp_debug_last_tick) >= RAMP_DEBUG_LOG_MS))
  {
    ramp_debug_last_tick = now;
    DBG_Sendf("[RAMP] L:%d/%d R:%d/%d\r\n",
              (int)current_left_percent, (int)target_left_percent,
              (int)current_right_percent, (int)target_right_percent);
  }
}

static void Motor_StopAll(void)
{
  Motion_SetTargets(0, 0);
}

static void DriveByCommand(char cmd, uint8_t speed_percent)
{
  speed_percent = ClampPercent((int32_t)speed_percent);

  switch (cmd)
  {
  case 'F':
    Motion_SetTargets((int16_t)speed_percent, (int16_t)speed_percent);
    break;

  case 'B':
    Motion_SetTargets((int16_t)(-((int16_t)speed_percent)), (int16_t)(-((int16_t)speed_percent)));
    break;

  case 'L':
    Motion_SetTargets((int16_t)(-((int16_t)speed_percent)), (int16_t)speed_percent);
    break;

  case 'R':
    Motion_SetTargets((int16_t)speed_percent, (int16_t)(-((int16_t)speed_percent)));
    break;

  default:
    Motor_StopAll();
    break;
  }
}

static void Process_Command(char *line)
{
  int value;

  while ((*line == ' ') || (*line == '\t'))
  {
    line++;
  }

  if (*line == '\0')
  {
    return;
  }

  for (char *p = line; *p != '\0'; p++)
  {
    *p = (char)toupper((unsigned char)*p);
  }

  if ((strcmp(line, "S") == 0) || (strcmp(line, "STOP") == 0))
  {
    Motor_StopAll();
    BT_Send("OK STOP\r\n");
    return;
  }

  if (strcmp(line, "0") == 0)
  {
    Motor_StopAll();
    BT_Send("OK STOP(0)\r\n");
    return;
  }

  if ((strcmp(line, "H") == 0) || (strcmp(line, "HELP") == 0))
  {
    BT_PrintHelp();
    return;
  }

  if (sscanf(line, "SPD %d", &value) == 1)
  {
    default_speed_percent = ClampPercent(value);
    BT_Sendf("OK SPD %u\r\n", (unsigned int)default_speed_percent);
    return;
  }

  if (sscanf(line, "M1 %d", &value) == 1)
  {
    int16_t speed = ClampSignedPercent(value);
    Motion_SetTarget(&motor_left, speed);
    BT_Sendf("OK M1 %d\r\n", (int)speed);
    return;
  }

  if (sscanf(line, "M2 %d", &value) == 1)
  {
    int16_t speed = ClampSignedPercent(value);
    Motion_SetTarget(&motor_right, speed);
    BT_Sendf("OK M2 %d\r\n", (int)speed);
    return;
  }

  if (sscanf(line, "BOTH %d", &value) == 1)
  {
    int16_t speed = ClampSignedPercent(value);
    Motion_SetTargets(speed, speed);
    BT_Sendf("OK BOTH %d\r\n", (int)speed);
    return;
  }

  if ((line[0] == 'F') || (line[0] == 'B') || (line[0] == 'L') || (line[0] == 'R'))
  {
    uint8_t speed = default_speed_percent;
    char *arg = &line[1];

    while ((*arg == ' ') || (*arg == '\t'))
    {
      arg++;
    }

    if (sscanf(arg, "%d", &value) == 1)
    {
      speed = ClampPercent(value);
    }

    DriveByCommand(line[0], speed);
    BT_Sendf("OK %c %u\r\n", line[0], (unsigned int)speed);
    return;
  }

  BT_Send("ERR Unknown command (type HELP)\r\n");
}

static void BT_Service(void)
{
  uint8_t rx;
  HAL_StatusTypeDef rx_status;
  static char line[UART_RX_LINE_SIZE];
  static uint8_t idx = 0U;
  static uint32_t last_rx_tick = 0U;

  rx_status = HAL_UART_Receive(&huart1, &rx, 1U, 10U);
  if (rx_status == HAL_OK)
  {
    if ((rx >= 32U) && (rx <= 126U))
    {
      DBG_Sendf("[BT BYTE] '%c' (0x%02X)\r\n", (char)rx, (unsigned int)rx);
    }
    else
    {
      DBG_Sendf("[BT BYTE] 0x%02X\r\n", (unsigned int)rx);
    }

    if ((rx == '\r') || (rx == '\n'))
    {
      if (idx > 0U)
      {
        line[idx] = '\0';
        DBG_Sendf("[BT RX] %s\r\n", line);
        Process_Command(line);
        idx = 0U;
      }
      return;
    }

    if (idx < (UART_RX_LINE_SIZE - 1U))
    {
      line[idx++] = (char)rx;
      last_rx_tick = HAL_GetTick();
    }
    else
    {
      idx = 0U;
      BT_Send("ERR Line too long\r\n");
      DBG_Send("[BT ERR] Line too long\r\n");
    }
    return;
  }

  if (rx_status == HAL_TIMEOUT)
  {
    if ((idx > 0U) && ((HAL_GetTick() - last_rx_tick) >= UART_RX_IDLE_TIMEOUT_MS))
    {
      line[idx] = '\0';
      DBG_Sendf("[BT RX timeout] %s\r\n", line);
      Process_Command(line);
      idx = 0U;
    }
    return;
  }

  if (rx_status == HAL_ERROR)
  {
    __HAL_UART_CLEAR_OREFLAG(&huart1);
    __HAL_UART_CLEAR_NEFLAG(&huart1);
    __HAL_UART_CLEAR_FEFLAG(&huart1);
    DBG_Send("[BT ERR] UART receive error\r\n");
  }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
  Motion_SetTargets(0, 0);
  current_left_percent = 0;
  current_right_percent = 0;
  Motor_ApplyPercent(&motor_left, current_left_percent);
  Motor_ApplyPercent(&motor_right, current_right_percent);
  ramp_last_tick = HAL_GetTick();
  ramp_debug_last_tick = ramp_last_tick;

  BT_Send("\r\n[Mower] Bluetooth motor controller ready\r\n");
  BT_Send("Type HELP and press enter.\r\n");
  DBG_Send("\r\n[Mower] Debug terminal ready (USART2 115200)\r\n");
  DBG_Send("[BT CFG] USART1 9600 8N1, line end CR/LF or idle timeout\r\n");
  DBG_Send("[MOTOR CFG] ramp 2%/20ms (soft start/stop)\r\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    BT_Service();
    Motion_Service();
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                              | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{
  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = PWM_PERIOD_TICKS;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }

  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }

  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }

  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;

  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }

  HAL_TIM_MspPostInit(&htim3);
}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 9600;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  HAL_GPIO_WritePin(GPIOB, M1_DIR_Pin | M2_DIR_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, M1_EN_N_Pin | M2_EN_N_Pin, MOTOR_ENABLE_INACTIVE_STATE);

  GPIO_InitStruct.Pin = M1_DIR_Pin | M2_DIR_Pin | M1_EN_N_Pin | M2_EN_N_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT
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
