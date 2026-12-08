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
#include "MPU6050.h"
#include "Motor.h"
#include "PID.h"
#include "stm32f1xx_hal.h"
#include "stm32f1xx_hal_dma.h"
#include "stm32f1xx_hal_uart.h"
#include <math.h>
#include <stdint.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum { ROBOT_STOP = 0, ROBOT_RUNNING = 1 } Robot_StateTypedef;
typedef struct __attribute__((packed)) {
  int16_t speed;
  int16_t steer;
  uint8_t enable;
} RobotCtrlData_Typedef;
typedef enum {
  RX_WAIT_HEADER1 = 0,
  RX_WAIT_HEADER2,
  RX_WAIT_CMD,
  RX_WAIT_LEN,
  RX_WAIT_PAYLOAD,
  RX_WAIT_CHECKSUM,
} UartRx_StateTypedef;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ANGLE_LOOP_TICK_5MS 1U
#define SPEED_LOOP_TICK_5MS 6U
#define S_TO_5MS 0.005f

#define MPU6050_ADDR 0x68
#define SAMPLES 200
#define IMU_FALL_LIMITS 5U
#define IMU_RESET_EVERY 40U

#define motor_right_REVERSED 0
#define motor_left_REVERSED 1
#define MOTOR_DEADBAND 500

#define ANGLE_KP 340.0f
#define ANGLE_KI 0.0f
#define ANGLE_KD 14.0f
#define ANGLE_OFFSET 8.5f
#define ANGLE_ANTI_WIND_UP 0.0f

#define SPEED_KP 0.1f
#define SPEED_KI 0.018f
#define SPEED_KD 0.0f
#define SPEED_ANTI_WIND_UP 10.0f
#define SPEED_TARGET_ANGLE_LIMIT_DEG 20.0f
#define SPEED_LFB_ALPHA 0.6F
#define SPEED_LOOP_DELAY_TICK5MS 30U

#define FALLING_ANGLE_DEG 45.0f
#define ARM_ANGLE_DEG 15.0f
#define ARM_HOLD_S 0.5f

#define MAX_PWM 2879
#define MIN_PWM -2879

#define UART2_RX_BUFFER_SIZE 64U
#define DATA_HEADER1 0xAAU
#define DATA_HEADER2 0X55U
#define DATA_CMD 0x01U
#define DATA_LEN 0x05U
#define DATA_PAYLOAD 0x05U

#define MAX_CMD_SPEED_PULSE 32.0f
#define MAX_CMD_STEER_PWM 320.0f
#define SPEED_RAMP_STEP 2.0f
#define UART_RX_TIME_OUT_MS 300U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c2;

IWDG_HandleTypeDef hiwdg;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart2_rx;

/* USER CODE BEGIN PV */
MPU6050_TypeDef MyMPU;

Motor_t motor_right;
Motor_t motor_left;

PID_t PID_Angle;
PID_t PID_Speed;

Robot_StateTypedef state = ROBOT_STOP;

float target_angle = 0.0f;
float target_speed = 0.0f;

float filtered_speed = 0.0f;
float arm_hold_s = 0.0f;
uint32_t run_start_tick = 0;

uint16_t last_en1 = 0;
uint16_t last_en2 = 0;

volatile uint32_t tick_5ms = 0;

uint8_t uart2_rx_dma_buff[UART2_RX_BUFFER_SIZE] = {0};
uint16_t uart2_buffer_tail = 0;
volatile uint32_t last_uart2_rx_ms = 0;

volatile RobotCtrlData_Typedef ctrl_data = {0, 0, 0};
volatile float cmd_steer_pwm = 0.0f;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_TIM1_Init(void);
static void MX_I2C2_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_IWDG_Init(void);
/* USER CODE BEGIN PFP */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim);
void Robot_AngleLoop(float dt);
void Robot_SpeedLoop(float dt);
void Robot_Stop(void);
void UART2_ProcessDMA(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
  if (htim->Instance == TIM2) {
    tick_5ms++;
  }
}
void Robot_Stop() {
  Motor_stop(&motor_right);
  Motor_stop(&motor_left);

  PID_reset(&PID_Angle);
  PID_reset(&PID_Speed);

  filtered_speed = 0.0f;
  target_speed = 0.0f;
  target_angle = ANGLE_OFFSET;
  cmd_steer_pwm = 0.0f;
  arm_hold_s = 0;

  state = ROBOT_STOP;
}
void Robot_AngleLoop(float dt) {
  static uint8_t failure = 0;
  if (MPU6050_ReadAll(&MyMPU, dt) != MPU_OK) {
    failure++;
    if (failure >= IMU_FALL_LIMITS)
      Robot_Stop();
    if (failure % IMU_RESET_EVERY == 0U)
      MPU6050_RecoverBus(&MyMPU);
    return;
  } else
    failure = 0;
  const float pitch = MyMPU.Pitch;
  if (state == ROBOT_RUNNING) {
    if (fabsf(pitch - ANGLE_OFFSET) >= FALLING_ANGLE_DEG) {
      Robot_Stop();
      return;
    }
    float pwm_motor = PID_compute_WithRate(&PID_Angle, target_angle, pitch,
                                           MyMPU.KalmanPitch.rate, dt);
    float pwm_motor_right = pwm_motor - cmd_steer_pwm;
    float pwm_motor_left = pwm_motor + cmd_steer_pwm;
    if (pwm_motor_right > (float)MAX_PWM)
      pwm_motor_right = (float)MAX_PWM;
    else if (pwm_motor_right < (float)MIN_PWM)
      pwm_motor_right = (float)MIN_PWM;

    if (pwm_motor_left > (float)MAX_PWM)
      pwm_motor_left = (float)MAX_PWM;
    else if (pwm_motor_left < (float)MIN_PWM)
      pwm_motor_left = (float)MIN_PWM;
    Motor_setspeed(&motor_right, pwm_motor_right);
    Motor_setspeed(&motor_left, pwm_motor_left);
  } else {
    if (fabsf(pitch - ANGLE_OFFSET) < ARM_ANGLE_DEG) {
      arm_hold_s += dt;
      if (arm_hold_s > ARM_HOLD_S) {
        run_start_tick = tick_5ms;
        target_angle = ANGLE_OFFSET;
        state = ROBOT_RUNNING;
      }
    } else {
      arm_hold_s = 0;
    }
  }
}
void Robot_SpeedLoop(float dt) {
  uint16_t curr_en1 = __HAL_TIM_GET_COUNTER(&htim3);
  uint16_t curr_en2 = __HAL_TIM_GET_COUNTER(&htim4);

  int16_t delta_en1 = (int16_t)(curr_en1 - last_en1);
  int16_t delta_en2 = -(int16_t)(curr_en2 - last_en2);

  last_en1 = curr_en1;
  last_en2 = curr_en2;
  if (state == ROBOT_STOP)
    return;

  float encoder_avg = (float)(delta_en1 + delta_en2) * 0.5f;

  filtered_speed = (1.0f - SPEED_LFB_ALPHA) * filtered_speed +
                   encoder_avg * (SPEED_LFB_ALPHA);
  float raw_cmd_speed = 0.0f;
  if (ctrl_data.enable == 1U &
      (HAL_GetTick() - last_uart2_rx_ms <= UART_RX_TIME_OUT_MS)) {
    raw_cmd_speed = ((float)ctrl_data.speed / 100.0f) * MAX_CMD_SPEED_PULSE;
    cmd_steer_pwm = ((float)ctrl_data.steer / 100.0f) * MAX_CMD_STEER_PWM;
  } else {
    raw_cmd_speed = 0.0f;
    cmd_steer_pwm = 0.0f;
  }
  if (target_speed < raw_cmd_speed) {
    target_speed += SPEED_RAMP_STEP;
    if (target_speed > raw_cmd_speed)
      target_speed = raw_cmd_speed;
  } else if (target_speed > raw_cmd_speed) {
    target_speed -= SPEED_RAMP_STEP;
    if (target_speed < raw_cmd_speed)
      target_speed = raw_cmd_speed;
  }
  const uint32_t now = tick_5ms;

  if (now - run_start_tick > SPEED_LOOP_DELAY_TICK5MS) {
    if (fabsf(target_speed) > 1.0f)
      PID_Speed.integral = 0.0f;

    target_angle = ANGLE_OFFSET +
                   PID_compute(&PID_Speed, target_speed, filtered_speed, dt);
  }
}

void UART2_ProcessDMA() {
  static UartRx_StateTypedef rx_state = RX_WAIT_HEADER1;
  static uint8_t frame_buff[7] = {0};
  static uint8_t payload_idx = 0;
  uint16_t head =
      UART2_RX_BUFFER_SIZE - (uint16_t)__HAL_DMA_GET_COUNTER(huart2.hdmarx);
  while (uart2_buffer_tail != head) {
    uint8_t byte = uart2_rx_dma_buff[uart2_buffer_tail];
    uart2_buffer_tail = (uart2_buffer_tail + 1U) % UART2_RX_BUFFER_SIZE;

    switch (rx_state) {
    case RX_WAIT_HEADER1:
      if (byte == DATA_HEADER1) {
        rx_state = RX_WAIT_HEADER2;
      }
      break;
    case RX_WAIT_HEADER2:
      if (byte == DATA_HEADER2) {
        rx_state = RX_WAIT_CMD;
      } else if (byte == DATA_HEADER1) {
        rx_state = RX_WAIT_HEADER2;
      } else {
        rx_state = RX_WAIT_HEADER1;
      }
      break;
    case RX_WAIT_CMD:

      if (byte == DATA_CMD) {
        frame_buff[0] = byte;
        rx_state = RX_WAIT_LEN;
      } else {
        rx_state = RX_WAIT_HEADER1;
      }
      break;

    case RX_WAIT_LEN:
      if (byte == DATA_LEN) {
        frame_buff[1] = byte;
        payload_idx = 0;
        rx_state = RX_WAIT_PAYLOAD;
      } else {
        rx_state = RX_WAIT_HEADER1;
      }
      break;

    case RX_WAIT_PAYLOAD:
      frame_buff[2U + payload_idx] = byte;
      payload_idx++;
      if (payload_idx >= 5U) {
        rx_state = RX_WAIT_CHECKSUM;
      }
      break;
    case RX_WAIT_CHECKSUM: {
      uint8_t calc_xor = 0;
      for (int i = 0; i < 7; i++) {
        calc_xor ^= frame_buff[i];
      }
      if (calc_xor == byte) {
        memcpy((void *)&ctrl_data, &frame_buff[2],
               sizeof(RobotCtrlData_Typedef));
        last_uart2_rx_ms = HAL_GetTick();
      }
      rx_state = RX_WAIT_HEADER1;
      break;
    }
    default:
      rx_state = RX_WAIT_HEADER1;
      break;
    }
  }
}

/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void) {

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick.
   */
  HAL_Init();

  /* USER CODE BEGIN Init */
  uint32_t last_angle_tick = 0;
  uint32_t last_speed_tick = 0;
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM1_Init();
  MX_I2C2_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */

  Motor_init(&motor_right, IN2_GPIO_Port, IN2_Pin, &htim1, TIM_CHANNEL_1,
             motor_right_REVERSED, MOTOR_DEADBAND);
  Motor_init(&motor_left, IN4_GPIO_Port, IN4_Pin, &htim1, TIM_CHANNEL_2,
             motor_left_REVERSED, MOTOR_DEADBAND);
  Motor_stop(&motor_right);
  Motor_stop(&motor_left);

  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  __HAL_TIM_MOE_ENABLE(&htim1);

  HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
  last_en1 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
  last_en2 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);

  if (MPU6050_Init(&MyMPU, &hi2c2, MPU6050_ADDR) != MPU_OK ||
      MPU6050_Calibrate(&MyMPU, SAMPLES) != MPU_OK) {
    Error_Handler();
  }

  PID_init(&PID_Angle, ANGLE_KP, ANGLE_KI, ANGLE_KD, MIN_PWM, MAX_PWM,
           ANGLE_ANTI_WIND_UP);

  PID_init(&PID_Speed, SPEED_KP, SPEED_KI, SPEED_KD,
           -SPEED_TARGET_ANGLE_LIMIT_DEG, SPEED_TARGET_ANGLE_LIMIT_DEG,
           SPEED_ANTI_WIND_UP);
  target_angle = ANGLE_OFFSET;
  HAL_TIM_Base_Start_IT(&htim2);
  MX_IWDG_Init();
  HAL_UART_Receive_DMA(&huart2, uart2_rx_dma_buff, UART2_RX_BUFFER_SIZE);
  __HAL_DMA_DISABLE_IT(huart2.hdmarx, DMA_IT_HT | DMA_IT_TC);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1) {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    UART2_ProcessDMA();
    uint32_t now = tick_5ms;
    uint32_t elasped = now - last_angle_tick;
    if (elasped >= ANGLE_LOOP_TICK_5MS) {
      Robot_AngleLoop((float)elasped * S_TO_5MS);
      last_angle_tick = now;
    }
    now = tick_5ms;
    elasped = now - last_speed_tick;
    __HAL_IWDG_RELOAD_COUNTER(&hiwdg);

    if (elasped >= SPEED_LOOP_TICK_5MS) {

      Robot_SpeedLoop((float)elasped * S_TO_5MS);
      last_speed_tick = now;
    }
  }
  /* USER CODE END 3 */
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void) {
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
   * in the RCC_OscInitTypeDef structure.
   */
  RCC_OscInitStruct.OscillatorType =
      RCC_OSCILLATORTYPE_LSI | RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
   */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) {
    Error_Handler();
  }
}

/**
 * @brief I2C2 Initialization Function
 * @param None
 * @retval None
 */
static void MX_I2C2_Init(void) {

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 400000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK) {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */
}

/**
 * @brief IWDG Initialization Function
 * @param None
 * @retval None
 */
static void MX_IWDG_Init(void) {

  /* USER CODE BEGIN IWDG_Init 0 */

  /* USER CODE END IWDG_Init 0 */

  /* USER CODE BEGIN IWDG_Init 1 */

  /* USER CODE END IWDG_Init 1 */
  hiwdg.Instance = IWDG;
  hiwdg.Init.Prescaler = IWDG_PRESCALER_32;
  hiwdg.Init.Reload = 3750;
  if (HAL_IWDG_Init(&hiwdg) != HAL_OK) {
    Error_Handler();
  }
  /* USER CODE BEGIN IWDG_Init 2 */

  /* USER CODE END IWDG_Init 2 */
}

/**
 * @brief TIM1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM1_Init(void) {

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 24;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 2879;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK) {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK) {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK) {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK) {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK) {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);
}

/**
 * @brief TIM2 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM2_Init(void) {

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 71;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK) {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK) {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK) {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
}

/**
 * @brief TIM3 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM3_Init(void) {

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK) {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK) {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
}

/**
 * @brief TIM4 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM4_Init(void) {

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK) {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK) {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */
}

/**
 * @brief USART2 Initialization Function
 * @param None
 * @retval None
 */
static void MX_USART2_UART_Init(void) {

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK) {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */
}

/**
 * Enable DMA controller clock
 */
static void MX_DMA_Init(void) {

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel6_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel6_IRQn);
}

/**
 * @brief GPIO Initialization Function
 * @param None
 * @retval None
 */
static void MX_GPIO_Init(void) {
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(IN2_GPIO_Port, IN2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(IN4_GPIO_Port, IN4_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : IN2_Pin */
  GPIO_InitStruct.Pin = IN2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
  HAL_GPIO_Init(IN2_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : IN4_Pin */
  GPIO_InitStruct.Pin = IN4_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
  HAL_GPIO_Init(IN4_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void) {
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state
   */
  __disable_irq();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
  while (1) {
    GPIOC->ODR ^= GPIO_PIN_13;
    for (volatile uint32_t i = 0; i < 400000; i++)
      ;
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
void assert_failed(uint8_t *file, uint32_t line) {
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line
     number, ex: printf("Wrong parameters value: file %s on line %d\r\n",
     file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
