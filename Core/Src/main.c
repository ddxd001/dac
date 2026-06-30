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
#include <math.h>
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum
{
  WAVE_SINE = 0,
  WAVE_SQUARE,
  WAVE_TRIANGLE,
  WAVE_SAWTOOTH
} WaveType;

typedef struct
{
  WaveType type;
  uint32_t frequency_hz;
  float amplitude_v;
  float offset_v;
  uint8_t running;
} WaveConfig;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define WAVE_TABLE_SIZE        256U
#define DAC_MAX_CODE           4095U
#define DAC_REF_VOLTAGE        3.3f
#define SCREEN_FRAME_MAX_SIZE  9U
#define WAVE_FREQ_MIN_HZ       1U
#define WAVE_FREQ_MAX_HZ       20000U
#define DEFAULT_FREQ_HZ        1000U
#define DEFAULT_AMPLITUDE_V    1.0f
#define DEFAULT_OFFSET_V       1.65f
#define PI_F                   3.14159265358979323846f
#define SCREEN_FRAME_HEAD1     0xAAU
#define SCREEN_FRAME_HEAD2     0xBBU
#define SCREEN_CMD_SINE        0x01U
#define SCREEN_CMD_SQUARE      0x02U
#define SCREEN_CMD_TRIANGLE    0x03U
#define SCREEN_CMD_SAWTOOTH    0x04U
#define SCREEN_CMD_STOP        0x05U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
DAC_HandleTypeDef hdac;
TIM_HandleTypeDef htim6;
UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_dac1;

/* USER CODE BEGIN PV */
static uint16_t wave_table[WAVE_TABLE_SIZE];
static WaveConfig wave_config = {
  WAVE_SINE,
  DEFAULT_FREQ_HZ,
  DEFAULT_AMPLITUDE_V,
  DEFAULT_OFFSET_V,
  1U
};

static uint8_t uart_rx_byte;
static uint8_t uart_rx_buffer[SCREEN_FRAME_MAX_SIZE];
static volatile uint16_t uart_rx_index;
static volatile uint16_t uart_frame_length;
static volatile uint8_t uart_command_ready;
static uint32_t last_sample_rate_hz;
static uint32_t last_tim_prescaler;
static uint32_t last_tim_period;
static uint32_t last_tim_clock_hz;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_DMA_Init(void);
static void MX_DAC_Init(void);
static void MX_TIM6_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
static void Wave_ApplyConfig(void);
static void Wave_GenerateTable(const WaveConfig *config);
static void Wave_SetTimerFrequency(uint32_t frequency_hz);
static uint32_t Wave_GetTim6ClockHz(void);
static uint16_t Wave_VoltageToDacCode(float voltage);
static void Wave_Start(void);
static void Wave_Stop(void);
static void Screen_StartReceive(void);
static void Screen_ProcessFrame(const uint8_t *frame, uint16_t length);
static void Screen_SendText(const char *text);
static void Screen_SendStatus(void);
static uint8_t Screen_DecodeWaveMode(uint8_t mode, WaveType *type);
static uint16_t Screen_ReadU16LE(const uint8_t *data);
static uint8_t Wave_ValidateConfig(const WaveConfig *config);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_DMA_Init();
  MX_DAC_Init();
  MX_TIM6_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  Wave_ApplyConfig();
  Screen_StartReceive();
  Screen_SendText("READY\r\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (uart_command_ready != 0U)
    {
      uint8_t frame[SCREEN_FRAME_MAX_SIZE];
      uint16_t length;

      __disable_irq();
      length = uart_frame_length;
      memcpy(frame, uart_rx_buffer, length);
      uart_command_ready = 0U;
      __enable_irq();

      Screen_ProcessFrame(frame, length);
    }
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_DMA_Init(void)
{
  __HAL_RCC_DMA1_CLK_ENABLE();

  HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);
}

static void MX_DAC_Init(void)
{
  DAC_ChannelConfTypeDef sConfig = {0};

  hdac.Instance = DAC;
  if (HAL_DAC_Init(&hdac) != HAL_OK)
  {
    Error_Handler();
  }

  sConfig.DAC_Trigger = DAC_TRIGGER_T6_TRGO;
  sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
  if (HAL_DAC_ConfigChannel(&hdac, &sConfig, DAC_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_TIM6_Init(void)
{
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 0;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 32767;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }

  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
}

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

/* USER CODE BEGIN 4 */
static void Wave_ApplyConfig(void)
{
  if (Wave_ValidateConfig(&wave_config) == 0U)
  {
    Screen_SendText("ERR:RANGE\r\n");
    return;
  }

  Wave_Stop();
  Wave_GenerateTable(&wave_config);
  Wave_SetTimerFrequency(wave_config.frequency_hz);

  if (wave_config.running != 0U)
  {
    Wave_Start();
  }
}

static void Wave_GenerateTable(const WaveConfig *config)
{
  uint32_t i;
  float low = config->offset_v - (config->amplitude_v * 0.5f);
  float high = config->offset_v + (config->amplitude_v * 0.5f);

  for (i = 0; i < WAVE_TABLE_SIZE; i++)
  {
    float voltage = config->offset_v;
    float phase = (float)i / (float)WAVE_TABLE_SIZE;

    switch (config->type)
    {
      case WAVE_SINE:
        voltage = config->offset_v + (config->amplitude_v * 0.5f * sinf(2.0f * PI_F * phase));
        break;

      case WAVE_SQUARE:
        voltage = (i < (WAVE_TABLE_SIZE / 2U)) ? high : low;
        break;

      case WAVE_TRIANGLE:
        if (phase < 0.5f)
        {
          voltage = low + ((high - low) * phase * 2.0f);
        }
        else
        {
          voltage = high - ((high - low) * (phase - 0.5f) * 2.0f);
        }
        break;

      case WAVE_SAWTOOTH:
        voltage = low + ((high - low) * phase);
        break;

      default:
        voltage = config->offset_v;
        break;
    }

    wave_table[i] = Wave_VoltageToDacCode(voltage);
  }
}

static void Wave_SetTimerFrequency(uint32_t frequency_hz)
{
  uint32_t tim_clock = Wave_GetTim6ClockHz();
  uint32_t sample_rate = frequency_hz * WAVE_TABLE_SIZE;
  uint32_t prescaler = 0U;
  uint32_t timer_counts;
  uint32_t period;

  if (sample_rate == 0U)
  {
    sample_rate = 1U;
  }

  timer_counts = (tim_clock + (sample_rate / 2U)) / sample_rate;
  while ((timer_counts > 65536U) && (prescaler < 65535U))
  {
    prescaler++;
    timer_counts = (tim_clock + (((prescaler + 1U) * sample_rate) / 2U)) /
                   ((prescaler + 1U) * sample_rate);
  }

  if (timer_counts == 0U)
  {
    timer_counts = 1U;
  }
  if (timer_counts > 65536U)
  {
    timer_counts = 65536U;
  }

  period = timer_counts - 1U;

  __HAL_TIM_DISABLE(&htim6);
  htim6.Instance->PSC = prescaler;
  htim6.Instance->ARR = period;
  htim6.Instance->CNT = 0U;
  htim6.Instance->EGR = TIM_EGR_UG;

  last_sample_rate_hz = sample_rate;
  last_tim_prescaler = prescaler;
  last_tim_period = period;
  last_tim_clock_hz = tim_clock;
}

static uint32_t Wave_GetTim6ClockHz(void)
{
  uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();

  if ((RCC->CFGR & RCC_CFGR_PPRE1) != RCC_CFGR_PPRE1_DIV1)
  {
    return pclk1 * 2U;
  }

  return pclk1;
}
static uint16_t Wave_VoltageToDacCode(float voltage)
{
  if (voltage < 0.0f)
  {
    voltage = 0.0f;
  }
  if (voltage > DAC_REF_VOLTAGE)
  {
    voltage = DAC_REF_VOLTAGE;
  }

  return (uint16_t)((voltage * (float)DAC_MAX_CODE / DAC_REF_VOLTAGE) + 0.5f);
}

static void Wave_Start(void)
{
  if (HAL_DAC_Start_DMA(&hdac,
                        DAC_CHANNEL_1,
                        (uint32_t *)wave_table,
                        WAVE_TABLE_SIZE,
                        DAC_ALIGN_12B_R) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_TIM_Base_Start(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
}

static void Wave_Stop(void)
{
  HAL_TIM_Base_Stop(&htim6);
  HAL_DAC_Stop_DMA(&hdac, DAC_CHANNEL_1);
}

static void Screen_StartReceive(void)
{
  if (HAL_UART_Receive_IT(&huart2, &uart_rx_byte, 1U) != HAL_OK)
  {
    Error_Handler();
  }
}

static void Screen_ProcessFrame(const uint8_t *frame, uint16_t length)
{
  WaveConfig next_config = wave_config;
  uint16_t frequency;
  uint16_t amplitude_mv;
  uint16_t offset_mv;

  if ((length < 3U) || (frame[0] != SCREEN_FRAME_HEAD1) || (frame[1] != SCREEN_FRAME_HEAD2))
  {
    Screen_SendText("ERR:FRAME\r\n");
    return;
  }

  if ((length == 3U) && (frame[2] == SCREEN_CMD_STOP))
  {
    wave_config.running = 0U;
    Wave_Stop();
    Screen_SendText("OK\r\n");
    return;
  }

  if (length != SCREEN_FRAME_MAX_SIZE)
  {
    Screen_SendText("ERR:LEN\r\n");
    return;
  }

  if (Screen_DecodeWaveMode(frame[2], &next_config.type) == 0U)
  {
    Screen_SendText("ERR:WAVE\r\n");
    return;
  }

  frequency = Screen_ReadU16LE(&frame[3]);
  amplitude_mv = Screen_ReadU16LE(&frame[5]);
  offset_mv = Screen_ReadU16LE(&frame[7]);

  next_config.frequency_hz = frequency;
  next_config.amplitude_v = (float)amplitude_mv / 1000.0f;
  next_config.offset_v = (float)offset_mv / 1000.0f;
  next_config.running = 1U;

  if (Wave_ValidateConfig(&next_config) == 0U)
  {
    Screen_SendText("ERR:RANGE\r\n");
    return;
  }

  wave_config = next_config;
  Wave_ApplyConfig();
  Screen_SendStatus();
}

static void Screen_SendText(const char *text)
{
  HAL_UART_Transmit(&huart2, (uint8_t *)text, (uint16_t)strlen(text), 100U);
}

static void Screen_SendStatus(void)
{
  char text[128];
  uint32_t amplitude_mv = (uint32_t)((wave_config.amplitude_v * 1000.0f) + 0.5f);
  uint32_t offset_mv = (uint32_t)((wave_config.offset_v * 1000.0f) + 0.5f);
  uint32_t psc = htim6.Instance->PSC;
  uint32_t arr = htim6.Instance->ARR;
  uint32_t update_hz = last_tim_clock_hz / ((psc + 1U) * (arr + 1U));
  uint32_t output_hz = update_hz / WAVE_TABLE_SIZE;

  snprintf(text,
           sizeof(text),
           "OK F=%lu OUT=%lu UPD=%lu TIM=%lu PSC=%lu ARR=%lu AMP=%lu OFF=%lu\r\n",
           (unsigned long)wave_config.frequency_hz,
           (unsigned long)output_hz,
           (unsigned long)update_hz,
           (unsigned long)last_tim_clock_hz,
           (unsigned long)psc,
           (unsigned long)arr,
           (unsigned long)amplitude_mv,
           (unsigned long)offset_mv);
  Screen_SendText(text);
}
static uint8_t Screen_DecodeWaveMode(uint8_t mode, WaveType *type)
{
  switch (mode)
  {
    case SCREEN_CMD_SINE:
      *type = WAVE_SINE;
      return 1U;

    case SCREEN_CMD_SQUARE:
      *type = WAVE_SQUARE;
      return 1U;

    case SCREEN_CMD_TRIANGLE:
      *type = WAVE_TRIANGLE;
      return 1U;

    case SCREEN_CMD_SAWTOOTH:
      *type = WAVE_SAWTOOTH;
      return 1U;

    default:
      return 0U;
  }
}

static uint16_t Screen_ReadU16LE(const uint8_t *data)
{
  return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}
static uint8_t Wave_ValidateConfig(const WaveConfig *config)
{
  float low = config->offset_v - (config->amplitude_v * 0.5f);
  float high = config->offset_v + (config->amplitude_v * 0.5f);

  if ((config->frequency_hz < WAVE_FREQ_MIN_HZ) || (config->frequency_hz > WAVE_FREQ_MAX_HZ))
  {
    return 0U;
  }
  if ((config->amplitude_v < 0.0f) || (config->amplitude_v > DAC_REF_VOLTAGE))
  {
    return 0U;
  }
  if ((low < 0.0f) || (high > DAC_REF_VOLTAGE))
  {
    return 0U;
  }

  return 1U;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    if (uart_command_ready != 0U)
    {
      (void)HAL_UART_Receive_IT(&huart2, &uart_rx_byte, 1U);
      return;
    }
    if (uart_rx_index == 0U)
    {
      if (uart_rx_byte == SCREEN_FRAME_HEAD1)
      {
        uart_rx_buffer[uart_rx_index++] = uart_rx_byte;
      }
    }
    else if (uart_rx_index == 1U)
    {
      if (uart_rx_byte == SCREEN_FRAME_HEAD2)
      {
        uart_rx_buffer[uart_rx_index++] = uart_rx_byte;
      }
      else if (uart_rx_byte == SCREEN_FRAME_HEAD1)
      {
        uart_rx_buffer[0] = uart_rx_byte;
        uart_rx_index = 1U;
      }
      else
      {
        uart_rx_index = 0U;
      }
    }
    else
    {
      uart_rx_buffer[uart_rx_index++] = uart_rx_byte;

      if ((uart_rx_index == 3U) && (uart_rx_byte == SCREEN_CMD_STOP))
      {
        if (uart_command_ready == 0U)
        {
          uart_frame_length = 3U;
          uart_command_ready = 1U;
        }
        uart_rx_index = 0U;
      }
      else if (uart_rx_index >= SCREEN_FRAME_MAX_SIZE)
      {
        if (uart_command_ready == 0U)
        {
          uart_frame_length = SCREEN_FRAME_MAX_SIZE;
          uart_command_ready = 1U;
        }
        uart_rx_index = 0U;
      }
    }

    (void)HAL_UART_Receive_IT(&huart2, &uart_rx_byte, 1U);
  }
}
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