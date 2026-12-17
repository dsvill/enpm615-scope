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
#include <string.h>
#include <math.h>
#include "tft.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define CAPTURE_LEN     2048u
#define TIM6_PSC_VAL    0UL
#define TIM6_ARR_VAL    499UL
#define SAMPLE_RATE_HZ  ((uint32_t)(170000000UL / ((TIM6_PSC_VAL+1UL)*(TIM6_ARR_VAL+1UL))))
#define TRIGGER_LEVEL   2048u           /* 12-bit midscale ~1.65 V default threshold */
#define SEND_LEN        1024u           /* samples sent per frame (window after trigger) */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

ADC_HandleTypeDef hadc1;
ADC_HandleTypeDef hadc2;
DMA_HandleTypeDef hdma_adc2;

DAC_HandleTypeDef hdac1;
DMA_HandleTypeDef hdma_dac1_ch1;

TIM_HandleTypeDef htim6;
TIM_HandleTypeDef htim7;
SPI_HandleTypeDef hspi1;

/* USER CODE BEGIN PV */
static uint16_t         adc_buf[2][CAPTURE_LEN];
static volatile uint8_t buf_ready;
static volatile uint8_t dma_buf_idx;

/* Time-base table: {TIM6 ARR, samples shown per screen}
 * view_n controls the horizontal time window; tft_draw_waveform maps view_n→320 pixels.
 * TIM6 is 16-bit (ARR max 65535). Slower rates use PSC > 0.
 * fs = 170 MHz / ((psc+1) * (arr+1))
 *
 * Lv  PSC   ARR    fs      n    window
 *  0    0   499  340kHz   128   0.38ms
 *  1    0   499  340kHz   256   0.75ms
 *  2    0   499  340kHz   384   1.13ms
 *  3    0   499  340kHz   512   1.51ms
 *  4    0   499  340kHz   768   2.26ms
 *  5    0   499  340kHz  1024   3.01ms
 *  6    0  1699  100kHz   256   2.56ms
 *  7    0  1699  100kHz   512   5.12ms
 *  8    0  1699  100kHz  1024  10.24ms
 *  9    0  4999   34kHz   256   7.5ms
 * 10    0  4999   34kHz   512   15ms
 * 11    0  4999   34kHz  1024   30ms
 * 12    0 16999   10kHz   512   51ms
 * 13    0 16999   10kHz  1024  102ms
 * 14    0 49999  3.4kHz   512  151ms
 * 15    0 49999  3.4kHz  1024  302ms
 * 16    4 33999    1kHz   512  512ms
 * 17    4 33999    1kHz  1024  1.02s
 * 18    9 33999  500Hz    512  1.02s
 * 19    9 33999  500Hz   1024  2.05s
 * 20   24 33999  200Hz    256  1.28s
 * 21   24 33999  200Hz    512  2.56s
 * 22   49 33999  100Hz    256  2.56s
 * 23   49 33999  100Hz    512  5.12s
 * 24   99 33999   50Hz    256  5.12s
 * 25   99 33999   50Hz    512  10.2s
 * 26  249 33999   20Hz    128  6.4s
 * 27  249 33999   20Hz    256  12.8s
 * 28  499 33999   10Hz    128  12.8s
 * 29  499 33999   10Hz    256  25.6s
 * 30  999 33999    5Hz    128  25.6s
 * 31  999 33999    5Hz    256  51.2s
 */
/* Entries are sorted by window time (view_n/fs) so the pot sweeps
   monotonically from shortest window (CW) to longest (CCW).
   cap_len/fs < 400ms on every row so DMA always finishes before the 500ms timeout. */
typedef struct { uint16_t psc; uint32_t arr; uint16_t view_n; uint16_t cap_len; } timebase_t;
static const timebase_t s_tb_arr[] = {
 /* PSC  ARR    view  cap     fs       window  */
  {0,   499,  128u, 2048u}, /*  0  340kS/s  ~376µs  */
  {0,   499,  256u, 2048u}, /*  1  340kS/s  ~753µs  */
  {0,  1699,  128u, 2048u}, /*  2  100kS/s  ~1.3ms  */
  {0,   499,  512u, 2048u}, /*  3  340kS/s  ~1.5ms  */
  {0,  1699,  256u, 2048u}, /*  4  100kS/s  ~2.6ms  */
  {0,   499, 1024u, 2048u}, /*  5  340kS/s  ~3.0ms  */
  {0,  1699,  512u, 2048u}, /*  6  100kS/s  ~5.1ms  */
  {0,  4999,  256u, 2048u}, /*  7   34kS/s  ~7.5ms  */
  {0,  1699, 1024u, 2048u}, /*  8  100kS/s  ~10.2ms */
  {0,  4999,  512u, 2048u}, /*  9   34kS/s  ~15ms   */
  {0, 16999,  256u, 2048u}, /* 10   10kS/s  ~25.6ms */
  {0,  4999, 1024u, 2048u}, /* 11   34kS/s  ~30ms   */
  {0, 16999,  512u, 2048u}, /* 12   10kS/s  ~51ms   */
  {0, 16999, 1024u, 2048u}, /* 13   10kS/s  ~102ms  */
  {0, 49999,  512u, 1024u}, /* 14  3.4kS/s  ~150ms  */
  {0, 49999, 1024u, 1024u}, /* 15  3.4kS/s  ~301ms  */
};
#define TB_COUNT  16u
static uint8_t        s_fs_idx      = 12u;   /* entry 12: 10kS/s, 51ms — ~2.5 cycles of 50Hz */
static uint32_t       current_fs    = 10000UL;
static uint16_t       current_view_n = 512u;
static uint16_t       current_cap_len = CAPTURE_LEN;

static volatile uint8_t  hw_paused       = 0u; /* 1 = firmware capture frozen */
static uint8_t           edge_rising     = 1u; /* 1 = rising, 0 = falling trigger */
static volatile uint8_t  snap_pending    = 0u; /* set by BTN_EDGE, cleared after next frame */
static volatile uint16_t auto_trig_level = 0u; /* 0 = use pot; nonzero = BTN_EDGE midpoint */

/* FreeRTOS handles */
static TaskHandle_t  capture_task_handle = NULL;

typedef struct {
    const uint16_t *samples;
    uint16_t  n;
    uint32_t  fs_hz;
    uint16_t  trig_level;
    uint16_t  vdiv_out;
    uint16_t  display_center;
} disp_frame_t;

static QueueHandle_t disp_queue = NULL;  /* depth-1 overwrite — always latest frame */

/* latest_buf_idx: index of the last fully-captured ADC buffer; read by button_task */
static volatile uint8_t latest_buf_idx = 0u;

static uint16_t         disp_snap[SEND_LEN];  /* triggered-window snapshot for display_task */
static volatile uint8_t disp_busy = 0u;       /* 1 while display_task is rendering */

/* 256-point sine LUT: 1 V–3 V on 3.3 V / 12-bit DAC.
   center=2482 (2.0 V), amplitude=1241 (1.0 V).
   TIM7 fires at 256 kHz → 256 steps → 1 kHz sine on PA4. */
static const uint16_t sine_lut[256] = {
  2482, 2512, 2543, 2573, 2604, 2634, 2664, 2694, 2724, 2754, 2784, 2813, 2842, 2871, 2900, 2929,
  2957, 2985, 3013, 3040, 3067, 3094, 3120, 3146, 3171, 3197, 3221, 3246, 3269, 3293, 3315, 3338,
  3360, 3381, 3402, 3422, 3441, 3460, 3479, 3497, 3514, 3530, 3546, 3562, 3576, 3590, 3604, 3617,
  3629, 3640, 3650, 3660, 3670, 3678, 3686, 3693, 3699, 3705, 3710, 3714, 3717, 3720, 3722, 3723,
  3723, 3723, 3722, 3720, 3717, 3714, 3710, 3705, 3699, 3693, 3686, 3678, 3670, 3660, 3650, 3640,
  3629, 3617, 3604, 3590, 3576, 3562, 3546, 3530, 3514, 3497, 3479, 3460, 3441, 3422, 3402, 3381,
  3360, 3338, 3315, 3293, 3269, 3246, 3221, 3197, 3171, 3146, 3120, 3094, 3067, 3040, 3013, 2985,
  2957, 2929, 2900, 2871, 2842, 2813, 2784, 2754, 2724, 2694, 2664, 2634, 2604, 2573, 2543, 2512,
  2482, 2452, 2421, 2391, 2360, 2330, 2300, 2270, 2240, 2210, 2180, 2151, 2122, 2093, 2064, 2035,
  2007, 1979, 1951, 1924, 1897, 1870, 1844, 1818, 1793, 1767, 1743, 1718, 1695, 1671, 1649, 1626,
  1604, 1583, 1562, 1542, 1523, 1504, 1485, 1467, 1450, 1434, 1418, 1402, 1388, 1374, 1360, 1347,
  1335, 1324, 1314, 1304, 1294, 1286, 1278, 1271, 1265, 1259, 1254, 1250, 1247, 1244, 1242, 1241,
  1241, 1241, 1242, 1244, 1247, 1250, 1254, 1259, 1265, 1271, 1278, 1286, 1294, 1304, 1314, 1324,
  1335, 1347, 1360, 1374, 1388, 1402, 1418, 1434, 1450, 1467, 1485, 1504, 1523, 1542, 1562, 1583,
  1604, 1626, 1649, 1671, 1695, 1718, 1743, 1767, 1793, 1818, 1844, 1870, 1897, 1924, 1951, 1979,
  2007, 2035, 2064, 2093, 2122, 2151, 2180, 2210, 2240, 2270, 2300, 2330, 2360, 2391, 2421, 2452,
};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC2_Init(void);
static void MX_TIM6_Init(void);
static void MX_DAC1_Init(void);
static void MX_TIM7_Init(void);
static void MX_ADC1_Init(void);
static void MX_SPI1_Init(void);
/* USER CODE BEGIN PFP */
static void capture_task(void *arg);
static void display_task(void *arg);
static void button_task(void *arg);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* Returns index of first edge crossing threshold (rising or falling).
 * Uses a 4-sample lookahead: pre-condition must hold 4 samples before the
 * crossing, eliminating noise spikes shorter than ~12 µs @ 340 kS/s. */
static uint16_t find_trigger(const uint16_t *buf, uint16_t cap_len, uint16_t send_n,
                              uint16_t threshold, uint8_t rising)
{
    uint16_t limit = (cap_len > send_n) ? (cap_len - send_n) : 0u;
    for (uint16_t i = 4u; i < limit; i++) {
        if (rising) {
            if (buf[i - 4u] < threshold && buf[i] >= threshold) return i;
        } else {
            if (buf[i - 4u] >= threshold && buf[i] < threshold) return i;
        }
    }
    return 0u;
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
  MX_DMA_Init();
  MX_ADC2_Init();
  MX_TIM6_Init();
  MX_DAC1_Init();
  MX_TIM7_Init();
  MX_ADC1_Init();
  MX_SPI1_Init();
  /* USER CODE BEGIN 2 */
  /* PA6 = ADC2_IN3 (timebase pot) — configure as analog input.
     CubeMX only configures PA0 (scope probe) for ADC2, so PA6 needs explicit init. */
  {
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin  = GPIO_PIN_6;
    gpio.Mode = GPIO_MODE_ANALOG;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &gpio);
  }

  HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
  HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);

  dma_buf_idx = 0;
  HAL_TIM_Base_Start(&htim6);
  HAL_TIM_Base_Start(&htim7);
  HAL_DAC_Start_DMA(&hdac1, DAC_CHANNEL_1,
                    (uint32_t *)sine_lut, 256u, DAC_ALIGN_12B_R);
  /* tft_init() is called in display_task after the scheduler starts,
     because HAL_Delay() needs SysTick→vApplicationTickHook→HAL_IncTick
     which only works once FreeRTOS is running. */
  /* USER CODE END 2 */

  /* Initialize leds */
  BSP_LED_Init(LED_GREEN);

  /* USER CODE BEGIN BSP */
  BSP_LED_On(LED_GREEN);
  /* USER CODE END BSP */

  /* Create FreeRTOS objects and start scheduler */
  /* USER CODE BEGIN WHILE */
  disp_queue = xQueueCreate(1u, sizeof(disp_frame_t));

  xTaskCreate(capture_task, "cap",  384u, NULL, 3u, &capture_task_handle);
  xTaskCreate(display_task, "disp", 320u, NULL, 2u, NULL);
  xTaskCreate(button_task,  "btn",  128u, NULL, 4u, NULL);

  vTaskStartScheduler();  /* never returns */

  /* USER CODE END WHILE */
  /* USER CODE BEGIN 3 */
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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief SPI1 Initialization Function (ST7789 TFT display)
  */
static void MX_SPI1_Init(void)
{
  hspi1.Instance               = SPI1;
  hspi1.Init.Mode              = SPI_MODE_MASTER;
  hspi1.Init.Direction         = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize          = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity       = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase          = SPI_PHASE_1EDGE;
  hspi1.Init.NSS               = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;  /* 170/8 = 21.25 MHz */
  hspi1.Init.FirstBit          = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode            = SPI_TIMODE_DISABLED;
  hspi1.Init.CRCCalculation    = SPI_CRCCALCULATION_DISABLED;
  hspi1.Init.CRCPolynomial     = 7;
  hspi1.Init.CRCLength         = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode          = SPI_NSS_PULSE_DISABLED;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.GainCompensation = 0;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_2;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_2CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief ADC2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC2_Init(void)
{

  /* USER CODE BEGIN ADC2_Init 0 */

  /* USER CODE END ADC2_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC2_Init 1 */

  /* USER CODE END ADC2_Init 1 */

  /** Common config
  */
  hadc2.Instance = ADC2;
  hadc2.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc2.Init.Resolution = ADC_RESOLUTION_12B;
  hadc2.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc2.Init.GainCompensation = 0;
  hadc2.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc2.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc2.Init.LowPowerAutoWait = DISABLE;
  hadc2.Init.ContinuousConvMode = DISABLE;
  hadc2.Init.NbrOfConversion = 1;
  hadc2.Init.DiscontinuousConvMode = DISABLE;
  hadc2.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T6_TRGO;
  hadc2.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc2.Init.DMAContinuousRequests = DISABLE;
  hadc2.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc2.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel — PA0 (ADC2_IN1) = scope probe input
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_47CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Injected Channel — PA6 (ADC2_IN3) = timebase pot RV3
  */
  ADC_InjectionConfTypeDef sConfigInjected = {0};
  sConfigInjected.InjectedChannel               = ADC_CHANNEL_3;
  sConfigInjected.InjectedRank                  = ADC_INJECTED_RANK_1;
  sConfigInjected.InjectedSamplingTime          = ADC_SAMPLETIME_47CYCLES_5;
  sConfigInjected.InjectedSingleDiff            = ADC_SINGLE_ENDED;
  sConfigInjected.InjectedOffsetNumber          = ADC_OFFSET_NONE;
  sConfigInjected.InjectedOffset                = 0;
  sConfigInjected.InjectedNbrOfConversion       = 1;
  sConfigInjected.InjectedDiscontinuousConvMode = DISABLE;
  sConfigInjected.AutoInjectedConv              = DISABLE;
  sConfigInjected.QueueInjectedContext          = DISABLE;
  sConfigInjected.ExternalTrigInjecConv         = ADC_INJECTED_SOFTWARE_START;
  sConfigInjected.ExternalTrigInjecConvEdge     = ADC_EXTERNALTRIGINJECCONV_EDGE_NONE;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc2, &sConfigInjected) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC2_Init 2 */

  /* USER CODE END ADC2_Init 2 */

}

/**
  * @brief DAC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_DAC1_Init(void)
{

  /* USER CODE BEGIN DAC1_Init 0 */

  /* USER CODE END DAC1_Init 0 */

  DAC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN DAC1_Init 1 */

  /* USER CODE END DAC1_Init 1 */

  /** DAC Initialization
  */
  hdac1.Instance = DAC1;
  if (HAL_DAC_Init(&hdac1) != HAL_OK)
  {
    Error_Handler();
  }

  /** DAC channel OUT1 config
  */
  sConfig.DAC_HighFrequency = DAC_HIGH_FREQUENCY_INTERFACE_MODE_AUTOMATIC;
  sConfig.DAC_DMADoubleDataMode = DISABLE;
  sConfig.DAC_SignedFormat = DISABLE;
  sConfig.DAC_SampleAndHold = DAC_SAMPLEANDHOLD_DISABLE;
  sConfig.DAC_Trigger = DAC_TRIGGER_T7_TRGO;  /* TIM7 drives DAC via DMA — no ISR needed */
  sConfig.DAC_Trigger2 = DAC_TRIGGER_NONE;
  sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
  sConfig.DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_EXTERNAL;
  sConfig.DAC_UserTrimming = DAC_TRIMMING_FACTORY;
  if (HAL_DAC_ConfigChannel(&hdac1, &sConfig, DAC_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DAC1_Init 2 */

  /* USER CODE END DAC1_Init 2 */

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 0;  /* matches entry 12 default */
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 16999; /* 10 kS/s — entry 12 default */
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
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

}

/**
  * @brief TIM7 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM7_Init(void)
{

  /* USER CODE BEGIN TIM7_Init 0 */

  /* USER CODE END TIM7_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM7_Init 1 */

  /* USER CODE END TIM7_Init 1 */
  htim7.Instance = TIM7;
  htim7.Init.Prescaler = 0;
  htim7.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim7.Init.Period = 13280; /* 170 MHz / 13281 / 256 LUT = 50 Hz sine */
  htim7.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim7) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim7, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM7_Init 2 */

  /* USER CODE END TIM7_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMAMUX1_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1 (ADC2): priority 6 — must be >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY (5)
     so vTaskNotifyGiveFromISR can be called from the completion callback */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 6, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
  /* DMA1_Channel2 (DAC DMA — configured but not used): keep at safe level */
  HAL_NVIC_SetPriority(DMA1_Channel2_IRQn, 7, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pins : BTN_STOP_Pin BTN_EDGE_Pin */
  GPIO_InitStruct.Pin = BTN_STOP_Pin|BTN_EDGE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    (void)htim;  /* DAC now uses TIM7-triggered DMA — no work to do in ISR */
}

/* DMA complete: notify capture_task via task notification */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance == ADC2) {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    if (capture_task_handle != NULL) {
      vTaskNotifyGiveFromISR(capture_task_handle, &xHigherPriorityTaskWoken);
    }
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
  }
}

/* FreeRTOS idle hook */
void vApplicationIdleHook(void) { }

/* FreeRTOS malloc-failed / stack-overflow hooks */
void vApplicationMallocFailedHook(void) { Error_Handler(); }

/* capture_task: ADC DMA → pot reads → trigger find → post to display/UART queues */
static void capture_task(void *arg)
{
  (void)arg;

  dma_buf_idx = 0u;
  HAL_ADC_Start_DMA(&hadc2, (uint32_t *)adc_buf[0], current_cap_len);

  for (;;) {
    /* 200 ms timeout: if DMA hasn't finished (slow timebase), read the timebase
       pot anyway so the user can always dial to a faster setting and escape. */
    if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500u)) == 0u) {
      HAL_ADC_Stop_DMA(&hadc2);
      /* Read only the timebase pot so TIM6 can be updated immediately */
      {
        /* Injected channel — no channel switching, no state conflict with DMA */
        uint16_t tb_raw = 0u;
        HAL_ADCEx_InjectedStart(&hadc2);
        if (HAL_ADCEx_InjectedPollForConversion(&hadc2, 10) == HAL_OK)
          tb_raw = (uint16_t)HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_1);
        HAL_ADCEx_InjectedStop(&hadc2);

        uint16_t inv     = tb_raw;
        uint8_t  new_idx = (uint8_t)(inv * TB_COUNT / 4096u);
        if (new_idx >= TB_COUNT) new_idx = (uint8_t)(TB_COUNT - 1u);
        if (new_idx != s_fs_idx) {
          s_fs_idx = new_idx;
          __HAL_TIM_SET_PRESCALER(&htim6, s_tb_arr[s_fs_idx].psc);
          __HAL_TIM_SET_AUTORELOAD(&htim6, s_tb_arr[s_fs_idx].arr);
          htim6.Instance->EGR = TIM_EGR_UG;
          current_fs      = 170000000UL /
                            ((uint32_t)(s_tb_arr[s_fs_idx].psc + 1u) *
                             (s_tb_arr[s_fs_idx].arr + 1UL));
          current_view_n  = s_tb_arr[s_fs_idx].view_n;
          current_cap_len = s_tb_arr[s_fs_idx].cap_len;
        }
      }
      HAL_ADC_Start_DMA(&hadc2, (uint32_t *)adc_buf[dma_buf_idx], current_cap_len);
      continue;
    }

    uint8_t idx = dma_buf_idx;
    HAL_ADC_Stop_DMA(&hadc2);
    latest_buf_idx = idx;

    if (hw_paused) { continue; }

    BSP_LED_Toggle(LED_GREEN);

    /* Read all three pots using regular single-shot conversions.
       ADC2 is stopped from DMA, so it can be polled like ADC1.
       After reading, restore ADC2 to scope input (ADC2_IN1) before DMA restart. */
    static uint16_t s_trig_ema = 2048u;  /* EMA keeps trigger stable despite pot noise */
    uint16_t trig_level   = TRIGGER_LEVEL;
    uint16_t vdiv_raw     = 4095u;   /* default = full-range view */
    uint16_t timebase_raw = 0u;
    {
      ADC_ChannelConfTypeDef ch = {0};
      ch.Rank         = ADC_REGULAR_RANK_1;
      ch.SamplingTime = ADC_SAMPLETIME_47CYCLES_5;
      ch.SingleDiff   = ADC_SINGLE_ENDED;
      ch.OffsetNumber = ADC_OFFSET_NONE;
      /* Trigger pot: PA1 = ADC1_IN2 */
      ch.Channel = ADC_CHANNEL_2;
      HAL_ADC_ConfigChannel(&hadc1, &ch);
      HAL_ADC_Start(&hadc1);
      if (HAL_ADC_PollForConversion(&hadc1, 10) == HAL_OK) {
        uint16_t raw = (uint16_t)HAL_ADC_GetValue(&hadc1);
        /* 7/8 old + 1/8 new — kills high-freq pot noise, tracks intentional turns */
        s_trig_ema = (uint16_t)((s_trig_ema * 7u + raw) >> 3u);
        trig_level = s_trig_ema;
      }
      HAL_ADC_Stop(&hadc1);
      /* V/div pot: PB0 = ADC1_IN15 */
      ch.Channel = ADC_CHANNEL_15;
      HAL_ADC_ConfigChannel(&hadc1, &ch);
      HAL_ADC_Start(&hadc1);
      if (HAL_ADC_PollForConversion(&hadc1, 10) == HAL_OK)
        vdiv_raw = (uint16_t)HAL_ADC_GetValue(&hadc1);
      HAL_ADC_Stop(&hadc1);
      /* Timebase pot: PA6 = ADC2_IN3 via injected channel — no switching needed */
      HAL_ADCEx_InjectedStart(&hadc2);
      if (HAL_ADCEx_InjectedPollForConversion(&hadc2, 10) == HAL_OK)
        timebase_raw = (uint16_t)HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_1);
      HAL_ADCEx_InjectedStop(&hadc2);
    }

    {
      /* CW = fastest (inv=0 → idx 0), CCW = slowest (inv=4095 → idx TB_COUNT-1). */
      uint16_t inv     = timebase_raw;
      uint8_t  new_idx = (uint8_t)(inv * TB_COUNT / 4096u);
      if (new_idx >= TB_COUNT) new_idx = (uint8_t)(TB_COUNT - 1u);
      if (new_idx != s_fs_idx) {
        s_fs_idx       = new_idx;
        __HAL_TIM_SET_PRESCALER(&htim6, s_tb_arr[s_fs_idx].psc);
        __HAL_TIM_SET_AUTORELOAD(&htim6, s_tb_arr[s_fs_idx].arr);
        htim6.Instance->EGR = TIM_EGR_UG;   /* force PSC reload immediately */
        current_fs      = 170000000UL /
                          ((uint32_t)(s_tb_arr[s_fs_idx].psc + 1u) *
                           (s_tb_arr[s_fs_idx].arr + 1UL));
        current_view_n  = s_tb_arr[s_fs_idx].view_n;
        current_cap_len = s_tb_arr[s_fs_idx].cap_len;
      }
    }

    /* Scan buffer for signal min/max → midpoint used for auto-centering and
       fallback trigger when the pot threshold misses the signal. */
    uint16_t sig_mid;
    {
        uint16_t amax = adc_buf[idx][0], amin = adc_buf[idx][0];
        for (uint16_t i = 1u; i < current_cap_len; i++) {
            if (adc_buf[idx][i] > amax) amax = adc_buf[idx][i];
            if (adc_buf[idx][i] < amin) amin = adc_buf[idx][i];
        }
        sig_mid = (uint16_t)((uint32_t)(amax + amin) >> 1u);
    }
    uint16_t display_center = auto_trig_level ? auto_trig_level : sig_mid;
    /* Trigger pot maps directly to the full ADC range — independent of V/div zoom. */
    if (trig_level < 2u)    trig_level = 2u;
    if (trig_level > 4093u) trig_level = 4093u;
    uint16_t trig_used = trig_level;

    uint16_t vdiv_out = vdiv_raw
                      | (edge_rising  ? 0x0000u : 0x8000u)
                      | (snap_pending ? 0x4000u : 0x0000u);
    snap_pending = 0u;

    /* send_n: display window size — limited by this entry's cap_len */
    uint16_t send_n = (current_cap_len < SEND_LEN) ? current_cap_len : SEND_LEN;
    uint16_t view_n = (current_view_n  < send_n)   ? current_view_n  : send_n;

    uint16_t trig = find_trigger(adc_buf[idx], current_cap_len, send_n, trig_used, edge_rising);
    if (trig == 0u) {
        trig = find_trigger(adc_buf[idx], current_cap_len, send_n, sig_mid, edge_rising);
    }
    const uint16_t *frame_ptr = adc_buf[idx] + trig;

    /* Copy snapshot for display_task only when it is idle — avoids a concurrent read */
    if (!disp_busy) {
      memcpy(disp_snap, frame_ptr, send_n * sizeof(uint16_t));
      disp_frame_t df = { disp_snap, view_n, current_fs, trig_used, vdiv_out, display_center };
      xQueueOverwrite(disp_queue, &df);
    }

    dma_buf_idx = (uint8_t)(1u - idx);
    HAL_ADC_Start_DMA(&hadc2, (uint32_t *)adc_buf[dma_buf_idx], current_cap_len);
  }
}

/* display_task: waits for a rendered frame and drives the TFT (~20 ms per frame) */
static void display_task(void *arg)
{
  (void)arg;

  tft_init();

  disp_frame_t f;
  for (;;) {
    if (xQueueReceive(disp_queue, &f, pdMS_TO_TICKS(100u)) == pdTRUE) {
      disp_busy = 1u;
      tft_draw_waveform(f.samples, f.n, f.fs_hz, f.trig_level, f.vdiv_out, f.display_center);
      disp_busy = 0u;
    }
  }
}

/* button_task: 20 ms polling loop — debounce PA8/PA9, update hw_paused and auto_trig_level */
static void button_task(void *arg)
{
  (void)arg;

  uint8_t    last_stop = 1u, last_edge = 1u;
  TickType_t wake = xTaskGetTickCount();

  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(5u));

    uint8_t btn_stop = (uint8_t)HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8);
    uint8_t btn_edge = (uint8_t)HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_9);

    if (last_stop && !btn_stop) {
      if (hw_paused) {
        /* Unfreeze: restart DMA into alternate buffer, then clear pause flag */
        uint8_t nidx = (uint8_t)(1u - dma_buf_idx);
        dma_buf_idx  = nidx;
        HAL_ADC_Start_DMA(&hadc2, (uint32_t *)adc_buf[nidx], current_cap_len);
        hw_paused = 0u;
      } else {
        hw_paused = 1u;
        BSP_LED_On(LED_GREEN);
      }
    }

    if (last_edge && !btn_edge) {
      /* Auto-center: set trigger display center to signal midpoint */
      uint8_t  bi   = latest_buf_idx;
      uint16_t amax = adc_buf[bi][0], amin = adc_buf[bi][0];
      for (uint16_t i = 1u; i < current_cap_len; i++) {
        if (adc_buf[bi][i] > amax) amax = adc_buf[bi][i];
        if (adc_buf[bi][i] < amin) amin = adc_buf[bi][i];
      }
      auto_trig_level = (uint16_t)((amax + amin) >> 1u);
      snap_pending    = 1u;
    }

    last_stop = btn_stop;
    last_edge = btn_edge;
  }
}


/* USER CODE END 4 */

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

/**
  * @}
  */

/**
  * @}
  */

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
