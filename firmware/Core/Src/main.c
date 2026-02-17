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

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define FIR_TAPS 257
#define FIR_HALF (FIR_TAPS / 2)
#define ADC_BUFFER_LEN 512

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

ADC_HandleTypeDef hadc1;

DAC_HandleTypeDef hdac1;

TIM_HandleTypeDef htim1;

/* USER CODE BEGIN PV */
volatile uint16_t adc_buffer[ADC_BUFFER_LEN] = {0};
volatile uint16_t adc_write_index = 0;
volatile uint16_t adc_read_index = 0;
volatile uint16_t adc_buffer_overruns = 0;

// FIR-Filter, Type: Low-pass; Order: 90; Sampling rate: 48kHz; Cutoff: 1750Hz
static const float fir_coeffs[FIR_TAPS] = {
    -0.0001721742f, -0.0001464998f, -0.0001129831f, -0.0000728287f,
    -0.0000275286f, 0.0000211558f, 0.0000712209f, 0.0001204600f,
    0.0001665190f, 0.0002069698f, 0.0002394030f, 0.0002615385f,
    0.0002713507f, 0.0002672041f, 0.0002479904f, 0.0002132589f,
    0.0001633298f, 0.0000993788f, 0.0000234835f, -0.0000613794f,
    -0.0001513916f, -0.0002420114f, -0.0003281521f, -0.0004044177f,
    -0.0004653873f, -0.0005059361f, -0.0005215765f, -0.0005087996f,
    -0.0004653940f, -0.0003907208f, -0.0002859201f, -0.0001540300f,
    0.0000000000f, 0.0001694115f, 0.0003458622f, 0.0005197709f,
    0.0006807716f, 0.0008182604f, 0.0009220088f, 0.0009828109f,
    0.0009931290f, 0.0009476963f, 0.0008440364f, 0.0006828608f,
    0.0004683085f, 0.0002080011f, -0.0000871058f, -0.0004030837f,
    -0.0007235987f, -0.0010306693f, -0.0013055831f, -0.0015299314f,
    -0.0016867078f, -0.0017614116f, -0.0017430900f, -0.0016252541f,
    -0.0014066038f, -0.0010915067f, -0.0006901826f, -0.0002185639f,
    0.0003021859f, 0.0008464898f, 0.0013854890f, 0.0018884453f,
    0.0023243516f, 0.0026636737f, 0.0028801314f, 0.0029524214f,
    0.0028657784f, 0.0026132763f, 0.0021967777f, 0.0016274545f,
    0.0009258230f, 0.0001212577f, -0.0007490216f, -0.0016414680f,
    -0.0025081803f, -0.0032992489f, -0.0039653714f, -0.0044606103f,
    -0.0047451511f, -0.0047879109f, -0.0045688461f, -0.0040808150f,
    -0.0033308676f, -0.0023408580f, -0.0011473031f, 0.0001995501f,
    0.0016374492f, 0.0030946110f, 0.0044928615f, 0.0057513209f,
    0.0067904739f, 0.0075364417f, 0.0079252492f, 0.0079068726f,
    0.0074488506f, 0.0065392566f, 0.0051888477f, 0.0034322427f,
    0.0013280174f, -0.0010423413f, -0.0035766319f, -0.0061552373f,
    -0.0086454231f, -0.0109064802f, -0.0127955100f, -0.0141736121f,
    -0.0149122068f, -0.0148992075f, -0.0140447575f, -0.0122862547f,
    -0.0095924116f, -0.0059661370f, -0.0014460721f, 0.0038933294f,
    0.0099432239f, 0.0165632821f, 0.0235859868f, 0.0308221736f,
    0.0380676005f, 0.0451102887f, 0.0517383324f, 0.0577478536f,
    0.0629507674f, 0.0671820250f, 0.0703060242f, 0.0722219103f,
    0.0728675363f, 0.0722219103f, 0.0703060242f, 0.0671820250f,
    0.0629507674f, 0.0577478536f, 0.0517383324f, 0.0451102887f,
    0.0380676005f, 0.0308221736f, 0.0235859868f, 0.0165632821f,
    0.0099432239f, 0.0038933294f, -0.0014460721f, -0.0059661370f,
    -0.0095924116f, -0.0122862547f, -0.0140447575f, -0.0148992075f,
    -0.0149122068f, -0.0141736121f, -0.0127955100f, -0.0109064802f,
    -0.0086454231f, -0.0061552373f, -0.0035766319f, -0.0010423413f,
    0.0013280174f, 0.0034322427f, 0.0051888477f, 0.0065392566f,
    0.0074488506f, 0.0079068726f, 0.0079252492f, 0.0075364417f,
    0.0067904739f, 0.0057513209f, 0.0044928615f, 0.0030946110f,
    0.0016374492f, 0.0001995501f, -0.0011473031f, -0.0023408580f,
    -0.0033308676f, -0.0040808150f, -0.0045688461f, -0.0047879109f,
    -0.0047451511f, -0.0044606103f, -0.0039653714f, -0.0032992489f,
    -0.0025081803f, -0.0016414680f, -0.0007490216f, 0.0001212577f,
    0.0009258230f, 0.0016274545f, 0.0021967777f, 0.0026132763f,
    0.0028657784f, 0.0029524214f, 0.0028801314f, 0.0026636737f,
    0.0023243516f, 0.0018884453f, 0.0013854890f, 0.0008464898f,
    0.0003021859f, -0.0002185639f, -0.0006901826f, -0.0010915067f,
    -0.0014066038f, -0.0016252541f, -0.0017430900f, -0.0017614116f,
    -0.0016867078f, -0.0015299314f, -0.0013055831f, -0.0010306693f,
    -0.0007235987f, -0.0004030837f, -0.0000871058f, 0.0002080011f,
    0.0004683085f, 0.0006828608f, 0.0008440364f, 0.0009476963f,
    0.0009931290f, 0.0009828109f, 0.0009220088f, 0.0008182604f,
    0.0006807716f, 0.0005197709f, 0.0003458622f, 0.0001694115f,
    0.0000000000f, -0.0001540300f, -0.0002859201f, -0.0003907208f,
    -0.0004653940f, -0.0005087996f, -0.0005215765f, -0.0005059361f,
    -0.0004653873f, -0.0004044177f, -0.0003281521f, -0.0002420114f,
    -0.0001513916f, -0.0000613794f, 0.0000234835f, 0.0000993788f,
    0.0001633298f, 0.0002132589f, 0.0002479904f, 0.0002672041f,
    0.0002713507f, 0.0002615385f, 0.0002394030f, 0.0002069698f,
    0.0001665190f, 0.0001204600f, 0.0000712209f, 0.0000211558f,
    -0.0000275286f, -0.0000728287f, -0.0001129831f, -0.0001464998f,
    -0.0001721742f};

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_ICACHE_Init(void);
static void MX_TIM1_Init(void);
static void MX_DAC1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/**
 * @brief  Configure the MPU attributes.
 * @note   The Base Address is RO area
 *   None
 * @retval None
 */
void MPU_Config(void)
{
    MPU_Attributes_InitTypeDef attr;
    MPU_Region_InitTypeDef region;

    /* Disable MPU before perloading and config update */
    HAL_MPU_Disable();

    /* Define cacheable memory via MPU */
    attr.Number = MPU_ATTRIBUTES_NUMBER0;
    attr.Attributes = INNER_OUTER(MPU_NOT_CACHEABLE);
    HAL_MPU_ConfigMemoryAttributes(&attr);

    /* BaseAddress-LimitAddress configuration */
    region.Enable = MPU_REGION_ENABLE;
    region.Number = MPU_REGION_NUMBER0;
    region.AttributesIndex = MPU_ATTRIBUTES_NUMBER0;
    region.BaseAddress = 0x08FFF800;
    region.LimitAddress = 0x08FFFFFF;
    region.AccessPermission = MPU_REGION_ALL_RW;
    region.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
    region.IsShareable = MPU_ACCESS_NOT_SHAREABLE;
    HAL_MPU_ConfigRegion(&region);

    /* Enable the MPU */
    HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
}

// Wraps any index (positive or negaive) into a valid array index
// and returns the value at that index.
static inline uint16_t ring_buff_at(const volatile uint16_t *buf, int index)
{
    index %= ADC_BUFFER_LEN;
    if (index < 0)
    {
        index += ADC_BUFFER_LEN;
    }
    return buf[index];
}

static inline uint16_t clamp_u12(int32_t x)
{
    if (x < 0)
        return 0;
    if (x > 4095)
        return 4095;
    return (uint16_t)x;
}
/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void)
{

    /* USER CODE BEGIN 1 */
    MPU_Config();
    /* USER CODE END 1 */

    /* MCU Configuration--------------------------------------------------------*/

    /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
    HAL_Init();

    /* USER CODE BEGIN Init */

    /* USER CODE END Init */

    /* Configure the system clock */
    SystemClock_Config();

    /* USER CODE BEGIN SysInit */

    // FOR TIMING AND DEBUG!
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    /* USER CODE END SysInit */

    /* Initialize all configured peripherals */
    MX_GPIO_Init();
    MX_ADC1_Init();
    MX_ICACHE_Init();
    MX_TIM1_Init();
    MX_DAC1_Init();
    /* USER CODE BEGIN 2 */
    // Calibrate ADC (use correct HAL signature: hadc, SingleDiff)
    if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK)
    {
        Error_Handler();
    }

    // Enable ADC in interrupt mode
    if (HAL_ADC_Start_IT(&hadc1) != HAL_OK)
    {
        Error_Handler();
    }

    // Start timer PWM
    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK)
    {
        Error_Handler();
    }

    // Start DAC
    if (HAL_DAC_Start(&hdac1, DAC_CHANNEL_2) != HAL_OK)
    {
    }

    /* USER CODE END 2 */

    /* Infinite loop */
    /* USER CODE BEGIN WHILE */
    while (1)
    {
        // While not caught up with ADC_WRITE_INDEX
        while (adc_read_index != adc_write_index)
        {
            volatile uint32_t start = DWT->CYCCNT;

            // Increment read index
            adc_read_index = (adc_read_index + 1) % ADC_BUFFER_LEN;
            int newest = (int)adc_read_index - 1;

            // ------- FIR Filtering -------
            float acc = 0.0f;

            // // Normal FIR-Filtering
            // for (int k = 0; k < FIR_TAPS; k++)
            // {
            //     const int idx = newest - k;
            //     acc += fir_coeffs[k] * (float)ring_buff_at(adc_buffer, idx);
            // }

            // Optimized using symetry
            for (int k = 0; k < FIR_HALF; k++)
            {
                // Most recent element (adc_read_index - 1) minus k (steps ago)
                const int idx0 = newest - k;
                const int idx1 = newest - (FIR_TAPS - 1 - k);

                // Get samples
                const uint16_t x0 = ring_buff_at(adc_buffer, idx0);
                const uint16_t x1 = ring_buff_at(adc_buffer, idx1);

                // Add to sum
                acc += fir_coeffs[k] * ((float)x0 + (float)x1);
            }

            // Add center tap
            acc += fir_coeffs[FIR_HALF] * (float)ring_buff_at(adc_buffer, newest - FIR_HALF);

            const int32_t out_sample = (int32_t)lroundf(acc);
            const uint16_t dac = clamp_u12(out_sample);

            HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_2, DAC_ALIGN_12B_R, dac);

            // DEBUG/TIME MEASUREMENT
            volatile uint32_t cycles = DWT->CYCCNT - start;
            volatile float us = (float)cycles / (SystemCoreClock / 1e6f);
        }
        /* USER CODE END WHILE */

        /* USER CODE BEGIN 3 */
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
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

    while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY))
    {
    }

    /** Initializes the RCC Oscillators according to the specified parameters
     * in the RCC_OscInitTypeDef structure.
     */
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSI | RCC_OSCILLATORTYPE_CSI;
    RCC_OscInitStruct.LSIState = RCC_LSI_ON;
    RCC_OscInitStruct.CSIState = RCC_CSI_ON;
    RCC_OscInitStruct.CSICalibrationValue = RCC_CSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLL1_SOURCE_CSI;
    RCC_OscInitStruct.PLL.PLLM = 1;
    RCC_OscInitStruct.PLL.PLLN = 125;
    RCC_OscInitStruct.PLL.PLLP = 2;
    RCC_OscInitStruct.PLL.PLLQ = 2;
    RCC_OscInitStruct.PLL.PLLR = 2;
    RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1_VCIRANGE_2;
    RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1_VCORANGE_WIDE;
    RCC_OscInitStruct.PLL.PLLFRACN = 0;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    /** Initializes the CPU, AHB and APB buses clocks
     */
    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2 | RCC_CLOCKTYPE_PCLK3;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
    RCC_ClkInitStruct.APB3CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
    {
        Error_Handler();
    }

    /** Configure the programming delay
     */
    __HAL_FLASH_SET_PROGRAM_DELAY(FLASH_PROGRAMMING_DELAY_2);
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

    ADC_ChannelConfTypeDef sConfig = {0};

    /* USER CODE BEGIN ADC1_Init 1 */

    /* USER CODE END ADC1_Init 1 */

    /** Common config
     */
    hadc1.Instance = ADC1;
    hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV8;
    hadc1.Init.Resolution = ADC_RESOLUTION_12B;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
    hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    hadc1.Init.LowPowerAutoWait = DISABLE;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.NbrOfConversion = 1;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T1_TRGO;
    hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
    hadc1.Init.DMAContinuousRequests = DISABLE;
    hadc1.Init.SamplingMode = ADC_SAMPLING_MODE_NORMAL;
    hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
    hadc1.Init.OversamplingMode = DISABLE;
    if (HAL_ADC_Init(&hadc1) != HAL_OK)
    {
        Error_Handler();
    }

    /** Configure Regular Channel
     */
    sConfig.Channel = ADC_CHANNEL_1;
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

    /** DAC channel OUT2 config
     */
    sConfig.DAC_HighFrequency = DAC_HIGH_FREQUENCY_INTERFACE_MODE_ABOVE_160MHZ;
    sConfig.DAC_DMADoubleDataMode = DISABLE;
    sConfig.DAC_SignedFormat = DISABLE;
    sConfig.DAC_SampleAndHold = DAC_SAMPLEANDHOLD_DISABLE;
    sConfig.DAC_Trigger = DAC_TRIGGER_NONE;
    sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
    sConfig.DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_EXTERNAL;
    sConfig.DAC_UserTrimming = DAC_TRIMMING_FACTORY;
    if (HAL_DAC_ConfigChannel(&hdac1, &sConfig, DAC_CHANNEL_2) != HAL_OK)
    {
        Error_Handler();
    }
    /* USER CODE BEGIN DAC1_Init 2 */

    /* USER CODE END DAC1_Init 2 */
}

/**
 * @brief ICACHE Initialization Function
 * @param None
 * @retval None
 */
static void MX_ICACHE_Init(void)
{

    /* USER CODE BEGIN ICACHE_Init 0 */

    /* USER CODE END ICACHE_Init 0 */

    /* USER CODE BEGIN ICACHE_Init 1 */

    /* USER CODE END ICACHE_Init 1 */

    /** Enable instruction cache (default 2-ways set associative cache)
     */
    if (HAL_ICACHE_Enable() != HAL_OK)
    {
        Error_Handler();
    }
    /* USER CODE BEGIN ICACHE_Init 2 */

    /* USER CODE END ICACHE_Init 2 */
}

/**
 * @brief TIM1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM1_Init(void)
{

    /* USER CODE BEGIN TIM1_Init 0 */

    /* USER CODE END TIM1_Init 0 */

    TIM_ClockConfigTypeDef sClockSourceConfig = {0};
    TIM_MasterConfigTypeDef sMasterConfig = {0};
    TIM_OC_InitTypeDef sConfigOC = {0};
    TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

    /* USER CODE BEGIN TIM1_Init 1 */

    /* USER CODE END TIM1_Init 1 */
    htim1.Instance = TIM1;
    htim1.Init.Prescaler = 0;
    htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim1.Init.Period = 5208;
    htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim1.Init.RepetitionCounter = 0;
    htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
    {
        Error_Handler();
    }
    sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
    if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
    {
        Error_Handler();
    }
    if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
    {
        Error_Handler();
    }
    sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
    sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
    sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
    {
        Error_Handler();
    }
    sConfigOC.OCMode = TIM_OCMODE_PWM1;
    sConfigOC.Pulse = 0;
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
    sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
    sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
    if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
    {
        Error_Handler();
    }
    sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
    sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
    sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
    sBreakDeadTimeConfig.DeadTime = 0;
    sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
    sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
    sBreakDeadTimeConfig.BreakFilter = 0;
    sBreakDeadTimeConfig.BreakAFMode = TIM_BREAK_AFMODE_INPUT;
    sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
    sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
    sBreakDeadTimeConfig.Break2Filter = 0;
    sBreakDeadTimeConfig.Break2AFMode = TIM_BREAK_AFMODE_INPUT;
    sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
    if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
    {
        Error_Handler();
    }
    /* USER CODE BEGIN TIM1_Init 2 */

    /* USER CODE END TIM1_Init 2 */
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
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    /*Configure GPIO pin : B1_BLUE_USER_BUTTON_Pin */
    GPIO_InitStruct.Pin = B1_BLUE_USER_BUTTON_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(B1_BLUE_USER_BUTTON_GPIO_Port, &GPIO_InitStruct);

    /* USER CODE BEGIN MX_GPIO_Init_2 */

    /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
// Conversion complete callback
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        uint16_t next_write = (adc_write_index + 1) % ADC_BUFFER_LEN;
        if (next_write == adc_read_index)
        {
            // We have arrived at the write index:
            // Buffer is full - main loop is too slow
            adc_buffer_overruns++;
        }
        else
        {
            adc_buffer[adc_write_index] = HAL_ADC_GetValue(hadc);
            adc_write_index = next_write;
        }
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
