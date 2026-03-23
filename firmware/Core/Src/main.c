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
#include "FIR_Filter.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ADC_BUFFER_LEN 256
#define NUM_SECTIONS_200 10
#define NUM_SECTIONS_300 10
#define MOVING_AVERAGE_WINDOW 50

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

ADC_HandleTypeDef hadc1;

TIM_HandleTypeDef htim1;

/* USER CODE BEGIN PV */

// Normalized SOS rows. (Divided by a0 (1.0))
static Biquad iir_sections_200hz[NUM_SECTIONS_200] = {
    {.b0 = 1.000000000e+00f, .b1 = 1.817731492e-01f, .b2 = 1.000000000e+00f, .a1 = -5.114043343e-01f, .a2 = 9.408385549e-01f, .s1 = 0.0f, .s2 = 0.0f},
    {.b0 = 1.000000000e+00f, .b1 = -3.462790719e-01f, .b2 = 9.999998682e-01f, .a1 = -5.123913489e-01f, .a2 = 9.011118933e-01f, .s1 = 0.0f, .s2 = 0.0f},
    {.b0 = 1.000000000e+00f, .b1 = -4.457791474e-01f, .b2 = 1.000003443e+00f, .a1 = -5.167981094e-01f, .a2 = 9.662364643e-01f, .s1 = 0.0f, .s2 = 0.0f},
    {.b0 = 1.000000000e+00f, .b1 = -4.822161577e-01f, .b2 = 9.999861164e-01f, .a1 = -5.227347197e-01f, .a2 = 9.903131589e-01f, .s1 = 0.0f, .s2 = 0.0f},
    {.b0 = 1.000000000e+00f, .b1 = -4.958229855e-01f, .b2 = 1.000010863e+00f, .a1 = -5.452396904e-01f, .a2 = 8.653547086e-01f, .s1 = 0.0f, .s2 = 0.0f},
    {.b0 = 1.000000000e+00f, .b1 = -7.376838212e-01f, .b2 = 9.999893756e-01f, .a1 = -6.087075632e-01f, .a2 = 8.667012447e-01f, .s1 = 0.0f, .s2 = 0.0f},
    {.b0 = 1.000000000e+00f, .b1 = -7.501514053e-01f, .b2 = 1.000013543e+00f, .a1 = -6.612844109e-01f, .a2 = 9.019090418e-01f, .s1 = 0.0f, .s2 = 0.0f},
    {.b0 = 1.000000000e+00f, .b1 = -7.830050353e-01f, .b2 = 9.999966664e-01f, .a1 = -6.896887807e-01f, .a2 = 9.388571096e-01f, .s1 = 0.0f, .s2 = 0.0f},
    {.b0 = 1.000000000e+00f, .b1 = -8.688956143e-01f, .b2 = 1.000000125e+00f, .a1 = -7.017921012e-01f, .a2 = 9.715836091e-01f, .s1 = 0.0f, .s2 = 0.0f},
    {.b0 = 1.000000000e+00f, .b1 = -1.247849351e+00f, .b2 = 1.000000000e+00f, .a1 = -7.052291750e-01f, .a2 = 9.898940205e-01f, .s1 = 0.0f, .s2 = 0.0f},
};

static Biquad iir_sections_300hz[NUM_SECTIONS_300] = {
    {.b0 = 1.000000000e+00f, .b1 = 1.247849351e+00f, .b2 = 1.000000000e+00f, .a1 = 7.062009887e-01f, .a2 = 9.905708369e-01f, .s1 = 0.0f, .s2 = 0.0f},
    {.b0 = 1.000000000e+00f, .b1 = 8.688956415e-01f, .b2 = 1.000000132e+00f, .a1 = 7.005342754e-01f, .a2 = 9.690399731e-01f, .s1 = 0.0f, .s2 = 0.0f},
    {.b0 = 1.000000000e+00f, .b1 = 7.830040742e-01f, .b2 = 9.999968179e-01f, .a1 = 6.880611965e-01f, .a2 = 9.401949416e-01f, .s1 = 0.0f, .s2 = 0.0f},
    {.b0 = 1.000000000e+00f, .b1 = 7.501556228e-01f, .b2 = 1.000012371e+00f, .a1 = 6.625073327e-01f, .a2 = 9.032267995e-01f, .s1 = 0.0f, .s2 = 0.0f},
    {.b0 = 1.000000000e+00f, .b1 = 7.376804247e-01f, .b2 = 9.999904644e-01f, .a1 = 6.094699842e-01f, .a2 = 8.669010667e-01f, .s1 = 0.0f, .s2 = 0.0f},
    {.b0 = 1.000000000e+00f, .b1 = 4.958275787e-01f, .b2 = 1.000006169e+00f, .a1 = 5.459001025e-01f, .a2 = 8.654056807e-01f, .s1 = 0.0f, .s2 = 0.0f},
    {.b0 = 1.000000000e+00f, .b1 = 4.822102464e-01f, .b2 = 9.999923752e-01f, .a1 = 5.233932795e-01f, .a2 = 9.902019659e-01f, .s1 = 0.0f, .s2 = 0.0f},
    {.b0 = 1.000000000e+00f, .b1 = 4.457806362e-01f, .b2 = 1.000001720e+00f, .a1 = 5.159371137e-01f, .a2 = 9.680353106e-01f, .s1 = 0.0f, .s2 = 0.0f},
    {.b0 = 1.000000000e+00f, .b1 = 3.462790142e-01f, .b2 = 9.999999517e-01f, .a1 = 5.132989453e-01f, .a2 = 9.005511461e-01f, .s1 = 0.0f, .s2 = 0.0f},
    {.b0 = 1.000000000e+00f, .b1 = -1.817731491e-01f, .b2 = 1.000000000e+00f, .a1 = 5.099670152e-01f, .a2 = 9.386202115e-01f, .s1 = 0.0f, .s2 = 0.0f},
};

static const float iir_200_gain = 8.476931710e-04f;
static const float iir_300_gain = 8.476931710e-04f;

volatile uint16_t adc_buffer[ADC_BUFFER_LEN] = {0};
volatile uint16_t adc_write_index = 0;
volatile uint16_t adc_read_index = 0;
volatile uint16_t adc_buffer_overruns = 0;

static uint8_t gpio_state = 0; // 0 = RESET, 1 = SET
static float d_acc = 0.0f;
static uint16_t d_count = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_ICACHE_Init(void);
static void MX_TIM1_Init(void);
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

    /* USER CODE END SysInit */

    /* Initialize all configured peripherals */
    MX_GPIO_Init();
    MX_ADC1_Init();
    MX_ICACHE_Init();
    MX_TIM1_Init();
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

    biquad_cascade_reset(iir_sections_200hz, NUM_SECTIONS_200);
    biquad_cascade_reset(iir_sections_300hz, NUM_SECTIONS_300);

    /* USER CODE END 2 */

    /* Infinite loop */
    /* USER CODE BEGIN WHILE */
    while (1)
    {
        // While not caught up with ADC_WRITE_INDEX
        while (adc_read_index != adc_write_index)
        {
            // Increment read index
            adc_read_index = (adc_read_index + 1) % ADC_BUFFER_LEN;
            int newest = (int)adc_read_index - 1;

            float x = (float)ring_buff_at(adc_buffer, newest);

            // Filter H1 og H2
            float y200 = biquad_cascade_process(iir_sections_200hz, NUM_SECTIONS_200, x, iir_200_gain);
            float y300 = biquad_cascade_process(iir_sections_300hz, NUM_SECTIONS_300, x, iir_300_gain);

            float ay200 = fabsf(y200);
            float ay300 = fabsf(y300);

            float d = ay300 - ay200;

            // Midlingsfilter + digital output
            d_acc += d;
            d_count++;

            if (d_count >= MOVING_AVERAGE_WINDOW)
            {
                float d_avg = d_acc / (float)MOVING_AVERAGE_WINDOW;

                if (d_avg > 0.0f)
                {
                    if (!gpio_state)
                    {
                        gpio_state = 1;
                        HAL_GPIO_WritePin(Digital_out_GPIO_Port, Digital_out_Pin, GPIO_PIN_SET);
                    }
                }
                else
                {
                    if (gpio_state)
                    {
                        gpio_state = 0;
                        HAL_GPIO_WritePin(Digital_out_GPIO_Port, Digital_out_Pin, GPIO_PIN_RESET);
                    }
                }

                d_acc = 0.0f;
                d_count = 0;
            }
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
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_CSI;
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
    htim1.Init.Prescaler = 100;
    htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim1.Init.Period = 2500;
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

    /*Configure GPIO pin Output Level */
    HAL_GPIO_WritePin(Digital_out_GPIO_Port, Digital_out_Pin, GPIO_PIN_RESET);

    /*Configure GPIO pin : B1_BLUE_USER_BUTTON_Pin */
    GPIO_InitStruct.Pin = B1_BLUE_USER_BUTTON_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(B1_BLUE_USER_BUTTON_GPIO_Port, &GPIO_InitStruct);

    /*Configure GPIO pin : Digital_out_Pin */
    GPIO_InitStruct.Pin = Digital_out_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(Digital_out_GPIO_Port, &GPIO_InitStruct);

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
