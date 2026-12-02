#include "board.h"
#include "config.h"

#include <math.h>

ADC_HandleTypeDef  hadc1;
DMA_HandleTypeDef  hdma_adc1;
DMA_HandleTypeDef  hdma_dac1;
DAC_HandleTypeDef  hdac1;
I2C_HandleTypeDef  hi2c1;
TIM_HandleTypeDef  htim1;
TIM_HandleTypeDef  htim6;
TIM_HandleTypeDef  htim7;
UART_HandleTypeDef huart2;
UART_HandleTypeDef hlpuart1;

volatile uint8_t         g_imu_ready;
volatile const uint16_t *g_eye_block;
volatile uint8_t         g_eye_ready;
volatile uint8_t         g_button_edge;
volatile uint32_t        g_button_edge_ms;

static uint16_t eye_buf[EYE_BUF_LEN];

#define SINE_LEN 32
static uint32_t sine_tbl[SINE_LEN];
static uint32_t buzzer_stop_ms;
static uint8_t  buzzer_on;

void Error_Handler(void)
{
    __disable_irq();
    /* Red LED solid on PE9 so a dead board is obvious, then hang. */
    GPIOE->MODER = (GPIOE->MODER & ~(3u << (9 * 2))) | (1u << (9 * 2));
    GPIOE->BSRR = GPIO_PIN_9;
    for (;;) {
    }
}

/* ---------- clocks: MSI 4 MHz -> PLL -> 120 MHz ---------- */

static void clock_init(void)
{
    RCC_OscInitTypeDef osc = { 0 };
    RCC_ClkInitTypeDef clk = { 0 };
    RCC_PeriphCLKInitTypeDef per = { 0 };

    __HAL_RCC_PWR_CLK_ENABLE();
    if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST) != HAL_OK)
        Error_Handler();

    osc.OscillatorType = RCC_OSCILLATORTYPE_MSI | RCC_OSCILLATORTYPE_HSI;
    osc.MSIState = RCC_MSI_ON;
    osc.MSICalibrationValue = RCC_MSICALIBRATION_DEFAULT;
    osc.MSIClockRange = RCC_MSIRANGE_6;              /* 4 MHz */
    osc.HSIState = RCC_HSI_ON;                       /* 16 MHz, for I2C1 */
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_MSI;
    osc.PLL.PLLM = 1;
    osc.PLL.PLLN = 60;                               /* 240 MHz VCO */
    osc.PLL.PLLP = RCC_PLLP_DIV2;
    osc.PLL.PLLQ = RCC_PLLQ_DIV2;
    osc.PLL.PLLR = RCC_PLLR_DIV2;                    /* 120 MHz */
    if (HAL_RCC_OscConfig(&osc) != HAL_OK)
        Error_Handler();

    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV1;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_5) != HAL_OK)
        Error_Handler();

    per.PeriphClockSelection = RCC_PERIPHCLK_I2C1 | RCC_PERIPHCLK_USART2 | RCC_PERIPHCLK_LPUART1;
    per.I2c1ClockSelection = RCC_I2C1CLKSOURCE_HSI;
    per.Usart2ClockSelection = RCC_USART2CLKSOURCE_PCLK1;
    per.Lpuart1ClockSelection = RCC_LPUART1CLKSOURCE_PCLK1;
    if (HAL_RCCEx_PeriphCLKConfig(&per) != HAL_OK)
        Error_Handler();
}

/* ---------- GPIO ---------- */

static void gpio_init(void)
{
    GPIO_InitTypeDef g = { 0 };

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();
    HAL_PWREx_EnableVddIO2();                        /* port G (LPUART1) */

    /* Eye sensors: PA3 (ADC1_IN8), PC0 (ADC1_IN1) */
    g.Mode = GPIO_MODE_ANALOG_ADC_CONTROL;
    g.Pull = GPIO_NOPULL;
    g.Pin = GPIO_PIN_3;
    HAL_GPIO_Init(GPIOA, &g);
    g.Pin = GPIO_PIN_0;
    HAL_GPIO_Init(GPIOC, &g);

    /* Buzzer: PA4 DAC1_OUT1 */
    g.Mode = GPIO_MODE_ANALOG;
    g.Pin = GPIO_PIN_4;
    HAL_GPIO_Init(GPIOA, &g);

    /* I2C1: PB8 SCL, PB9 SDA */
    g.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    g.Mode = GPIO_MODE_AF_OD;
    g.Pull = GPIO_PULLUP;            /* the Adafruit board has its own pull-ups too */
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = GPIO_AF4_I2C1;
    HAL_GPIO_Init(GPIOB, &g);

    /* MPU-6050 INT: PE7, rising edge */
    g.Pin = GPIO_PIN_7;
    g.Mode = GPIO_MODE_IT_RISING;
    g.Pull = GPIO_PULLDOWN;
    g.Alternate = 0;
    HAL_GPIO_Init(GPIOE, &g);

    /* User button B1: PC13, both edges (active high, external pull-down on board) */
    g.Pin = GPIO_PIN_13;
    g.Mode = GPIO_MODE_IT_RISING_FALLING;
    g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOC, &g);

    /* RGB LED: PE9 / PE11 / PE13, TIM1 CH1-3 */
    g.Pin = GPIO_PIN_9 | GPIO_PIN_11 | GPIO_PIN_13;
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Alternate = GPIO_AF1_TIM1;
    HAL_GPIO_Init(GPIOE, &g);

    /* USART2: PD5 TX, PD6 RX */
    g.Pin = GPIO_PIN_5 | GPIO_PIN_6;
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOD, &g);

    /* LPUART1: PG7 TX, PG8 RX */
    g.Pin = GPIO_PIN_7 | GPIO_PIN_8;
    g.Alternate = GPIO_AF8_LPUART1;
    HAL_GPIO_Init(GPIOG, &g);

    HAL_NVIC_SetPriority(EXTI9_5_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
    HAL_NVIC_SetPriority(EXTI15_10_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
}

/* ---------- ADC1 + TIM6 + DMA: eye sensors at 200 Hz, 16x oversampled ---------- */

static void adc_init(void)
{
    __HAL_RCC_ADC_CLK_ENABLE();
    __HAL_RCC_DMAMUX1_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();
    __HAL_RCC_TIM6_CLK_ENABLE();

    hdma_adc1.Instance = DMA1_Channel1;
    hdma_adc1.Init.Request = DMA_REQUEST_ADC1;
    hdma_adc1.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_adc1.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_adc1.Init.MemInc = DMA_MINC_ENABLE;
    hdma_adc1.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    hdma_adc1.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
    hdma_adc1.Init.Mode = DMA_CIRCULAR;
    hdma_adc1.Init.Priority = DMA_PRIORITY_HIGH;
    if (HAL_DMA_Init(&hdma_adc1) != HAL_OK)
        Error_Handler();
    __HAL_LINKDMA(&hadc1, DMA_Handle, hdma_adc1);
    HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);

    hadc1.Instance = ADC1;
    hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;   /* 30 MHz */
    hadc1.Init.Resolution = ADC_RESOLUTION_12B;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
    hadc1.Init.EOCSelection = ADC_EOC_SEQ_CONV;
    hadc1.Init.LowPowerAutoWait = DISABLE;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.NbrOfConversion = 2;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T6_TRGO;
    hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
    hadc1.Init.DMAContinuousRequests = ENABLE;
    hadc1.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
    hadc1.Init.OversamplingMode = ENABLE;
    hadc1.Init.Oversampling.Ratio = ADC_OVERSAMPLING_RATIO_16;
    hadc1.Init.Oversampling.RightBitShift = ADC_RIGHTBITSHIFT_4;   /* back to 12 bits */
    hadc1.Init.Oversampling.TriggeredMode = ADC_TRIGGEREDMODE_SINGLE_TRIGGER;
    hadc1.Init.Oversampling.OversamplingStopReset = ADC_REGOVERSAMPLING_CONTINUED_MODE;
    if (HAL_ADC_Init(&hadc1) != HAL_OK)
        Error_Handler();

    ADC_ChannelConfTypeDef ch = { 0 };
    ch.SamplingTime = ADC_SAMPLETIME_247CYCLES_5;   /* QRE1113 output is high impedance */
    ch.SingleDiff = ADC_SINGLE_ENDED;
    ch.OffsetNumber = ADC_OFFSET_NONE;
    ch.Channel = ADC_CHANNEL_8;                     /* PA3, left eye */
    ch.Rank = ADC_REGULAR_RANK_1;
    if (HAL_ADC_ConfigChannel(&hadc1, &ch) != HAL_OK)
        Error_Handler();
    ch.Channel = ADC_CHANNEL_1;                     /* PC0, right eye */
    ch.Rank = ADC_REGULAR_RANK_2;
    if (HAL_ADC_ConfigChannel(&hadc1, &ch) != HAL_OK)
        Error_Handler();

    /* TIM6: 120 MHz / 12000 = 10 kHz, / 50 = 200 Hz TRGO */
    htim6.Instance = TIM6;
    htim6.Init.Prescaler = 12000 - 1;
    htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim6.Init.Period = (10000 / EYE_RATE_HZ) - 1;
    htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
        Error_Handler();
    TIM_MasterConfigTypeDef m = { 0 };
    m.MasterOutputTrigger = TIM_TRGO_UPDATE;
    m.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &m) != HAL_OK)
        Error_Handler();
}

void board_start_eye_sampling(void)
{
    if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK)
        Error_Handler();
    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)eye_buf, EYE_BUF_LEN) != HAL_OK)
        Error_Handler();
    if (HAL_TIM_Base_Start(&htim6) != HAL_OK)
        Error_Handler();
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *h)
{
    (void)h;
    g_eye_block = &eye_buf[0];
    g_eye_ready = 1;
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *h)
{
    (void)h;
    g_eye_block = &eye_buf[EYE_BUF_LEN / 2];
    g_eye_ready = 1;
}

/* ---------- I2C1, 400 kHz from HSI16 ---------- */

static void i2c_init(void)
{
    __HAL_RCC_I2C1_CLK_ENABLE();
    hi2c1.Instance = I2C1;
    hi2c1.Init.Timing = 0x10320309;   /* RM0432 table: 16 MHz source, Fast-mode 400 kHz */
    hi2c1.Init.OwnAddress1 = 0;
    hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2 = 0;
    hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c1) != HAL_OK)
        Error_Handler();
    HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE);
}

/* ---------- TIM1 PWM: RGB LED at 1 kHz, duty 0..1000 ---------- */

static void led_init(void)
{
    __HAL_RCC_TIM1_CLK_ENABLE();
    htim1.Instance = TIM1;
    htim1.Init.Prescaler = 120 - 1;                 /* 1 MHz */
    htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim1.Init.Period = 1000 - 1;                   /* 1 kHz */
    htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim1.Init.RepetitionCounter = 0;
    htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
        Error_Handler();

    TIM_OC_InitTypeDef oc = { 0 };
    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = 0;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCNPolarity = TIM_OCNPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    oc.OCIdleState = TIM_OCIDLESTATE_RESET;
    oc.OCNIdleState = TIM_OCNIDLESTATE_RESET;
    if (HAL_TIM_PWM_ConfigChannel(&htim1, &oc, TIM_CHANNEL_1) != HAL_OK ||
        HAL_TIM_PWM_ConfigChannel(&htim1, &oc, TIM_CHANNEL_2) != HAL_OK ||
        HAL_TIM_PWM_ConfigChannel(&htim1, &oc, TIM_CHANNEL_3) != HAL_OK)
        Error_Handler();

    /* HAL_TIM_PWM_Start sets MOE for TIM1 (advanced timer). */
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
}

void led_set(uint16_t r, uint16_t g, uint16_t b)
{
    if (r > 1000) r = 1000;
    if (g > 1000) g = 1000;
    if (b > 1000) b = 1000;
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, r);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, g);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, b);
}

int button_pressed(void)
{
    return HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) == GPIO_PIN_SET;
}

/* ---------- DAC1 + TIM7 + DMA: piezo tones ---------- */

static void buzzer_init(void)
{
    __HAL_RCC_DAC1_CLK_ENABLE();
    __HAL_RCC_TIM7_CLK_ENABLE();

    for (int i = 0; i < SINE_LEN; i++)
        sine_tbl[i] = (uint32_t)(2047.5f + 2047.0f * sinf(6.2831853f * (float)i / SINE_LEN));

    hdma_dac1.Instance = DMA1_Channel2;
    hdma_dac1.Init.Request = DMA_REQUEST_DAC1_CH1;
    hdma_dac1.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_dac1.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_dac1.Init.MemInc = DMA_MINC_ENABLE;
    hdma_dac1.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
    hdma_dac1.Init.MemDataAlignment = DMA_MDATAALIGN_WORD;
    hdma_dac1.Init.Mode = DMA_CIRCULAR;
    hdma_dac1.Init.Priority = DMA_PRIORITY_LOW;
    if (HAL_DMA_Init(&hdma_dac1) != HAL_OK)
        Error_Handler();
    __HAL_LINKDMA(&hdac1, DMA_Handle1, hdma_dac1);
    HAL_NVIC_SetPriority(DMA1_Channel2_IRQn, 4, 0);
    HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);

    hdac1.Instance = DAC1;
    if (HAL_DAC_Init(&hdac1) != HAL_OK)
        Error_Handler();
    DAC_ChannelConfTypeDef c = { 0 };
    c.DAC_HighFrequency = DAC_HIGH_FREQUENCY_INTERFACE_MODE_ABOVE_80MHZ;
    c.DAC_SampleAndHold = DAC_SAMPLEANDHOLD_DISABLE;
    c.DAC_Trigger = DAC_TRIGGER_T7_TRGO;
    c.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
    c.DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_DISABLE;
    c.DAC_UserTrimming = DAC_TRIMMING_FACTORY;
    if (HAL_DAC_ConfigChannel(&hdac1, &c, DAC_CHANNEL_1) != HAL_OK)
        Error_Handler();

    htim7.Instance = TIM7;
    htim7.Init.Prescaler = 0;
    htim7.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim7.Init.Period = 1249;                       /* overwritten per tone */
    htim7.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&htim7) != HAL_OK)
        Error_Handler();
    TIM_MasterConfigTypeDef m = { 0 };
    m.MasterOutputTrigger = TIM_TRGO_UPDATE;
    m.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim7, &m) != HAL_OK)
        Error_Handler();
}

static void buzzer_stop(void)
{
    HAL_TIM_Base_Stop(&htim7);
    HAL_DAC_Stop_DMA(&hdac1, DAC_CHANNEL_1);
    buzzer_on = 0;
}

void buzzer_beep(uint16_t freq_hz, uint16_t ms)
{
    if (freq_hz < 100 || freq_hz > 10000)
        return;
    if (buzzer_on)
        buzzer_stop();
    uint32_t arr = HAL_RCC_GetPCLK1Freq() / ((uint32_t)freq_hz * SINE_LEN);
    __HAL_TIM_SET_COUNTER(&htim7, 0);
    __HAL_TIM_SET_AUTORELOAD(&htim7, arr - 1);
    HAL_DAC_Start_DMA(&hdac1, DAC_CHANNEL_1, sine_tbl, SINE_LEN, DAC_ALIGN_12B_R);
    HAL_TIM_Base_Start(&htim7);
    buzzer_on = 1;
    buzzer_stop_ms = HAL_GetTick() + ms;
}

void buzzer_poll(uint32_t now)
{
    if (buzzer_on && (int32_t)(now - buzzer_stop_ms) >= 0)
        buzzer_stop();
}

/* ---------- UARTs ---------- */

static void uart_init(void)
{
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_LPUART1_CLK_ENABLE();

    huart2.Instance = USART2;
    huart2.Init.BaudRate = 115200;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.Mode = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
    if (HAL_UART_Init(&huart2) != HAL_OK)
        Error_Handler();

    hlpuart1.Instance = LPUART1;
    hlpuart1.Init = huart2.Init;
    if (HAL_UART_Init(&hlpuart1) != HAL_OK)
        Error_Handler();

    HAL_NVIC_SetPriority(USART2_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
    HAL_NVIC_SetPriority(LPUART1_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(LPUART1_IRQn);
}

/* ---------- EXTI ---------- */

void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
    if (pin == GPIO_PIN_7) {
        g_imu_ready = 1;
    } else if (pin == GPIO_PIN_13) {
        g_button_edge = 1;
        g_button_edge_ms = HAL_GetTick();
    }
}

void board_init(void)
{
    HAL_Init();
    clock_init();
    gpio_init();
    uart_init();
    i2c_init();
    adc_init();
    led_init();
    buzzer_init();
}
