/**
 * Underwater Magnetic Induction Messaging System - Receiver, stage 2 (bit decoder)
 * Board: NUCLEO-F401RE
 *
 * Reads the binary envelope from the H723ZG (PA0 -> PA6/PA7) and rebuilds
 * the 18-bit frames:
 *   - Rising edge on PA7 (EXTI) = start bit. EXTI is disabled and TIM10 is
 *     started with its counter preset to 183 so samples avoid bit edges.
 *   - TIM10 (~3 kHz, 333 us) samples PA6 52 times, 3 samples per bit.
 *   - Each bit is decided by majority vote of its 3 samples, the 16 data
 *     bits give two ASCII characters, sent to the PC GUI on USART2 (9600 baud).
 *   - EXTI on PA7 is re-enabled for the next frame.
 */

#include "main.h"

/* USER CODE BEGIN Includes */
#include <stdlib.h>
#include <stdio.h>
/* USER CODE END Includes */

TIM_HandleTypeDef htim10;
UART_HandleTypeDef huart2;

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM10_Init(void);

/* USER CODE BEGIN 0 */
uint8_t packet[52];             /* raw PA6 samples for one frame, then decoded bits */
int packet_index = 0;           /* next sample slot */
uint16_t decimal_value = 0;     /* 16 decoded data bits */
uint8_t size = 16;              /* data bits per frame */

/* Majority-vote the samples into 16 bits, split into 2 chars and send them over USART2. */
void process_samples()
{
    for (uint8_t i = 0; i < size; i++)
    {
        uint32_t sum = 0;
        uint8_t start_index = 4 + (i * 3);      /* samples 4-6, 7-9, 10-12, ... */

        for (uint8_t j = 0; j < 3; j++)
        {
            sum += packet[start_index + j];
        }

        packet[i] = (sum >= 2) ? 1 : 0;         /* 1 if at least 2 of 3 samples are high */
    }

    decimal_value = 0;
    for (uint8_t i = 0; i < size; i++)
    {
        decimal_value = (decimal_value << 1) | packet[i];
    }

    char first_char = (decimal_value >> 8) & 0xFF;
    char second_char = decimal_value & 0xFF;

    printf("%c%c", first_char, second_char);
    fflush(stdout);

    HAL_UART_Transmit(&huart2, (uint8_t*)&first_char, 1, HAL_MAX_DELAY);
    HAL_UART_Transmit(&huart2, (uint8_t*)&second_char, 1, HAL_MAX_DELAY);

    NVIC_ClearPendingIRQ(EXTI1_IRQn);
    HAL_NVIC_EnableIRQ(EXTI1_IRQn);
}

/* TIM10 tick (333 us): take one sample of PA6; after 52 samples decode the frame. */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim == &htim10)
    {
        if (packet_index < 52)
        {
            packet[packet_index] = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_6);
            packet_index = packet_index + 1;
        }
        else if (packet_index == 52)
        {
            packet_index = 0;
            HAL_TIM_Base_Stop_IT(&htim10);
            __HAL_TIM_SET_COUNTER(&htim10, 0);

            process_samples();

            __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_7);
            NVIC_ClearPendingIRQ(EXTI9_5_IRQn);
            HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
        }
    }
}

/* Start bit detected on PA7: mask further edges and start sampling. */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == GPIO_PIN_7)
    {
        HAL_NVIC_DisableIRQ(EXTI9_5_IRQn);
        NVIC_ClearPendingIRQ(EXTI9_5_IRQn);
        __HAL_TIM_SET_COUNTER(&htim10, 183);
        HAL_TIM_Base_Start_IT(&htim10);
    }
}
/* USER CODE END 0 */

int main(void)
{
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_USART2_UART_Init();
    MX_TIM10_Init();

    /* All processing happens in the EXTI and TIM10 interrupts */
    while (1)
    {
    }
}

/* 84 MHz SYSCLK from HSI via PLL */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
    RCC_OscInitStruct.PLL.PLLM = 16;
    RCC_OscInitStruct.PLL.PLLN = 336;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
    RCC_OscInitStruct.PLL.PLLQ = 7;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
    {
        Error_Handler();
    }
}

/* TIM10: 84 MHz / (83+1) = 1 MHz tick, period 333 ticks -> ~3 kHz sampling */
static void MX_TIM10_Init(void)
{
    htim10.Instance = TIM10;
    htim10.Init.Prescaler = 83;
    htim10.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim10.Init.Period = 332;
    htim10.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim10.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_Base_Init(&htim10) != HAL_OK)
    {
        Error_Handler();
    }
}

/* USART2 (ST-LINK virtual COM port): 9600 8N1 */
static void MX_USART2_UART_Init(void)
{
    huart2.Instance = USART2;
    huart2.Init.BaudRate = 9600;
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

/* PA6: data input, PA7: start-bit EXTI (rising edge), both pulled down */
static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOH_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

    GPIO_InitStruct.Pin = B1_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = LD2_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_6;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_7;
    GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
    GPIO_InitStruct.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    HAL_NVIC_SetPriority(EXTI9_5_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
}

void Error_Handler(void)
{
    __disable_irq();
    while (1)
    {
    }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
}
#endif /* USE_FULL_ASSERT */
