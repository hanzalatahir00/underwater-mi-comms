/**
 * Underwater Magnetic Induction Messaging System - Receiver, stage 1 (envelope detector)
 * Board: NUCLEO-H723ZG
 *
 * ADC1 (PF11) samples the RX coil at ~1 MHz (TIM6 trigger) into a 32-sample
 * circular DMA buffer. Each half-buffer is run through a 32-tap low-pass FIR
 * (CMSIS-DSP) that acts as an envelope detector, then thresholded:
 *   filtered > 200 -> PA0 high (carrier present, bit 1)
 *   filtered <= 200 -> PA0 low  (no carrier, bit 0)
 * PA0 feeds the STM32F401RE decoder. The filtered signal is also written to
 * DAC1 (PA4) for viewing on a scope.
 */

#include "main.h"
#include "adc.h"
#include "dac.h"
#include "dma.h"
#include "eth.h"
#include "memorymap.h"
#include "tim.h"
#include "usart.h"
#include "usb_otg.h"
#include "gpio.h"

/* USER CODE BEGIN Includes */
#include "arm_math.h"
#include <stdint.h>
/* USER CODE END Includes */

/* USER CODE BEGIN PD */
#define N 32            /* DMA buffer length */
#define halfN 16        /* samples processed per half-transfer callback */
#define NUM_TAPS 32     /* FIR length */
/* USER CODE END PD */

/* USER CODE BEGIN PV */
uint32_t adc_buffer[N];
uint32_t dac_buffer[N];
float32_t filt_out[N];
float32_t filt_in[N];
float32_t *filt_in_ptr = &filt_in[0];
float32_t *filt_out_ptr = &filt_out[0];

arm_fir_instance_f32 filter1;
float32_t State[halfN + NUM_TAPS - 1];

/* 32-tap symmetric low-pass FIR */
float32_t Coeffs[NUM_TAPS] = {
    -0.0022602601159969343, 0.006010398232904148, 0.007470004655103004, 0.010945657685822466,
     0.015601811289707498,  0.021173664135196796, 0.027497751517764957, 0.034391012117894776,
     0.04162180978016213,   0.048900688749875944, 0.05594991644751284,  0.06243903297321116,
     0.06806328954933381,   0.07255259203915854,  0.07568053507937578,  0.07728253433110004,
     0.07728253433110004,   0.07568053507937578,  0.07255259203915854,  0.06806328954933381,
     0.06243903297321116,   0.05594991644751284,  0.048900688749875944, 0.04162180978016213,
     0.034391012117894776,  0.027497751517764957, 0.021173664135196796, 0.015601811289707498,
     0.010945657685822466,  0.007470004655103004, 0.006010398232904148, -0.0022602601159969343
};
/* USER CODE END PV */

void SystemClock_Config(void);

int main(void)
{
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_DMA_Init();
    MX_USB_OTG_HS_USB_Init();
    MX_ADC1_Init();
    MX_ETH_Init();
    MX_USART3_UART_Init();
    MX_TIM6_Init();
    MX_DAC1_Init();

    /* USER CODE BEGIN 2 */
    HAL_ADC_Start_DMA(&hadc1, adc_buffer, N);
    HAL_DAC_Start_DMA(&hdac1, DAC_CHANNEL_1, dac_buffer, N, DAC_ALIGN_12B_R);
    HAL_TIM_Base_Start(&htim6);
    arm_fir_init_f32(&filter1, NUM_TAPS, &Coeffs[0], &State[0], halfN);
    /* USER CODE END 2 */

    /* All processing happens in the ADC DMA callbacks */
    while (1)
    {
    }
}

/* 550 MHz SYSCLK from HSE (bypass) via PLL1 */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);
    while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48 | RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
    RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM = 4;
    RCC_OscInitStruct.PLL.PLLN = 275;
    RCC_OscInitStruct.PLL.PLLP = 1;
    RCC_OscInitStruct.PLL.PLLQ = 4;
    RCC_OscInitStruct.PLL.PLLR = 2;
    RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_1;
    RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
    RCC_OscInitStruct.PLL.PLLFRACN = 0;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2
                                | RCC_CLOCKTYPE_D3PCLK1 | RCC_CLOCKTYPE_D1PCLK1;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
    RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
    {
        Error_Handler();
    }
}

/* USER CODE BEGIN 4 */
/* First half of adc_buffer ready: filter samples 0..15 and drive PA0. */
void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef* hadc1)
{
    for (int n = 0; n < halfN; n++)
    {
        filt_in[n] = (float32_t) adc_buffer[n];
    }

    arm_fir_f32(&filter1, filt_in_ptr, filt_out_ptr, halfN);

    for (int n = 0; n < halfN; n++)
    {
        dac_buffer[n] = (uint32_t) filt_out[n];
        if (filt_out[n] <= 200)
        {
            HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, 0);
        }
        else
        {
            HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, 1);
        }
    }
}

/* Second half of adc_buffer ready: filter samples 16..31 and drive PA0. */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc1)
{
    for (int n = halfN; n < N; n++)
    {
        filt_in[n] = (float32_t) adc_buffer[n];
    }

    arm_fir_f32(&filter1, filt_in_ptr + halfN, filt_out_ptr + halfN, halfN);

    for (int n = halfN; n < N; n++)
    {
        dac_buffer[n] = (uint32_t) filt_out[n];
        if (filt_out[n] <= 200)
        {
            HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, 0);
        }
        else
        {
            HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, 1);
        }
    }
}
/* USER CODE END 4 */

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
