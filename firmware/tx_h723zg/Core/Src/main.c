/**
 * Underwater Magnetic Induction Messaging System - Transmitter
 * Board: NUCLEO-H723ZG
 *
 * Receives ASCII text from the PC GUI over USART3 (9600 baud), packs two
 * characters per 18-bit frame (1 start bit, 16 data bits, 1 stop bit) and
 * transmits each bit as OOK at 1000 bit/s:
 *   - TIM7 (1 kHz) interrupt steps through the frame, one bit per tick.
 *   - Bit = 1: DAC1 plays a 10-sample sine table via DMA, triggered by
 *     TIM6 (~1 MHz) -> ~100 kHz carrier on PA4.
 *   - Bit = 0: DAC DMA stopped -> no carrier.
 * PA4 -> coupling capacitor -> PA05 power amplifier -> TX coil.
 */

#include "main.h"
#include "dac.h"
#include "dma.h"
#include "eth.h"
#include "memorymap.h"
#include "tim.h"
#include "usart.h"
#include "usb_otg.h"
#include "gpio.h"

/* USER CODE BEGIN Includes */
#include "string.h"
#include <stdlib.h>
#include <stdio.h>
/* USER CODE END Includes */

void SystemClock_Config(void);

/* USER CODE BEGIN 0 */
#define MAX_BITS 18                 /* 1 start + 16 data + 1 stop */

uint8_t bin_data[MAX_BITS] = {0};   /* current frame, one bit per element */
uint8_t i = 0;                      /* bit index inside the frame */
uint8_t restartcheck = 0;           /* set by TIM7 ISR when a frame is done */
uint8_t stop = 0;                   /* set when the whole message is sent */
uint8_t last_frame = 0;             /* set when the frame being sent is the last one */
uint8_t sending = 0;                /* 1 while a message is being transmitted */
uint8_t byte;                       /* UART RX byte */
uint8_t idx = 0;                    /* write index into text[] */

/* One period of the carrier: 10 samples, 12-bit, centred on 2048 */
uint32_t sine_val[] = {2048, 3251, 3995, 3995, 3251, 2048, 844, 100, 100, 844};

char text[100];                     /* message received from the GUI */
int text_index = 0;                 /* next character to pack */

void stringToBinaryPackets();

/* Start sending the message in text[]: enable the carrier clock and send the first frame. */
void start_transmit()
{
    sending = 1;
    stop = 0;
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, 1);
    HAL_TIM_Base_Start(&htim6);
    stringToBinaryPackets();
}

/* End of message (called after the last frame has been sent): clear the buffer and stop both timers. */
void stop_transmit()
{
    memset(text, 0, sizeof(text));
    sending = 0;
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, 0);
    stop = 1;
    HAL_TIM_Base_Stop(&htim6);
    HAL_TIM_Base_Stop_IT(&htim7);
    printf("Transmission complete\n");
    fflush(stdout);
}

/* Pack the next two characters into bin_data[] (MSB first) and start TIM7 to send it. */
void stringToBinaryPackets()
{
    HAL_Delay(1);
    bin_data[0] = 1;                /* start bit */
    bin_data[MAX_BITS - 1] = 0;     /* stop bit */

    char char1 = text[text_index];
    char char2 = (text_index + 1 < strlen(text)) ? text[text_index + 1] : 0;
    text_index += 2;

    /* Last frame: let it go out first, main loop calls stop_transmit() when it is done */
    if (text_index >= strlen(text))
    {
        text_index = 0;
        last_frame = 1;
    }

    uint16_t combined = (char1 << 8) | char2;
    for (int in = 1; in < MAX_BITS - 1; in++)
    {
        bin_data[in] = (combined >> (16 - (in))) & 1;
    }

    HAL_TIM_Base_Start_IT(&htim7);
}

/* TIM7 tick (1 ms): output one bit of the frame as carrier on / off. */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim == &htim7)
    {
        if (bin_data[i] == 1)
        {
            HAL_DAC_Stop_DMA(&hdac1, DAC_CHANNEL_1);
            HAL_DAC_Start_DMA(&hdac1, DAC_CHANNEL_1, sine_val, 10, DAC_ALIGN_12B_R);
            HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, 1);
        }
        else
        {
            HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, 0);
            HAL_DAC_Stop_DMA(&hdac1, DAC_CHANNEL_1);
        }

        i++;
        if (i > (MAX_BITS))
        {
            i = 0;
            HAL_TIM_Base_Stop_IT(&htim7);
            restartcheck = 1;
        }
    }
}
/* USER CODE END 0 */

int main(void)
{
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_DMA_Init();
    MX_USART3_UART_Init();
    MX_USB_OTG_HS_USB_Init();
    MX_DAC1_Init();
    MX_ETH_Init();
    MX_TIM7_Init();
    MX_TIM6_Init();
    MX_TIM14_Init();

    /* USER CODE BEGIN 2 */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, 1);
    /* USER CODE END 2 */

    /* USER CODE BEGIN WHILE */
    while (1)
    {
        /* Idle: block on UART until a full message (terminated by '\0') arrives */
        if (sending == 0)
        {
            while (1)
            {
                if (HAL_UART_Receive(&huart3, &byte, 1, HAL_MAX_DELAY) == HAL_OK)
                {
                    text[idx++] = byte;
                    if (byte == '\0')
                    {
                        text[idx] = '\0';
                        idx = 0;
                        start_transmit();
                        break;
                    }
                }
            }
        }

        /* Previous frame finished: stop if it was the last one, otherwise send the next frame */
        if (restartcheck == 1 && stop == 0)
        {
            restartcheck = 0;
            if (last_frame == 1)
            {
                last_frame = 0;
                stop_transmit();
            }
            else
            {
                stringToBinaryPackets();
            }
        }
    }
    /* USER CODE END 3 */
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
