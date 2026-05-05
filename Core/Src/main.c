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
#include "dma.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "ssd1306.h"
#include "ssd1306_fonts.h"
#include "bno055_stm32.h"
#include <stdlib.h>
#include <string.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

#define LORA_PAYLOAD_SIZE 15 // in bytes before representing as string for AT+SEND

typedef union
{
	uint8_t bytes[LORA_PAYLOAD_SIZE];
	struct
	{
		float ahrs_x;  // 4 bytes
		float ahrs_y;  // 4 bytes
		float ahrs_z;  // 4 bytes
		uint8_t enc1;  // 1 byte
		uint8_t enc2;  // 1 byte
		uint8_t button1 :1;  // 1 bit
		uint8_t button2 :1;  // 1 bit
	// 6 bits not used
	};
} lora_payload_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define LORA_SEND_PERIOD 300  // ms
#define LORA_RX_NODE_ID 2

#define BNO_I2C_HANDLE &hi2c1

#define TIM3_MAX 0xFF  // encoder knob
#define TIM3_INIT_VAL 0x7F
#define TIM4_MAX 0xFF  // encoder knob
#define TIM4_INIT_VAL 0x7F

#define LORA_RX_BUFFER_SIZE 128

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

COM_InitTypeDef BspCOMInit;

/* USER CODE BEGIN PV */

uint32_t LoraSoftTimer;
uint8_t lora_at_msg[128];
uint8_t lora_payload[64];
uint8_t lora_at_msg_length;
lora_payload_t payload_to_bytes;

bno055_vector_t bno_vector;

uint16_t encKnob1 = TIM3_INIT_VAL;
uint16_t encKnob2 = TIM4_INIT_VAL;
uint8_t encButton1 = 0;
uint8_t encButton2 = 0;

uint8_t rxData[LORA_RX_BUFFER_SIZE];
uint8_t rxDataBis[LORA_RX_BUFFER_SIZE];

volatile uint8_t lora_data_received_flag = 0;
volatile uint16_t lora_data_received_size = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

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
	MX_GPIO_Init();
	MX_DMA_Init();
	MX_I2C1_Init();
	MX_TIM3_Init();
	MX_TIM4_Init();
	MX_USART1_UART_Init();
	/* USER CODE BEGIN 2 */

	ssd1306_Init();

	ssd1306_Fill(Black);
	ssd1306_SetCursor(20, 4);
	ssd1306_WriteString("ufnalski.edu.pl", Font_6x8, White);
	ssd1306_SetCursor(16, 22);
	ssd1306_WriteString("Remote controller", Font_6x8, White);
	ssd1306_SetCursor(18, 40);
	ssd1306_WriteString("BNO055 / RYLR998", Font_6x8, White);
	ssd1306_SetCursor(10, 54);
	ssd1306_WriteString("NetID = 3, addr = 5", Font_6x8, White);
	ssd1306_UpdateScreen();

	bno055_assignI2C(BNO_I2C_HANDLE);
	bno055_setup();
	bno055_setOperationModeNDOF();

	HAL_TIM_Encoder_Start_IT(&htim3, TIM_CHANNEL_ALL);  // encoder knob
	HAL_TIM_Encoder_Start_IT(&htim4, TIM_CHANNEL_ALL);  // encoder knob
	__HAL_TIM_SET_COUNTER(&htim3, TIM3_INIT_VAL);
	__HAL_TIM_SET_COUNTER(&htim4, TIM4_INIT_VAL);

	/* USER CODE END 2 */

	/* Initialize COM1 port (115200, 8 bits (7-bit data + 1 stop bit), no parity */
	BspCOMInit.BaudRate = 115200;
	BspCOMInit.WordLength = COM_WORDLENGTH_8B;
	BspCOMInit.StopBits = COM_STOPBITS_1;
	BspCOMInit.Parity = COM_PARITY_NONE;
	BspCOMInit.HwFlowCtl = COM_HWCONTROL_NONE;
	if (BSP_COM_Init(COM1, &BspCOMInit) != BSP_ERROR_NONE)
	{
		Error_Handler();
	}

	/* USER CODE BEGIN BSP */

	/* -- Sample board code to send message over COM1 port ---- */
	printf("\r\nWelcome to STM32 LoRa remote controller world!\r\n");

	/* USER CODE END BSP */

	/* Infinite loop */
	/* USER CODE BEGIN WHILE */

	HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rxData, LORA_RX_BUFFER_SIZE);

	LoraSoftTimer = HAL_GetTick();

	while (1)
	{
		if (HAL_GetTick() - LoraSoftTimer > LORA_SEND_PERIOD)
		{
			LoraSoftTimer = HAL_GetTick();
			bno_vector = bno055_getVectorEuler();

			payload_to_bytes.ahrs_x = bno_vector.x;
			payload_to_bytes.ahrs_y = bno_vector.y;
			payload_to_bytes.ahrs_z = bno_vector.z;
			payload_to_bytes.enc1 = (uint8_t) encKnob1;
			payload_to_bytes.enc2 = (uint8_t) encKnob2;
			payload_to_bytes.button1 = encButton1;
			payload_to_bytes.button2 = encButton2;

			encButton1 = 0;
			encButton2 = 0;

			uint8_t *idx = lora_payload;
			for (uint8_t i = 0; i < LORA_PAYLOAD_SIZE; i++)
			{
				idx += sprintf((char*) idx, "%02X", payload_to_bytes.bytes[i]);
			}

			lora_at_msg_length = sprintf((char*) lora_at_msg,
					"AT+SEND=%d,%d,%s\r\n", LORA_RX_NODE_ID,
					LORA_PAYLOAD_SIZE * 2, lora_payload);
			HAL_UART_Transmit_DMA(&huart1, lora_at_msg, lora_at_msg_length);
			printf((char*) lora_at_msg);
			HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
		}

		if (lora_data_received_flag == 1)
		{
			lora_data_received_flag = 0;
			memcpy(rxDataBis, rxData, lora_data_received_size);
			memset(rxData, 0x00, LORA_RX_BUFFER_SIZE);
			HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rxData, LORA_RX_BUFFER_SIZE);
			printf((char*) rxDataBis);
			printf("\r\n");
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
	RCC_OscInitTypeDef RCC_OscInitStruct =
	{ 0 };
	RCC_ClkInitTypeDef RCC_ClkInitStruct =
	{ 0 };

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
	RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
			| RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
	RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
	RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
	RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
	RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

	if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
	{
		Error_Handler();
	}
}

/* USER CODE BEGIN 4 */

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
	if (htim->Instance == TIM3)
	{
		if ((TIM3->CNT > TIM3_MAX) && (TIM3->CNT < 60000))
		{
			TIM3->CNT = TIM3_MAX;
		}
		else if (TIM3->CNT > 60000)
		{
			TIM3->CNT = 0;
		}
		else
		{
			__NOP();
		}
		encKnob1 = TIM3->CNT;
	}

	if (htim->Instance == TIM4)
	{
		if ((TIM4->CNT > TIM4_MAX) && (TIM4->CNT < 60000))
		{
			TIM4->CNT = TIM4_MAX;
		}
		else if (TIM4->CNT > 60000)
		{
			TIM4->CNT = 0;
		}
		else
		{
			__NOP();
		}
		encKnob2 = TIM4->CNT;
	}
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	if (GPIO_Pin == ENC_BUTTON1_EXTI_Pin)
	{
		encButton1 = 1;
	}

	if (GPIO_Pin == ENC_BUTTON2_EXTI_Pin)
	{
		encButton2 = 1;
	}
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	if (huart->Instance == USART1)
	{
		lora_data_received_flag = 1;
		lora_data_received_size = Size;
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
