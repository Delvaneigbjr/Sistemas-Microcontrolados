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
 ****************------------------------------------------------**************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdlib.h>
#include <stdbool.h>
#include <math.h>
#include <stdio.h>
#include "lcd_i2c.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim5;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
bool falha_ativa = false;          // true = parada de emergência (PB10)
uint16_t adc_buf[2];               // [0] = CH7 (rank 1), [1] = CH6 (rank 2)
int32_t litragem = 1000;           // Volume do tanque escolhido (1000 a 10000)
bool litragem_confirmada = false; // false = escolhendo | true = sistema rodando
uint16_t unidade_galao = 0;        // false = litros | true = galão
uint8_t tela = 0;          // 0 = volume atual | 1 = entrada/saída | 2 = % cheio

int32_t pot_entrada = 0;           // Leitura ADC entrada (0 a 4095)
int32_t pot_saida = 0;             // Leitura ADC saída (0 a 4095)
int32_t fluxo_tanque = 0;          // Saldo de entrada/saída por ciclo
int32_t nivel_tanque = 0;          // Nível atual (0 a litragem)
uint8_t estado_tanque = 0;     // 0 = Vazio, 1 = Normal, 2 = Cheio, 3 = Overflow
uint32_t pwm_leds[8] = { 0 };       // Duty cycle atual de cada LED (LED 1 a 8)
float raio = 0.25; // 250mm
float area;
float vel_entrada = 0;
float vel_saida = 0;
float pressao_entrada = 0;
float pressao_saida = 0;

char lcd_linha0_texto[17] = "";
char lcd_linha1_texto[17] = "";
int estado = 0;
UART_HandleTypeDef huart1;          // o CubeMX gera isto; não duplique se já existir
char log_buf[128];                  // vetor de log enviado pela UART

static const char *const nome_estado[] = { "VAZIO", "NORMAL", "CHEIO", "OVERFLOW", "BAIXO" };
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM5_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM4_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void Enviar_Log(void) {
	// Só monta um novo log se a UART terminou o envio anterior
	if (huart1.gState != HAL_UART_STATE_READY)
		return;

	const char *modo = falha_ativa ? "FALHA" :
					   (!litragem_confirmada ? "CONFIG" : "OPER");

	int ve = (int) (vel_entrada * 100);   // float em inteiro (x100), evita %f
	int vs = (int) (vel_saida * 100);

	int n = snprintf(log_buf, sizeof(log_buf),
			"MODO:%s ST:%s NIV:%ld/%ld ENT:%ld SAI:%ld FLX:%ld "
			"VE:%d.%02d VS:%d.%02d PE:%d PS:%d\r\n",
			modo, nome_estado[estado_tanque],
			(long) nivel_tanque, (long) litragem,
			(long) pot_entrada, (long) pot_saida, (long) fluxo_tanque,
			ve / 100, ve % 100, vs / 100, vs % 100,
			(int) pressao_entrada, (int) pressao_saida);

	if (n > 0)
		HAL_UART_Transmit_IT(&huart1, (uint8_t*) log_buf, (uint16_t) n);
}
uint32_t Calcular_PWM_LED(int32_t nivel, int32_t limite_inferior, int32_t faixa) {
	int32_t valor = ((nivel - limite_inferior) * 1000) / faixa;
	if (valor < 0)
		return 0;
	if (valor > 1000)
		return 1000;
	return (uint32_t) valor;
}

// Litros ou galões (1 L = 0,264172 gal), só com inteiros
static void Fmt_Vol(char *out, int32_t litros, const char *sufixo) {
	switch (unidade_galao) {
	case 0:
		snprintf(out, 17, "%dL%s", (int) litros, sufixo);
		break;
	case 1:
		int32_t galao10 = (litros * 2642) / 1000;   // galões x10
		snprintf(out, 17, "%d.%dgal%s", (int) (galao10 / 10),
				(int) abs((galao10 % 10)), sufixo);
		break;
	case 2:

		// Multiplica por 100 e divide por 1000 (simplificado para / 10) para ter 2 casas decimais
		int32_t m3_100 = (litros * 100) / 1000;

		// %02d garante que se o resto for menor que 10 (ex: .05), ele exiba o zero à esquerda
		snprintf(out, 17, "%d.%02dm3%s", (int) (m3_100 / 100),
				(int) abs(m3_100 % 100), sufixo);
		break;
	case 3:
		int32_t qt = (litros * 2642 * 4) / 1000;   // galões x10
		snprintf(out, 17, "%d.%dqt%s", (int) (qt / 10), (int) abs(qt % 10),
				sufixo);
		break;
	case 4:
		int32_t pt = (litros * 2113) / 1000;   // galões x10
		snprintf(out, 17, "%d.%dpt%s", (int) (pt), (int) abs(pt % 10), sufixo);
		break;
	default:
		snprintf(out, 17, "%dL%s", (int) litros, sufixo);
		break;
	}
}

void Atualizar_LCD(void) {
	char volume[17];
	char temp0[17];
	char temp1[17];
	int time = 0;
	int aux;
	if (falha_ativa) {
		snprintf(temp0, sizeof(temp0), "*CANO OBSTRUIDO*");
		snprintf(temp1, sizeof(temp1), "  LIMPE AGORA  ");
	} else {
		if (estado_tanque == 3) {
			snprintf(temp0, sizeof(temp0), "  ** ALERTA **  ");
			snprintf(temp1, sizeof(temp1), "    OVERFLOW    ");
		} else if (!litragem_confirmada) {
			snprintf(temp0, sizeof(temp0), "Volume total:");
			snprintf(temp1, sizeof(temp1), "Escolha: %d L", (int) litragem);
		} else {
			// Sistema rodando e confirmado: usamos o switch para alternar as telas
			switch (tela) {
			case 0:   //volume tanque
				Fmt_Vol(volume, nivel_tanque, "");
				snprintf(temp0, sizeof(temp0), "Volume atual:");
				snprintf(temp1, sizeof(temp1), "%s", volume);
				break;

			case 1:   //fluxo entrada saida
				char ent_str[17], sai_str[17];
				Fmt_Vol(ent_str, pot_entrada / 10, "/s");
				Fmt_Vol(sai_str, pot_saida / 10, "/s");

				snprintf(temp0, sizeof(temp0), "Ent: %s", ent_str);
				snprintf(temp1, sizeof(temp1), "Sai: %s", sai_str);
				break;

			case 2:   //nivel em %
				if (estado_tanque == 0) {
					snprintf(temp0, sizeof(temp0), "Tanque vazio:");
					snprintf(temp1, sizeof(temp1), "0 %%");
				} else if (estado_tanque == 2 || estado_tanque == 3) {
					snprintf(temp0, sizeof(temp0), "Tanque cheio:");
					snprintf(temp1, sizeof(temp1), "%d %%",
							(int) ((nivel_tanque * 100) / litragem));
				} else {
					snprintf(temp0, sizeof(temp0), "Nivel do tanque:");
					snprintf(temp1, sizeof(temp1), "%d %%",
							(int) ((nivel_tanque * 100) / litragem));
				}
				break;
			case 3:   //fluxo resulte e tempo de encher/esvaziar
				Fmt_Vol(volume, fluxo_tanque, "/s");
				snprintf(temp0, sizeof(temp0), "Fluxo:%s", volume);
				if (fluxo_tanque > 0) {
					time = (litragem - nivel_tanque) / (4 * fluxo_tanque);

					snprintf(temp1, sizeof(temp1), "Enche em:%.ds",
							abs((int) time));
				}
				if (fluxo_tanque < 0) {
					time = (nivel_tanque) / (4 * fluxo_tanque);
					snprintf(temp1, sizeof(temp1), "Esvazia em:%ds",
							abs((int) time));
				}
				if (fluxo_tanque == 0) {
					if (estado_tanque == 2) {
						snprintf(temp1, sizeof(temp1), "Tanque cheio   ");
					} else {
						snprintf(temp1, sizeof(temp1), "Nivel estavel   ");
					}

				}
				break;
			case 4: // velocidade de entrada
				aux = vel_entrada * 100;
				snprintf(temp0, sizeof(temp0), "Vel. Ent:%d.%dm/s",
						(int) (aux / 100), (int) (aux % 100));
				snprintf(temp1, sizeof(temp1), "P. Ent:%dPa",
						(int) (pressao_entrada));
				break;
			case 5: //velocidade saida
				aux = vel_saida * 100;
				snprintf(temp0, sizeof(temp0), "Vel. Sai:%d.%dm/s",
						(int) (aux / 100), (int) (aux % 100));
				snprintf(temp1, sizeof(temp1), "P. Sai:%dPa",
						(int) (pressao_saida));
				break;
			}
		}

// Formata com preenchimento de espaços à direita (%-16s) para apagar restos antigos
		snprintf(lcd_linha0_texto, sizeof(lcd_linha0_texto), "%-16s", temp0);
		snprintf(lcd_linha1_texto, sizeof(lcd_linha1_texto), "%-16s", temp1);

// Envio direto e rápido para o display físico
		lcd_put_cur(0, 0);
		lcd_send_string(lcd_linha0_texto);
		lcd_put_cur(1, 0);
		lcd_send_string(lcd_linha1_texto);
	}

// Formata com preenchimento de espaços à direita (%-16s) para apagar restos antigos sem usar clear_line
	snprintf(lcd_linha0_texto, sizeof(lcd_linha0_texto), "%-16s", temp0);
	snprintf(lcd_linha1_texto, sizeof(lcd_linha1_texto), "%-16s", temp1);

// Envio direto e rápido para o display físico (sem delay de limpeza de linha)
	lcd_put_cur(0, 0);
	lcd_send_string(lcd_linha0_texto);
	lcd_put_cur(1, 0);
	lcd_send_string(lcd_linha1_texto);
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
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM5_Init();
  MX_ADC1_Init();
  MX_TIM4_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
	HAL_NVIC_SetPriority(SysTick_IRQn, 0, 0);
	HAL_ADC_Start_DMA(&hadc1, (uint32_t*) adc_buf, 2);
	HAL_NVIC_DisableIRQ(DMA2_Stream0_IRQn);
	HAL_NVIC_SetPriority(SysTick_IRQn, 0, 0);

	HAL_TIM_Base_Start_IT(&htim1);
	HAL_TIM_Base_Start_IT(&htim4);
	HAL_TIM_Base_Start_IT(&htim2);
	/* PWMs ... */

// Iniciar os PWMs dos LEDs (TIM3 e TIM5)
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);

	HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_4);

// Inicialização do LCD com a primeira biblioteca
	lcd_init(&hi2c1);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
	uint32_t t_lcd = 0;

	while (1) {

// Atualiza o LCD a cada 200 ms
		if (HAL_GetTick() - t_lcd >= 200) {
			t_lcd = HAL_GetTick();
			Atualizar_LCD();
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
  RCC_OscInitStruct.PLL.PLLN = 192;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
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

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ENABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 2;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_7;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_6;
  sConfig.Rank = 2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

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

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 9599;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 2499;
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
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 9599;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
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
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 1;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 1380;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 9599;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 499;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief TIM5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM5_Init(void)
{

  /* USER CODE BEGIN TIM5_Init 0 */

  /* USER CODE END TIM5_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM5_Init 1 */

  /* USER CODE END TIM5_Init 1 */
  htim5.Instance = TIM5;
  htim5.Init.Prescaler = 1;
  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim5.Init.Period = 1380;
  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim5) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim5, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim5) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim5, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim5, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim5, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim5, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim5, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM5_Init 2 */

  /* USER CODE END TIM5_Init 2 */
  HAL_TIM_MspPostInit(&htim5);

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA2_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);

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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PA4 PA5 */
  GPIO_InitStruct.Pin = GPIO_PIN_4|GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PB2 */
  GPIO_InitStruct.Pin = GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PB10 */
  GPIO_InitStruct.Pin = GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PA12 */
  GPIO_InitStruct.Pin = GPIO_PIN_12;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
	if (htim->Instance == TIM1) {
// ================= TIM1: lógica do tanque (250 ms) =================
		if (litragem_confirmada && !falha_ativa) {
			int32_t faixa_por_led = litragem / 8;

			pot_saida = adc_buf[0];   // CH7 (rank 1)
			pot_entrada = adc_buf[1]; // CH6 (rank 2)
			if (pot_entrada < 450)
				pot_entrada = 0;
			if (pot_entrada > 4000)
				pot_entrada = 4000;
			if (pot_saida < 450)
				pot_saida = 0;
			if (pot_saida > 4000)
				pot_saida = 4000;
			if (nivel_tanque == 0)
				pot_saida = 0;
			fluxo_tanque = (pot_entrada - pot_saida) / 40;
			nivel_tanque += fluxo_tanque;

			if (nivel_tanque >= litragem) {
				nivel_tanque = litragem;
				estado_tanque = (fluxo_tanque > 0) ? 3 : 2; // 3 = Overflow, 2 = Cheio
			} else if (nivel_tanque <= 0) {
				nivel_tanque = 0;
				estado_tanque = 0;                           // Vazio
			} else if (nivel_tanque <= (litragem / 10)) {
				estado_tanque = 4;
			} else {
				estado_tanque = 1;
			}

			for (int i = 0; i < 8; i++) {
				pwm_leds[i] = Calcular_PWM_LED(nivel_tanque, i * faixa_por_led,
						faixa_por_led);
			}
			if (estado_tanque == 4) {
				__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_1, estado * 1000);
				estado = (estado + 1) % 2;
			} else {
				__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_1, pwm_leds[0]);
				__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_2, pwm_leds[1]);
				__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_3, pwm_leds[2]);
				__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_4, pwm_leds[3]);

				__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pwm_leds[4]);
				__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, pwm_leds[5]);
				__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, pwm_leds[6]);
				__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, pwm_leds[7]);
			}
			//calculo velocidade pressao
			area = M_PI * pow(raio, 2);
			vel_entrada = pot_entrada / (10000 * area);
			vel_saida = pot_saida / (10000 * area);
			pressao_entrada = 0.5f * 1000 * pow(vel_entrada, 2);
			pressao_saida = 0.5f * 1000 * pow(vel_saida, 2);
		}
		Enviar_Log();
	}
// ================= TIM2: pisca do LED de overflow (200 ms) =================
	if (htim->Instance == TIM2) {
		if (falha_ativa) {
			HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13); // pisca o LED de falha
			HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_RESET); // overflow apagado
		} else {
			HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET); // LED de falha apagado
			if (litragem_confirmada && estado_tanque == 3) {
				HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_2);
			} else {
				HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_RESET);
			}
		}
	}
// ================= TIM4: leitura dos botões (50 ms) =================
	if (htim->Instance == TIM4) {
		static bool pa4_anterior = false;
		static bool pa5_anterior = false;

// pull-up: pressionado = RESET
		bool pa4 = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_4) == GPIO_PIN_RESET);
		bool pa5 = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_5) == GPIO_PIN_RESET);

		if (!litragem_confirmada) {
			if (pa4 && !pa4_anterior && litragem < 10000)
				litragem += 1000;
			if (pa5 && !pa5_anterior && litragem > 1000)
				litragem -= 1000;
		} else {
			if (pa4 && !pa4_anterior)
				tela = (tela + 1) % 6;                  // próxima tela
			if (pa5 && !pa5_anterior)
				unidade_galao = (unidade_galao + 1) % 5;     // litros <-> galão
		}

		pa4_anterior = pa4;
		pa5_anterior = pa5;
	}
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
	static uint32_t ultimo_tick_pa12 = 0;
	static uint32_t ultimo_tick_pb10 = 0;

	if (GPIO_Pin == GPIO_PIN_12) {
		if ((HAL_GetTick() - ultimo_tick_pa12) < 200)
			return;
		ultimo_tick_pa12 = HAL_GetTick();

		litragem_confirmada = !litragem_confirmada;
		nivel_tanque = 0;
		fluxo_tanque = 0;
		estado_tanque = 0;
		falha_ativa = false; // reiniciar o sistema também limpa a falha
	}

	if (GPIO_Pin == GPIO_PIN_10) {
		if ((HAL_GetTick() - ultimo_tick_pb10) < 200)
			return;                       // debounce
		ultimo_tick_pb10 = HAL_GetTick();

		falha_ativa = !falha_ativa;       // liga/desliga a falha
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
	while (1) {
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
