/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Osciloscopio Digital - STM32F411
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "i2c_lcd.h"
#include <stdio.h>
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum {
  EST_INIT = 0,
  EST_IDLE = 1,
  EST_RUN  = 2,
  EST_HOLD = 3,
  EST_WARN = 4,
  EST_FAIL = 5,
  EST_TEST = 6
} EstadoSistema_t;

typedef struct {
  uint32_t tempo_ms;
  uint8_t  estado;
  uint8_t  protecao;
  uint8_t  falha_inj;
  uint16_t pwm_duty;
  float    v1;
  float    v2;
} RegistroLog_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define VREF         3.30f
#define ADC_MAX      4095.0f
#define JANELA_BUF   20
#define TOTAL_MENUS  6
#define TAM_LOG      20
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

/* USER CODE BEGIN PV */
I2C_LCD_HandleTypeDef lcd;

volatile uint8_t flag_tick_100ms = 0;
volatile uint8_t flag_pb0_evento = 0;
volatile uint8_t flag_pb1_evento = 0;
volatile uint32_t ultimo_irq_pb0 = 0;
volatile uint32_t ultimo_irq_pb1 = 0;

EstadoSistema_t estado_atual = EST_INIT;
uint8_t menu_opcao = 0;
uint8_t modo_hold = 0;
uint16_t pwm_duty_atual = 0;

// 0: Normal | 1: Sobretensao | 2: Subtensao | 3: Desbalanceamento | 4: Sobrepotencia
uint8_t protecao_ativa = 0;

// 0: Normal | 1: Pico 3.3V | 2: Queda 0V | 3: Ruido | 4: ADC travado
uint8_t falha_injetada = 0;

uint16_t raw_pa0 = 0;
uint16_t raw_pa1 = 0;

float historico_pa0[JANELA_BUF];
uint8_t indice_buf = 0;
uint8_t buffer_iniciado = 0;

// Grandezas medidas e calculadas
float tensao_pa0     = 0.0f;
float tensao_pa1     = 0.0f;
float v_max          = 0.0f;
float v_min          = 0.0f;
float v_pp           = 0.0f;
float v_med          = 0.0f;
float v_rms          = 0.0f;
float v_diff         = 0.0f;
float v_soma         = 0.0f;
float v_media_canais = 0.0f;
float potencia_mw    = 0.0f;
float energia_mj     = 0.0f;

RegistroLog_t log_operacao[TAM_LOG];
uint8_t log_indice = 0;
uint32_t log_total_eventos = 0;
uint32_t ultimo_log_ms = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */
uint16_t Ler_ADC(uint32_t canal);
void Aplicar_Injecao_Falha(void);
void Atualizar_Modelos_Matematicos(void);
void Atualizar_PWM(void);
void Verificar_Protecoes(void);
void Atualizar_Maquina_Estados(void);
void Registrar_Log_Continuo(void);
void Atualizar_LEDs(void);
void Processar_Interrupcoes_Botoes(void);
void Atualizar_LCD(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// Base de tempo de 100ms via TIM2
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM2)
  {
    flag_tick_100ms = 1;
  }
}

// Interrupcao dos botoes PB0 e PB1 com debounce de 200ms
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  uint32_t agora = HAL_GetTick();

  if (GPIO_Pin == GPIO_PIN_0)
  {
    if ((agora - ultimo_irq_pb0) > 200)
    {
      ultimo_irq_pb0 = agora;
      flag_pb0_evento = 1;
    }
  }
  else if (GPIO_Pin == GPIO_PIN_1)
  {
    if ((agora - ultimo_irq_pb1) > 200)
    {
      ultimo_irq_pb1 = agora;
      flag_pb1_evento = 1;
    }
  }
}

uint16_t Ler_ADC(uint32_t canal)
{
  ADC_ChannelConfTypeDef sConfig = {0};
  sConfig.Channel = canal;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_15CYCLES;
  HAL_ADC_ConfigChannel(&hadc1, &sConfig);

  HAL_ADC_Start(&hadc1);
  HAL_ADC_PollForConversion(&hadc1, 10);
  uint16_t valor = HAL_ADC_GetValue(&hadc1);
  HAL_ADC_Stop(&hadc1);

  return valor;
}

void Aplicar_Injecao_Falha(void)
{
  static uint16_t valor_travado = 2048;
  static uint8_t alterna_ruido = 0;

  switch (falha_injetada)
  {
    case 1: // Pico em 3.3V
      raw_pa0 = 4095;
      break;

    case 2: // Queda para 0V
      raw_pa0 = 0;
      break;

    case 3: // Ruido alternado (~0.85V)
      alterna_ruido = !alterna_ruido;
      if (alterna_ruido)
      {
        uint32_t com_ruido = raw_pa0 + 1050;
        raw_pa0 = (com_ruido > 4095) ? 4095 : (uint16_t)com_ruido;
      }
      break;

    case 4: // Congela leitura do ADC
      raw_pa0 = valor_travado;
      break;

    default:
      valor_travado = raw_pa0;
      break;
  }
}

void Atualizar_Modelos_Matematicos(void)
{
  // Media simples de 4 leituras consecutivas para estabilizar o sinal
  uint32_t soma_pa0 = 0;
  uint32_t soma_pa1 = 0;

  for (uint8_t i = 0; i < 4; i++)
  {
    soma_pa0 += Ler_ADC(ADC_CHANNEL_0);
    soma_pa1 += Ler_ADC(ADC_CHANNEL_1);
  }

  raw_pa0 = (uint16_t)(soma_pa0 / 4);
  raw_pa1 = (uint16_t)(soma_pa1 / 4);

  Aplicar_Injecao_Falha();

  tensao_pa0 = (raw_pa0 * VREF) / ADC_MAX;
  tensao_pa1 = (raw_pa1 * VREF) / ADC_MAX;

  if (!buffer_iniciado)
  {
    for (uint8_t i = 0; i < JANELA_BUF; i++)
      historico_pa0[i] = tensao_pa0;
    buffer_iniciado = 1;
  }

  historico_pa0[indice_buf] = tensao_pa0;
  indice_buf = (indice_buf + 1) % JANELA_BUF;

  float max_local = historico_pa0[0];
  float min_local = historico_pa0[0];
  float soma_janela = 0.0f;
  float soma_quadrados = 0.0f;

  for (uint8_t i = 0; i < JANELA_BUF; i++)
  {
    float v = historico_pa0[i];
    if (v > max_local) max_local = v;
    if (v < min_local) min_local = v;
    soma_janela += v;
    soma_quadrados += (v * v);
  }

  v_max = max_local;
  v_min = min_local;
  v_pp  = v_max - v_min;

  v_med = soma_janela / (float)JANELA_BUF;
  v_rms = sqrtf(soma_quadrados / (float)JANELA_BUF);

  v_diff         = tensao_pa0 - tensao_pa1;
  v_soma         = tensao_pa0 + tensao_pa1;
  v_media_canais = (tensao_pa0 + tensao_pa1) / 2.0f;

  // Considerando carga resistiva de 1k Ohm (P em mW, dt = 0.1s)
  potencia_mw = tensao_pa0 * tensao_pa0;
  energia_mj += potencia_mw * 0.1f;
  if (energia_mj > 999.9f) energia_mj = 0.0f;
}

// Duty cycle em PA6 proporcional a tensao de PA0
void Atualizar_PWM(void)
{
  if (estado_atual == EST_FAIL)
  {
    pwm_duty_atual = 0;
  }
  else
  {
    pwm_duty_atual = (uint16_t)(((float)raw_pa0 / ADC_MAX) * 999.0f);
  }
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pwm_duty_atual);
}

void Verificar_Protecoes(void)
{
  float diff_abs = (v_diff < 0.0f) ? -v_diff : v_diff;

  if (tensao_pa0 > 3.00f)
  {
    protecao_ativa = 1;
  }
  else if (tensao_pa0 < 0.20f)
  {
    protecao_ativa = 2;
  }
  else if (potencia_mw > 8.00f)
  {
    protecao_ativa = 4;
  }
  else if (diff_abs > 2.00f)
  {
    protecao_ativa = 3;
  }
  else
  {
    protecao_ativa = 0;
  }
}

void Atualizar_Maquina_Estados(void)
{
  if (protecao_ativa == 1 || protecao_ativa == 2)
  {
    estado_atual = EST_FAIL;
  }
  else if (protecao_ativa == 3 || protecao_ativa == 4)
  {
    estado_atual = EST_WARN;
  }
  else if (falha_injetada != 0)
  {
    estado_atual = EST_TEST;
  }
  else if (modo_hold)
  {
    estado_atual = EST_HOLD;
  }
  else if (HAL_GetTick() < 1500)
  {
    estado_atual = EST_IDLE;
  }
  else
  {
    estado_atual = EST_RUN;
  }
}

// Salva amostras no buffer circular a cada 500ms
void Registrar_Log_Continuo(void)
{
  uint32_t agora = HAL_GetTick();
  if ((agora - ultimo_log_ms) >= 500)
  {
    ultimo_log_ms = agora;
    log_operacao[log_indice].tempo_ms  = agora;
    log_operacao[log_indice].estado    = (uint8_t)estado_atual;
    log_operacao[log_indice].protecao  = protecao_ativa;
    log_operacao[log_indice].falha_inj = falha_injetada;
    log_operacao[log_indice].pwm_duty  = pwm_duty_atual;
    log_operacao[log_indice].v1        = tensao_pa0;
    log_operacao[log_indice].v2        = tensao_pa1;

    log_indice = (log_indice + 1) % TAM_LOG;
    log_total_eventos++;
  }
}

void Atualizar_LEDs(void)
{
  if (estado_atual == EST_FAIL)
  {
    GPIO_PinState pisca = ((HAL_GetTick() / 150) % 2) ? GPIO_PIN_SET : GPIO_PIN_RESET;
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_12, pisca);
  }
  else
  {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8,  (tensao_pa0 >= 0.60f) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_9,  (tensao_pa0 >= 1.20f) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, (tensao_pa0 >= 1.80f) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, (tensao_pa0 >= 2.40f) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_12, (tensao_pa0 >= 3.00f) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  }
}

// PB0: toque curto alterna HOLD, toque longo (>= 1s) alterna injecao de falha
// PB1: troca a tela do menu no LCD
void Processar_Interrupcoes_Botoes(void)
{
  if (flag_pb0_evento)
  {
    flag_pb0_evento = 0;
    uint32_t t0 = HAL_GetTick();
    while (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0) == GPIO_PIN_RESET && (HAL_GetTick() - t0) < 1100);

    if ((HAL_GetTick() - t0) >= 1000)
    {
      falha_injetada = (falha_injetada + 1) % 5;
      lcd_clear(&lcd);
    }
    else
    {
      modo_hold = !modo_hold;
    }
  }

  if (flag_pb1_evento)
  {
    flag_pb1_evento = 0;
    menu_opcao = (menu_opcao + 1) % TOTAL_MENUS;
    lcd_clear(&lcd);
  }
}

void Atualizar_LCD(void)
{
  char linha0[17];
  char linha1[17];

  const char *nomes_estado[7] = {"INIT", "IDLE", "RUN ", "HOLD", "ALRT", "FALA", "TEST"};

  // Converte os floats para inteiros multiplicados por 100 para exibir sem printf float
  int v1_x100   = (int)(tensao_pa0 * 100.0f + 0.5f);
  int v2_x100   = (int)(tensao_pa1 * 100.0f + 0.5f);
  int vmax_x100 = (int)(v_max * 100.0f + 0.5f);
  int vmin_x100 = (int)(v_min * 100.0f + 0.5f);
  int vpp_x100  = (int)(v_pp * 100.0f + 0.5f);
  int vmed_x100 = (int)(v_med * 100.0f + 0.5f);
  int vrms_x100 = (int)(v_rms * 100.0f + 0.5f);
  int vsom_x100 = (int)(v_soma * 100.0f + 0.5f);
  int vmc_x100  = (int)(v_media_canais * 100.0f + 0.5f);
  int pot_x100  = (int)(potencia_mw * 100.0f + 0.5f);
  int en_x10    = (int)(energia_mj * 10.0f + 0.5f);

  char sinal_diff = (v_diff < 0.0f) ? '-' : '+';
  int vdif_abs_x100 = (int)(((v_diff < 0.0f) ? -v_diff : v_diff) * 100.0f + 0.5f);

  switch (menu_opcao)
  {
    case 0:
      snprintf(linha0, sizeof(linha0), "1/6 V1:%d.%02dV %s", v1_x100 / 100, v1_x100 % 100, nomes_estado[estado_atual]);
      snprintf(linha1, sizeof(linha1), "    V2:%d.%02dV P:%d ", v2_x100 / 100, v2_x100 % 100, protecao_ativa);
      break;

    case 1:
      snprintf(linha0, sizeof(linha0), "2/6 Mx:%d.%02d Mn:%d.%01d", vmax_x100 / 100, vmax_x100 % 100, vmin_x100 / 100, (vmin_x100 % 100) / 10);
      snprintf(linha1, sizeof(linha1), "    Vpp:%d.%02dV   ", vpp_x100 / 100, vpp_x100 % 100);
      break;

    case 2:
      snprintf(linha0, sizeof(linha0), "3/6 Vmed:%d.%02dV  ", vmed_x100 / 100, vmed_x100 % 100);
      snprintf(linha1, sizeof(linha1), "    Vrms:%d.%02dV  ", vrms_x100 / 100, vrms_x100 % 100);
      break;

    case 3:
      snprintf(linha0, sizeof(linha0), "4/6 Df:%c%d.%01d Sm:%d.%01d", sinal_diff, vdif_abs_x100 / 100, (vdif_abs_x100 % 100) / 10, vsom_x100 / 100, (vsom_x100 % 100) / 10);
      snprintf(linha1, sizeof(linha1), "    MedCh:%d.%02dV ", vmc_x100 / 100, vmc_x100 % 100);
      break;

    case 4:
      snprintf(linha0, sizeof(linha0), "5/6 Pot:%2d.%02dmW ", pot_x100 / 100, pot_x100 % 100);
      snprintf(linha1, sizeof(linha1), "    En:%3d.%01dmJ  ", en_x10 / 10, en_x10 % 10);
      break;

    default:
      snprintf(linha0, sizeof(linha0), "6/6 Pr:%d Fl:%d PW:%2d", protecao_ativa, falha_injetada, pwm_duty_atual / 10);
      snprintf(linha1, sizeof(linha1), "    Log:%05lu   ", (unsigned long)log_total_eventos);
      break;
  }

  lcd_gotoxy(&lcd, 0, 0);
  lcd_puts(&lcd, linha0);
  lcd_gotoxy(&lcd, 0, 1);
  lcd_puts(&lcd, linha1);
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
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
  estado_atual = EST_INIT;
  lcd.hi2c = &hi2c1;
  if (HAL_I2C_IsDeviceReady(&hi2c1, (0x27 << 1), 2, 50) == HAL_OK)
    lcd.address = (0x27 << 1);
  else
    lcd.address = (0x3F << 1);

  lcd_init(&lcd);
  lcd_clear(&lcd);
  lcd_gotoxy(&lcd, 0, 0);
  lcd_puts(&lcd, "Osciloscopio F411");
  lcd_gotoxy(&lcd, 0, 1);
  lcd_puts(&lcd, "TIM+IRQ+PWM OK!");
  HAL_Delay(1000);
  lcd_clear(&lcd);

  HAL_TIM_Base_Start_IT(&htim2);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  estado_atual = EST_IDLE;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    Processar_Interrupcoes_Botoes();

    if (flag_tick_100ms)
    {
      flag_tick_100ms = 0;

      if (!modo_hold)
      {
        Atualizar_Modelos_Matematicos();
      }

      Verificar_Protecoes();
      Atualizar_Maquina_Estados();
      Atualizar_PWM();
      Registrar_Log_Continuo();
      Atualizar_LEDs();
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
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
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
  htim2.Init.Prescaler = 9600-1;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 1000-1;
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
  htim3.Init.Prescaler = 96-1;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 1000-1;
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
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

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
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10|GPIO_PIN_11
                          |GPIO_PIN_12, GPIO_PIN_RESET);

  /*Configure GPIO pins : PB0 PB1 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PA8 PA9 PA10 PA11
                           PA12 */
  GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10|GPIO_PIN_11
                          |GPIO_PIN_12;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI0_IRQn);

  HAL_NVIC_SetPriority(EXTI1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI1_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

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
