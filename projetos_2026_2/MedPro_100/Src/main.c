/* USER CODE BEGIN Header */
/**
  * PROJETO FINAL - Medidor de grandezas elétricas (STM32F411 Black Pill + LCD 16x2 I2C)
  *
  * Versão 3. PROJETO-BASE: trabalho original de Lucas Teodoro Azoni
  * (utilizado como ponto de partida, conforme permitido pelo professor).
  * Alterações desta versão estão marcadas nos comentários com [NOVO] e [CORREÇÃO].
  */
/**
  **************************
  * @file           : main.c
  * @brief          : Main program body
  **************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  **************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "i2c_lcd.h" //Biblioteca para Escrever no display
#include <stdio.h> //Biblioteca para formatação os textos
#include <math.h> //Biblioteca para cálculos
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define PI 3.14159265f //Constante pi

//[NOVO] Tempos do sistema (em milissegundos)
#define PERIODO_CICLO_MS 100 //Intervalo entre dois ciclos de leitura/atualização do display
#define ANTIREPIQUE_MS      150 //Tempo mínimo entre dois cliques válidos do mesmo botão
#define TEMPO_AVISO_MS   800 //Tempo que a mensagem "RESETADO" fica na tela
#define TEMPO_INIT_MS   2000 //Duração do estado de inicialização
#define TEMPO_CORTE_MS  5000 //Tempo de sobretensão/sobrecorrente até o corte de proteção

//[NOVO] Os 6 estados da máquina de estados de operação (MEF)
#define ESTADO_INICIALIZACAO  0 //Teste dos leds e tela de abertura
#define ESTADO_OPERACAO       1 //Funcionamento normal
#define ESTADO_ALERTA         2 //Existe alguma proteção atuando
#define ESTADO_CORTE          3 //Corte de proteção (carga desligada) - só sai com reset manual
#define ESTADO_MANUTENCAO     4 //Menu CFG aberto (ajustes e testes) - proteções em pausa
#define ESTADO_FALHA_GRAVE    5 //Falha de sensor - só sai com reset manual

//[NOVO] Posição de cada proteção nos vetores falha[], falha_ant[], cont_falha[] e nomes_falha[]
#define F_SUBTENSAO     0
#define F_SOBRETENSAO   1
#define F_SUBCORRENTE   2
#define F_SOBRECORRENTE 3
#define F_FP            4
#define N_FALHAS        5
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim10;
TIM_HandleTypeDef htim11;

/* USER CODE BEGIN PV */

typedef enum {
	//Tela menu principal
	TELA_MENU_PRINCIPAL,
	//Tela menu de medições
	TELA_MEDICOES_MENU,
    //Telas U-I - Tensão e corrente
    TELA_MED_UI_V_I, TELA_V_RMS, TELA_I_RMS, TELA_ANGULO,
    //Telas PWR - Potência
    TELA_PWR_PRINCIPAL, TELA_PWR_FP, TELA_PWR_S, TELA_PWR_P, TELA_PWR_Q,
    //Telas AMP - Amplitude
    TELA_AMP_PRINCIPAL, TELA_AMP_VP, TELA_AMP_IP, TELA_AMP_VPP, TELA_AMP_IPP,
    //Tela E - Energia
    TELA_E_PRINCIPAL, TELA_E_ATIVA, TELA_E_REATIVA, TELA_E_APARENTE,
    //Tela I - Impedância
    TELA_I_PRINCIPAL, TELA_I_Z, TELA_I_R, TELA_I_X,
    //Tela LOG - Status de leitura e [NOVO] contador de eventos
    TELA_LOG_ESTADO, TELA_LOG_EVENTOS,
	//Tela RST - Reset
	TELA_RST_CONFIRMA, TELA_RST_AVISO,
	//[NOVO] Tela CFG - Ajuste dos limites e injeção de falhas
	TELA_CFG
} EstadoTela_t; //Mapa de todas as telas do projeto

EstadoTela_t telaAtual = TELA_MENU_PRINCIPAL; //Programa começa com a tela do menu principal
uint8_t cursor_principal = 0; //[CORREÇÃO] Cursor próprio do menu principal (lembra a última opção escolhida)
uint8_t cursor_pos = 0; //Cursor para leitura e controle dos submenus
uint8_t cfg_idx = 0; //[NOVO] Item que está sendo ajustado na tela CFG (0 a 7)

//[NOVO] Estado atual da máquina de estados de operação (volatile porque o TIM2 também lê)
volatile uint8_t estado_mef = ESTADO_INICIALIZACAO;

//[NOVO] Instantes de tempo guardados (em ms, vindos do HAL_GetTick)
uint32_t t_ciclo = 0; //Último ciclo executado
uint32_t t_estado = 0; //Momento em que o estado atual começou (usado na inicialização)
uint32_t t_sobre = 0; //Momento em que começou a sobretensão/sobrecorrente (0 = não está ocorrendo)
uint32_t t_aviso = 0; //Momento em que a mensagem "RESETADO" apareceu
uint32_t t_btn_voltar = 0, t_btn_confirma = 0, t_btn_esq = 0, t_btn_dir = 0; //Último clique aceito de cada botão (anti-repique)

//Variáveis para os 4 botões
volatile uint8_t flag_btn_voltar  = 0; //Botão voltar
volatile uint8_t flag_btn_confirma = 0; //Botão enter
volatile uint8_t flag_btn_esq   = 0; //Botão esquerda
volatile uint8_t flag_btn_dir   = 0; //Botão direita

volatile uint8_t contador_led = 0; //[NOVO] Conta as interrupções do TIM2 para o pisca do Led amarelo

//Variáveis de Energia
volatile float energia_a = 0.0f; //Energia ativa
volatile float energia_r = 0.0f; //Energia reativa
volatile float energia_s = 0.0f; //Energia aparente

//Variáveis de Potência
volatile float p_ativa = 0.0f; //Potência ativa
volatile float q_reativa = 0.0f; //Potência reativa
volatile float s_aparente = 0.0f; //Potência aparente

//[NOVO] Últimas leituras dos potênciometros (ficam guardadas para poder "congelar" na falha de comunicação)
uint32_t bruto_tensao = 0, bruto_corrente = 0, bruto_angulo = 0;

//[NOVO] Variáveis globais para acompanhar na janela Expressões ao Vivo / Watch do depurador
//(antes eram locais da função Ciclo_Principal e o depurador não conseguia mostrá-las)
volatile float val_tensao = 0.0f;   //Tensão em volts (0 a 250)
volatile float val_corrente = 0.0f; //Corrente em ampères (0 a 15)
volatile float val_angulo = 0.0f;   //Ângulo em graus (0 a 90)
volatile float ang_rad = 0.0f;      //Ângulo em radianos
volatile float fp = 0.0f;           //Fator de potência
volatile float v_pico = 0.0f;       //Tensão de pico
volatile float i_pico = 0.0f;       //Corrente de pico
volatile float v_pp = 0.0f;         //Tensão pico a pico
volatile float i_pp = 0.0f;         //Corrente pico a pico
volatile float z_imp = 0.0f;        //Impedância
volatile float r_res = 0.0f;        //Resistência
volatile float x_reat = 0.0f;       //Reatância
volatile int n_falhas = 0;          //Quantas proteções estão atuando agora

//[NOVO] Limites de proteção ajustáveis pelo menu CFG (guardados como inteiros)
int16_t lim_v_min  = 100; //Subtensão (V)
int16_t lim_v_max  = 230; //Sobretensão (V)
int16_t lim_i_min  = 20;  //Subcorrente (em décimos de ampère: 20 = 2,0 A)
int16_t lim_i_max  = 120; //Sobrecorrente (em décimos de ampère: 120 = 12,0 A)
int16_t lim_fp_min = 90;  //Fator de potência mínimo (em centésimos: 90 = 0,90)

//[NOVO] As 3 proteções (1 = atuando). Cada posição é uma proteção (ver os #define F_...)
uint8_t falha[N_FALHAS] = {0, 0, 0, 0, 0}; //Situação neste ciclo
uint8_t falha_ant[N_FALHAS] = {0, 0, 0, 0, 0}; //Situação no ciclo anterior
uint16_t cont_falha[N_FALHAS] = {0, 0, 0, 0, 0}; //Quantas vezes cada uma ocorreu

//[NOVO] As 3 injeções de falha (1 = ligada). Ligadas pelo menu CFG
uint8_t falha_sensor = 0; //Sensor de tensão desconectado (leitura vai a 0 V)
uint8_t falha_curto = 0; //Curto-circuito (corrente no máximo e tensão despenca)
uint8_t falha_comunicacao = 0; //Perda de comunicação (as leituras ficam congeladas)

//[NOVO] Textos usados nas telas (máximo de 11 letras nas falhas para caber no display)
char *nomes_falha[N_FALHAS] = { "Subtensao", "Sobretensao", "Subcorrente", "Sobrecorrente", "FP < min" };
char *nomes_cfg[8] = { "LIM. SUBTENSAO", "LIM. SOBRETENSAO", "LIM. SUBCORRENTE", "LIM. SOBRECORR.", "FP MINIMO",
                       "INJ. SENSOR V", "INJ. CURTO-CIRC.", "INJ. COMUNICACAO" };

int16_t brilho_pwm = 0; //Brilho atual do Led verde (0 a 100)
int8_t passo_pwm = 10; //Quanto o brilho muda a cada ciclo na "respiração"

char texto_lcd[32]; //Texto montado com snprintf antes de ir para o display
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM10_Init(void);
static void MX_TIM11_Init(void);
static void MX_TIM2_Init(void);
/* USER CODE BEGIN PFP */

void Ciclo_Principal(void); //[NOVO] Todo o trabalho de um ciclo (leitura, cálculos, estados, telas e leds)
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

I2C_LCD_HandleTypeDef meu_lcd; //Variável para a biblioteca do LCD

//Função para selecionar o canal (potênciometro) que será lido
//Le 6 vezes e retorna a média, para redução de picos de leitura
uint32_t Ler_Canal_ADC(uint32_t Canal) {
    ADC_ChannelConfTypeDef sConfig = {0};
    sConfig.Channel = Canal;
    sConfig.Rank = 1;
    sConfig.SamplingTime = ADC_SAMPLETIME_15CYCLES;

    HAL_ADC_ConfigChannel(&hadc1, &sConfig);

    uint32_t soma = 0;
    for (int i = 0; i < 6; i++) {
        HAL_ADC_Start(&hadc1);
        HAL_ADC_PollForConversion(&hadc1, 10);
        soma += HAL_ADC_GetValue(&hadc1);
    }

    return soma / 6;
}

//[NOVO] Escreve um texto em uma linha do display, completando com espaços até 16 letras.
//Assim não precisa limpar o display inteiro a cada ciclo (acaba o "pisca" da tela)
//e o texto nunca passa da 16ª coluna.
void escreve_linha(uint8_t linha, char *texto) {
    char saida[17];
    int i = 0;
    while (i < 16 && texto[i] != '\0') { //Copia o texto (no máximo 16 letras)
        saida[i] = texto[i];
        i++;
    }
    while (i < 16) { //Completa o resto da linha com espaços
        saida[i] = ' ';
        i++;
    }
    saida[16] = '\0'; //Fim do texto
    lcd_gotoxy(&meu_lcd, 0, linha);
    lcd_puts(&meu_lcd, saida);
}

//[NOVO] Multiplica pelo fator e ARREDONDA para inteiro (fator 10 = uma casa decimal, 100 = duas casas).
//Antes o valor era truncado: 0.29 virava 0.28, por exemplo.
//Para imprimir: arredonda(x,100)/100 é a parte inteira e arredonda(x,100)%100 são as duas casas decimais.
int arredonda(float valor, int fator) {
    return (int)(valor * fator + 0.5f);
}

//[NOVO] Devolve o nome do estado da MEF para escrever no display
char *nome_estado(uint8_t estado) {
    if (estado == ESTADO_INICIALIZACAO) return "INICIANDO";
    if (estado == ESTADO_OPERACAO) return "OPERACAO";
    if (estado == ESTADO_ALERTA) return "ALERTA";
    if (estado == ESTADO_CORTE) return "CORTE";
    if (estado == ESTADO_MANUTENCAO) return "MANUTENCAO";
    return "FALHA GRAVE";
}

//[NOVO] Altera o item selecionado no menu CFG (sentido = +1 direita ou -1 esquerda).
//Itens 0 a 4: limites de proteção. Itens 5 a 7: ligam (direita) ou desligam (esquerda) uma injeção de falha.
void ajusta_cfg(int sentido) {
    int novo;
    if (cfg_idx == 0) { //Subtensão: passo de 5 V (mínimo 50 V, sempre 5 V abaixo da sobretensão)
        novo = lim_v_min + 5 * sentido;
        if (novo >= 50 && novo <= lim_v_max - 5) lim_v_min = novo;
    }
    else if (cfg_idx == 1) { //Sobretensão: passo de 5 V (máximo 250 V)
        novo = lim_v_max + 5 * sentido;
        if (novo >= lim_v_min + 5 && novo <= 250) lim_v_max = novo;
    }
    else if (cfg_idx == 2) { //Subcorrente: passo de 0,5 A
        novo = lim_i_min + 5 * sentido;
        if (novo >= 5 && novo <= lim_i_max - 5) lim_i_min = novo;
    }
    else if (cfg_idx == 3) { //Sobrecorrente: passo de 0,5 A (máximo 15 A)
        novo = lim_i_max + 5 * sentido;
        if (novo >= lim_i_min + 5 && novo <= 150) lim_i_max = novo;
    }
    else if (cfg_idx == 4) { //Fator de potência mínimo: passo de 0,01
        novo = lim_fp_min + sentido;
        if (novo >= 50 && novo <= 100) lim_fp_min = novo;
    }
    else if (cfg_idx == 5) { //Injeção: falha de sensor
        if (sentido > 0) falha_sensor = 1; else falha_sensor = 0;
    }
    else if (cfg_idx == 6) { //Injeção: curto-circuito
        if (sentido > 0) falha_curto = 1; else falha_curto = 0;
    }
    else { //Injeção: falha de comunicação
        if (sentido > 0) falha_comunicacao = 1; else falha_comunicacao = 0;
    }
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
  MX_TIM10_Init();
  MX_TIM11_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */

  //Prepara, inicializa e limpa o display
  meu_lcd.hi2c = &hi2c1;
  meu_lcd.address = 0x4E;
  lcd_init(&meu_lcd);
  lcd_clear(&meu_lcd);

  //Inicia o sinal PWM para ligar o led verde
  HAL_TIM_PWM_Start(&htim10, TIM_CHANNEL_1);

  //[CORRECAO] Habilita no NVIC as interrupcoes dos timers (antes so a dos botoes estava habilitada)
  HAL_NVIC_SetPriority(TIM1_TRG_COM_TIM11_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(TIM1_TRG_COM_TIM11_IRQn);
  HAL_NVIC_SetPriority(TIM2_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(TIM2_IRQn);

  //Inicia o timer 11 para cálculos de energia
  HAL_TIM_Base_Start_IT(&htim11);

  // Inicia o timer para o pisca alerta do Led de erro
  HAL_TIM_Base_Start_IT(&htim2);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    Ciclo_Principal(); //[NOVO] Todo o trabalho de cada ciclo está nesta função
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
  //[CORRECAO] O TIM2 foi criado como "Pulso Único" no CubeMX, e por isso o clock dele nunca era ligado.
  //Sem clock o timer nao conta e o Led amarelo nunca piscava.
  __HAL_RCC_TIM2_CLK_ENABLE();
  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 15999;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 499;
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
  * @brief TIM10 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM10_Init(void)
{

  /* USER CODE BEGIN TIM10_Init 0 */

  /* USER CODE END TIM10_Init 0 */

  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM10_Init 1 */

  /* USER CODE END TIM10_Init 1 */
  htim10.Instance = TIM10;
  htim10.Init.Prescaler = 0;
  htim10.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim10.Init.Period = 65535;
  htim10.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim10.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim10) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim10) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim10, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM10_Init 2 */

  /* USER CODE END TIM10_Init 2 */
  HAL_TIM_MspPostInit(&htim10);

}

/**
  * @brief TIM11 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM11_Init(void)
{

  /* USER CODE BEGIN TIM11_Init 0 */

  /* USER CODE END TIM11_Init 0 */

  /* USER CODE BEGIN TIM11_Init 1 */

  /* USER CODE END TIM11_Init 1 */
  htim11.Instance = TIM11;
  htim11.Init.Prescaler = 9599;
  htim11.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim11.Init.Period = 999;
  htim11.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim11.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim11) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM11_Init 2 */

  /* USER CODE END TIM11_Init 2 */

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
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3|GPIO_PIN_5|GPIO_PIN_7, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PA3 PA5 PA7 */
  GPIO_InitStruct.Pin = GPIO_PIN_3|GPIO_PIN_5|GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PB1 */
  GPIO_InitStruct.Pin = GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PB12 PB13 PB14 PB15 */
  GPIO_InitStruct.Pin = GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

//[NOVO] Um ciclo completo do programa. O main apenas chama esta função em loop.
//Ela só executa a cada PERIODO_CICLO_MS, SEM travar o processador com HAL_Delay (antes, o HAL_Delay(150)
//e o HAL_Delay(800) do aviso de reset deixavam o sistema "surdo" durante a espera).
void Ciclo_Principal(void)
{
  int i; //Contador dos laços for

  uint32_t agora = HAL_GetTick(); //Relógio do sistema em milissegundos
  if ((agora - t_ciclo) < PERIODO_CICLO_MS) return; //Ainda não é hora do próximo ciclo
  t_ciclo = agora;
  EstadoTela_t tela_antes = telaAtual; //Guarda a tela do início do ciclo para saber se ela mudou

  //---------------- 1. Leitura dos potênciometros ----------------
  //[NOVO] Na falha de comunicação as leituras NÃO são atualizadas: ficam os últimos valores lidos
  if (falha_comunicacao == 0) {
      bruto_tensao   = Ler_Canal_ADC(ADC_CHANNEL_0); //Leitura bruta média do potênciometro de tensão
      bruto_corrente = Ler_Canal_ADC(ADC_CHANNEL_1); //Leitura bruta média dos valores do potênciometro da corrente
      bruto_angulo   = Ler_Canal_ADC(ADC_CHANNEL_2); //Leitura bruta média dos valores do potênciometro do ângulo
  }

  //[CORREÇÃO] Limita a leitura em 4095 (fundo de escala do ADC de 12 bits): 100% do curso = 250 V, 15 A e 90 graus
  if (bruto_tensao > 4095) bruto_tensao = 4095;
  if (bruto_corrente > 4095) bruto_corrente = 4095;
  if (bruto_angulo > 4095) bruto_angulo = 4095;

  val_tensao   = (bruto_tensao * 250.0f) / 4095.0f; //Transformação do valor lido para a escala de tensão (0 a 250V)
  val_corrente = (bruto_corrente * 15.0f) / 4095.0f; //Transformação do valor lido para a escala de corrente (0 a 15A)
  val_angulo   = (bruto_angulo * 90.0f) / 4095.0f; //Transformação do valor lido para a escala do angulo (0 a 90º)

  //---------------- 2. Injeção de falhas ----------------
  //[NOVO] Falha de sensor: o sensor de tensão "desconectou" e a leitura vai para 0 V
  if (falha_sensor == 1) val_tensao = 0.0f;
  //[NOVO] Curto-circuito: a corrente vai ao máximo (15 A) e a tensão cai para 30% do valor
  if (falha_curto == 1) { val_corrente = 15.0f; val_tensao = val_tensao * 0.3f; }

  //---------------- 3. Cálculos (os modelos matemáticos) ----------------
  //Configuração do angulo para realização dos cálculos (graus -> radianos)
  ang_rad = val_angulo * (PI / 180.0f);

  //Fórmula matemática para obtenção do Fator de Potência (cos(angulo))
  fp = cosf(ang_rad);

  //Fórmula matemática para obtenção da Potência Aparente (tensão x corrente)
  s_aparente = val_tensao * val_corrente;

  //Fórmula matemática para obtenção da Potência Ativa (Potência aparente x Fator de potência)
  p_ativa = s_aparente * fp;

  //Fórmula matemática para obtenção da Potência Reativa (Potência aparente x sen(angulo)
  q_reativa = s_aparente * sinf(ang_rad);

  //Fórmula matemática para obtenção da Tensão de Pico (Tensão x raiz de 2)
  v_pico = val_tensao * 1.4142f;

  //Fórmula matemática para obtenção da Corrente de Pico (Corrente x raiz de 2)
  i_pico = val_corrente * 1.4142f;

  //Fórmula matemática para obtenção da Tensão de Pico a Pico (Tensão de Pico x 2)
  v_pp = v_pico * 2.0f;

  //Fórmula matemática para obtenção da Corrente de Pico a Pico (Corrente de Pico x 2)
  i_pp = i_pico * 2.0f;

  z_imp = 0; r_res = 0; x_reat = 0; //Zera antes de calcular
  //Só calcula o valor da impedância se a corrente for maior que 0, para não dividir por 0
  if (val_corrente > 0.1f) {
      //Fórmula matemática para obtenção da Impedância (Tensão / Corrente)
      z_imp = val_tensao / val_corrente;
      //Fórmula matemática para obtenção da Resistência (Impedância x cos(angulo))
      r_res = z_imp * cosf(ang_rad);
      //Fórmula matemática para obtenção da Reatância (Impedância x sen(angulo))
      x_reat = z_imp * sinf(ang_rad);
  }

  //---------------- 4. Proteções ----------------
  //[NOVO] Cada proteção vale 1 quando o valor está fora do limite escolhido no menu CFG
  //[CORREÇÃO] Isto agora acontece ANTES de desenhar as telas (antes ficava depois do switch)
  for (i = 0; i < N_FALHAS; i++) falha[i] = 0; //Começa sem nenhuma proteção atuando
  if (val_tensao < lim_v_min) falha[F_SUBTENSAO] = 1;
  if (val_tensao > lim_v_max) falha[F_SOBRETENSAO] = 1;
  if (val_corrente < lim_i_min / 10.0f) falha[F_SUBCORRENTE] = 1;
  if (val_corrente > lim_i_max / 10.0f) falha[F_SOBRECORRENTE] = 1;
  if (fp < lim_fp_min / 100.0f) falha[F_FP] = 1;

  //Conta quantas proteções estão atuando agora
  n_falhas = 0;
  for (i = 0; i < N_FALHAS; i++) n_falhas = n_falhas + falha[i];

  //[NOVO] Conta o INÍCIO de cada falha (era 0 no ciclo anterior e agora é 1). Falha que continua não conta de novo.
  for (i = 0; i < N_FALHAS; i++) {
      if (falha[i] == 1 && falha_ant[i] == 0) {
          if (cont_falha[i] < 99) cont_falha[i]++;
      }
      falha_ant[i] = falha[i]; //Guarda a situação para comparar no próximo ciclo
  }

  //[NOVO] Cronômetro da sobretensão/sobrecorrente: guarda quando ela começou (e zera quando termina)
  if (falha[F_SOBRETENSAO] == 1 || falha[F_SOBRECORRENTE] == 1) {
      if (t_sobre == 0) t_sobre = agora;
  } else {
      t_sobre = 0;
  }

  //---------------- 5. Máquina de estados de operação (6 estados) ----------------
  switch (estado_mef) {

  case ESTADO_INICIALIZACAO:
      //Fica 2 segundos mostrando a abertura e testando os leds, depois entra em operação
      if ((agora - t_estado) >= TEMPO_INIT_MS) estado_mef = ESTADO_OPERACAO;
      break;

  case ESTADO_OPERACAO:
      if (telaAtual == TELA_CFG) estado_mef = ESTADO_MANUTENCAO; //Abriu o menu CFG
      else if (falha_sensor == 1) estado_mef = ESTADO_FALHA_GRAVE; //Sensor com defeito
      else if (falha_curto == 1) estado_mef = ESTADO_CORTE; //Curto-circuito: corta na hora
      else if (n_falhas > 0 || falha_comunicacao == 1) estado_mef = ESTADO_ALERTA; //Alguma proteção atuou
      break;

  case ESTADO_ALERTA:
      if (telaAtual == TELA_CFG) estado_mef = ESTADO_MANUTENCAO;
      else if (falha_sensor == 1) estado_mef = ESTADO_FALHA_GRAVE;
      else if (falha_curto == 1) estado_mef = ESTADO_CORTE;
      //Sobretensão ou sobrecorrente por 5 segundos seguidos: corte de proteção
      else if (t_sobre != 0 && (agora - t_sobre) >= TEMPO_CORTE_MS) estado_mef = ESTADO_CORTE;
      //Tudo voltou ao normal: volta a operar
      else if (n_falhas == 0 && falha_comunicacao == 0) estado_mef = ESTADO_OPERACAO;
      break;

  case ESTADO_CORTE:
      //Carga desligada. Só sai com o reset manual (menu RST)
      break;

  case ESTADO_MANUTENCAO:
      t_sobre = 0; //Em manutenção as proteções ficam em pausa
      if (telaAtual != TELA_CFG) estado_mef = ESTADO_OPERACAO; //Saiu do menu CFG
      break;

  case ESTADO_FALHA_GRAVE:
      //Medição inválida. Só sai com o reset manual (menu RST)
      break;

  default:
      estado_mef = ESTADO_INICIALIZACAO;
      break;
  }

  //---------------- 6. Botões ----------------
  uint8_t clique_confirma = 0, clique_voltar = 0, clique_dir = 0, clique_esq = 0;

  //Botões funcionam por interrupção
  //Verifica o estado de cada botão. Se estiver levantada (1), registra o clique e abaixa a bandeira (0)
  if (flag_btn_voltar) { clique_voltar  = 1; flag_btn_voltar  = 0; }
  if (flag_btn_confirma) { clique_confirma = 1; flag_btn_confirma = 0; }
  if (flag_btn_esq) { clique_esq   = 1; flag_btn_esq   = 0; }
  if (flag_btn_dir) { clique_dir   = 1; flag_btn_dir   = 0; }

  //---------------- 7. Telas ----------------
  if (estado_mef == ESTADO_INICIALIZACAO && telaAtual != TELA_RST_AVISO) {
      //[NOVO] Durante a inicialização só aparece a abertura (os botões são ignorados).
      //[CORREÇÃO] Exceto a mensagem "RESETADO", que aparece primeiro quando o reset acabou de ser feito
      escreve_linha(0, "MEDIDOR ELETRICO");
      escreve_linha(1, "Iniciando...");
  }
  else {
  switch (telaAtual)  { //Switch com um case para cada tela do programa

  case TELA_MENU_PRINCIPAL:
      //[NOVO] A primeira linha mostra o estado da máquina de estados
      snprintf(texto_lcd, sizeof(texto_lcd), "EST:%s", nome_estado(estado_mef));
      escreve_linha(0, texto_lcd);

      //Move o cursor para direita de acordo com a posição atual (0 -> 1 -> 2 -> 3 -> 0)
      if (clique_dir) cursor_principal = (cursor_principal + 1) % 4;
      //Move o cursor para esquerda: volta uma posição, e vai para a 3 quando está na 0
      if (clique_esq) cursor_principal = (cursor_principal == 0) ? 3 : cursor_principal - 1;

      //Escreve o cursor conforme a posição atual
      if (cursor_principal == 0) escreve_linha(1, ">MSR LOG RST CFG");
      else if (cursor_principal == 1) escreve_linha(1, " MSR>LOG RST CFG");
      else if (cursor_principal == 2) escreve_linha(1, " MSR LOG>RST CFG");
      else escreve_linha(1, " MSR LOG RST>CFG");

      //Muda a tela quando clica Confirma em uma opção do Menu Principal
      //[CORREÇÃO] Agora com "else if": só uma opção é executada por clique
      if (clique_confirma) {
          if (cursor_principal == 0) { telaAtual = TELA_MEDICOES_MENU; cursor_pos = 0; }
          else if (cursor_principal == 1) { telaAtual = TELA_LOG_ESTADO; }
          else if (cursor_principal == 2) { telaAtual = TELA_RST_CONFIRMA; cursor_pos = 1; } //[CORREÇÃO] Começa em "Nao"
          else { telaAtual = TELA_CFG; cfg_idx = 0; }
      }
      break;

  case TELA_MEDICOES_MENU:
      escreve_linha(0, "MEDICOES");
      //Move o cursor para direita de acordo com a posição atual (0 -> 1 -> 2 -> 3 -> 4 -> 0)
      if (clique_dir) cursor_pos = (cursor_pos + 1) % 5;
      //Move o cursor para esquerda: volta uma posição, e vai para a 4 quando está na 0
      if (clique_esq) cursor_pos = (cursor_pos == 0) ? 4 : cursor_pos - 1;

      //Escreve o cursor conforme a posição atual
      if (cursor_pos == 0)      escreve_linha(1, ">U-I PWR AMP E I");
      else if (cursor_pos == 1) escreve_linha(1, " U-I>PWR AMP E I");
      else if (cursor_pos == 2) escreve_linha(1, " U-I PWR>AMP E I");
      else if (cursor_pos == 3) escreve_linha(1, " U-I PWR AMP>E I");
      else escreve_linha(1, " U-I PWR AMP E>I");

      //Volta a tela quando clica Voltar
      if (clique_voltar) telaAtual = TELA_MENU_PRINCIPAL;
      //Muda a tela quando clica Confirma em uma opção do Menu de Medições
      if (clique_confirma) {
          if (cursor_pos == 0) telaAtual = TELA_MED_UI_V_I;
          if (cursor_pos == 1) telaAtual = TELA_PWR_PRINCIPAL;
          if (cursor_pos == 2) telaAtual = TELA_AMP_PRINCIPAL;
          if (cursor_pos == 3) telaAtual = TELA_E_PRINCIPAL;
          if (cursor_pos == 4) telaAtual = TELA_I_PRINCIPAL;
      }
      break;

  //----- Telas U-I
  case TELA_MED_UI_V_I:
      //Imprime o valor da medição na tela com as devidas casas decimais e unidade de medida
      //Para exigir menos da memória, utilizamos os valores em "inteiro", representando o valor inteiro e decimal
      snprintf(texto_lcd, sizeof(texto_lcd), "V:%03d.%dV I:%02d.%dA", arredonda(val_tensao,10)/10, arredonda(val_tensao,10)%10, arredonda(val_corrente,10)/10, arredonda(val_corrente,10)%10);
      escreve_linha(0, texto_lcd);
      snprintf(texto_lcd, sizeof(texto_lcd), "Ang:%02d.%d graus", arredonda(val_angulo,10)/10, arredonda(val_angulo,10)%10);
      escreve_linha(1, texto_lcd);
      //Avança o menu conforme botão precionado pelo usuário
      if (clique_dir) telaAtual = TELA_V_RMS;
      if (clique_esq) telaAtual = TELA_ANGULO;
      if (clique_voltar) telaAtual = TELA_MEDICOES_MENU;
      break;
  case TELA_V_RMS:
      escreve_linha(0, "TENSAO RMS");
      snprintf(texto_lcd, sizeof(texto_lcd), "%d.%02d Volts", arredonda(val_tensao,100)/100, arredonda(val_tensao,100)%100);
      escreve_linha(1, texto_lcd);
      if (clique_dir) telaAtual = TELA_I_RMS;
      if (clique_esq) telaAtual = TELA_MED_UI_V_I;
      if (clique_voltar) telaAtual = TELA_MEDICOES_MENU;
      break;
  case TELA_I_RMS:
      escreve_linha(0, "CORRENTE RMS");
      snprintf(texto_lcd, sizeof(texto_lcd), "%d.%02d Amperes", arredonda(val_corrente,100)/100, arredonda(val_corrente,100)%100);
      escreve_linha(1, texto_lcd);
      if (clique_dir) telaAtual = TELA_ANGULO;
      if (clique_esq) telaAtual = TELA_V_RMS;
      if (clique_voltar) telaAtual = TELA_MEDICOES_MENU;
      break;
  case TELA_ANGULO:
      escreve_linha(0, "ANGULO V/A");
      snprintf(texto_lcd, sizeof(texto_lcd), "%d.%d graus", arredonda(val_angulo,10)/10, arredonda(val_angulo,10)%10);
      escreve_linha(1, texto_lcd);
      if (clique_dir) telaAtual = TELA_MED_UI_V_I;
      if (clique_esq) telaAtual = TELA_I_RMS;
      if (clique_voltar) telaAtual = TELA_MEDICOES_MENU;
      break;

  //----- Telas PWR
  case TELA_PWR_PRINCIPAL:
      //[CORREÇÃO] Esta tela estava com o snprintf dentro de um comentário e nunca mostrava nada.
      //[CORREÇÃO] O FP 1.00 aparecia como "0.00". Agora usa a parte inteira e as duas casas decimais.
      snprintf(texto_lcd, sizeof(texto_lcd), "FP:%d.%02d S:%4dVA", arredonda(fp,100)/100, arredonda(fp,100)%100, arredonda(s_aparente,1));
      escreve_linha(0, texto_lcd);
      snprintf(texto_lcd, sizeof(texto_lcd), "P%4dW Q%4dVAr", arredonda(p_ativa,1), arredonda(q_reativa,1));
      escreve_linha(1, texto_lcd);
      if (clique_dir) telaAtual = TELA_PWR_FP;
      if (clique_esq) telaAtual = TELA_PWR_Q;
      if (clique_voltar) telaAtual = TELA_MEDICOES_MENU;
      break;
  case TELA_PWR_FP:
      escreve_linha(0, "FAT. DE POTENCIA");
      snprintf(texto_lcd, sizeof(texto_lcd), "%d.%02d", arredonda(fp,100)/100, arredonda(fp,100)%100);
      escreve_linha(1, texto_lcd);
      if (clique_dir) telaAtual = TELA_PWR_S;
      if (clique_esq) telaAtual = TELA_PWR_PRINCIPAL;
      if (clique_voltar) telaAtual = TELA_MEDICOES_MENU;
      break;
  case TELA_PWR_S:
      escreve_linha(0, "POTENC. APARENTE");
      snprintf(texto_lcd, sizeof(texto_lcd), "%d.%02d VA", arredonda(s_aparente,100)/100, arredonda(s_aparente,100)%100);
      escreve_linha(1, texto_lcd);
      if (clique_dir) telaAtual = TELA_PWR_P;
      if (clique_esq) telaAtual = TELA_PWR_FP;
      if (clique_voltar) telaAtual = TELA_MEDICOES_MENU;
      break;
  case TELA_PWR_P:
      escreve_linha(0, "POTENCIA ATIVA");
      snprintf(texto_lcd, sizeof(texto_lcd), "%d.%02d W", arredonda(p_ativa,100)/100, arredonda(p_ativa,100)%100);
      escreve_linha(1, texto_lcd);
      if (clique_dir) telaAtual = TELA_PWR_Q;
      if (clique_esq) telaAtual = TELA_PWR_S;
      if (clique_voltar) telaAtual = TELA_MEDICOES_MENU;
      break;
  case TELA_PWR_Q:
      escreve_linha(0, "POTENCIA REATIVA");
      snprintf(texto_lcd, sizeof(texto_lcd), "%d.%02d VAr", arredonda(q_reativa,100)/100, arredonda(q_reativa,100)%100);
      escreve_linha(1, texto_lcd);
      if (clique_dir) telaAtual = TELA_PWR_PRINCIPAL;
      if (clique_esq) telaAtual = TELA_PWR_P;
      if (clique_voltar) telaAtual = TELA_MEDICOES_MENU;
      break;

  //----- Telas AMP
  case TELA_AMP_PRINCIPAL:
      snprintf(texto_lcd, sizeof(texto_lcd), "VP:%03dV IP:%02dA", arredonda(v_pico,1), arredonda(i_pico,1));
      escreve_linha(0, texto_lcd);
      snprintf(texto_lcd, sizeof(texto_lcd), "VPP:%03dV IPP:%02dA", arredonda(v_pp,1), arredonda(i_pp,1));
      escreve_linha(1, texto_lcd);
      if (clique_dir) telaAtual = TELA_AMP_VP;
      if (clique_esq) telaAtual = TELA_AMP_IPP;
      if (clique_voltar) telaAtual = TELA_MEDICOES_MENU;
      break;
  case TELA_AMP_VP:
      escreve_linha(0, "TENSAO DE PICO");
      snprintf(texto_lcd, sizeof(texto_lcd), "%d.%02d Volts", arredonda(v_pico,100)/100, arredonda(v_pico,100)%100);
      escreve_linha(1, texto_lcd);
      if (clique_dir) telaAtual = TELA_AMP_IP;
      if (clique_esq) telaAtual = TELA_AMP_PRINCIPAL;
      if (clique_voltar) telaAtual = TELA_MEDICOES_MENU;
      break;
  case TELA_AMP_IP:
      escreve_linha(0, "CORRENTE DE PICO");
      snprintf(texto_lcd, sizeof(texto_lcd), "%d.%02d Amperes", arredonda(i_pico,100)/100, arredonda(i_pico,100)%100);
      escreve_linha(1, texto_lcd);
      if (clique_dir) telaAtual = TELA_AMP_VPP;
      if (clique_esq) telaAtual = TELA_AMP_VP;
      if (clique_voltar) telaAtual = TELA_MEDICOES_MENU;
      break;
  case TELA_AMP_VPP:
      escreve_linha(0, "V DE PICO-A-PICO");
      snprintf(texto_lcd, sizeof(texto_lcd), "%d.%02d Volts", arredonda(v_pp,100)/100, arredonda(v_pp,100)%100);
      escreve_linha(1, texto_lcd);
      if (clique_dir) telaAtual = TELA_AMP_IPP;
      if (clique_esq) telaAtual = TELA_AMP_IP;
      if (clique_voltar) telaAtual = TELA_MEDICOES_MENU;
      break;
  case TELA_AMP_IPP:
      escreve_linha(0, "I DE PICO-A-PICO");
      snprintf(texto_lcd, sizeof(texto_lcd), "%d.%02d Amperes", arredonda(i_pp,100)/100, arredonda(i_pp,100)%100);
      escreve_linha(1, texto_lcd);
      if (clique_dir) telaAtual = TELA_AMP_PRINCIPAL;
      if (clique_esq) telaAtual = TELA_AMP_VPP;
      if (clique_voltar) telaAtual = TELA_MEDICOES_MENU;
      break;

  //----- Telas E (energia)
  case TELA_E_PRINCIPAL:
      //[CORREÇÃO] O resumo mostra a energia sem casa decimal: com 3 dígitos o texto antigo passava das 16 colunas
      snprintf(texto_lcd, sizeof(texto_lcd), "Ea%5d Er%5d", (int)energia_a, (int)energia_r);
      escreve_linha(0, texto_lcd);
      snprintf(texto_lcd, sizeof(texto_lcd), "Es%5d (Wh)", (int)energia_s);
      escreve_linha(1, texto_lcd);
      if (clique_dir) telaAtual = TELA_E_ATIVA;
      if (clique_esq) telaAtual = TELA_E_APARENTE;
      if (clique_voltar) telaAtual = TELA_MEDICOES_MENU;
      break;
  case TELA_E_ATIVA:
      escreve_linha(0, "ENERGIA ATIVA");
      snprintf(texto_lcd, sizeof(texto_lcd), "%d.%02d Wh", arredonda(energia_a,100)/100, arredonda(energia_a,100)%100);
      escreve_linha(1, texto_lcd);
      if (clique_dir) telaAtual = TELA_E_REATIVA;
      if (clique_esq) telaAtual = TELA_E_PRINCIPAL;
      if (clique_voltar) telaAtual = TELA_MEDICOES_MENU;
      break;
  case TELA_E_REATIVA:
      escreve_linha(0, "ENERGIA REATIVA");
      snprintf(texto_lcd, sizeof(texto_lcd), "%d.%02d VArh", arredonda(energia_r,100)/100, arredonda(energia_r,100)%100);
      escreve_linha(1, texto_lcd);
      if (clique_dir) telaAtual = TELA_E_APARENTE;
      if (clique_esq) telaAtual = TELA_E_ATIVA;
      if (clique_voltar) telaAtual = TELA_MEDICOES_MENU;
      break;
  case TELA_E_APARENTE:
      escreve_linha(0, "ENERGIA APARENTE");
      snprintf(texto_lcd, sizeof(texto_lcd), "%d.%02d VAh", arredonda(energia_s,100)/100, arredonda(energia_s,100)%100);
      escreve_linha(1, texto_lcd);
      if (clique_dir) telaAtual = TELA_E_PRINCIPAL;
      if (clique_esq) telaAtual = TELA_E_REATIVA;
      if (clique_voltar) telaAtual = TELA_MEDICOES_MENU;
      break;

  //----- Telas I (impedância)
  case TELA_I_PRINCIPAL:
      //[CORREÇÃO] Z chega a 2500 ohms (250 V / 0,1 A): o texto antigo passava das 16 colunas
      snprintf(texto_lcd, sizeof(texto_lcd), "Z:%4d R:%4d", arredonda(z_imp,1), arredonda(r_res,1));
      escreve_linha(0, texto_lcd);
      snprintf(texto_lcd, sizeof(texto_lcd), "X:%4d (Ohms)", arredonda(x_reat,1));
      escreve_linha(1, texto_lcd);
      if (clique_dir) telaAtual = TELA_I_Z;
      if (clique_esq) telaAtual = TELA_I_X;
      if (clique_voltar) telaAtual = TELA_MEDICOES_MENU;
      break;
  case TELA_I_Z:
      escreve_linha(0, "IMPEDANCIA TOTAL");
      snprintf(texto_lcd, sizeof(texto_lcd), "%d.%02d Ohms", arredonda(z_imp,100)/100, arredonda(z_imp,100)%100);
      escreve_linha(1, texto_lcd);
      if (clique_dir) telaAtual = TELA_I_R;
      if (clique_esq) telaAtual = TELA_I_PRINCIPAL;
      if (clique_voltar) telaAtual = TELA_MEDICOES_MENU;
      break;
  case TELA_I_R:
      escreve_linha(0, "RESISTENCIA");
      snprintf(texto_lcd, sizeof(texto_lcd), "%d.%02d Ohms", arredonda(r_res,100)/100, arredonda(r_res,100)%100);
      escreve_linha(1, texto_lcd);
      if (clique_dir) telaAtual = TELA_I_X;
      if (clique_esq) telaAtual = TELA_I_Z;
      if (clique_voltar) telaAtual = TELA_MEDICOES_MENU;
      break;
  case TELA_I_X:
      escreve_linha(0, "REATANCIA");
      snprintf(texto_lcd, sizeof(texto_lcd), "%d.%02d Ohms", arredonda(x_reat,100)/100, arredonda(x_reat,100)%100);
      escreve_linha(1, texto_lcd);
      if (clique_dir) telaAtual = TELA_I_PRINCIPAL;
      if (clique_esq) telaAtual = TELA_I_R;
      if (clique_voltar) telaAtual = TELA_MEDICOES_MENU;
      break;

  //----- LOG
  case TELA_LOG_ESTADO: {
      snprintf(texto_lcd, sizeof(texto_lcd), "LOG: %s", nome_estado(estado_mef)); //Título com o estado da MEF
      escreve_linha(0, texto_lcd);

      //[NOVO] Mostra a primeira proteção que está atuando e, se houver mais, quantas outras (+N)
      char *nome = "Registrando";
      for (i = N_FALHAS - 1; i >= 0; i--) {
          if (falha[i] == 1) nome = nomes_falha[i]; //No fim do laço fica a de menor posição
      }
      if (n_falhas > 1) snprintf(texto_lcd, sizeof(texto_lcd), "%s +%d", nome, n_falhas - 1);
      else snprintf(texto_lcd, sizeof(texto_lcd), "%s", nome);
      escreve_linha(1, texto_lcd);

      if (clique_confirma) { telaAtual = TELA_LOG_EVENTOS; cursor_pos = 0; } //[NOVO] Confirma abre o contador de eventos
      if (clique_voltar) telaAtual = TELA_MENU_PRINCIPAL; //Lógica de menu
      break;
  }

  case TELA_LOG_EVENTOS: //[NOVO] Quantas vezes cada proteção atuou desde o último reset
      snprintf(texto_lcd, sizeof(texto_lcd), "EVENTOS %d/%d", cursor_pos + 1, N_FALHAS);
      escreve_linha(0, texto_lcd);
      snprintf(texto_lcd, sizeof(texto_lcd), "%s:%d", nomes_falha[cursor_pos], cont_falha[cursor_pos]);
      escreve_linha(1, texto_lcd);
      if (clique_dir) cursor_pos = (cursor_pos + 1) % N_FALHAS;
      if (clique_esq) cursor_pos = (cursor_pos == 0) ? N_FALHAS - 1 : cursor_pos - 1;
      if (clique_voltar) telaAtual = TELA_LOG_ESTADO;
      break;

  //----- RST (reset manual)
  case TELA_RST_CONFIRMA:
      escreve_linha(0, "RESETAR SISTEMA?");

      //Caso o usuário clique nos botões direita ou esquerda altera o cursor
      if (clique_dir || clique_esq) cursor_pos = (cursor_pos == 0) ? 1 : 0;
      if (cursor_pos == 0) escreve_linha(1, ">Sim   Nao");
      else escreve_linha(1, " Sim  >Nao");

      if (clique_confirma) {
          //Caso o usuário aperte enter em "Sim": zera energias e contadores e reinicia a máquina de estados
          if (cursor_pos == 0) {
              energia_a = 0.0f;
              energia_r = 0.0f;
              energia_s = 0.0f;
              for (i = 0; i < N_FALHAS; i++) cont_falha[i] = 0;
              estado_mef = ESTADO_INICIALIZACAO; //[NOVO] É assim que se sai do CORTE e da FALHA GRAVE
              t_estado = agora;
              t_sobre = 0;
              telaAtual = TELA_RST_AVISO; //Confirma a ação ao usuário
              t_aviso = agora;
          } else {
              telaAtual = TELA_MENU_PRINCIPAL; //Caso não, volta ao Menu Principal
          }
      }

      if (clique_voltar) telaAtual = TELA_MENU_PRINCIPAL; //Volta ao Menu Principal
      break;

  case TELA_RST_AVISO:
      //[CORREÇÃO] Sem HAL_Delay: a tela volta ao menu quando o tempo passar e o resto do sistema segue rodando
      escreve_linha(0, " ");
      escreve_linha(1, "RESETADO");
      if ((agora - t_aviso) >= TEMPO_AVISO_MS) telaAtual = TELA_MENU_PRINCIPAL;
      break;

  //----- CFG (limites e injeção de falhas)
  case TELA_CFG:
      escreve_linha(0, nomes_cfg[cfg_idx]); //Nome do item que está sendo ajustado
      if (cfg_idx == 0) snprintf(texto_lcd, sizeof(texto_lcd), "<   %d V   >", lim_v_min);
      else if (cfg_idx == 1) snprintf(texto_lcd, sizeof(texto_lcd), "<   %d V   >", lim_v_max);
      else if (cfg_idx == 2) snprintf(texto_lcd, sizeof(texto_lcd), "<   %d.%d A   >", lim_i_min / 10, lim_i_min % 10);
      else if (cfg_idx == 3) snprintf(texto_lcd, sizeof(texto_lcd), "<   %d.%d A   >", lim_i_max / 10, lim_i_max % 10);
      else if (cfg_idx == 4) snprintf(texto_lcd, sizeof(texto_lcd), "<   %d.%02d   >", lim_fp_min / 100, lim_fp_min % 100);
      else if (cfg_idx == 5) snprintf(texto_lcd, sizeof(texto_lcd), "%s", falha_sensor ? "<   LIGADA    >" : "<  DESLIGADA  >");
      else if (cfg_idx == 6) snprintf(texto_lcd, sizeof(texto_lcd), "%s", falha_curto ? "<   LIGADA    >" : "<  DESLIGADA  >");
      else snprintf(texto_lcd, sizeof(texto_lcd), "%s", falha_comunicacao ? "<   LIGADA    >" : "<  DESLIGADA  >");
      escreve_linha(1, texto_lcd);

      if (clique_dir) ajusta_cfg(+1); //Direita: aumenta o limite / liga a injeção
      if (clique_esq) ajusta_cfg(-1); //Esquerda: diminui o limite / desliga a injeção
      if (clique_confirma) cfg_idx = (cfg_idx + 1) % 8; //Confirma passa para o próximo item
      if (clique_voltar) telaAtual = TELA_MENU_PRINCIPAL;
      break;

  } //Fim do Switch Case
  } //Fim do else

  //---------------- 8. Leds vermelhos de proteção ----------------
  if (estado_mef == ESTADO_INICIALIZACAO) {
      //Na inicialização todos acendem (teste dos leds)
      HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_SET);
      HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
      HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_SET);
  } else {
      //Led de tensão: acende se houver subtensão ou sobretensão
      if (falha[F_SUBTENSAO] == 1 || falha[F_SOBRETENSAO] == 1) HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_SET);
      else HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_RESET);
      //Led de corrente: acende se houver subcorrente ou sobrecorrente
      if (falha[F_SUBCORRENTE] == 1 || falha[F_SOBRECORRENTE] == 1) HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
      else HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
      //Led de fator de potência
      if (falha[F_FP] == 1) HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_SET);
      else HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_RESET);
  }

  //---------------- 9. Led verde (PWM): o brilho depende do estado ----------------
  if (estado_mef == ESTADO_INICIALIZACAO) brilho_pwm = 100; //Aceso no máximo
  else if (estado_mef == ESTADO_OPERACAO) {
      brilho_pwm += passo_pwm; //Faz o fade do Led verde ir e voltar ("respirando")
      if (brilho_pwm >= 100) { brilho_pwm = 100; passo_pwm = -10; }
      else if (brilho_pwm <= 0) { brilho_pwm = 0; passo_pwm = 10; }
  }
  else if (estado_mef == ESTADO_ALERTA) brilho_pwm = 20; //Brilho reduzido
  else if (estado_mef == ESTADO_MANUTENCAO) brilho_pwm = 50; //Meio brilho
  else brilho_pwm = 0; //Corte e falha grave: apagado
  __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, (htim10.Instance->ARR * brilho_pwm) / 100);

  //[NOVO] Se o usuário clicou em qualquer botão ou mudou de tela neste ciclo, o próximo ciclo roda imediatamente
  //(sem esperar os 100 ms), assim o display responde na hora ao clique
  if (telaAtual != tela_antes || clique_voltar || clique_confirma || clique_esq || clique_dir) t_ciclo = 0;
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    //Verifica se foi o TIM11 que chamou
    if (htim->Instance == TIM11) {

    	//[NOVO] A energia só acumula com a carga ligada (estados OPERACAO e ALERTA)
    	if (estado_mef == ESTADO_OPERACAO || estado_mef == ESTADO_ALERTA) {
    	    //Energia = Potência x Variação do Tempo
    	    //Variação do Tempo está 0.1 segundos, divide por 3600 para dar hora
    	    energia_a += p_ativa * (0.1f / 3600.0f); //Atualiza o valor de Energia Ativa
    	    energia_r += q_reativa * (0.1f / 3600.0f); //Atualiza o valor de Energia Reativa
    	    energia_s += s_aparente * (0.1f / 3600.0f); //Atualiza o valor de Energia Aparente
    	}
    }

    //Verifica se foi o TIM2 que chamou (a cada ~83 ms)
    //[NOVO] O Led amarelo (PB1) mostra o estado: ALERTA pisca devagar, FALHA GRAVE pisca rápido,
    //CORTE e INICIALIZACAO ficam acesos fixos, e nos demais estados fica apagado
    if (htim->Instance == TIM2) {
        contador_led++;
        if (estado_mef == ESTADO_ALERTA) {
            if (contador_led >= 3) { HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_1); contador_led = 0; }
        } else if (estado_mef == ESTADO_FALHA_GRAVE) {
            HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_1);
        } else if (estado_mef == ESTADO_CORTE || estado_mef == ESTADO_INICIALIZACAO) {
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_SET);
        } else {
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
        }
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    //[NOVO] Anti-repique por software: a chave mecânica "quica" e gera vários pulsos num único aperto.
    //Cada botão só vale se já passou ANTIREPIQUE_MS desde o último clique aceito dele.
    uint32_t agora = HAL_GetTick();

    //Verifica qual pino gerou a interrupção
    if (GPIO_Pin == GPIO_PIN_12 && (agora - t_btn_voltar) > ANTIREPIQUE_MS) { flag_btn_voltar = 1; t_btn_voltar = agora; } //Levanta a bandeira do botão Voltar
    if (GPIO_Pin == GPIO_PIN_13 && (agora - t_btn_confirma) > ANTIREPIQUE_MS) { flag_btn_confirma = 1; t_btn_confirma = agora; } //Levanta a bandeira do botão Confirma
    if (GPIO_Pin == GPIO_PIN_14 && (agora - t_btn_esq) > ANTIREPIQUE_MS) { flag_btn_esq = 1; t_btn_esq = agora; } //Levanta a bandeira do botão Esquerdo
    if (GPIO_Pin == GPIO_PIN_15 && (agora - t_btn_dir) > ANTIREPIQUE_MS) { flag_btn_dir = 1; t_btn_dir = agora; } //Levanta a bandeira do botão Direito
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
