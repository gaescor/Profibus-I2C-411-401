/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "vpc3.h"
#include "DpAppl.h"
#include <stdbool.h>
#include <stdio.h>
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
I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

// ============================================================================
// VARIABLES DE SIMULACION DE PROCESO - PROFIBUS SETPOINT/PV SYSTEM
// ============================================================================

// Variables de estado interno para simulación
static float pv_float = 0.0f;          // PV interno en float para precisión
static uint8_t flow_history[20] = {0}; // Buffer circular para retardo de caudal (2s @ 10ms ciclo)
static uint8_t flow_index = 0;         // Índice circular para buffer de caudal
static uint16_t lfsr_noise = 0xACE1;   // LFSR para ruido reproducible
static uint8_t heartbeat = 0;          // Contador heartbeat
// static uint32_t last_simulation_time = 0; // No usado actualmente

// ============================================================================
// VARIABLES I2C Y BOTON
// ============================================================================
//I2C_HandleTypeDef hi2c1;
//UART_HandleTypeDef huart2;

volatile bool buttonPressed = false;
volatile bool i2c_tx_in_progress = false;
#define SLAVE_ADDRESS (0x30 << 1)
#define I2C_TIMEOUT 100
uint8_t i2c_data[2] = {'A', 'B'};
uint8_t i2c_rx_data[2]; // <--- Add this line

// Función auxiliar para saturación
static inline uint8_t clamp_uint8(int16_t value, uint8_t min, uint8_t max) {
    if (value < min) return min;
    if (value > max) return max;
    return (uint8_t)value;
}

// Función auxiliar para saturación float
static inline float clamp_float(float value, float min, float max) {
    if (value < min) return min;
    if (value > max) return max;
    return value;
}

// Función para generar ruido reproducible con LFSR
static uint16_t generate_noise(void) {
    lfsr_noise = (lfsr_noise >> 1) ^ (-(lfsr_noise & 1) & 0xB400);
    return lfsr_noise;
}

// Función principal de simulación de proceso
static void simulate_process_variables(void) {
    // Leer parámetros de entrada del PLC con valores por defecto seguros
    uint8_t setpoint = clamp_uint8(sDpAppl.abDpOutputData[0], 0, 100);
    uint8_t control_flags = sDpAppl.abDpOutputData[1];
    uint8_t noise_pct = clamp_uint8(sDpAppl.abDpOutputData[2], 0, 20);  // Saturar ruido a 20%
    uint8_t tau_raw = clamp_uint8(sDpAppl.abDpOutputData[3], 0, 100);
    
    // Extraer flags de control
    bool enable = (control_flags & 0x01) != 0;
    bool reset = (control_flags & 0x02) != 0;
    
    // Calcular constante de tiempo (alpha) para sistema de 1er orden
    float tau_seconds = tau_raw * 0.1f;  // 0 a 10 segundos
    float dt = 0.01f;  // Asumiendo ciclo de 10ms
    float alpha = (tau_seconds > 0.001f) ? (dt / (tau_seconds + dt)) : 1.0f;
    
    // Lógica de reset - forzar PV a cero
    if (reset) {
        pv_float = 0.0f;
    }
    
    // Simulación del proceso principal
    if (enable) {
        // Sistema de 1er orden: PV[k+1] = PV[k] + alpha*(SP - PV[k])
        pv_float += alpha * ((float)setpoint - pv_float);

        // Añadir ruido si está configurado
        if (noise_pct > 0) {
            uint16_t noise_val = generate_noise();
            float noise_range = (float)noise_pct * 0.01f * (float)setpoint;
            float noise = ((float)(noise_val % 201) - 100.0f) * noise_range * 0.01f;
            pv_float += noise;
        }
    } else {
        // Sin enable: converger a 0
        pv_float += alpha * (0.0f - pv_float);
    }
    
    // Saturar PV y convertir a entero
    pv_float = clamp_float(pv_float, 0.0f, 100.0f);
    uint8_t pv = (uint8_t)(pv_float + 0.5f);  // Redondeo
    
    // Calcular error con signo (offset +128 para representar negativos)
    int16_t error_raw = (int16_t)setpoint - (int16_t)pv;
    uint8_t error_signed = clamp_uint8(error_raw + 128, 0, 255);
    
    // Calcular status flags
    uint8_t status = 0;
    status |= (enable && !reset) ? 0x01 : 0x00;      // bit0: OK (funcionando normal)
    status |= enable ? 0x02 : 0x00;                  // bit1: Enable_Echo
    status |= (pv >= 95 || pv <= 5) ? 0x04 : 0x00;   // bit2: Limit (cerca límites)
    status |= reset ? 0x08 : 0x00;                   // bit3: Reset_Ack
    status |= (heartbeat & 0x80);                    // bit7: Heartbeat MSB
    
    // Simular temperatura (20-80°C basado en PV)
    float temp_base = 20.0f + ((float)pv * 60.0f / 100.0f);
    uint16_t temp_noise_val = generate_noise() ^ 0x1234;
    float temp_noise = ((float)(temp_noise_val % 41) - 20.0f) * 0.1f;  // ±2°C
    uint8_t temperature = clamp_uint8((int16_t)(temp_base + temp_noise), 20, 80);
    
    // Simular presión (0-100 bar, sigue PV con ruido independiente)
    uint16_t press_noise_val = generate_noise() ^ 0x5678;
    float press_noise = ((float)(press_noise_val % 21) - 10.0f) * 0.2f;  // ±2 bar
    uint8_t pressure = clamp_uint8((int16_t)((float)pv + press_noise), 0, 100);
    
    // Simular caudal con retardo (buffer circular)
    flow_history[flow_index] = pv;
    flow_index = (flow_index + 1) % 20;
    uint8_t delayed_index = (flow_index + 10) % 20;  // Retardo ~1s (10 ciclos)
    uint8_t flow_rate = flow_history[delayed_index];
    
    // Incrementar heartbeat
    heartbeat = (heartbeat + 1) & 0xFF;
    
    // Calcular checksum simple
    uint8_t checksum = (pv + error_signed + status + temperature + pressure + flow_rate + heartbeat) & 0xFF;
    
    // Escribir datos de entrada al PLC (STM32 → PLC)
    sDpAppl.abDpInputData[0] = pv;           // %IB0: Process Value
    sDpAppl.abDpInputData[1] = error_signed; // %IB1: Error con signo
    sDpAppl.abDpInputData[2] = status;       // %IB2: Status flags
    sDpAppl.abDpInputData[3] = temperature;  // %IB3: Temperatura simulada
    sDpAppl.abDpInputData[4] = pressure;     // %IB4: Presión simulada
    sDpAppl.abDpInputData[5] = flow_rate;    // %IB5: Caudal con retardo
    sDpAppl.abDpInputData[6] = heartbeat;    // %IB6: Heartbeat
    sDpAppl.abDpInputData[7] = checksum;     // %IB7: Checksum
}

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_SPI1_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
static void MX_I2C1_Init(void);
static void MX_USART2_UART_Init(void);
void I2C_ClearBusyFlagErratum(I2C_HandleTypeDef *hi2c);
void I2C_Bus_Recovery(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#include <string.h>

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    // Solo cambia la bandera, la lógica pesada va en el bucle principal
    if (GPIO_Pin == GPIO_PIN_13)
    {
        buttonPressed = true;
    }
}

/**
  * @brief  Recupera el bus I2C si está atascado.
  * @note   Función NO BLOQUEANTE para evitar conflictos en el sistema.
  * @retval None
  */
void I2C_Bus_Recovery(void)
{
    HAL_I2C_DeInit(&hi2c1);

    GPIO_InitTypeDef GPIO_InitStruct = {0};

    // 1. Configurar PB8 (SCL) y PB9 (SDA) como GPIO de salida con pull-up
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_OD;
    GPIO_InitStruct.Pull  = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    GPIO_InitStruct.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET); // SDA alto
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET); // SCL alto

    // 2. Generar hasta 9 pulsos de reloj
    for (int i = 0; i < 9; i++) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET); // SCL bajo
        HAL_Delay(1); // Pequeño delay para pulso
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);   // SCL alto
        HAL_Delay(1);
    }

    // 3. Generar una condición STOP manual
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET); // SDA bajo
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET); // SCL bajo
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);   // SCL alto
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);   // SDA alto

    // 4. Reinicializar el periférico I2C
    MX_I2C1_Init();
}

void I2C_ClearBusyFlagErratum(I2C_HandleTypeDef *hi2c)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_I2C1_FORCE_RESET();
    __HAL_RCC_I2C1_RELEASE_RESET();
    __HAL_RCC_I2C1_CLK_DISABLE();

    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;

    GPIO_InitStruct.Pin = GPIO_PIN_8; // SCL
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_9; // SDA
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    for (int i = 0; i < 9; i++)
    {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
        HAL_Delay(1);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
        HAL_Delay(1);
    }

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
    HAL_Delay(1);

    GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
    GPIO_InitStruct.Alternate = GPIO_AF4_I2C1;

    GPIO_InitStruct.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    __HAL_RCC_I2C1_CLK_ENABLE();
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

  // Habilitar DWT CYCCNT para DelayUs preciso (no interfiere con SysTick/HAL_Delay)
  // Si ya estuviera habilitado, estas líneas no causan efecto adverso.
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART2_UART_Init();
  MX_SPI1_Init();
  MX_I2C1_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */

  // --- Inicialización de Profibus (portado del main.c original) ---
  DpAppl_SetResetVPC3Channel1();
  DpAppl_ProfibusInit();


  MX_I2C1_Init();
  MX_USART2_UART_Init();

  // --- Inicialización de Profibus (portado del main.c original) ---
  DpAppl_SetResetVPC3Channel1();
  DpAppl_ProfibusInit();


/*  static uint8_t prev_outputs[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  bool changed = false;
  for(int i = 0; i < 8; i++) {
      if(sDpAppl.abDpOutputData[i] != prev_outputs[i]) {
          changed = true;
          prev_outputs[i] = sDpAppl.abDpOutputData[i];
      }
  }
  if (changed) {
      char buf[256];
      int n = snprintf(buf, sizeof(buf),
          "PLC->STM: SP=%03d En=%d Rs=%d N=%02d T=%03d | STM->PLC: PV=%03d Err=%03d St=%02X Tmp=%02d Prs=%03d Flw=%03d HB=%03d CS=%02X\r\n",
          sDpAppl.abDpOutputData[0], (sDpAppl.abDpOutputData[1] & 0x01), (sDpAppl.abDpOutputData[1] & 0x02) >> 1,
          sDpAppl.abDpOutputData[2], sDpAppl.abDpOutputData[3],
          sDpAppl.abDpInputData[0], sDpAppl.abDpInputData[1], sDpAppl.abDpInputData[2], sDpAppl.abDpInputData[3],
          sDpAppl.abDpInputData[4], sDpAppl.abDpInputData[5], sDpAppl.abDpInputData[6], sDpAppl.abDpInputData[7]);
      HAL_UART_Transmit(&huart2, (uint8_t*)buf, n, 100);
  }*/

  // Mensaje de inicio del sistema I2C
  char msg_start[] = "Sistema listo. Presione el pulsador azul para iniciar I2C.\r\n";
  HAL_UART_Transmit(&huart2, (uint8_t*)msg_start, strlen(msg_start), HAL_MAX_DELAY);


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

	  // --- Lógica principal de Profibus (portado del main.c original) ---
	  DpAppl_ProfibusMain();

	  // ========================================================================
	  // SIMULACION DE PROCESO - SISTEMA SETPOINT/PV
	  // ========================================================================
	  // Ejecutar simulación de proceso basada en datos del PLC
	  simulate_process_variables();


	  // Lógica I2C (completamente no bloqueante)
	     if (buttonPressed) {
	         buttonPressed = false; // Reinicia la bandera

	         // Si ya hay una transmisión en curso, no iniciar otra
	         if (i2c_tx_in_progress) {
	             return;
	         }

	         i2c_tx_in_progress = true;

	         char msg_tx_start[] = "Pulsador detectado, iniciando transmision I2C...\r\n";
	         HAL_UART_Transmit(&huart2, (uint8_t*)msg_tx_start, strlen(msg_tx_start), HAL_MAX_DELAY);

	         // Intento de transmision
	         HAL_StatusTypeDef res = HAL_I2C_Master_Transmit(&hi2c1, SLAVE_ADDRESS, i2c_data, 2, I2C_TIMEOUT);

	         if (res == HAL_OK) {
	             char tx_msg[50];
	             sprintf(tx_msg, "TX OK: %c %c\r\n", i2c_data[0], i2c_data[1]);
	             HAL_UART_Transmit(&huart2, (uint8_t*)tx_msg, strlen(tx_msg), HAL_MAX_DELAY);

	             // ¡¡¡NUEVA LÓGICA DE RECEPCIÓN!!!
	             // Pausa necesaria para que el esclavo procese la recepción
	             HAL_Delay(200);

	             // Paso 2: Recibir datos del esclavo
	             res = HAL_I2C_Master_Receive(&hi2c1, SLAVE_ADDRESS, i2c_rx_data, 2, I2C_TIMEOUT);

	             HAL_Delay(50);

	             if (res == HAL_OK) {
	                 sprintf(tx_msg, "RX OK: %c %c\r\n", i2c_rx_data[0], i2c_rx_data[1]);
	                 HAL_UART_Transmit(&huart2, (uint8_t*)tx_msg, strlen(tx_msg), HAL_MAX_DELAY);
	             }
	             else {
	                 sprintf(tx_msg, "Error en RX I2C: %d\r\n", res);
	                 HAL_UART_Transmit(&huart2, (uint8_t*)tx_msg, strlen(tx_msg), HAL_MAX_DELAY);
	             }


	         }
	         else {
	             // Error en la primera transmision. Intentar recuperar y reintentar
	             char msg_err[] = "Error I2C, intentando recuperacion de bus y reintento...\r\n";
	             HAL_UART_Transmit(&huart2, (uint8_t*)msg_err, strlen(msg_err), HAL_MAX_DELAY);

	             I2C_Bus_Recovery();

	             res = HAL_I2C_Master_Transmit(&hi2c1, SLAVE_ADDRESS, i2c_data, 2, I2C_TIMEOUT);

	             char tx_msg[50];
	             if (res == HAL_OK) {
	                 sprintf(tx_msg, "Reintento OK: %c %c\r\n", i2c_data[0], i2c_data[1]);
	             } else {
	                 sprintf(tx_msg, "Reintento Fallido: %d\r\n", res);
	             }
	             HAL_UART_Transmit(&huart2, (uint8_t*)tx_msg, strlen(tx_msg), HAL_MAX_DELAY);
	         }

	         i2c_tx_in_progress = false; // Fin de la operación
	     }

	  // ========================================================================
	  // PROCESAMIENTO DE DATOS DE SALIDA DEL PLC (OPCIONAL - PARA DEBUG)
	  // ========================================================================
	  // Los datos ya se procesan en simulate_process_variables()
	  // Aquí solo extraemos QB0 para visualización en LED
	  //uint8_t qb0 = sDpAppl.abDpOutputData[0];  // Setpoint (0-100)
	  // uint8_t qb1 = sDpAppl.abDpOutputData[1];  // Control flags (Enable/Reset)
	  // uint8_t qb2 = sDpAppl.abDpOutputData[2];  // Noise % (0-20)
	  // uint8_t qb3 = sDpAppl.abDpOutputData[3];  // Time constant (0-100)

	  // Visualizar setpoint en LED PB8 (encendido si setpoint > 0)
//	  HAL_GPIO_WritePin(TEST_PB8_GPIO_Port, TEST_PB8_Pin, (qb0 != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);


// HABILITAR DEBUGG POR UART DE RECEPCIÓN Y ENVIO DE PROFIBUS

	  // Log de todos los bytes de salida por UART (opcional)
	  static uint8_t prev_outputs[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
	  bool changed = false;
	  for(int i = 0; i < 8; i++) {
	      if(sDpAppl.abDpOutputData[i] != prev_outputs[i]) {
	          changed = true;
	          prev_outputs[i] = sDpAppl.abDpOutputData[i];
	      }
	  }
	  if (changed) {
	      char buf[256];
	      int n = snprintf(buf, sizeof(buf),
	          "PLC->STM: SP=%03d En=%d Rs=%d N=%02d T=%03d | STM->PLC: PV=%03d Err=%03d St=%02X Tmp=%02d Prs=%03d Flw=%03d HB=%03d CS=%02X\r\n",
	          sDpAppl.abDpOutputData[0], (sDpAppl.abDpOutputData[1] & 0x01), (sDpAppl.abDpOutputData[1] & 0x02) >> 1,
	          sDpAppl.abDpOutputData[2], sDpAppl.abDpOutputData[3],
	          sDpAppl.abDpInputData[0], sDpAppl.abDpInputData[1], sDpAppl.abDpInputData[2], sDpAppl.abDpInputData[3],
	          sDpAppl.abDpInputData[4], sDpAppl.abDpInputData[5], sDpAppl.abDpInputData[6], sDpAppl.abDpInputData[7]);
	      HAL_UART_Transmit(&huart2, (uint8_t*)buf, n, 100);
	  }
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
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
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
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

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
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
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
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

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
  HAL_GPIO_WritePin(GPIOA, VPC3_RESET_Pin|VPC3_CS_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : VPC3_RESET_Pin VPC3_CS_Pin */
  GPIO_InitStruct.Pin = VPC3_RESET_Pin|VPC3_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : VPC3_INT_Pin_Pin */
  GPIO_InitStruct.Pin = VPC3_INT_Pin_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(VPC3_INT_Pin_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : BTN1_Pin_Pin BTN2_Pin_Pin */
  GPIO_InitStruct.Pin = BTN1_Pin_Pin|BTN2_Pin_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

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
