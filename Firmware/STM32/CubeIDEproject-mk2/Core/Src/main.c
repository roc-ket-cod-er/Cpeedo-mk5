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
#include "app_usbx_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdbool.h"
#include "string.h"
#include "INA226.h"
#include "CSE_CST328.h"
#include "stdarg.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
} io;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

// IO States
#define OFF 0
#define ON  1

// Pins
#define TX 			(io){GPIOA, TX_Pin}
#define RX 			(io){GPIOA, RX_Pin}
#define LED 		(io){GPIOE, GPIO_PIN_2}
#define ESP_PWR 	(io){GPIOC, GPIO_PIN_5}
#define INA_PWR		(io){GPIOE, GPIO_PIN_3}
#define ON_OFF		(io){GPIOB, IN2_Pin}
#define TP1_RST		(io){GPIOE, GPIO_PIN_15}

// Clock States
#define MHz48 1
#define lwPWR 2

// Others
#define wake_pause  1000

// Power
#define DEBUG_USB        0        // 1 = USB serial prints, and no sleeping
#define REPORT_PERIOD_S  300      // seconds between reports
#define UPDATE_TIMEOUT   150000    // ms before giving up on a report
#define LOW_BATT_MV      3200
#define INA_RUN_CFG      (INA226_MODE_CONT_SHUNT_AND_BUS | INA226_VBUS_140uS | INA226_VSH_140uS | INA226_AVG_16)

#define MAX(a, b) (((a) > (b)) ? (a) : (b))

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c2;

SPI_HandleTypeDef hspi1;

PCD_HandleTypeDef hpcd_USB_OTG_FS;

/* USER CODE BEGIN PV */
bool esp_on = false;
uint32_t esp_on_ticks = 0;
uint8_t update = 0;
uint32_t last_printed_tick = 0;
uint8_t clock_state;
uint32_t last_update_tick;

// USB
#define BUFFER_SIZE 512
char buffer[BUFFER_SIZE];
uint32_t received = 0;
uint32_t sent = 0;

// Touch
CST328_HandleTypeDef touch;

// SPI
uint8_t tx_buf[5] = "HELLO";
uint8_t rx_buf[5];

volatile uint8_t report_due = 1;	// report once at boot
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ICACHE_Init(void);
static void MX_I2C1_Init(void);
static void MX_USB_OTG_FS_PCD_Init(void);
static void MX_SPI1_Init(void);
static void MX_I2C2_Init(void);
/* USER CODE BEGIN PFP */
void SystemClock_ConfigUSB(void);

void write_io(io pin, int state) {
	HAL_GPIO_WritePin(pin.port, pin.pin, state);
}

int read_io(io pin) {
	return HAL_GPIO_ReadPin(pin.port, pin.pin);
}

void print(char* text, ...) {
	if (!DEBUG_USB) return;
	ux_device_stack_tasks_run();
	char buffer[1024];
	va_list args;
	va_start(args, text);
	vsnprintf(buffer, sizeof(buffer), text, args);
	va_end(args);
	if (clock_state == lwPWR) {
		SystemClock_ConfigUSB();
	}
	int len = strlen(buffer);
	int offset = 0;
	while (offset < len) {
		int chunk_size = (len - offset > 8) ? 8 : (len - offset);
		USBD_CDC_ACM_Transmit((uint8_t*)buffer + offset, chunk_size, &sent);
		offset += chunk_size;
		ux_device_stack_tasks_run();
	}
	if (clock_state == lwPWR) {
		SystemClock_Config();
	}
}

int current_ua() {
	return INA226_getShuntV(&hi2c1, INA226_ADDRESS) * 50;
}

int current_ma() {
	return (int)(current_ua() / 1000);
}

int voltage_mv() {
	return (int)(INA226_getBusV(&hi2c1, INA226_ADDRESS));
}

void esp_power_off(void) {
	write_io(ESP_PWR, OFF);
	write_io(TX, OFF);
	write_io(LED, OFF);
	write_io(TP1_RST, OFF);			// don't back-power the ESP rail
	HAL_SPI_DeInit(&hspi1);			// same for the SPI lines
	esp_on = false;
	update = 0;
}

void esp_power_on(uint8_t tracking) {
	MX_SPI1_Init();
	write_io(TP1_RST, ON);
	write_io(ESP_PWR, ON);
	write_io(TX, tracking);			// high = tracking boot
	HAL_Delay(wake_pause);
	esp_on = true;
	update = tracking;
	esp_on_ticks = HAL_GetTick();
}

// RTC wake-up timer from LSI, set up directly so the .ioc needs no changes
void rtc_wakeup_init(void) {
	RCC_OscInitTypeDef osc = {0};
	RCC_PeriphCLKInitTypeDef clk = {0};

	__HAL_RCC_PWR_CLK_ENABLE();
	HAL_PWR_EnableBkUpAccess();
	osc.OscillatorType = RCC_OSCILLATORTYPE_LSI;
	osc.LSIState = RCC_LSI_ON;
	osc.LSIDiv = RCC_LSI_DIV1;
	osc.PLL.PLLState = RCC_PLL_NONE;
	if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();
	clk.PeriphClockSelection = RCC_PERIPHCLK_RTC;
	clk.RTCClockSelection = RCC_RTCCLKSOURCE_LSI;
	if (HAL_RCCEx_PeriphCLKConfig(&clk) != HAL_OK) Error_Handler();
	__HAL_RCC_RTC_ENABLE();
	__HAL_RCC_RTCAPB_CLK_ENABLE();
	__HAL_RCC_RTCAPB_CLKAM_ENABLE();

	RTC->WPR = 0xCA;
	RTC->WPR = 0x53;
	RTC->ICSR |= RTC_ICSR_INIT;
	while (!(RTC->ICSR & RTC_ICSR_INITF)) {}
	RTC->PRER = (127UL << 16) | 249UL;		// 32 kHz -> 1 Hz
	RTC->ICSR &= ~RTC_ICSR_INIT;
	RTC->CR &= ~(RTC_CR_WUTE | RTC_CR_WUTIE);
	while (!(RTC->ICSR & RTC_ICSR_WUTWF)) {}
	RTC->WUTR = REPORT_PERIOD_S - 1;
	RTC->CR = (RTC->CR & ~RTC_CR_WUCKSEL) | RTC_CR_WUCKSEL_2;	// 1 Hz clock
	RTC->SCR = RTC_SCR_CWUTF;
	RTC->CR |= RTC_CR_WUTIE | RTC_CR_WUTE;
	RTC->WPR = 0xFF;

	HAL_NVIC_SetPriority(RTC_IRQn, 5, 0);
	HAL_NVIC_EnableIRQ(RTC_IRQn);
}

void wake_pins_init(void) {
	GPIO_InitTypeDef g = {0};

	g.Pin = IN2_Pin;				// button (PB12)
	g.Mode = GPIO_MODE_IT_FALLING;
	g.Pull = GPIO_PULLUP;
	HAL_GPIO_Init(GPIOB, &g);
	HAL_NVIC_SetPriority(EXTI12_IRQn, 5, 0);
	HAL_NVIC_EnableIRQ(EXTI12_IRQn);

	g.Pin = SPI1_CS_Pin;			// don't leave it floating
	g.Mode = GPIO_MODE_INPUT;
	g.Pull = GPIO_PULLDOWN;
	HAL_GPIO_Init(SPI1_CS_GPIO_Port, &g);

	// switched sensor supplies: hold them off
	g.Mode = GPIO_MODE_OUTPUT_PP;
	g.Pull = GPIO_NOPULL;
	g.Speed = GPIO_SPEED_FREQ_LOW;
	__HAL_RCC_GPIOA_CLK_ENABLE();
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4 | GPIO_PIN_5, GPIO_PIN_RESET);
	g.Pin = GPIO_PIN_4 | GPIO_PIN_5;	// compass, e-ink
	HAL_GPIO_Init(GPIOA, &g);
	HAL_GPIO_WritePin(GPIOD, GPIO_PIN_7, GPIO_PIN_RESET);
	g.Pin = GPIO_PIN_7;					// IMU
	HAL_GPIO_Init(GPIOD, &g);
}

// Stop 2 until the RTC or the button wakes us
void sleep_until_event(void) {
	INA226_setConfig(&hi2c1, INA226_ADDRESS, INA226_MODE_POWER_DOWN);
	HAL_SuspendTick();
	__disable_irq();				// a late event stays pending and ends WFI
	if (!report_due && read_io(ON_OFF)) {
		HAL_PWREx_EnterSTOP2Mode(PWR_STOPENTRY_WFI);
	}
	__enable_irq();
	SystemClock_Config();
	HAL_ResumeTick();
	INA226_setConfig(&hi2c1, INA226_ADDRESS, INA_RUN_CFG);
	HAL_Delay(10);					// wait for a fresh reading
}

// Battery voltage for the ESP32: header, value, inverted value
void send_battery(void) {
	uint16_t mv = voltage_mv();
	uint8_t out[5] = {0xB5, mv >> 8, mv & 0xFF, ~(mv >> 8), ~(mv & 0xFF)};
	uint8_t in[5];
	HAL_SPI_TransmitReceive(&hspi1, out, in, 5, 20);
}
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
  clock_state = lwPWR;
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ICACHE_Init();
  MX_I2C1_Init();
  MX_USBX_Device_Init();
  MX_SPI1_Init();
  MX_I2C2_Init();
  /* USER CODE BEGIN 2 */
  INA226_setConfig(&hi2c1, INA226_ADDRESS, INA_RUN_CFG);
  clock_state = MHz48;

  if (DEBUG_USB) {
	  MX_USB_OTG_FS_PCD_Init();
  }

  write_io(INA_PWR, ON);
  CST328_InitHandle(&touch, &hi2c2, 240, 320);
  touch.rst_port = GPIOE;
  touch.rst_pin = GPIO_PIN_15;

  wake_pins_init();
  esp_power_off();
  rtc_wakeup_init();
  HAL_Delay(10);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1) {
	  if (DEBUG_USB) ux_device_stack_tasks_run();

	  if (esp_on && update) {
		  send_battery();
	  } else if (esp_on) {
		  HAL_SPI_TransmitReceive(&hspi1, tx_buf, rx_buf, 5, 3);
		  CST328_ReadData(&touch);
		  if (touch.touchPoints[0].state) {
			  tx_buf[0] = 255;
			  tx_buf[1] = touch.touchPoints[0].x % 256;
			  tx_buf[2] = touch.touchPoints[0].x-256 > 255;
			  tx_buf[3] = touch.touchPoints[0].y % 256;
			  tx_buf[4] = touch.touchPoints[0].y > 255;
		  } else {
			  tx_buf[0] = 0;
		  }
	  }

	  if (DEBUG_USB && HAL_GetTick() >= last_printed_tick + 500) {
		  print("Current: %d uA\nVoltage: %d mV\n\n", current_ua(), voltage_mv());
		  last_printed_tick = HAL_GetTick();
	  }

	  // ESP32 asks to be turned off
	  if (esp_on && read_io(RX)) {
		  HAL_Delay(10);
		  if (read_io(RX)) {
			  if (HAL_GetTick() < esp_on_ticks + 100) {
				  uint8_t mode = update;
				  write_io(ESP_PWR, OFF);
				  HAL_Delay(10);
				  esp_power_on(mode);
			  } else {
				  esp_power_off();
				  HAL_Delay(10);
			  }
		  }
	  }

	  // Button
	  if (!read_io(ON_OFF)) {
		  if (esp_on && update) {
			  esp_power_off();
			  HAL_Delay(50);
		  }
		  if (!esp_on) {
			  esp_power_on(0);
		  } else {
			  write_io(TX, ON);		// ask ESP32 to shut down
			  write_io(LED, ON);
		  }
	  }

	  // Scheduled report
	  if (report_due) {
		  report_due = 0;
		  if (!esp_on) esp_power_on(1);
	  }

	  // Report hung: give up until the next slot
	  if (esp_on && update && HAL_GetTick() - esp_on_ticks > UPDATE_TIMEOUT) {
		  esp_power_off();
	  }

	  // Low battery
	  if (voltage_mv() < LOW_BATT_MV) {
		  if (esp_on) {
			  if (update) {				// reboot normally so it can shut down cleanly
				  esp_power_off();
				  HAL_Delay(100);
				  esp_power_on(0);
				  HAL_Delay(5000);
			  }
			  write_io(TX, ON);
			  write_io(LED, ON);
			  HAL_Delay(15000);
		  }
		  esp_power_off();
		  write_io(INA_PWR, OFF);
		  HAL_NVIC_DisableIRQ(RTC_IRQn);
		  RTC->WPR = 0xCA;
		  RTC->WPR = 0x53;
		  RTC->CR &= ~(RTC_CR_WUTE | RTC_CR_WUTIE);
		  RTC->WPR = 0xFF;
		  // keep the ESP32 regulator disabled in Standby
		  HAL_PWREx_EnableGPIOPullDown(PWR_GPIO_C, PWR_GPIO_BIT_5);
		  HAL_PWREx_EnablePullUpPullDownConfig();
		  HAL_PWR_EnterSTANDBYMode();
	  }

	  if (!esp_on && !DEBUG_USB && read_io(ON_OFF)) {
		  sleep_until_event();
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
  RCC_CRSInitTypeDef RCC_CRSInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE3) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48|RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = RCC_MSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_0;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_PCLK3;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_MSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Enable the SYSCFG APB clock
  */
  __HAL_RCC_CRS_CLK_ENABLE();

  /** Configures CRS
  */
  RCC_CRSInitStruct.Prescaler = RCC_CRS_SYNC_DIV1;
  RCC_CRSInitStruct.Source = RCC_CRS_SYNC_SOURCE_USB;
  RCC_CRSInitStruct.Polarity = RCC_CRS_SYNC_POLARITY_RISING;
  RCC_CRSInitStruct.ReloadValue = __HAL_RCC_CRS_RELOADVALUE_CALCULATE(48000000,1000);
  RCC_CRSInitStruct.ErrorLimitValue = 34;
  RCC_CRSInitStruct.HSI48CalibrationValue = 32;

  HAL_RCCEx_CRSConfig(&RCC_CRSInitStruct);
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
  hi2c1.Init.Timing = 0x20303E5D;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.Timing = 0x20303E5D;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c2, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c2, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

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

  /** Enable instruction cache in 1-way (direct mapped cache)
  */
  if (HAL_ICACHE_ConfigAssociativityMode(ICACHE_1WAY) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_ICACHE_Enable() != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ICACHE_Init 2 */

  /* USER CODE END ICACHE_Init 2 */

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

  SPI_AutonomousModeConfTypeDef HAL_SPI_AutonomousMode_Cfg_Struct = {0};

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_SLAVE;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 0x7;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  hspi1.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
  hspi1.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
  hspi1.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
  hspi1.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
  hspi1.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
  hspi1.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_DISABLE;
  hspi1.Init.IOSwap = SPI_IO_SWAP_DISABLE;
  hspi1.Init.ReadyMasterManagement = SPI_RDY_MASTER_MANAGEMENT_INTERNALLY;
  hspi1.Init.ReadyPolarity = SPI_RDY_POLARITY_HIGH;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  HAL_SPI_AutonomousMode_Cfg_Struct.TriggerState = SPI_AUTO_MODE_DISABLE;
  HAL_SPI_AutonomousMode_Cfg_Struct.TriggerSelection = SPI_GRP1_GPDMA_CH0_TCF_TRG;
  HAL_SPI_AutonomousMode_Cfg_Struct.TriggerPolarity = SPI_TRIG_POLARITY_RISING;
  if (HAL_SPIEx_SetConfigAutonomousMode(&hspi1, &HAL_SPI_AutonomousMode_Cfg_Struct) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief USB_OTG_FS Initialization Function
  * @param None
  * @retval None
  */
static void MX_USB_OTG_FS_PCD_Init(void)
{

  /* USER CODE BEGIN USB_OTG_FS_Init 0 */

  /* USER CODE END USB_OTG_FS_Init 0 */

  /* USER CODE BEGIN USB_OTG_FS_Init 1 */

  /* USER CODE END USB_OTG_FS_Init 1 */
  hpcd_USB_OTG_FS.Instance = USB_OTG_FS;
  hpcd_USB_OTG_FS.Init.dev_endpoints = 6;
  hpcd_USB_OTG_FS.Init.speed = PCD_SPEED_FULL;
  hpcd_USB_OTG_FS.Init.phy_itface = PCD_PHY_EMBEDDED;
  hpcd_USB_OTG_FS.Init.Sof_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.low_power_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.lpm_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.battery_charging_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.use_dedicated_ep1 = DISABLE;
  hpcd_USB_OTG_FS.Init.vbus_sensing_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.dma_enable = DISABLE;
  if (HAL_PCD_Init(&hpcd_USB_OTG_FS) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USB_OTG_FS_Init 2 */
  HAL_PCDEx_SetRxFiFo(&hpcd_USB_OTG_FS, 0x80);
  HAL_PCDEx_SetTxFiFo(&hpcd_USB_OTG_FS, 0, USBD_MAX_EP0_SIZE / 4);
  HAL_PCDEx_SetTxFiFo(&hpcd_USB_OTG_FS, 1, USBD_CDCACM_EPIN_FS_MPS / 4);
  HAL_PCDEx_SetTxFiFo(&hpcd_USB_OTG_FS, 2, USBD_CDCACM_EPINCMD_FS_MPS / 4);

  _ux_dcd_stm32_initialize((ULONG)NULL, (ULONG)&hpcd_USB_OTG_FS);

  HAL_PCD_Start(&hpcd_USB_OTG_FS);
  /* USER CODE END USB_OTG_FS_Init 2 */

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
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, LED_Pin|TP1_RST_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(INA_PWR_GPIO_Port, INA_PWR_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(ESP_PWR_GPIO_Port, ESP_PWR_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(TX_GPIO_Port, TX_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : LED_Pin INA_PWR_Pin TP1_RST_Pin */
  GPIO_InitStruct.Pin = LED_Pin|INA_PWR_Pin|TP1_RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pin : SPI1_CS_Pin */
  GPIO_InitStruct.Pin = SPI1_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(SPI1_CS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : ESP_PWR_Pin */
  GPIO_InitStruct.Pin = ESP_PWR_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(ESP_PWR_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : IN1_Pin IN2_Pin */
  GPIO_InitStruct.Pin = IN1_Pin|IN2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : TP1_INT_Pin */
  GPIO_InitStruct.Pin = TP1_INT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(TP1_INT_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : TX_Pin */
  GPIO_InitStruct.Pin = TX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(TX_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : RX_Pin */
  GPIO_InitStruct.Pin = RX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(RX_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void RTC_IRQHandler(void)
{
  RTC->SCR = RTC_SCR_CWUTF;
  report_due = 1;
}

void EXTI12_IRQHandler(void)
{
  __HAL_GPIO_EXTI_CLEAR_IT(IN2_Pin);		// waking is all we need
}

void SystemClock_ConfigUSB(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_CRSInitTypeDef RCC_CRSInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE3) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48|RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = RCC_MSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_0;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_PCLK3;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_MSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Enable the SYSCFG APB clock
  */
  __HAL_RCC_CRS_CLK_ENABLE();

  /** Configures CRS
  */
  RCC_CRSInitStruct.Prescaler = RCC_CRS_SYNC_DIV1;
  RCC_CRSInitStruct.Source = RCC_CRS_SYNC_SOURCE_USB;
  RCC_CRSInitStruct.Polarity = RCC_CRS_SYNC_POLARITY_RISING;
  RCC_CRSInitStruct.ReloadValue = __HAL_RCC_CRS_RELOADVALUE_CALCULATE(48000000,1000);
  RCC_CRSInitStruct.ErrorLimitValue = 34;
  RCC_CRSInitStruct.HSI48CalibrationValue = 32;

  HAL_RCCEx_CRSConfig(&RCC_CRSInitStruct);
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
