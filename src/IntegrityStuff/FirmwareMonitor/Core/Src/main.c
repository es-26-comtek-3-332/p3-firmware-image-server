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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define REGION_A_ADDR 0x08020000UL // base-adresse for region A (Sektor 5)
#define REGION_B_ADDR 0x08040000UL // base-adresse for region B (Sektor 6)
#define REGION_C_ADDR 0x08060000UL // base-adresse for region C (Sektor 7)

#define SCRUB_INTERVAL_MS 10000u // scrub hver 10. sekund
#define STORE_INTERVAL_MS 2000u  // skriv til flash hver 2. sekund

#define VERBOSE 1     // 1 = print debug info, 0 = ikke
#define TEST_INJECT 1 // slå til for at indsætte fejl til test

#define DATA_WORDS 16u                // 16 ord = 64 bytes data i RAM
#define BLOCK_WORDS (DATA_WORDS + 1u) // 1 ord til CRC
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CRC_HandleTypeDef hcrc;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
static const uint32_t base_addr[3] = {REGION_A_ADDR, REGION_B_ADDR,
                                      REGION_C_ADDR};
static const uint32_t sector_id[3] = {FLASH_SECTOR_5, FLASH_SECTOR_6,
                                      FLASH_SECTOR_7};

static uint32_t ram_data[DATA_WORDS]; // det "rigtige" array i RAM
static uint32_t blk[BLOCK_WORDS];     // arbejdsbuffer: data + CRC
static uint32_t voted[BLOCK_WORDS];   // resultat af TMR-afstemning

static uint32_t last_scrub_ms;
static uint32_t last_store_ms;
static uint32_t counter = 0;

typedef enum {
  SCRUB_OK = 0,    // ingen fejl fundet
  SCRUB_FIXED = 1, // fejl fundet og rettet (valideret med CRC bagefter)
  SCRUB_FAIL = -1  // kunne ikke rettes
} scrub_result_t;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_CRC_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static inline const uint32_t *copy_ptr(int c) {
  return (const uint32_t *)base_addr[c];
}

static void dcache_flush(void) {
  __HAL_FLASH_DATA_CACHE_DISABLE();
  __HAL_FLASH_DATA_CACHE_RESET();
  __HAL_FLASH_DATA_CACHE_ENABLE();
}

static int erase_sector(uint32_t sector) {
  FLASH_EraseInitTypeDef er = {0};
  uint32_t err = 0;
  er.TypeErase = FLASH_TYPEERASE_SECTORS;
  er.VoltageRange = FLASH_VOLTAGE_RANGE_3;
  er.Sector = sector;
  er.NbSectors = 1;
  HAL_FLASH_Unlock();
  int st = (HAL_FLASHEx_Erase(&er, &err) == HAL_OK) ? 0 : -1;
  HAL_FLASH_Lock();
  dcache_flush();
  return st;
}

// CRC over DATA_WORDS ord (hardware-CRC nulstilles af HAL_CRC_Calculate)
static uint32_t crc_data(const uint32_t *p) {
  return HAL_CRC_Calculate(&hcrc, (uint32_t *)p, DATA_WORDS);
}

// Er kopi c intern konsistent? (CRC over data == gemt CRC)
static int copy_ok(int c) {
  const uint32_t *p = copy_ptr(c);
  return crc_data(p) == p[DATA_WORDS];
}

static uint32_t vote3(uint32_t a, uint32_t b, uint32_t c) {
  return (a & b) | (a & c) | (b & c);
}

// Sletter sektor c og skriver BLOCK_WORDS ord fra src
static int write_copy(int c, const uint32_t *src) {
  if (erase_sector(sector_id[c]))
    return -1;
  int st = 0;
  HAL_FLASH_Unlock();
  for (uint32_t i = 0; i < BLOCK_WORDS && !st; i++)
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, base_addr[c] + 4 * i,
                          src[i]) != HAL_OK)
      st = -1;
  HAL_FLASH_Lock();
  dcache_flush();
  return st;
}

// Gem ram_data (+ CRC) i alle tre regioner. 0 = ok
static int array_store(void) {
  memcpy(blk, ram_data, sizeof ram_data);
  blk[DATA_WORDS] = crc_data(blk);
  for (int c = 0; c < 3; c++)
    if (write_copy(c, blk))
      return -1;
  return 0;
}

// Bit-for-bit TMR af alle tre kopier (data + CRC-ord) ind i voted[]
static void tmr_vote(void) {
  for (uint32_t i = 0; i < BLOCK_WORDS; i++)
    voted[i] = vote3(copy_ptr(0)[i], copy_ptr(1)[i], copy_ptr(2)[i]);
}

// Er kopi c bit-identisk med voted[]?
static int copy_equals_voted(int c) {
  return memcmp(copy_ptr(c), voted, sizeof voted) == 0;
}

// 1) tjek CRC på alle tre kopier
// 2) ved fejl: TMR -> tjek CRC på resultatet -> skriv afvigende kopier
// 3) valider alle tre kopier med CRC igen
static scrub_result_t array_scrub(uint32_t *bad_mask_out) {
  uint32_t bad = 0;

  // --- trin 1: CRC-tjek (og sammenligning, så "stille" uoverensstemmelse
  //             mellem to gyldige kopier også opdages) ---
  for (int c = 0; c < 3; c++)
    if (!copy_ok(c))
      bad |= 1u << c;
  if (!bad) {
    if (memcmp(copy_ptr(0), copy_ptr(1), BLOCK_WORDS * 4) != 0 ||
        memcmp(copy_ptr(0), copy_ptr(2), BLOCK_WORDS * 4) != 0)
      bad = 0x8; // markér "uoverensstemmelse" (ingen enkelt kopi udpeget)
  }
  if (bad_mask_out)
    *bad_mask_out = bad;
  if (!bad)
    return SCRUB_OK;

  // --- trin 2: TMR ---
  tmr_vote();
  if (crc_data(voted) != voted[DATA_WORDS])
    return SCRUB_FAIL; // afstemningen gav ikke gyldig CRC -> kan ikke stole på
                       // den

  for (int c = 0; c < 3; c++)
    if (!copy_equals_voted(c))
      if (write_copy(c, voted))
        return SCRUB_FAIL;

  // --- trin 3: endelig validering ---
  for (int c = 0; c < 3; c++)
    if (!copy_ok(c) || !copy_equals_voted(c))
      return SCRUB_FAIL;

  memcpy(ram_data, voted,
         sizeof ram_data); // RAM-kopien opdateres med det rettede
  return SCRUB_FIXED;
}

// Ved opstart: gendan ram_data fra flash hvis muligt
static int array_load(void) {
  uint32_t bad;
  scrub_result_t r = array_scrub(&bad);
  if (r == SCRUB_FAIL)
    return -1;
  memcpy(ram_data, copy_ptr(0), sizeof ram_data); // alle tre er nu ens
  return 0;
}

#if VERBOSE
static void vprintf_uart(const char *fmt, ...) {
  char buf[96];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  HAL_UART_Transmit(&huart2, (uint8_t *)buf, strlen(buf), HAL_MAX_DELAY);
}
#define LOG(...) vprintf_uart(__VA_ARGS__)
#else
#define LOG(...) ((void)0)
#endif

#ifdef TEST_INJECT
// Tester: skriv 0x00000000 ind i ét dataord i kopi c (flash kan kun 1->0 uden
// sletning). Hvis din chip afviser det, så ændr flash via debugger i stedet.
static void inject_fault(int c, uint32_t word_idx) {
  HAL_FLASH_Unlock();
  HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, base_addr[c] + 4 * word_idx, 0);
  HAL_FLASH_Lock();
  dcache_flush();
}
#endif
/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void) {

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick.
   */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART2_UART_Init();
  MX_CRC_Init();
  const char *hello = "hej\r\n";
  HAL_UART_Transmit(&huart2, (uint8_t *)hello, 5, 100);
  /* USER CODE BEGIN 2 */
  {
    // Første opstart: flash er tom (0xFF..) -> CRC fejler -> TMR fejler -> gem
    // startværdier. Ellers gendannes data fra flash.
    if (array_load() != 0) {
      for (uint32_t i = 0; i < DATA_WORDS; i++)
        ram_data[i] = i;
      int s = array_store();
      LOG("flash tom/ødelagt: initialiseret, status=%d\r\n", s);
    } else {
      LOG("data gendannet fra flash, ram_data[0]=%lu\r\n",
          (unsigned long)ram_data[0]);
    }
    last_scrub_ms = last_store_ms = HAL_GetTick();
  }
  /* USER CODE END 2 */

  while (1) {
    /* USER CODE BEGIN 3 */
    {
      uint32_t now = HAL_GetTick();

      // Gem kun hvis data faktisk er ændret (sparer flash-sletninger)
      if (now - last_store_ms >= STORE_INTERVAL_MS) {
        ram_data[0] = ++counter; // eksempel: ændr data
        int s = array_store();
        LOG("gemt, counter=%lu, status=%d\r\n", (unsigned long)counter, s);
        last_store_ms = HAL_GetTick();
#ifdef TEST_INJECT
        inject_fault(1, 3); // ødelæg ord 3 i kopi B
#endif
      }

      if (now - last_scrub_ms >= SCRUB_INTERVAL_MS) {
        uint32_t bad;
        scrub_result_t r = array_scrub(&bad);
        switch (r) {
        case SCRUB_OK:
          LOG("scrub: OK\r\n");
          break;
        case SCRUB_FIXED:
          LOG("scrub: fejl i maske 0x%lX rettet, CRC valideret\r\n",
              (unsigned long)bad);
          break;
        default:
          LOG("scrub: FEJL, kunne ikke rettes (maske 0x%lX)\r\n",
              (unsigned long)bad);
          break;
        }
        last_scrub_ms = HAL_GetTick();
      }
    }
    /* USER CODE END 3 */
  }
}
/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void) {
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
   */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
   * in the RCC_OscInitTypeDef structure.
   */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
   */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) {
    Error_Handler();
  }
}

/**
 * @brief CRC Initialization Function
 * @param None
 * @retval None
 */
static void MX_CRC_Init(void) {

  /* USER CODE BEGIN CRC_Init 0 */

  /* USER CODE END CRC_Init 0 */

  /* USER CODE BEGIN CRC_Init 1 */

  /* USER CODE END CRC_Init 1 */
  hcrc.Instance = CRC;
  if (HAL_CRC_Init(&hcrc) != HAL_OK) {
    Error_Handler();
  }
  /* USER CODE BEGIN CRC_Init 2 */

  /* USER CODE END CRC_Init 2 */
}

/**
 * @brief USART2 Initialization Function
 * @param None
 * @retval None
 */
static void MX_USART2_UART_Init(void) {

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
  if (HAL_UART_Init(&huart2) != HAL_OK) {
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
static void MX_GPIO_Init(void) {
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void) {
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state
   */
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
void assert_failed(uint8_t *file, uint32_t line) {
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line
    number, ex: printf("Wrong parameters value: file %s on line %d\r\n", file,
    line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
