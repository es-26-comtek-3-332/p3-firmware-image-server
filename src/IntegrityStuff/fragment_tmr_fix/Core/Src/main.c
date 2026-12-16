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
#define SECTOR_SIZE                                                            \
  (128u * 1024u) // STM32F411 har 128 kB flash-sektorer men med overhead til CRC
                 // og metadata bliver det fyldt op før 128 kB reel data
#define MAX_FRAG_BYTES 1024u     // max antal fragmenter i en region
#define HDR_EMPTY 0xFFFFFFFFu    // markerer et tomt fragment
#define SCRUB_INTERVAL_MS 10000u // scrub hver 10. sekund
#define STORE_INTERVAL_MS 2000u  // skriv til flash hver 2. sekund
#define VERBOSE 1                // 1 = print debug info, 0 = ikke

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CRC_HandleTypeDef hcrc;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
static const uint32_t base_addr[3] = {
    REGION_A_ADDR, REGION_B_ADDR,
    REGION_C_ADDR}; // base-adresser for de tre regioner, så vi kan beregne
                    // offset
static const uint32_t sector_id[3] = {
    FLASH_SECTOR_5, FLASH_SECTOR_6,
    FLASH_SECTOR_7};    // sektornumre for de tre regioner
static uint32_t offset; // offset i loggen (i bytes) for næste append
static uint32_t
    rec[MAX_FRAG_BYTES / 4 +
        2]; // RAM buffer til fragmenter
            // MAX_FRAG_BYTES/4 er fordi MAX_FRAG_BYTES er i bytes men uint32_t
            // er et 4 byte ord, så /4 er for at oversætte til uint32_t ord.
// +2 er et ord til CRC (4 bytes), og header som består af index og length (2
// bytes hver, samlet 4 bytes = 1 ord)

static uint32_t last_scrub_ms; // sidste scrub-tidspunkt (ms)
static uint32_t last_store_ms; // sidste skrivning til flash (ms)
static uint8_t ram_data[64];   // dine data i wRAM
static uint16_t seq = 0;       // løbenummer, gemmes i header ("idx")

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
static inline uint32_t words_of(uint32_t len) {
  return (len + 3) / 4;
} // afrunder op til nærmeste ord
static inline uint32_t rd(int c, uint32_t off) { //
  return *(volatile uint32_t *)(base_addr[c] + off);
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

// Skriver rec[0..w+1] til kopi c på offset off
static int prog_rec(int c, uint32_t off, uint32_t w) {
  int st = 0;
  HAL_FLASH_Unlock();
  for (uint32_t i = 0; i < w + 2 && !st; i++)
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, base_addr[c] + off + 4 * i,
                          rec[i]) != HAL_OK)
      st = -1;
  HAL_FLASH_Lock();
  dcache_flush();
  return st;
}

// Antal databord (w) hvis posten i kopi c er gyldig, ellers 0
static uint32_t copy_words(int c, uint32_t off) {
  if (off + 8 > SECTOR_SIZE)
    return 0;
  uint32_t hdr = rd(c, off), len = hdr & 0xFFFF;
  if (hdr == HDR_EMPTY || len == 0 || len > MAX_FRAG_BYTES)
    return 0;
  uint32_t w = words_of(len);
  if (off + (w + 2) * 4 > SECTOR_SIZE)
    return 0;
  uint32_t crc =
      HAL_CRC_Calculate(&hcrc, (uint32_t *)(base_addr[c] + off), w + 1);
  return (crc == rd(c, off + 4 * (w + 1))) ? w : 0;
}

// Antal poster, der kan holdes i RAM, mens en kopi genopbygges (se
// rebuild_copy). Koster STAGE_SLOTS * 1032 bytes RAM.
#define STAGE_SLOTS 2u

static uint32_t stage_buf[STAGE_SLOTS][MAX_FRAG_BYTES / 4 + 2];
static uint32_t stage_off[STAGE_SLOTS];

static uint32_t vote3(uint32_t a, uint32_t b, uint32_t c) {
  return (a & b) | (a & c) | (b & c);
}

// Bit-for-bit afstemning af posten på off over de tre kopier, ind i rec[].
// Header-ordet stemmes først (giver længden), derefter alle ord i posten.
// Resultatet accepteres kun, hvis CRC'en over det er gyldig.
// Returnerer 0 = gyldig (*w_out = antal dataord), -1 = kan ikke gendannes
static int vote_record(uint32_t off, uint32_t *w_out) {
  if (off + 8 > SECTOR_SIZE)
    return -1;
  uint32_t hdr = vote3(rd(0, off), rd(1, off), rd(2, off));
  uint32_t len = hdr & 0xFFFF;
  if (len == 0 || len > MAX_FRAG_BYTES) // tomt eller ugyldigt header-ord
    return -1;
  uint32_t w = words_of(len);
  if (off + (w + 2) * 4 > SECTOR_SIZE)
    return -1;
  for (uint32_t i = 0; i < w + 2; i++)
    rec[i] = vote3(rd(0, off + 4 * i), rd(1, off + 4 * i), rd(2, off + 4 * i));
  if (HAL_CRC_Calculate(&hcrc, rec, w + 1) != rec[w + 1])
    return -1;
  *w_out = w;
  return 0;
}

// Er posten i kopi c bit-identisk med rec[] (w dataord)?
static int copy_equals_rec(int c, uint32_t off, uint32_t w) {
  for (uint32_t i = 0; i < w + 2; i++)
    if (rd(c, off + 4 * i) != rec[i])
      return 0;
  return 1;
}

// Ved opstart: find loggens slutning (offset) og næste index (seq)
static int log_recover(void) {
  offset = 0;
  seq = 0;
  while (offset + 8 <= SECTOR_SIZE) {
    if (rd(0, offset) == HDR_EMPTY && rd(1, offset) == HDR_EMPTY &&
        rd(2, offset) == HDR_EMPTY)
      return 0;
    uint32_t w;
    if (vote_record(offset, &w) < 0)
      return -1;
    seq = (uint16_t)(rec[0] >> 16) + 1;
    offset += (w + 2) * 4;
  }
  return 0;
}

// Append ét fragment til alle tre logs. 0 = ok
static int log_append(uint16_t idx, const uint8_t *data, uint16_t len) {
  if (len == 0 || len > MAX_FRAG_BYTES)
    return -2;
  uint32_t w = words_of(len), need = (w + 2) * 4;
  if (offset + need > SECTOR_SIZE)
    return -3; // fuld

  rec[0] = (uint32_t)len | ((uint32_t)idx << 16);
  rec[w] = 0; // nul-udfyldning af sidste dataord
  memcpy(&rec[1], data, len);
  rec[w + 1] = HAL_CRC_Calculate(&hcrc, rec, w + 1);

  for (int c = 0; c < 3; c++)
    if (prog_rec(c, offset, w))
      return -1;
  offset += need;
  return 0;
}

// Henter posten på off fra den første af kopierne c1, c2, hvis CRC er gyldig,
// ind i rec[]. Bruges kun mens kopi c er slettet og genopbygges.
static int fetch_valid(int c1, int c2, uint32_t off, uint32_t *w_out) {
  int src[2] = {c1, c2};
  for (int k = 0; k < 2; k++) {
    uint32_t w = copy_words(src[k], off);
    if (w) {
      for (uint32_t i = 0; i < w + 2; i++)
        rec[i] = rd(src[k], off + 4 * i);
      *w_out = w;
      return 0;
    }
  }
  return -1;
}

// Genopbygger kopi c: sletter sektoren og skriver alle poster tilbage.
// Posterne skal være rettet FØR sletningen, fordi afstemningen bruger alle tre
// kopier. Er en post allerede identisk med den stemte post i en af de to andre
// kopier, kan den hentes derfra bagefter. Ellers (den er beskadiget i begge de
// andre kopier) findes den kun som afstemning og gemmes i RAM under sletningen
// (max STAGE_SLOTS poster). Er der flere, slettes intet.
// Returnerer 0 = ok, -1 = ikke genopbygget
static int rebuild_copy(int c) {
  int a = (c + 1) % 3, b = (c + 2) % 3; // de to andre kopier
  uint32_t n = 0, w = 0, off;

  // 1) før sletning: find poster, der skal gemmes i RAM
  for (off = 0; off < offset; off += (w + 2) * 4) {
    if (vote_record(off, &w) < 0)
      return -1;
    if (!copy_equals_rec(a, off, w) && !copy_equals_rec(b, off, w)) {
      if (n >= STAGE_SLOTS)
        return -1; // for mange, og intet er slettet endnu
      memcpy(stage_buf[n], rec, (w + 2) * 4);
      stage_off[n++] = off;
    }
  }

  // 2) slet sektoren
  if (erase_sector(sector_id[c]))
    return -1;

  // 3) skriv alle poster tilbage
  for (off = 0; off < offset; off += (w + 2) * 4) {
    uint32_t k = 0;
    while (k < n && stage_off[k] != off)
      k++;
    if (k < n) { // posten er gemt i RAM
      w = words_of(stage_buf[k][0] & 0xFFFF);
      memcpy(rec, stage_buf[k], (w + 2) * 4);
    } else if (fetch_valid(a, b, off, &w) < 0) {
      return -1; // kan ikke ske: a eller b er identisk med den gyldige post
    }
    if (prog_rec(c, off, w))
      return -1;
  }
  return 0;
}

// Gennemgår hele loggen: stem hver post, tjek CRC'en på resultatet, og marker
// de kopier, der afviger (dirty). *unrec = 1, hvis en post ikke kan gendannes
// (så kendes de efterfølgende posters placering ikke).
// Det, der står efter loggens slutning, skal være slettet i alle kopier;
// ellers (fx afbrudt skrivning) er kopien også dirty.
static void scan_log(int dirty[3], int *unrec) {
  uint32_t off = 0, w;
  dirty[0] = dirty[1] = dirty[2] = 0;
  *unrec = 0;

  while (off < offset) {
    if (vote_record(off, &w) < 0) {
      *unrec = 1;
      return;
    }
    for (int c = 0; c < 3; c++)
      if (!copy_equals_rec(c, off, w))
        dirty[c] = 1;
    off += (w + 2) * 4;
  }
  if (offset + 4 <= SECTOR_SIZE)
    for (int c = 0; c < 3; c++)
      if (rd(c, offset) != HDR_EMPTY)
        dirty[c] = 1;
}

// Scrub: 1) stem og sammenlign, 2) genopbyg afvigende kopier, 3) valider.
// Returnerer antal genopbyggede kopier.
// *unrec = antal fejl, der stadig er tilbage: poster, der ikke kan gendannes,
// plus kopier, der ikke kunne genopbygges. Kan en post ikke gendannes, skrives
// intet (som ved hele billedet, hvor en ugyldig afstemning giver SCRUB_FAIL).
static int log_scrub(int *unrec) {
  int dirty[3], left[3], unrec_after;

  scan_log(dirty, unrec);
  if (*unrec)
    return 0;
  int todo = dirty[0] + dirty[1] + dirty[2];
  if (!todo)
    return 0;

  // En genopbygget kopi er rigtig bagefter, så den kan bruges til at genopbygge
  // de næste uden RAM. Derfor prøves igen, indtil intet mere lykkes.
  for (int pass = 0; pass < 3; pass++) {
    int progress = 0;
    for (int c = 0; c < 3; c++)
      if (dirty[c] && rebuild_copy(c) == 0) {
        dirty[c] = 0;
        progress = 1;
      }
    if (!progress)
      break;
  }

  // validering
  scan_log(left, &unrec_after);
  int bad = left[0] + left[1] + left[2];
  *unrec = unrec_after + bad;
  return (bad < todo) ? todo - bad : 0;
}

// Start forfra: slet alle tre logs
static int log_clear(void) {
  for (int c = 0; c < 3; c++)
    if (erase_sector(sector_id[c]))
      return -1;
  offset = 0;
  return 0;
}
#if VERBOSE
static void uart_print(const char *s) {
  HAL_UART_Transmit(&huart2, (uint8_t *)s, strlen(s), HAL_MAX_DELAY);
}

static void vprintf_uart(const char *fmt, ...) {
  char buf[96];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  uart_print(buf);
}

static void dump_last_record(void) {
  uint32_t off = offset - ((words_of(sizeof ram_data) + 2) * 4);
  for (int c = 0; c < 3; c++)
    vprintf_uart("kopi %c: %08lX %08lX %08lX %08lX crc=%s\r\n", 'A' + c,
                 (unsigned long)rd(c, off), (unsigned long)rd(c, off + 4),
                 (unsigned long)rd(c, off + 8), (unsigned long)rd(c, off + 12),
                 copy_words(c, off) ? "OK" : "FEJL");
}
#define LOG(...) vprintf_uart(__VA_ARGS__)
#else
#define LOG(...) ((void)0)
#define dump_last_record() ((void)0)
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
  int unrec;
  log_recover();
  LOG("start: offset=%lu, seq=%u\r\n", (unsigned long)offset, seq);
  int fixed = log_scrub(&unrec);
  LOG("scrub: fixed=%d, unfixable=%d\r\n", fixed, unrec);
  last_scrub_ms = last_store_ms = HAL_GetTick();
  /* USER CODE END 2 */

  while (1) {
    /* USER CODE BEGIN 3 */
    uint32_t now = HAL_GetTick();

    if (now - last_store_ms >= STORE_INTERVAL_MS) {
      // testdata: løbenummer + tæller + mønster
      uint32_t t = HAL_GetTick();
      memcpy(&ram_data[0], &seq, sizeof seq);
      memcpy(&ram_data[4], &t, sizeof t);
      for (size_t i = 8; i < sizeof ram_data; i++)
        ram_data[i] = (uint8_t)(i + seq);

      int a = log_append(seq, ram_data, sizeof ram_data);
      if (a == 0) {
        LOG("gemt #%u, offset=%lu\r\n", seq, (unsigned long)offset);
        dump_last_record();
        seq++;
      } else if (a == -3) {
        log_clear(); // loggen er fuld: start forfra
        seq = 0;
      }
      last_store_ms = HAL_GetTick();
    }

    if (HAL_GetTick() - last_scrub_ms >= SCRUB_INTERVAL_MS) {
      int f = log_scrub(&unrec);
      LOG("scrub: fixed=%d, unfixable=%d\r\n", f, unrec);
      last_scrub_ms = HAL_GetTick();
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
