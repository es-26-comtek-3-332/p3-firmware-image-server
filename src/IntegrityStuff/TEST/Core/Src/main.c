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
typedef enum {
  SCRUB_OK = 0,    // ingen fejl fundet
  SCRUB_FIXED = 1, // fejl fundet og rettet (valideret med CRC bagefter)
  SCRUB_FAIL = -1  // kunne ikke rettes
} scrub_result_t;

typedef enum { FAULT_SBU = 1, FAULT_MBU, FAULT_SEU } fault_mode_t;
typedef struct {
  uint8_t copies; // bitmaske: bit0=A, bit1=B, bit2=C
  uint32_t mask;  // bits der vendes i ordet
} fault_t;

typedef struct {
  const char *name;
  uint8_t word[3];  // ord der rammes i kopi A, B, C
  uint32_t mask[3]; // bits der vendes (0 = kopien rammes ikke)
} acc_case_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define REGION_A_ADDR 0x08020000UL // base-adresse for region A (Sektor 5)
#define REGION_B_ADDR 0x08040000UL // base-adresse for region B (Sektor 6)
#define REGION_C_ADDR 0x08060000UL // base-adresse for region C (Sektor 7)

#define SCRUB_INTERVAL_MS 10000u // scrub hver 10. sekund
#define STORE_INTERVAL_MS 2000u  // skriv til flash hver 2. sekund

#define VERBOSE 1 // 1 = print debug info, 0 = ikke

#define DATA_WORDS 16u                // 16 ord = 64 bytes data i RAM
#define BLOCK_WORDS (DATA_WORDS + 2u) // 2 ord til header + CRC

#define AUTO_STORE 0 // 0 = Ingen periodisk lagring under test
#define TEST_WORD 3u // dataord der rammes (0..15, 16 = CRC-ordet)
#define TEST_BIT 5u  // Laveste bit der kan vendes
#define TEST_MBU_BITS 4u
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

static fault_mode_t fault_mode = FAULT_SBU;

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

static fault_t fault_get(fault_mode_t m) {
  switch (m) {
  case FAULT_MBU:
    return (fault_t){0x2, ((1u << TEST_MBU_BITS) - 1u) << TEST_BIT};
  case FAULT_SEU:
    return (fault_t){0x7, 1u << TEST_BIT};
  default: // SBU
    return (fault_t){0x2, 1u << TEST_BIT};
  }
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

// Læs kopi -> flip bits -> skriv tilbage UDEN at opdatere CRC
static int inject_fault(int c, uint32_t word_idx, uint32_t flip_mask) {
  uint32_t tmp[BLOCK_WORDS];
  memcpy(tmp, copy_ptr(c), sizeof tmp);
  tmp[word_idx] ^= flip_mask;
  return write_copy(c, tmp);
}

static void inject(fault_mode_t m) {
  fault_t f = fault_get(m);
  for (int c = 0; c < 3; c++)
    if (f.copies & (1u << c))
      inject_fault(c, TEST_WORD, f.mask);
  LOG("injiceret mode=%d copies=0x%X mask=0x%08lX ord=%u\r\n", (int)m, f.copies,
      (unsigned long)f.mask, (unsigned)TEST_WORD);
}

static void run_scrub(void) {
  uint32_t bad;
  scrub_result_t r = array_scrub(&bad);
  switch (r) {
  case SCRUB_OK:
    LOG("scrub: OK\r\n");
    break;
  case SCRUB_FIXED:
    LOG("scrub: rettet, maske 0x%lX\r\n", (unsigned long)bad);
    break;
  default:
    LOG("scrub: FEJL, maske 0x%lX\r\n", (unsigned long)bad);
    break;
  }
  last_scrub_ms = HAL_GetTick();
}

#define ACC_BITSWEEP                                                           \
  0 // 1 = tilføj sweep over bitpositioner (tager længere tid)

static const acc_case_t acc_cases[] = {
    // ---- inden for grænsen: højst én kopi forkert pr. bitposition ----
    {"SBU A ord3 bit5", {3, 3, 3}, {0x20, 0, 0}}, // A=ord3, bit5 vendt
    {"SBU B ord3 bit5", {3, 3, 3}, {0, 0x20, 0}}, // B=ord3, bit5 vendt
    {"SBU C ord3 bit5", {3, 3, 3}, {0, 0, 0x20}}, // C=ord3, bit5 vendt
    {"SBU B ord0 bit0", {0, 0, 0}, {0, 0x1, 0}},  // B=ord0, bit0 vendt
    {"SBU B ord15 bit31",
     {15, 15, 15},
     {0, 0x80000000u, 0}},                             // B=ord15, bit31 vendt
    {"SBU A CRC-ord bit0", {16, 16, 16}, {0x1, 0, 0}}, // A=CRC-ord, bit0 vendt
    {"SBU B CRC-ord bit1", {16, 16, 16}, {0, 0x2, 0}}, // B=CRC-ord, bit1 vendt
    {"SBU C CRC-ord bit31",
     {16, 16, 16},
     {0, 0, 0x80000000u}},                     // C=CRC-ord, bit31 vendt
    {"MBU B 4 bit", {3, 3, 3}, {0, 0x1E0, 0}}, // B=ord3, bit5..bit8 vendt
    {"MBU A hele ord",
     {3, 3, 3},
     {0xFFFFFFFFu, 0, 0}}, // A=ord3, alle 32 bit vendt
    {"MBU C CRC-ord 8 bit",
     {16, 16, 16},
     {0, 0, 0xFF}}, // C=CRC-ord, bit0..bit7 vendt
    {"2 kopier, forsk. bit",
     {3, 3, 3},
     {0x20, 0x40, 0}}, // 2 kopier, forskellige bits, f.eks. A=bit5, B=bit6
    {"2 kopier, forsk. ord",
     {3, 7, 3},
     {0x20, 0x20, 0}}, // 2 kopier, forskellige ord, f.eks. A=ord3, B=ord7
    {"2 kopier, data+CRC-ord",
     {3, 16, 3},
     {0x20, 0x20, 0}}, // 2 kopier, forskellige ord, f.eks. A=ord3, B=CRC-ord
    {"3 kopier, forsk. bit",
     {3, 3, 3},
     {0x1, 0x2,
      0x4}}, // 3 kopier, forskellige bits, f.eks. A=bit0, B=bit1, C=bit2
    {"3 kopier, forsk. ord",
     {1, 2, 3},
     {0x20, 0x20,
      0x20}}, // 3 kopier, forskellige ord, f.eks. A=ord1, B=ord2, C=ord3
    {"3 kopier, data+CRC-ord",
     {3, 16, 7},
     {0x20, 0x20,
      0x20}}, // 3 kopier, forskellige ord, f.eks. A=ord3, B=CRC-ord, C=ord7
    // ---- uden for grænsen: forventet FAIL (detekteret) ----
    {"A+B samme bit", {3, 3, 3}, {0x20, 0x20, 0}}, // A+B=ord3, bit5 vendt
    {"A+C samme bit", {3, 3, 3}, {0x20, 0, 0x20}}, // A+C=ord3, bit5 vendt
    {"B+C samme bit", {3, 3, 3}, {0, 0x20, 0x20}}, // B+C=ord3, bit5 vendt
    {"SEU A+B+C samme bit",
     {3, 3, 3},
     {0x20, 0x20, 0x20}}, // A+B+C=ord3, bit5 vendt
    {"A+B MBU overlap",
     {3, 3, 3},
     {0x1E0, 0x0F0, 0}}, // A+B=ord3, bit5..bit8 vendt, B=ord3, bit4..bit7 vendt
    {"A+B CRC-ord samme bit", {16, 16, 16}, {0x1, 0x1, 0}},
    {"A+B+C hele ord", {3, 3, 3}, {0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu}},
};
#define ACC_N (sizeof acc_cases / sizeof acc_cases[0])

static uint32_t ref[BLOCK_WORDS]; // reference: data + CRC fra ren baseline

static const char *rname(scrub_result_t r) {
  return r == SCRUB_OK ? "OK" : (r == SCRUB_FIXED ? "FIXED" : "FAIL");
}

// 1 = mønsteret er inden for TMR's grænse (højst én kopi forkert pr. bit)
static int acc_within_bounds(const acc_case_t *t) {
  for (int a = 0; a < 3; a++)
    for (int b = a + 1; b < 3; b++)
      if (t->mask[a] && t->mask[b] && t->word[a] == t->word[b] &&
          (t->mask[a] & t->mask[b]))
        return 0;
  return 1;
}

static int acc_baseline(void) {
  for (uint32_t i = 0; i < DATA_WORDS; i++)
    ram_data[i] = i;
  if (array_store())
    return -1;
  memcpy(ref, blk, sizeof ref);
  return 0;
}

// returnerer 1 = PASS, 0 = FAIL
static int acc_run_case(const acc_case_t *t, unsigned n) {
  uint32_t bad;
  int ok = 1;
  int within = acc_within_bounds(t);
  scrub_result_t exp = within ? SCRUB_FIXED : SCRUB_FAIL;

  if (acc_baseline()) {
    LOG("T%02u %s: FEJL i baseline\r\n", n, t->name);
    return 0;
  }
  for (int c = 0; c < 3; c++)
    if (t->mask[c] && inject_fault(c, t->word[c], t->mask[c])) {
      LOG("T%02u %s: FEJL i injektion\r\n", n, t->name);
      return 0;
    }

  scrub_result_t r = array_scrub(&bad);
  if (r != exp)
    ok = 0;

  if (within) {
    // alle tre kopier og RAM skal være bit-identiske med referencen
    for (int c = 0; c < 3; c++)
      if (memcmp(copy_ptr(c), ref, sizeof ref) != 0)
        ok = 0;
    if (memcmp(ram_data, ref, sizeof ram_data) != 0)
      ok = 0;
    if (array_scrub(&bad) != SCRUB_OK) // idempotens: ren scrub bagefter
      ok = 0;
  } else {
    // fejlen skal detekteres, og RAM må ikke være overskrevet med forkerte data
    if (memcmp(ram_data, ref, sizeof ram_data) != 0)
      ok = 0;
  }

  LOG("T%02u %s: forv=%s fik=%s %s\r\n", n, t->name, rname(exp), rname(r),
      ok ? "PASS" : "FAIL");
  return ok;
}

static void run_acceptance(void) {
  unsigned pass = 0, total = 0;
  LOG("=== ACCEPTANCE START ===\r\n");
  for (unsigned i = 0; i < ACC_N; i++, total++)
    pass += acc_run_case(&acc_cases[i], total + 1);
#if ACC_BITSWEEP
  for (uint32_t b = 0; b < 32; b++, total++) {
    acc_case_t t = {"bitsweep", {0, 0, 0}, {0, 0, 0}};
    uint32_t c = b % 3;
    t.word[c] = (uint8_t)(b % 17);
    t.mask[c] = 1u << b;
    pass += acc_run_case(&t, total + 1);
  }
#endif
  acc_baseline(); // efterlad ren baseline
  LOG("=== ACCEPTANCE %s: %u/%u ===\r\n", pass == total ? "PASS" : "FAIL", pass,
      total);
  last_scrub_ms = HAL_GetTick();
}

// 1=SBU 2=MBU 3=SEU (vælg), i=injicér, s=scrub nu, r=skriv ren baseline
static void test_poll(void) {
  uint8_t ch;
  if (HAL_UART_Receive(&huart2, &ch, 1, 0) != HAL_OK)
    return;
  switch (ch) {
  case '1': // SBU
    fault_mode = FAULT_SBU;
    LOG("mode: SBU\r\n");
    break;
  case '2': // MBU
    fault_mode = FAULT_MBU;
    LOG("mode: MBU\r\n");
    break;
  case '3': // SEU
    fault_mode = FAULT_SEU;
    LOG("mode: SEU\r\n");
    break;
  case 'i': // injicér fejl i RAM-kopierne
    inject(fault_mode);
    break;
  case 's': // scrub nu
    run_scrub();
    break;
  case 'r': // skriv baseline til flash
    LOG("store: %d\r\n", array_store());
    break;
  case 'a':
    run_acceptance();
    break;
  }
}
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

  /* USER CODE BEGIN 2 */
  const char *hello = "hej\r\n";
  HAL_UART_Transmit(&huart2, (uint8_t *)hello, 5, 100);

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
  /* USER CODE END 2 */

  while (1) {
    /* USER CODE BEGIN 3 */
    uint32_t now = HAL_GetTick();
    test_poll();

#if AUTO_STORE
    if (now - last_store_ms >= STORE_INTERVAL_MS) {
      ram_data[0] = ++counter;
      LOG("gemt, counter=%lu, status=%d\r\n", (unsigned long)counter,
          array_store());
      last_store_ms = HAL_GetTick();
    }
#endif

    if (now - last_scrub_ms >= SCRUB_INTERVAL_MS)
      run_scrub();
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
