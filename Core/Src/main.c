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
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "rtc_clock.h"   /* RTC_Clock_StartLse */
#include "csdr_app.h"
#include "runtime_diag.h"
#include "lcd_bus_fmc.h"
#include "pa_overcurrent.h"
#include "input_scan.h"
#include "boot_dfu.h"
#include "fsdr_analog.h"   /* PWR_BootGuard */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* EMI (GĐ8 Bước C, 2026-11-28): backlight TIM8_CH4 + fan TIM17_CH1.
 * Timer clock 240 MHz, ARR 999 (duty 0..1000 giữ nguyên).
 *   PSC 0 → 240 kHz: hài cách 240 kHz phủ toàn HF (28.080 MHz = FT8 10m +6 kHz).
 *   PSC 9 →  24 kHz: mỗi vạch hài thấp hơn ~20 dB, ngoài dải nghe, đúng chuẩn
 *                    PWM quạt (~25 kHz).  Đặt lại 0 để A/B khi đo birdie. */
#define BL_FAN_PWM_PSC   9U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
ADC_HandleTypeDef hadc2;

I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c2;

SAI_HandleTypeDef hsai_BlockA1;
SAI_HandleTypeDef hsai_BlockB1;
DMA_HandleTypeDef hdma_sai1_a;
DMA_HandleTypeDef hdma_sai1_b;

SPI_HandleTypeDef hspi3;

TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim8;
TIM_HandleTypeDef htim17;

SRAM_HandleTypeDef hsram1;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_SAI1_Init(void);
static void MX_I2C1_Init(void);
static void MX_ADC1_Init(void);
static void MX_ADC2_Init(void);
static void MX_SPI3_Init(void);
static void MX_FMC_Init(void);
static void MX_I2C2_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM8_Init(void);
static void MX_TIM17_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/*
 * ============================================================================
 * CSDR PROJECT — MANUAL SDR REALTIME PATCHES ACTIVE
 * ============================================================================
 * WARNING: CubeMX regeneration can silently break this project.
 *
 * Known hazards — check all of these after every regeneration:
 *
 *   MPU (USER CODE BEGIN SysInit)
 *     CubeMX sets SRAM1 Region 0 to MPU_REGION_NO_ACCESS. The USER CODE
 *     SysInit block re-programs it to FULL_ACCESS so SAI DMA can reach its
 *     buffers. If missing: MemManage_Handler loop ~10 ms after boot.
 *
 *   IRQ PRIORITY HIERARCHY (lower number = higher priority on Cortex-M7)
 *     Priority 0 : SAI1_IRQn, DMA1_Stream0_IRQn (SAI TX), DMA1_Stream1_IRQn (SAI RX)
 *     Priority 2 : OTG_FS_IRQn  -- overridden in usbd_conf.c USER CODE block
 *     Priority 15: SysTick      -- TICK_INT_PRIORITY in stm32h7xx_hal_conf.h
 *
 *     USB MUST stay at a lower priority (higher number) than SAI/DMA.
 *     If USB and audio DMA share priority 0 the USB ISR can preempt the DMA
 *     half-complete callback and starve the audio pipeline -> RXOVR / TXUND.
 *     CubeMX regenerates HAL_PCD_MspInit() with OTG_FS at priority 0; the
 *     USER CODE block in usbd_conf.c corrects it to priority 2. Do not remove.
 *
 *   FMC / LCD INIT ORDER (between USER CODE END SysInit and USER CODE BEGIN 2)
 *     Required sequence (generated code section -- verify after regeneration):
 *       MX_FMC_Init()          -- configures FMC SRAM bank, calls LCD_Bus_Init()
 *       MX_USB_DEVICE_Init()   -- must come AFTER FMC so MPU Region 1
 *                                 (Strongly-Ordered, 0x60000000) is active
 *     CubeMX may reorder these. If USB appears before FMC in generated code,
 *     move MX_FMC_Init() above MX_USB_DEVICE_Init() manually.
 *
 *   LSE (SystemClock_Config, generated)
 *     CubeMX adds RCC_OSCILLATORTYPE_LSE and LSEState = RCC_LSE_ON.  Take both
 *     out again: HAL_RCC_OscConfig waits 5 s for the crystal and then fails, so a
 *     dead 32 kHz crystal would stop the whole radio (Error_Handler, reboot)
 *     instead of costing only the clock.  RTC_Clock_StartLse() starts it.
 *
 *   FLASH_CS (MX_GPIO_Init, generated)
 *     Must come up HIGH, or the SPI flash stays selected until W25Q_Init.
 *
 *   After ANY CubeMX regeneration:
 *     1. git diff -- review every changed line
 *     2. Confirm USER CODE blocks are present and unmodified
 *     3. Confirm MX_FMC_Init() precedes MX_USB_DEVICE_Init() in main()
 *     4. Build, run, test USB audio + LCD before committing
 * ============================================================================
 */

/* ── hw_config_active.h sanity checks ────────────────────────────────────────
 * These _Static_assert()s turn the "mirror" macros in hw_config_active.h into
 * real compile-time guards.  They catch the most common mistake: editing the
 * HSE frequency or PLL dividers in CubeMX / main.c without re-running
 * python tools/hw_config.py (or vice-versa).
 *
 * Asserts fail → re-run:  python tools/hw_config.py  then rebuild.
 *
 * (1) HSE_VALUE in stm32h7xx_hal_conf.h must match HW_HSE_FREQ_HZ from the
 *     active profile.  hw_config.py patches both files together; a mismatch
 *     means one was edited manually.
 *
 * (2) The PLL1 dividers must produce exactly 480 MHz SYSCLK from the configured
 *     HSE.  Arithmetic: (HSE / M) × N / P = VCO_out / P = SYSCLK.
 *     VCO_out ≤ 960 MHz so the intermediate product fits in uint32_t.          */
_Static_assert(HW_HSE_FREQ_HZ == HSE_VALUE,
    "HSE mismatch: HSE_VALUE in stm32h7xx_hal_conf.h != HW_HSE_FREQ_HZ. "
    "Re-run: python tools/hw_config.py");
_Static_assert(
    (HW_HSE_FREQ_HZ / HW_PLL1_M) * HW_PLL1_N / HW_PLL1_P == 480000000UL,
    "PLL1 config does not produce 480 MHz SYSCLK. "
    "Re-run: python tools/hw_config.py");

/* (3) HSE config must match the oscillator actually fitted on the board.
 *     (1)/(2) only prove the generated files agree with each other; this one
 *     catches "selected the production board but kept the dev-board 25 MHz
 *     crystal settings".  Keep in sync with BOARD_REQUIRED_HSE in hw_config.py.
 *     PRODUCTION: X2 Epson 24 MHz clipped-sine TCXO, AC-coupled into PH0,
 *     oscillator mode (RCC_HSE_ON) — NOT bypass (H743 bypass needs CMOS levels). */
#ifndef HW_BOARD_TYPE
#error "hw_config_active.h has no HW_BOARD_TYPE. Re-run: python tools/hw_config.py"
#endif
#if HW_BOARD_TYPE == HW_BOARD_PRODUCTION
_Static_assert(HW_HSE_FREQ_HZ == 24000000UL,
    "Production board has a 24 MHz TCXO (X2) but HW_HSE_FREQ_HZ != 24 MHz. "
    "Re-run: python tools/hw_config.py  (HSE 24 MHz, source CRYSTAL)");
_Static_assert(HW_HSE_RCC_MODE == RCC_HSE_ON,
    "Production board: clipped-sine TCXO needs RCC_HSE_ON (oscillator mode), "
    "not RCC_HSE_BYPASS. Re-run: python tools/hw_config.py  (source CRYSTAL)");
#endif
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* Enable the CPU Cache */

  /* Enable I-Cache---------------------------------------------------------*/
  SCB_EnableICache();

  /* Enable D-Cache---------------------------------------------------------*/
  SCB_EnableDCache();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  /* ── DFU redirect (reset-path from boot_enter_dfu) ─────────────────────
   * boot_enter_dfu() writes 0xB007DEAD to RTC_BKP0R then calls
   * NVIC_SystemReset().  After the reset the MCU lands here before
   * SystemClock_Config() or any peripheral init: HSI 64 MHz, no PLLs, no
   * peripheral clocks — the ROM bootloader gets the cleanest possible state
   * and can initialise USB DFU without interference from prior app clocks.
   *
   * Note: MPU_Config() and SCB_EnableI/DCache() already ran (6 lines above)
   * so we must undo them before jumping.                                    */
  {
    SET_BIT(RCC->APB4ENR, RCC_APB4ENR_RTCAPBEN);  /* enable RTC APB clock  */
    SET_BIT(PWR->CR1, PWR_CR1_DBP);                /* backup domain access  */
    __DSB();
    if (RTC->BKP0R == 0xB007DEADUL) {
      RTC->BKP0R = 0U;
      __DSB();
      SCB_DisableDCache();   /* flush + disable (was enabled above) */
      SCB_DisableICache();
      MPU->CTRL = 0U;        /* disable MPU (configured by MPU_Config above) */
      __DSB(); __ISB();
      uint32_t bl_sp = *(volatile uint32_t *)0x1FF09800UL;
      typedef void (*BootFn)(void);
      BootFn bl_fn = (BootFn)(*(volatile uint32_t *)0x1FF09804UL);
      SCB->VTOR = 0x1FF09800UL;
      __DSB();
      __set_MSP(bl_sp);
      __ISB();
      bl_fn();
      while(1) {}
    }
  }
  /* 32 kHz crystal for the clock: start it here and do not wait, it needs
   * 0.3-2 s; RTC_Clock_Init picks it up.  Not in SystemClock_Config, see the
   * hazard list above. */
  RTC_Clock_StartLse();
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* Configure the peripherals common clocks */
  PeriphCommonClock_Config();

  /* USER CODE BEGIN SysInit */

  /* ══════════════════════════════════════════════════════════════════════════
   * CRITICAL MPU OVERRIDE — DO NOT REMOVE, DO NOT MOVE OUTSIDE USER CODE
   * ══════════════════════════════════════════════════════════════════════════
   *
   * WHY THIS EXISTS:
   *   CubeMX generates MPU_Config() (below main) with Region 0 covering SRAM1
   *   (0x24000000, 512 KB) set to AccessPermission = MPU_REGION_NO_ACCESS.
   *   This is a known CubeMX H7 bug: it marks SRAM1 no-access to "protect" it
   *   while leaving the TEX/C/B fields at Non-Cacheable values for DMA use.
   *   The result is that ALL accesses to SRAM1 — including the SAI DMA buffers
   *   placed there via the .DMA_SRAM linker section — trigger a MemManage fault
   *   the instant DMA or the CPU touches them.
   *
   * WHAT THIS BLOCK DOES:
   *   Re-programs Region 0 to FULL_ACCESS (R/W from both privileged and user
   *   mode) while keeping IsCacheable=0 / IsBufferable=0 (write-through, no
   *   cache) so DMA coherency is preserved without explicit cache maintenance.
   *
   * WHAT BREAKS IF DELETED:
   *   - Hard MemManage fault on first SAI DMA transfer (~10 ms after boot)
   *   - USB audio stops immediately; no audio path at all
   *   - System appears to hang with LED/debug showing MemManage_Handler loop
   *
   * AFTER CUBEMX REGENERATION:
   *   MPU_Config() will be regenerated with NO_ACCESS again. This USER CODE
   *   block is preserved by CubeMX. Verify it is still present and unmodified
   *   after every regeneration before building.
   * ══════════════════════════════════════════════════════════════════════════
   */
  {
    MPU_Region_InitTypeDef rg = {0};
    HAL_MPU_Disable();
    rg.Enable           = MPU_REGION_ENABLE;
    rg.Number           = MPU_REGION_NUMBER0;
    rg.BaseAddress      = 0x24000000U;         /* SRAM1 base */
    rg.Size             = MPU_REGION_SIZE_512KB;
    rg.SubRegionDisable = 0x00U;
    rg.TypeExtField     = MPU_TEX_LEVEL1;
    rg.AccessPermission = MPU_REGION_FULL_ACCESS;   /* R/W privileged & user */
    rg.DisableExec      = MPU_INSTRUCTION_ACCESS_ENABLE;
    rg.IsShareable      = MPU_ACCESS_NOT_SHAREABLE;
    rg.IsCacheable      = MPU_ACCESS_NOT_CACHEABLE; /* DMA buffers - bypass cache */
    rg.IsBufferable     = MPU_ACCESS_NOT_BUFFERABLE;
    HAL_MPU_ConfigRegion(&rg);
    /* Region 2 over it: from .cached_ram (CPU-only buffers) to the end of
     * SRAM1 cacheable, write-back.  The subregions below, with the DMA buffers,
     * are disabled here and stay with region 0. */
    extern uint32_t _cached_ram_start;
    rg.Number           = MPU_REGION_NUMBER2;
    rg.SubRegionDisable = (uint8_t)((1UL << (((uint32_t)&_cached_ram_start - 0x24000000U) >> 16)) - 1U);
    rg.IsCacheable      = MPU_ACCESS_CACHEABLE;
    rg.IsBufferable     = MPU_ACCESS_BUFFERABLE;
    HAL_MPU_ConfigRegion(&rg);
    HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
  }
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_SAI1_Init();
  MX_I2C1_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_SPI3_Init();
  /* FMC + LCD MPU setup MUST precede USB start so the Strongly-Ordered MPU
   * region covering 0x60000000 is active before any bus activity.
   * CubeMX may regenerate this block with USB before FMC — if so, re-swap.
   * MX_USB_DEVICE_Init() is intentionally in USER CODE BEGIN 2 (after CSDR_Init)
   * so all application state is ready before USB IRQs can fire CDC callbacks. */
  MX_FMC_Init();
  MX_I2C2_Init();
  MX_TIM4_Init();
  MX_TIM8_Init();
  MX_TIM17_Init();
  /* USER CODE BEGIN 2 */

  /* ── Init order: CSDR first, then USB ───────────────────────────────────
   * CSDR_Init() must complete before MX_USB_DEVICE_Init() calls USBD_Start().
   * Reason: USBD_Start() enables OTG_FS IRQ; a fast-connecting host can send
   * CDC/CAT data within the first SOF frame, invoking CSDR functions before
   * they are initialised → undefined behaviour.
   * CubeMX regeneration moves MX_USB_DEVICE_Init() into the peripheral block
   * above — move it back here after CSDR_Init() when that happens. */

  CSDR_Init();
  MX_USB_DEVICE_Init();
  CSDR_VerifyIRQConfig();
  RuntimeDiag_WatchdogStart();   /* last: init has waits longer than its 2 s */
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  CSDR_Loop();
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

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 5;
  RCC_OscInitStruct.PLL.PLLN = 192;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 8;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_2;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }

  /** Enable the SYSCFG APB clock
  */
  __HAL_RCC_CRS_CLK_ENABLE();

  /** Configures CRS
  */
  RCC_CRSInitStruct.Prescaler = RCC_CRS_SYNC_DIV1;
  RCC_CRSInitStruct.Source = RCC_CRS_SYNC_SOURCE_USB2;
  RCC_CRSInitStruct.Polarity = RCC_CRS_SYNC_POLARITY_RISING;
  RCC_CRSInitStruct.ReloadValue = __HAL_RCC_CRS_RELOADVALUE_CALCULATE(48000000,1000);
  RCC_CRSInitStruct.ErrorLimitValue = 34;
  RCC_CRSInitStruct.HSI48CalibrationValue = 32;

  HAL_RCCEx_CRSConfig(&RCC_CRSInitStruct);
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  /** Initializes the peripherals clock
  */
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_ADC|RCC_PERIPHCLK_SAI1;
  PeriphClkInitStruct.PLL2.PLL2M = 2;
  PeriphClkInitStruct.PLL2.PLL2N = 58;
  PeriphClkInitStruct.PLL2.PLL2P = 59;
  PeriphClkInitStruct.PLL2.PLL2Q = 2;
  PeriphClkInitStruct.PLL2.PLL2R = 2;
  PeriphClkInitStruct.PLL2.PLL2RGE = RCC_PLL2VCIRANGE_3;
  PeriphClkInitStruct.PLL2.PLL2VCOSEL = RCC_PLL2VCOWIDE;
  PeriphClkInitStruct.PLL2.PLL2FRACN = 0;
  PeriphClkInitStruct.Sai1ClockSelection = RCC_SAI1CLKSOURCE_PLL2;
  PeriphClkInitStruct.AdcClockSelection = RCC_ADCCLKSOURCE_PLL2;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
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

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
  hadc1.Init.Resolution = ADC_RESOLUTION_16B;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DR;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.LeftBitShift = ADC_LEFTBITSHIFT_NONE;
  hadc1.Init.OversamplingMode = DISABLE;
  hadc1.Init.Oversampling.Ratio = 1;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_18;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_1CYCLE_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  sConfig.OffsetSignedSaturation = DISABLE;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief ADC2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC2_Init(void)
{

  /* USER CODE BEGIN ADC2_Init 0 */

  /* USER CODE END ADC2_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC2_Init 1 */

  /* USER CODE END ADC2_Init 1 */

  /** Common config
  */
  hadc2.Instance = ADC2;
  hadc2.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
  hadc2.Init.Resolution = ADC_RESOLUTION_16B;
  hadc2.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc2.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc2.Init.LowPowerAutoWait = DISABLE;
  hadc2.Init.ContinuousConvMode = DISABLE;
  hadc2.Init.NbrOfConversion = 1;
  hadc2.Init.DiscontinuousConvMode = DISABLE;
  hadc2.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc2.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc2.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DR;
  hadc2.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc2.Init.LeftBitShift = ADC_LEFTBITSHIFT_NONE;
  hadc2.Init.OversamplingMode = DISABLE;
  hadc2.Init.Oversampling.Ratio = 1;
  if (HAL_ADC_Init(&hadc2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_14;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_1CYCLE_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  sConfig.OffsetSignedSaturation = DISABLE;
  if (HAL_ADC_ConfigChannel(&hadc2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC2_Init 2 */

  /* USER CODE END ADC2_Init 2 */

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
  hi2c1.Init.Timing = 0x00B03FDB;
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
  hi2c2.Init.Timing = 0x00B03FDB;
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
  * @brief SAI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SAI1_Init(void)
{

  /* USER CODE BEGIN SAI1_Init 0 */

  /* USER CODE END SAI1_Init 0 */

  /* USER CODE BEGIN SAI1_Init 1 */

  /* USER CODE END SAI1_Init 1 */
  hsai_BlockA1.Instance = SAI1_Block_A;
  hsai_BlockA1.Init.Protocol = SAI_FREE_PROTOCOL;
  hsai_BlockA1.Init.AudioMode = SAI_MODEMASTER_TX;
  hsai_BlockA1.Init.DataSize = SAI_DATASIZE_16;
  hsai_BlockA1.Init.FirstBit = SAI_FIRSTBIT_MSB;
  hsai_BlockA1.Init.ClockStrobing = SAI_CLOCKSTROBING_FALLINGEDGE;
  hsai_BlockA1.Init.Synchro = SAI_ASYNCHRONOUS;
  hsai_BlockA1.Init.OutputDrive = SAI_OUTPUTDRIVE_DISABLE;
  hsai_BlockA1.Init.NoDivider = SAI_MCK_OVERSAMPLING_DISABLE;
  hsai_BlockA1.Init.MckOverSampling = SAI_MCK_OVERSAMPLING_DISABLE;
  hsai_BlockA1.Init.FIFOThreshold = SAI_FIFOTHRESHOLD_EMPTY;
  hsai_BlockA1.Init.AudioFrequency = SAI_AUDIO_FREQUENCY_48K;
  hsai_BlockA1.Init.SynchroExt = SAI_SYNCEXT_DISABLE;
  hsai_BlockA1.Init.MonoStereoMode = SAI_STEREOMODE;
  hsai_BlockA1.Init.CompandingMode = SAI_NOCOMPANDING;
  hsai_BlockA1.Init.TriState = SAI_OUTPUT_NOTRELEASED;
  hsai_BlockA1.Init.PdmInit.Activation = DISABLE;
  hsai_BlockA1.Init.PdmInit.MicPairsNbr = 1;
  hsai_BlockA1.Init.PdmInit.ClockEnable = SAI_PDM_CLOCK1_ENABLE;
  hsai_BlockA1.FrameInit.FrameLength = 64;
  hsai_BlockA1.FrameInit.ActiveFrameLength = 32;
  hsai_BlockA1.FrameInit.FSDefinition = SAI_FS_CHANNEL_IDENTIFICATION;
  hsai_BlockA1.FrameInit.FSPolarity = SAI_FS_ACTIVE_LOW;
  hsai_BlockA1.FrameInit.FSOffset = SAI_FS_BEFOREFIRSTBIT;
  hsai_BlockA1.SlotInit.FirstBitOffset = 1;
  hsai_BlockA1.SlotInit.SlotSize = SAI_SLOTSIZE_32B;
  hsai_BlockA1.SlotInit.SlotNumber = 2;
  hsai_BlockA1.SlotInit.SlotActive = 0x00000003;
  if (HAL_SAI_Init(&hsai_BlockA1) != HAL_OK)
  {
    Error_Handler();
  }
  hsai_BlockB1.Instance = SAI1_Block_B;
  hsai_BlockB1.Init.Protocol = SAI_FREE_PROTOCOL;
  hsai_BlockB1.Init.AudioMode = SAI_MODESLAVE_RX;
  hsai_BlockB1.Init.DataSize = SAI_DATASIZE_16;
  hsai_BlockB1.Init.FirstBit = SAI_FIRSTBIT_MSB;
  hsai_BlockB1.Init.ClockStrobing = SAI_CLOCKSTROBING_FALLINGEDGE;
  hsai_BlockB1.Init.Synchro = SAI_SYNCHRONOUS;
  hsai_BlockB1.Init.OutputDrive = SAI_OUTPUTDRIVE_DISABLE;
  hsai_BlockB1.Init.MckOverSampling = SAI_MCK_OVERSAMPLING_DISABLE;
  hsai_BlockB1.Init.FIFOThreshold = SAI_FIFOTHRESHOLD_EMPTY;
  hsai_BlockB1.Init.SynchroExt = SAI_SYNCEXT_DISABLE;
  hsai_BlockB1.Init.MonoStereoMode = SAI_STEREOMODE;
  hsai_BlockB1.Init.CompandingMode = SAI_NOCOMPANDING;
  hsai_BlockB1.Init.TriState = SAI_OUTPUT_NOTRELEASED;
  hsai_BlockB1.Init.PdmInit.Activation = DISABLE;
  hsai_BlockB1.Init.PdmInit.MicPairsNbr = 1;
  hsai_BlockB1.Init.PdmInit.ClockEnable = SAI_PDM_CLOCK1_ENABLE;
  hsai_BlockB1.FrameInit.FrameLength = 64;
  hsai_BlockB1.FrameInit.ActiveFrameLength = 32;
  hsai_BlockB1.FrameInit.FSDefinition = SAI_FS_CHANNEL_IDENTIFICATION;
  hsai_BlockB1.FrameInit.FSPolarity = SAI_FS_ACTIVE_LOW;
  hsai_BlockB1.FrameInit.FSOffset = SAI_FS_BEFOREFIRSTBIT;
  hsai_BlockB1.SlotInit.FirstBitOffset = 1;
  hsai_BlockB1.SlotInit.SlotSize = SAI_SLOTSIZE_32B;
  hsai_BlockB1.SlotInit.SlotNumber = 2;
  hsai_BlockB1.SlotInit.SlotActive = 0x00000003;
  if (HAL_SAI_Init(&hsai_BlockB1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SAI1_Init 2 */

  /* USER CODE END SAI1_Init 2 */

}

/**
  * @brief SPI3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI3_Init(void)
{

  /* USER CODE BEGIN SPI3_Init 0 */

  /* USER CODE END SPI3_Init 0 */

  /* USER CODE BEGIN SPI3_Init 1 */

  /* USER CODE END SPI3_Init 1 */
  /* SPI3 parameter configuration*/
  hspi3.Instance = SPI3;
  hspi3.Init.Mode = SPI_MODE_MASTER;
  hspi3.Init.Direction = SPI_DIRECTION_2LINES;
  hspi3.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi3.Init.CLKPolarity = SPI_POLARITY_HIGH;  /* W25Q MODE3 (hw_config) */
  hspi3.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi3.Init.NSS = SPI_NSS_SOFT;
  hspi3.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4;
  hspi3.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi3.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi3.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi3.Init.CRCPolynomial = 0x0;
  hspi3.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  hspi3.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
  hspi3.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
  hspi3.Init.TxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi3.Init.RxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi3.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
  hspi3.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
  hspi3.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
  hspi3.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_DISABLE;
  hspi3.Init.IOSwap = SPI_IO_SWAP_DISABLE;
  if (HAL_SPI_Init(&hspi3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI3_Init 2 */

  /* USER CODE END SPI3_Init 2 */

}

/**
  * @brief TIM8 Initialization Function — LCD backlight PWM (TIM8_CH4, PC9)
  * @param None
  * @retval None
  */
static void MX_TIM8_Init(void)
{

  /* USER CODE BEGIN TIM8_Init 0 */

  /* USER CODE END TIM8_Init 0 */

  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM8_Init 1 */

  /* USER CODE END TIM8_Init 1 */
  htim8.Instance = TIM8;
  htim8.Init.Prescaler = 0;
  htim8.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim8.Init.Period = 999;
  htim8.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim8.Init.RepetitionCounter = 0;
  htim8.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim8) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim8, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM8_Init 2 */
  /* Override PSC sau init (CubeMX regen ghi lại Prescaler = 0 ở trên). */
  htim8.Init.Prescaler = BL_FAN_PWM_PSC;
  __HAL_TIM_SET_PRESCALER(&htim8, BL_FAN_PWM_PSC);
  htim8.Instance->EGR = TIM_EGR_UG;          /* nạp PSC ngay, timer chưa chạy */
  /* USER CODE END TIM8_Init 2 */
  HAL_TIM_MspPostInit(&htim8);

}

/**
  * @brief TIM17 Initialization Function — fan PWM (TIM17_CH1, PB9)
  * @param None
  * @retval None
  */
static void MX_TIM17_Init(void)
{

  /* USER CODE BEGIN TIM17_Init 0 */

  /* USER CODE END TIM17_Init 0 */

  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM17_Init 1 */

  /* USER CODE END TIM17_Init 1 */
  htim17.Instance = TIM17;
  htim17.Init.Prescaler = 0;
  htim17.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim17.Init.Period = 999;
  htim17.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim17.Init.RepetitionCounter = 0;
  htim17.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim17) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim17, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim17, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM17_Init 2 */
  htim17.Init.Prescaler = BL_FAN_PWM_PSC;
  __HAL_TIM_SET_PRESCALER(&htim17, BL_FAN_PWM_PSC);
  htim17.Instance->EGR = TIM_EGR_UG;
  /* USER CODE END TIM17_Init 2 */
  HAL_TIM_MspPostInit(&htim17);

}

/**
  * @brief TIM4 Initialization Function — quadrature encoder (TIM4_CH1=PD12, TIM4_CH2=PD13)
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 10;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 10;
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK)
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
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
  /* DMA1_Stream1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);

}

/* FMC initialization function */
static void MX_FMC_Init(void)
{

  /* USER CODE BEGIN FMC_Init 0 */

  /* USER CODE END FMC_Init 0 */

  FMC_NORSRAM_TimingTypeDef Timing = {0};

  /* USER CODE BEGIN FMC_Init 1 */

  /* USER CODE END FMC_Init 1 */

  /** Perform the SRAM1 memory initialization sequence
  */
  hsram1.Instance = FMC_NORSRAM_DEVICE;
  hsram1.Extended = FMC_NORSRAM_EXTENDED_DEVICE;
  /* hsram1.Init */
  hsram1.Init.NSBank = FMC_NORSRAM_BANK1;
  hsram1.Init.DataAddressMux = FMC_DATA_ADDRESS_MUX_DISABLE;
  hsram1.Init.MemoryType = FMC_MEMORY_TYPE_SRAM;
  hsram1.Init.MemoryDataWidth = FMC_NORSRAM_MEM_BUS_WIDTH_16;  /* hw_config: 16BIT */
  hsram1.Init.BurstAccessMode = FMC_BURST_ACCESS_MODE_DISABLE;
  hsram1.Init.WaitSignalPolarity = FMC_WAIT_SIGNAL_POLARITY_LOW;
  hsram1.Init.WaitSignalActive = FMC_WAIT_TIMING_BEFORE_WS;
  hsram1.Init.WriteOperation = FMC_WRITE_OPERATION_ENABLE;
  hsram1.Init.WaitSignal = FMC_WAIT_SIGNAL_DISABLE;
  hsram1.Init.ExtendedMode = FMC_EXTENDED_MODE_DISABLE;
  hsram1.Init.AsynchronousWait = FMC_ASYNCHRONOUS_WAIT_DISABLE;
  hsram1.Init.WriteBurst = FMC_WRITE_BURST_DISABLE;
  hsram1.Init.ContinuousClock = FMC_CONTINUOUS_CLOCK_SYNC_ONLY;
  hsram1.Init.WriteFifo = FMC_WRITE_FIFO_ENABLE;
  hsram1.Init.PageSize = FMC_PAGE_SIZE_NONE;
  /* Timing */
  Timing.AddressSetupTime = 2;
  Timing.AddressHoldTime = 15;
  Timing.DataSetupTime = 10;
  Timing.BusTurnAroundDuration = 15;
  Timing.CLKDivision = 16;
  Timing.DataLatency = 17;
  Timing.AccessMode = FMC_ACCESS_MODE_A;
  /* ExtTiming */

  if (HAL_SRAM_Init(&hsram1, &Timing, NULL) != HAL_OK)
  {
    Error_Handler( );
  }

  /* USER CODE BEGIN FMC_Init 2 */
  /* Apply hardware-profile FMC timing (HW_FMC_* from hw_config_active.h).
   * CubeMX regenerates the literal values above; this second HAL_SRAM_Init
   * call overrides them with the profile values before the LCD bus is used.
   * Survives CubeMX regeneration. */
  {
    FMC_NORSRAM_TimingTypeDef hw_tim = {0};
    hw_tim.AddressSetupTime      = HW_FMC_ADDR_SETUP;
    hw_tim.AddressHoldTime       = HW_FMC_ADDR_HOLD;
    hw_tim.DataSetupTime         = HW_FMC_DATA_SETUP;
    hw_tim.BusTurnAroundDuration = HW_FMC_BUS_TURN;
    hw_tim.CLKDivision           = HW_FMC_CLK_DIV;
    hw_tim.DataLatency           = HW_FMC_DATA_LATENCY;
    hw_tim.AccessMode            = FMC_ACCESS_MODE_A;
    HAL_SRAM_Init(&hsram1, &hw_tim, NULL);
  }

  /* ── USB DFU boot check ────────────────────────────────────────────────
   * Runs BEFORE LCD_Bus_Init() so buttons need only be held ~50 ms from
   * power-on rather than 600 ms (LCD init has ~530 ms of mandatory delays).
   * FMC SRAM and GPIO are ready; USB stack has NOT started yet.
   * Hold PW_KEY + ENC_SW at power-on to enter the STM32 ROM DFU bootloader.
   *
   * Debounce: check → 50 ms settle → confirm.
   *   • No delay on normal boot (buttons not pressed).
   *   • Both buttons must remain pressed across the settle window to avoid
   *     spurious DFU entry from contact bounce or accidental simultaneous
   *     press.                                                              */
  if (boot_dfu_requested()) {
      HAL_Delay(50U);
      if (boot_dfu_requested()) {
          /* Init LCD only for the DFU confirmation screen; MPU Region 1
           * (Strongly-Ordered, 0x60000000) is installed inside LCD_Bus_Init(). */
          LCD_Bus_Init();
          ui_show_dfu_screen();
          HAL_Delay(1000U);
          boot_enter_dfu();   /* never returns */
      }
  }

  /* Normal boot: install MPU Region 1 and bring up LCD bus.
   * Without this region the D-Cache can corrupt 8080-mode writes. */
  LCD_Bus_Init();
  /* USER CODE END FMC_Init 2 */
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
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level — shared control bus idles LOW (595 SRCLK,
    PE4312 CLK and MCP4822 SCK all shift on the rising edge), BPF RCLK LOW. */
  HAL_GPIO_WritePin(GPIOA, CTL_SCK_Pin|CTL_SDO_Pin|PA_BIAS_EN_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level — SPI flash deselected until it is used */
  HAL_GPIO_WritePin(FLASH_CS_GPIO_Port, FLASH_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level — 74AHC595 OE is active-LOW and tri-states
    Q0-Q7 when HIGH: park HIGH at boot so the 3253 OE pull-ups hold every mux
    side off (isolated) until BPF_LPF_Init shifts a valid word in and pulls
    this LOW. LPF_A2:A0 = 111 selects 74HC238 Y7 (LPF_OFF, unconnected) so
    no relay coil is energised at boot — 000 would close the 160m relay
    until BPF_LPF_Init runs. Do not rely on the GPIO reset default — regen
    can revert it. */
  HAL_GPIO_WritePin(GPIOC, LPF_A0_Pin|LPF_A1_Pin|BPF_OE_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level — BPF RCLK LOW; BPF 595 private SER/SRCLK
    (PC2_C/PC3_C) idle LOW: SRCLK shifts on the rising edge. */
  HAL_GPIO_WritePin(GPIOC, BPF_RCLK_Pin|BPF_SER_Pin|BPF_SCK_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level — LPF_A2 HIGH (Y7, see above); DAC_CS
    (MCP4822) parked HIGH before any shared-bus clock edge so the DAC never
    sees the BPF/ATT traffic as a frame. PB14 has no reset pull. */
  HAL_GPIO_WritePin(GPIOB, LPF_A2_Pin|DAC_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, ATT_LATCH_Pin|T_R_SW_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level — LCD_RESET deasserted high before FMC/LCD init */
  HAL_GPIO_WritePin(LCD_RESET_GPIO_Port, LCD_RESET_Pin, GPIO_PIN_SET);

  /*Configure GPIO pins : CTL_SCK_Pin CTL_SDO_Pin PA_BIAS_EN_Pin FLASH_CS_Pin
    PA_BIAS_EN (PA10) LOW = bias PA bị kẹp (khớp R201 47k kéo xuống trên PA
    board); PA_Bias_Init mới cho phép khi đã nạp xong bias. */
  GPIO_InitStruct.Pin = CTL_SCK_Pin|CTL_SDO_Pin|PA_BIAS_EN_Pin|FLASH_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : LPF_A0_Pin LPF_A1_Pin BPF_SER_Pin BPF_SCK_Pin
                           BPF_RCLK_Pin BPF_OE_Pin */
  GPIO_InitStruct.Pin = LPF_A0_Pin|LPF_A1_Pin|BPF_SER_Pin|BPF_SCK_Pin|BPF_RCLK_Pin|BPF_OE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : ATT_LATCH_Pin T_R_SW_Pin LPF_A2_Pin DAC_CS_Pin */
  GPIO_InitStruct.Pin = ATT_LATCH_Pin|T_R_SW_Pin|LPF_A2_Pin|DAC_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : DAH_Pin (PB8) PW_Pin (PB12) */
  GPIO_InitStruct.Pin = DAH_Pin|PW_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : ENC_SW_Pin (PC6) */
  GPIO_InitStruct.Pin = ENC_SW_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(ENC_SW_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : DIT_Pin (PE0) PTT_Pin (PE1) */
  GPIO_InitStruct.Pin = DIT_Pin|PTT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pin : LCD_RESET_Pin (PC8) */
  GPIO_InitStruct.Pin = LCD_RESET_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(LCD_RESET_GPIO_Port, &GPIO_InitStruct);

  /*AnalogSwitch Config */
  HAL_SYSCFG_AnalogSwitchConfig(SYSCFG_SWITCH_PA0, SYSCFG_SWITCH_PA0_CLOSE);

  /*AnalogSwitch Config */
  HAL_SYSCFG_AnalogSwitchConfig(SYSCFG_SWITCH_PA1, SYSCFG_SWITCH_PA1_CLOSE);

  /*AnalogSwitch Config — PC2_C / PC3_C pads (LQFP100 chỉ có pad _C) nối vào
    PC2/PC3 digital để dùng làm BPF_SER / BPF_SCK (SER/SRCLK riêng của 74AHC595
    BPF, tách khỏi bus CTL chung). Pad TT_a: KHÔNG chịu 5V. */
  HAL_SYSCFG_AnalogSwitchConfig(SYSCFG_SWITCH_PC2, SYSCFG_SWITCH_PC2_CLOSE);
  HAL_SYSCFG_AnalogSwitchConfig(SYSCFG_SWITCH_PC3, SYSCFG_SWITCH_PC3_CLOSE);

  /*Configure GPIO pin : HP_DET_Pin (PD3) — pull-up ngoài R30 100k lên AVDD_CODEC */
  GPIO_InitStruct.Pin = HP_DET_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(HP_DET_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* PA_OC_ALERT (PB13): INA226 ALERT output, active-LOW, falling edge.
   * EXTI15_10_IRQn, priority 5 — below audio DMA (0) and USB (2). */
  GPIO_InitStruct.Pin  = PA_OC_ALERT_GPIO_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(PA_OC_ALERT_GPIO_PORT, &GPIO_InitStruct);
  HAL_NVIC_SetPriority(PA_OC_ALERT_EXTI_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(PA_OC_ALERT_EXTI_IRQn);

  /* PCA9555_INT (PB15): GPIO expander INT, active-LOW, falling edge, pull-up.
   * Shares EXTI15_10_IRQn with PA_OC_ALERT (PB13) at same priority. */
  GPIO_InitStruct.Pin  = PCA9555_INT_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(PCA9555_INT_PORT, &GPIO_InitStruct);
  /* NVIC already enabled above for EXTI15_10_IRQn */

  /* AUDIO_SD / SPK_SD (PC13): speaker amp U4 gate qua Q1 đảo cực
   * (SPK_SD → R27 10k → base Q1 S8050 NPN; collector = U4.1 TPA6211 SHUTDOWN
   * active-LOW, R24 100k lên SPK_VCC 5V).  SPK_SD HIGH = amp TẮT, LOW = amp BẬT.
   * Khởi tạo HIGH = loa tắt cho tới khi csdr_spk_apply() quyết định.
   * Pull-up ngoài R13 47k lên MCU_VDD (PCB 12-02) giữ amp TẮT cả lúc reset;
   * open-drain + pull-up nội (~40k) ‖ R13 → Ib≈80µA ≫ Ic≈50µA/β → Q1 bão hòa sâu. */
  HAL_GPIO_WritePin(AUDIO_SD_GPIO_Port, AUDIO_SD_Pin, GPIO_PIN_SET);
  GPIO_InitStruct.Pin   = AUDIO_SD_Pin;
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull  = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(AUDIO_SD_GPIO_Port, &GPIO_InitStruct);

  /* PW_HOLD (PB1, U1.35 — swap với T/R_SW 2026-11-22 theo PCB): CubeMX nhóm nhầm vào block INPUT trên GPIOD.
   * Config lại đúng: OUTPUT_PP, initial HIGH để giữ latch nguồn. */
  GPIO_InitStruct.Pin   = PW_HOLD_Pin;
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_WritePin(PW_HOLD_GPIO_Port, PW_HOLD_Pin, GPIO_PIN_SET);
  HAL_GPIO_Init(PW_HOLD_GPIO_Port, &GPIO_InitStruct);

  /* Cắm nguồn DC nóng không tự bật máy: POR mà không giữ nút PW → nhả chốt. */
  PWR_BootGuard();
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x24000000;
  MPU_InitStruct.Size = MPU_REGION_SIZE_512KB;
  MPU_InitStruct.SubRegionDisable = 0x00;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL1;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_ENABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_NOT_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* Cuts RF, records the caller and restarts; does not return. */
  RuntimeDiag_Crash(NULL, CRASH_ERROR_HANDLER, (uint32_t)__builtin_return_address(0));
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
