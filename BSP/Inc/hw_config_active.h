/* hw_config_active.h -- CSDR Hardware Configuration (auto-generated)
 * DO NOT EDIT -- regenerate with:  python tools/hw_config.py
 *
 * Generated  : 2026-12-20 13:45:28
 * Controller : ST7796
 * Orientation: Landscape BGR
 * FMC width  : 16-bit
 * GPIO speed : MEDIUM
 * Board      : Test board
 * HSE        : 25.000 MHz  CRYSTAL
 * SYSCLK     : 480 MHz  (PLL1 M=5 N=192 P=2)
 * SAI1       : 12.2881 MHz  (PLL2 M=2 N=58 P=59)
 * Storage    : W25Q NOR  W25Q64  64 Mbit
 * Encoder    : EC11 mechanical  (4 count/step)
 * Touch      : None
 */

#ifndef HW_CONFIG_ACTIVE_H
#define HW_CONFIG_ACTIVE_H

/* -- Panel ---------------------------------------------------------------
 * HW_LCD_PANEL is read by lcd_panel_config.h to select the driver path.
 * LCD_W / LCD_H: 480x320 landscape (the only UI layout).                 */
#define HW_LCD_PANEL        1   /* ST7796 */
#define LCD_W               480U
#define LCD_H               320U

/* -- Display inversion ---------------------------------------------------
 * 1 = send INVON in init (ILI9488 IPS modules).  Ignored by ST7796.   */
#define HW_LCD_INVERT       0

/* -- MADCTL (register 0x36) ----------------------------------------------
 * MY|MX|MV|BGR  landscape, BGR filter                                 */
#define HW_LCD_MADCTL       0xE8U

/* -- FMC SRAM timing (AHB cycles, asynchronous mode A) ------------------
 * Limits per STM32H7 RM0433: ADDR_SETUP 0-15, ADDR_HOLD 1-15,
 * DATA_SETUP 1-255, BUS_TURN 0-15, CLK_DIV 2-16, DATA_LATENCY 2-17.   */
#define HW_FMC_ADDR_SETUP   2U
#define HW_FMC_ADDR_HOLD    15U
#define HW_FMC_DATA_SETUP   10U
#define HW_FMC_BUS_TURN     15U
#define HW_FMC_CLK_DIV      16U
#define HW_FMC_DATA_LATENCY 17U

/* -- FMC GPIO drive strength ---------------------------------------------
 * One of GPIO_SPEED_FREQ_LOW / MEDIUM / HIGH / VERY_HIGH               */
#define HW_FMC_GPIO_SPEED   GPIO_SPEED_FREQ_MEDIUM

/* -- FMC bus data width -------------------------------------------------
 * HW_FMC_8BIT / HW_FMC_16BIT: exactly one equals 1.
 * HW_FMC_DATA_WIDTH: 8 or 16 (FMC data-bus bits).
 * HW_FMC_DATA_ADDR_OFFSET: byte offset from FMC Bank1 NE1 base
 *   (0x60000000) to the DATA (RS/DC HIGH) address.
 *   8-bit : A16 = CPU bit 16 → offset 0x10000
 *   16-bit: A16 = CPU bit 17 (bus width shift) → offset 0x20000
 * lcd_bus_fmc.h reads these to set LCD_FMC_DATA_ADDR and lcd_bus_t.  */
#define HW_FMC_8BIT             0
#define HW_FMC_16BIT            1
#define HW_FMC_DATA_WIDTH       16U
#define HW_FMC_DATA_ADDR_OFFSET 0x20000UL

/* -- LCD DMA push chunk size (spectrum strip height) --------------------
 * Must be <= SPEC_H (72). Valid range 1-64.                             */
#define HW_DMA_CHUNK_ROWS   8U

/* -- Board type ----------------------------------------------------------
 * main.c static-asserts that the HSE config matches the board fitted.   */
#define HW_BOARD_TEST       1
#define HW_BOARD_PRODUCTION 2
#define HW_BOARD_LONG_FPC   3
#define HW_BOARD_TYPE       HW_BOARD_TEST

/* -- HSE clock source and PLL configuration -----------------------------
 * hw_config.py also patches Core/Src/main.c (PLL1/PLL2 dividers,
 * HSEState) and HSE_VALUE in stm32h7xx_hal_conf.h / system_stm32h7xx.c.
 * These macros mirror those patched values for reference / static assert.*/
#define HW_HSE_FREQ_HZ      25000000UL
#define HW_HSE_RCC_MODE     RCC_HSE_ON

#define HW_PLL1_M           5U
#define HW_PLL1_N           192U
#define HW_PLL1_P           2U
#define HW_PLL1_VCIRANGE    RCC_PLL1VCIRANGE_2

#define HW_PLL2_M           2U
#define HW_PLL2_N           58U
#define HW_PLL2_P           59U
#define HW_PLL2_VCIRANGE    RCC_PLL2VCIRANGE_3

/* -- External NVM storage -----------------------------------------------
 * Selected : W25Q NOR Flash  W25Q64  64 Mbit (8 MB)
 *
 * Use #if HW_STORAGE_W25Q / HW_STORAGE_NONE for conditional compilation.
 *
 * HW_HAS_PERSISTENT_STORAGE : any writable NVM is fitted
 * HW_HAS_LARGE_NVM          : >= 8 Mbit fitted (suitable for IQ/WF buffering)
 * HW_SUPPORTS_WATERFALL_CACHE: large NVM available for waterfall snapshots  */

/* Storage type flags (exactly one equals 1) */
#define HW_STORAGE_NONE              0
#define HW_STORAGE_W25Q              1

/* Storage type ID  (0=none 1=w25q) */
#define HW_STORAGE_TYPE              1

/* Capability flags */
#define HW_HAS_PERSISTENT_STORAGE    1
#define HW_HAS_LARGE_NVM             1
#define HW_SUPPORTS_WATERFALL_CACHE  1

/* W25Q geometry  (valid only when HW_STORAGE_W25Q == 1) */
#define HW_W25Q_CAPACITY_MBIT        64U
#define HW_W25Q_CAPACITY_BYTES       (64UL * 131072UL)
#define HW_W25Q_PAGE_SIZE            256U
#define HW_W25Q_SECTOR_SIZE          4096U
#define HW_W25Q_BLOCK32_SIZE         32768U
#define HW_W25Q_BLOCK64_SIZE         65536U

/* -- Front-panel encoder (TIM4 quadrature, PD12/PD13) --------------------
 * HW_ENC_PROFILE is read by encoder_config.h, which derives
 * ENC_COUNTS_PER_STEP and ENC_DIR_GUARD_MS from it:
 *   1 = EC11 mechanical      4 count/detent, 40 ms direction guard
 *   2 = Optical 4 cnt/det    4 count/detent, 10 ms direction guard
 *   3 = Optical 1 cnt/det    1 count/detent, 10 ms direction guard
 *
 * Pick by MEASURING, not guessing: the difference in TIM4->CNT over
 * exactly one revolution equals 4 x PPR.
 *   80 -> profile 1    96 or 128 -> profile 2    16/24/32 -> profile 3
 *
 * Acceleration is NOT set here: encoder.c derives it from the timing
 * between steps, so it is independent of PPR. Turn it off with
 * ENC_ACCEL_ENABLE in encoder_config.h if the knob feels too twitchy. */
#define HW_ENC_PROFILE      1   /* EC11 mechanical */

/* -- Capacitive touch panel ----------------------------------------------
 * HW_HAS_TOUCH is read by touch_gt911.h (HAS_TOUCH_GT911).
 *   0 = no CTP fitted (HP35006-D): driver compiled out -- no I2C probes,
 *       no touch UI, no selftest item.
 *   1 = GT911 CTP (HP35006-DCT) on UI_PCB J3, RST = PCA9555 P0.4,
 *       INT = P0.3: tap/drag tuning + pinch zoom on SPEC/WF.           */
#define HW_HAS_TOUCH        0   /* none */

#endif /* HW_CONFIG_ACTIVE_H */
