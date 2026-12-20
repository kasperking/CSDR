/* USER CODE BEGIN Header */
/**
 * @file  boot_dfu.c
 * @brief Power-on USB DFU mode detection and STM32H750 ROM bootloader jump.
 *
 *  Designed to be called from MX_FMC_Init() USER CODE FMC_Init 2, immediately
 *  after LCD_Bus_Init() and before MX_USB_DEVICE_Init().  At that point:
 *    - GPIO is initialised  → buttons are readable
 *    - FMC + ST7796S is up  → LCD_FillRect / LCD_Clear are safe
 *    - USB stack NOT started → clean slate for ROM DFU enumeration
 *    - No DSP, no FreeRTOS, no audio DMA
 *
 *  Text is rendered with anti-aliased glyphs sent as direct LCD_FillRect
 *  runs (no line buffer, no DMA_SRAM dependency) so the DFU path works
 *  before the SRAM1 MPU region has been granted full access.
 */
/* USER CODE END Header */

#include "boot_dfu.h"
#include "main.h"           /* PW_Pin / PW_GPIO_Port, ENC_SW_Pin / ENC_SW_GPIO_Port */
#include "stm32h7xx_hal.h"
#include "lcd_bus_fmc.h"    /* LCD_Clear, LCD_W, LCD_H */
#include "lcd_render.h"     /* AA fonts, LCD_DrawTextDirect (FillRect, no line buffer) */

/* ── STM32H750VB ROM bootloader base ──────────────────────────────────────────
 * System memory for STM32H750/H742/H743: 0x1FF09800.
 * Verify against ST AN2606 Table 8 when targeting a different H7 variant.
 */
#define DFU_BOOTLOADER_ADDR  0x1FF09800UL

/* Text is drawn with LCD_DrawTextDirect: glyph data is const in internal
 * flash and every pixel run goes out through LCD_FillRect, so nothing here
 * touches the DMA_SRAM line buffer (MPU region not yet opened on this path). */
static void draw_str_centered(const char *str, uint16_t y,
                              const AAFont_t *f, uint16_t fg)
{
    uint16_t w = LCD_TextWidth(str, f);
    uint16_t x = (w < LCD_W) ? (uint16_t)((LCD_W - w) / 2U) : 0U;
    LCD_DrawTextDirect(x, y, str, f, fg, 0x0000U);
}

/* ── Public API ───────────────────────────────────────────────────────────── */

bool boot_dfu_requested(void)
{
    /* Both pins have PULLUP; active-low → pressed == GPIO_PIN_RESET */
    return (HAL_GPIO_ReadPin(PW_GPIO_Port,     PW_Pin)     == GPIO_PIN_RESET) &&
           (HAL_GPIO_ReadPin(ENC_SW_GPIO_Port, ENC_SW_Pin) == GPIO_PIN_RESET);
}

void ui_show_dfu_screen(void)
{
    /* Black background */
    LCD_Clear(0x0000U);

    /* Layout (cells): "DFU" AA_Huge 56 + 6 + AA_Med 16 + 10 + AA_Med 16 */
    const uint16_t block_h = (uint16_t)(AA_Huge.height + 6U + AA_Med.height + 10U + AA_Med.height);
    const uint16_t title_y = (uint16_t)((LCD_H - block_h) / 2U);
    const uint16_t sub_y   = (uint16_t)(title_y + AA_Huge.height + 6U);
    const uint16_t hint_y  = (uint16_t)(sub_y + AA_Med.height + 10U);

    draw_str_centered("DFU",              title_y, &AA_Huge, 0xFFFFU); /* white */
    draw_str_centered("USB FIRMWARE UPDATE", sub_y, &AA_Med,  0xFFFFU); /* white */
    draw_str_centered("Connect to PC...", hint_y,  &AA_Med,  0x07FFU); /* cyan  */
}

void boot_enter_dfu(void)
{
    /* ── Signal ROM-bootloader intent via backup register + system reset ─────
     * A direct application-context jump requires manually undoing all clock
     * and peripheral state (HAL_RCC_DeInit, cache flush, etc.).  If any clock
     * is not in the exact state the ROM bootloader expects, USB DFU will not
     * enumerate — HAL_RCC_DeInit() disables HSI48 and PLLs, and there is no
     * guarantee the ROM bootloader re-enables them before trying to start USB.
     *
     * Reliable approach: write a magic value to RTC_BKP0R (a backup-domain
     * register that survives NVIC_SystemReset), then reset.  The early check
     * in main() [USER CODE BEGIN Init] detects the magic and jumps to the ROM
     * bootloader while the system is still in hardware-reset state — HSI 64 MHz,
     * no PLLs, no peripheral clocks, caches flushed+disabled.  The ROM
     * bootloader then initialises its own clocks and USB stack cleanly.       */
    /* Blank screen before reset.  NVIC_SystemReset() resets the FMC peripheral;
     * the brief bus transition can corrupt the frame buffer with garbage pixels.
     * Filling black first leaves the display cleanly off during DFU.           */
    LCD_Clear(0x0000U);

    __disable_irq();
    SysTick->CTRL = 0U;

    /* Enable RTC APB interface clock and backup-domain write access */
    SET_BIT(RCC->APB4ENR, RCC_APB4ENR_RTCAPBEN);
    SET_BIT(PWR->CR1, PWR_CR1_DBP);
    __DSB();

    RTC->BKP0R = 0xB007DEADUL;  /* magic; checked in main() USER CODE Init */
    __DSB();

    NVIC_SystemReset();  /* backup domain is preserved through system reset */
    while(1) {}          /* never reached */
}
