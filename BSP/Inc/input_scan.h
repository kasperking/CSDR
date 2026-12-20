/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    input_scan.h
  * @brief   Centralized input scan – PCA9555 managed path
  *
  *  Architecture:
  *    - Encoder (ENC_SW, TIM4 quadrature on PD12/PD13): direct MCU, handled by encoder.c
  *    - All function buttons: PCA9555 on I2C2, managed here
  *
  *  Call order each main loop iteration:
  *    Input_Scan()           <- refresh g_pca9555_raw from PCA9555 once
  *    csdr_handle_encoder()  <- reads TIM4 + ENC_SW direct GPIO
  *    csdr_handle_keys()     <- calls Key_Poll() which reads g_pca9555_raw
  *
  *  Input_F4_IsPressed() does a live I2C read and is used only by the
  *  blocking sweep-abort loops in sdr_scan.c.
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __INPUT_SCAN_H
#define __INPUT_SCAN_H

/* 0 = PCA9555 not installed; all expander I/O is disabled at compile time */
#define HAS_PCA9555  1

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32h7xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

/* ── PCA9555 configuration ──────────────────────────────────────────────── */

/* I2C address: A0=A1=A2=GND → 7-bit 0x20 → 8-bit HAL 0x40 */
#define INPUT_PCA9555_ADDR   0x40U

/* INT pin: PB15, active-LOW, falling edge → EXTI15_10_IRQn (shared with PA_OC_ALERT PB13) */
#define PCA9555_INT_PIN      GPIO_PIN_15
#define PCA9555_INT_PORT     GPIOB

/* PCA9555 bit assignments (raw: P0 = bits 7:0, P1 = bits 15:8).
 * Pin map follows UI_PCB 2026-12-01 (chosen for routing, not order):
 *   P0.0 pin4 MODE, P0.1 pin5 BAND, P0.2 pin6 MENU
 *   P1.0 pin13 TUNE, P1.1 pin14 F4, P1.2 pin15 F3, P1.3 pin16 F2, P1.4 pin17 F1
 * P0.3 pin7 TP_INT (GT911 INT / addr select), P0.4 pin8 TP_RST (R17 10k
 * pull-down holds GT911 in reset while the pin is an input).
 * Unused: P0.5-P0.7 (pins 9-11), P1.5-P1.7 (pins 18-20).
 * PTT/DIT/DAH are direct MCU (PE1/PE0/PB8) — NOT on PCA9555. */
#define PCA_BIT_MODE    0U   /*!< MODE key — P0.0 */
#define PCA_BIT_BAND    1U   /*!< BAND key — P0.1 */
#define PCA_BIT_MENU    2U   /*!< MENU key — P0.2 */
#define PCA_BIT_TUNE    8U   /*!< TUNE key — P1.0 (dedicated, momentary push-to-tune) */
#define PCA_BIT_F4      9U   /*!< F4 key   — P1.1 */
#define PCA_BIT_F3     10U   /*!< F3 key   — P1.2 */
#define PCA_BIT_F2     11U   /*!< F2 key   — P1.3 */
#define PCA_BIT_F1     12U   /*!< F1 key   — P1.4 */
#define PCA_BIT_TP_INT  3U   /*!< GT911 INT — P0.3 (not a key) */
#define PCA_BIT_TP_RST  4U   /*!< GT911 RST — P0.4 (not a key, output) */

/* ── INT-driven scan ────────────────────────────────────────────────────── */

/**
  * @brief  Called from EXTI15_10_IRQHandler when PB15 (PCA9555 INT) fires.
  *         Sets a volatile flag; Input_Scan() reads PCA9555 only when set.
  */
void Input_SetIrqPending(void);

/* ── Shared state ───────────────────────────────────────────────────────── */

/**
  * @brief  Cached PCA9555 input register (Port1:Port0), updated by Input_Scan().
  *         Bit = 0 → pin low → button pressed (active-low).
  *         Bit = 1 → pin high → button released.
  *         Initialized to 0xFFFF (all released) before first scan.
  */
extern uint16_t g_pca9555_raw;
extern uint32_t dbg_pca_init_attempts;
extern uint32_t dbg_pca_timeout_count;

/* ── API ────────────────────────────────────────────────────────────────── */

void Input_Init(void);

/**
  * @brief  Read PCA9555 inputs into g_pca9555_raw.
  *         Call once per main loop before Key_Poll().
  *         On I2C error the previous value is preserved.
  */
void Input_Scan(void);

/**
  * @brief  Immediate PCA9555 read — for blocking scan-abort loops only.
  *         Bypasses the Key_t debounce state machine.
  * @retval true if F4 is currently pressed
  */
bool Input_F4_IsPressed(void);

/**
  * @brief  Drive / release port-0 pins (touch RST/INT).  For each bit in
  *         @p mask: out_en=1 → output at @p level, out_en=0 → input.
  *         Key bits are masked out.  The state is remembered and re-applied
  *         on every PCA9555 reinit.  Returns HAL_ERROR without I2C while the
  *         chip is faulted.
  */
HAL_StatusTypeDef Input_Pca_SetP0Pins(uint8_t mask, uint8_t out_en, uint8_t level);
bool     Input_PcaOk(void);
uint32_t Input_PcaInitCount(void);   /* bumps on every successful (re)init */

#ifdef __cplusplus
}
#endif
#endif /* __INPUT_SCAN_H */
