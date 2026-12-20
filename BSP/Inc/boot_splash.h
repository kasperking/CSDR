/* USER CODE BEGIN Header */
/**
  * @file    boot_splash.h
  * @brief   Boot splash screen with a live init progress bar.
  *
  *  Two looks, picked at BootSplash_Begin():
  *   - SPI-flash logo (flash_tool.py logo-upload): the user's 480×320 image,
  *     with a thin 3 px progress bar along the bottom edge.
  *   - Built-in (flash blank/absent): procedural splash drawn from Font6x8 —
  *     spectrum + waterfall motif, "CSDR" title, version, callsign, and a
  *     progress bar with the name of the init step in progress.
  *
  *  Call sequence (CSDR_Init):
  *    BootSplash_Begin(...)      after LCD_Render_Init (fonts resolved)
  *    BootSplash_Step(pct, "…")  between init stages — redraws ~20 rows only
  *    BootSplash_Finish()        BEFORE USB/SAI start: holds until the splash
  *                               has been on screen BOOT_SPLASH_MIN_MS, then
  *                               the caller draws the normal UI frame.
  *
  *  Boot-time only — never call from CSDR_Loop (blocking FMC pushes).
  */
/* USER CODE END Header */

#ifndef BOOT_SPLASH_H
#define BOOT_SPLASH_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "w25q.h"

/* Minimum time the splash stays visible (ms, measured from Begin).  Init
 * work runs underneath, so this is not added to the boot time — only the
 * remainder after init is waited out. */
#define BOOT_SPLASH_MIN_MS   1500U

/* flash/flash_ok: source of the optional logo image.
 * callsign: station call shown bottom-right ("" or NULL = hidden). */
void BootSplash_Begin(W25Q_Handle_t *flash, bool flash_ok, const char *callsign);

/* pct 0..100 (monotonic, clamped); label = current init stage (≤ 24 chars),
 * NULL keeps the previous label. */
void BootSplash_Step(uint8_t pct, const char *label);

/* Fill to 100 %, then wait out the remaining minimum display time. */
void BootSplash_Finish(void);

#ifdef __cplusplus
}
#endif

#endif /* BOOT_SPLASH_H */
