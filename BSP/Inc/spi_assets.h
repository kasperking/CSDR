/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    spi_assets.h
  * @brief   SPI flash asset loader — moves large const tables from internal
  *          flash to W25Q SPI NOR, loading them into AXI-SRAM at boot.
  *
  *  Asset map (mirrors FLASH_ADDR_* in w25q.h):
  *   SPI_ASSET_FFT_TWIDDLE @ 0x060000  zone 16KB  twiddleCoef_512[1024] (4096 B)
  *   SPI_ASSET_FFT_BITREV  @ 0x064000  zone 16KB  armBitRevIndexTable512[448] (896 B)
  *
  *  (Fonts are anti-aliased and compiled in — lcd_render.c / aa_font_data.h;
  *   the old 0x058000 font zone is no longer read.)
  *
  *  Fallback flag (set to 0 once SPI flash is programmed to reclaim space):
  *   SPI_ASSETS_FFT_FALLBACK   — keep arm_cfft_sR_f32_len512 in internal flash
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __SPI_ASSETS_H
#define __SPI_ASSETS_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32h7xx_hal.h"
#include "w25q.h"
#include <stdint.h>
#include <stdbool.h>

/* ── Asset IDs ─────────────────────────────────────────────────────────── */
typedef enum {
    SPI_ASSET_FFT_TWIDDLE = 0,   /* twiddleCoef_512[1024] float32         */
    SPI_ASSET_FFT_BITREV  = 1,   /* armBitRevIndexTable512[448] uint16_t  */
    SPI_ASSET_COUNT
} SpiAssetId_t;

/* ── FFT table sizes ────────────────────────────────────────────────────── */
#define SPI_FFT_TWIDDLE_LEN    1024U
#define SPI_FFT_BITREV_LEN     448U
#define SPI_FFT_TWIDDLE_SIZE   (SPI_FFT_TWIDDLE_LEN * 4U)  /* 4096 bytes */
#define SPI_FFT_BITREV_SIZE    (SPI_FFT_BITREV_LEN  * 2U)  /*  896 bytes */

/* ── Fallback compile-time gates ────────────────────────────────────────── *
 * 1 = keep embedded fallback in internal flash (safe while SPI not yet     *
 *     programmed).  Set to 0 after write-assets to reclaim ~5 KB.          */
#ifndef SPI_ASSETS_FFT_FALLBACK
#  define SPI_ASSETS_FFT_FALLBACK   1
#endif

/* ── API ────────────────────────────────────────────────────────────────── */

/**
 * Load all assets from SPI flash into RAM buffers.
 * Skips sectors whose first 4 bytes are 0xFFFFFFFF (not yet programmed).
 * Call after W25Q_Init(), before DSP_Init().
 */
HAL_StatusTypeDef SPI_Assets_LoadAll(W25Q_Handle_t *dev);

/** Returns true if asset was successfully loaded from SPI flash. */
bool              SPI_Assets_IsLoaded(SpiAssetId_t id);

/** Returns pointer to RAM buffer for a loaded asset, NULL if not loaded. */
void             *SPI_Assets_GetBuf(SpiAssetId_t id);

/* ── Debug diagnostics ──────────────────────────────────────────────────── *
 * Inspect in debugger after SPI_Assets_LoadAll() returns:                   *
 *   dbg_spi_assets_loaded   bitmask — bit N set = asset N loaded OK         *
 *   dbg_spi_assets_probe[N] probe word read from sector N                   *
 *     0xFFFFFFFF = blank (write-assets not yet run)                         *
 *     0xDEAD0000 = SPI read error during probe                              */
extern uint32_t dbg_spi_assets_loaded;
extern uint32_t dbg_spi_assets_probe[SPI_ASSET_COUNT];

#ifdef __cplusplus
}
#endif
#endif /* __SPI_ASSETS_H */
