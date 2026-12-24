/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    bpf_lpf.h
  * @brief   Band-Pass Filter (4× SN74CBT3253 via 74AHC595) + Low-Pass Filter
  *          (74HC238) Driver
  *
  *  ── BPF (4× SN74CBT3253 dual 4:1 FET mux, 2 banks of {QSD-side, ant-side}
  *         pair, driven by one 74AHC595 shift register — NOT direct GPIO) ──
  *  PA5 CTL_SCK   – 595 shift clock (SRCLK) — shared control bus, ctl_bus.h
  *  PA6 CTL_SDO   – 595 serial data in (SER) — shared control bus
  *  PC4 BPF_RCLK  – 595 storage-register latch (pulse HIGH then LOW to commit)
  *  PC5 BPF_OE    – 595 chip output-enable, active-LOW. Tri-states Q0..Q7
  *                  (all mux OE pins float) when HIGH. Pull-ups on the 3253
  *                  OE nets hold every mux side OFF while floating, so this
  *                  pin must be driven HIGH by the time the MCU takes over
  *                  and must stay HIGH until the first valid word has been
  *                  shifted + latched — see BPF_LPF_Init().
  *
  *  595 output bit → function (see bpf_lpf.c bpf595_shift() / BPF595_BIT_*).
  *  NOTE: the BPF signals start at QB, not QA (QA is left unconnected on
  *  the PCB), AND S0 is swapped with OE_1.1 — the mapping is
  *  not sequential, read it off the table:
  *    QA (bit0) = unused (not connected)
  *    QB (bit1) = OE_1.1 — bank A (chip pair 1) RX side enable, active-LOW
  *    QC (bit2) = S1   — filter channel select bit 1, shared by all 4 chips
  *    QD (bit3) = S0   — filter channel select bit 0, shared by all 4 chips
  *    QE (bit4) = OE_1.2 — bank A (chip pair 1) TX side enable, active-LOW
  *    QF (bit5) = OE_2.1 — bank B (chip pair 2) RX side enable, active-LOW
  *    QG (bit6) = OE_2.2 — bank B (chip pair 2) TX side enable, active-LOW
  *    QH (bit7) = QSE_OE — TX QSE mixer (U19 1OE/2OE) enable, active-LOW;
  *                LOW only in RF_MODE_TX. In RX the shared LO keeps clocking
  *                the QSE while the codec DAC feeds it RX audio (same line-out
  *                as the headphone) — enabled, it would re-modulate that audio
  *                onto the RX frequency (RF feedback + emission). Needs a 10k
  *                pull-up to 3V3 for the boot Hi-Z window. QH' unused.
  *  Exactly one of OE_1.1/OE_1.2/OE_2.1/OE_2.2 may be LOW at a time — never
  *  two at once (would join TX/RX paths, or join bank A/B, through the
  *  filters). BPF_Set() enforces this with a break-before-make shift+latch.
  *
  *  code = (bank << 2) | (S1 << 1) | S0 — 7 of 8 populated.
  *  FST3253 truth table: S1S0 = 00 → B1 (pin 6/10), 01 → B2, 10 → B3,
  *  11 → B4 (pin 3/13).  On the PCB the filter nets run the OTHER way
  *  (U12/U14: 1B4 = IN_B1 … 1B1 = IN_B4; U13/U15: 1B4 = IN_B7, 1B2 = IN_B5,
  *  1B1 left open), so the codes are NOT sequential — 2026-12-10 remap,
  *  before that 20m selected the open bank-B B1 pin and bank A ran reversed.
  *  Filter values: BPF page, computed 2026-12-10 (passband = firmware
  *  crossover range of BPF_FilterForFreq()):
  *   IN_B1  code 3  bank A S1S0=11 — 1.5-2.45 MHz  (160m)
  *   IN_B2  code 2  bank A S1S0=10 — 2.45-4.55 MHz (80m)
  *   IN_B3  code 1  bank A S1S0=01 — 4.55-7.5 MHz  (60m, 40m)
  *   IN_B4  code 0  bank A S1S0=00 — 7.5-11.6 MHz  (30m)
  *   IN_B5  code 5  bank B S1S0=01 — 11.6-14.8 MHz (20m)
  *   IN_B6  code 6  bank B S1S0=10 — 14.8-20.5 MHz (17m)
  *   IN_B7  code 7  bank B S1S0=11 — 20.5-32 MHz   (15m, 12m, 10m)
  *   —      code 4  bank B S1S0=00 — B1 pins open (spare, never selected)
  *
  *  ── LPF (74HC238 3-to-8 Decoder) ────────────────────────
  *  PC0 LPF_A0, PC1 LPF_A1, PB5 LPF_A2 – decoder address (A2:A1:A0)
  *  NOTE (PA_PCB 2026-12-23): nets LPF_A0/LPF_A2 are crossed at U400 —
  *  LPF_A0 drives decoder A2, LPF_A2 drives A0; set_lpf_ch() swaps bit0/bit2.
  *  Decoder enable pins E1/E2/E3 are hardwired on PCB (always enabled).
  *  Enum value = decoder address: (uint8_t)lpf_band_t → A2:A1:A0 directly.
  *
  *  PA_BOARD (2026-12-03): 6 × 7-pole Chebyshev, one G6K-2F DPDT relay per
  *  filter (NC poles short the idle filter ends to GND), driven by ULN2003A.
  *  Y→relay order follows the PA_PCB layout (2026-12-03 remap for planar
  *  routing of the ULN2003 outputs), NOT the filter order:
  *  A2:A1:A0 = 000 → Y0  LPF_12_10M  — fc 31 MHz   (12m/10m)  K406
  *  A2:A1:A0 = 001 → Y1  LPF_60_40M  — fc 7.8 MHz  (60m/40m)  K403
  *  A2:A1:A0 = 010 → Y2  LPF_80M     — fc 4.3 MHz  (80m)      K402
  *  A2:A1:A0 = 011 → Y3  LPF_160M    — fc 2.3 MHz  (160m)     K401
  *  A2:A1:A0 = 100 → Y4  LPF_30_20M  — fc 16 MHz   (30m/20m)  K404
  *  A2:A1:A0 = 101 → Y5  LPF_17_15M  — fc 22.5 MHz (17m/15m)  K405
  *  A2:A1:A0 = 110 → Y6  (unused, unconnected)
  *  A2:A1:A0 = 111 → Y7  LPF_OFF    — all relay coils released
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __BPF_LPF_H
#define __BPF_LPF_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

/* Exported defines ----------------------------------------------------------*/

/* Band indices (khớp với SDR_State_t.band_idx) */
#define BAND_160M    0U
#define BAND_80M     1U
#define BAND_60M     2U
#define BAND_40M     3U
#define BAND_30M     4U
#define BAND_20M     5U
#define BAND_17M     6U
#define BAND_15M     7U
#define BAND_12M     8U
#define BAND_10M     9U
/* 6m removed: LO ×4 architecture caps CLK0 at 150 MHz → LO ≤ 37.5 MHz
 * (SI5351_CalcMSDiv ms_div ≥ 6).  EEPROM BandCalBlock_t keeps 11 slots
 * (BAND_CAL_SLOTS in w25q.h) so stored per-band cal stays valid. */
#define BAND_COUNT   10U

/* Band frequency edges (Hz) */
static const uint32_t BAND_FREQ_MIN[BAND_COUNT] = {
  1800000UL,  3500000UL,  5330000UL,  7000000UL, 10100000UL,
 14000000UL, 18068000UL, 21000000UL, 24890000UL, 28000000UL
};
static const uint32_t BAND_FREQ_MAX[BAND_COUNT] = {
  2000000UL,  4000000UL,  5410000UL,  7300000UL, 10150000UL,
 14350000UL, 18168000UL, 21450000UL, 24990000UL, 29700000UL
};

/* ── RF mode / filter enums ─────────────────────────────── */

/* bpf_filter_t value = (bank << 2) | (S1 << 1) | S0 — NOT sequential, the
 * PCB wires the mux B pins in reverse; see the header table above. Code 4
 * (bank B, B1) is an open pin. */
typedef enum {
  BPF_160M   = 3U,   /* IN_B1 bankA S1=1 S0=1 — 1.5-2.45 MHz  (160m) */
  BPF_80M    = 2U,   /* IN_B2 bankA S1=1 S0=0 — 2.45-4.55 MHz (80m)  */
  BPF_40M    = 1U,   /* IN_B3 bankA S1=0 S0=1 — 4.55-7.5 MHz  (60m, 40m) */
  BPF_30M    = 0U,   /* IN_B4 bankA S1=0 S0=0 — 7.5-11.6 MHz  (30m)  */
  BPF_20M    = 5U,   /* IN_B5 bankB S1=0 S0=1 — 11.6-14.8 MHz (20m)  */
  BPF_17M    = 6U,   /* IN_B6 bankB S1=1 S0=0 — 14.8-20.5 MHz (17m)  */
  BPF_15_10M = 7U,   /* IN_B7 bankB S1=1 S0=1 — 20.5-32 MHz (15m, 12m, 10m) */
} bpf_filter_t;

typedef enum {
  RF_MODE_RX = 0U,    /* enables the bank's side-1 (RX) OE, active-LOW */
  RF_MODE_TX = 1U,    /* enables the bank's side-2 (TX) OE, active-LOW */
} rf_mode_t;

/* ── LPF decoder band enum ──────────────────────────────────
 * Enum value = 74HC238 address (A2:A1:A0) written to MCU GPIO.
 * Cast to uint8_t to get the 3-bit decoder address directly.
 * Y6 is unused/unconnected on the PA board.
 * LPF_OFF selects Y7 (unconnected) — all relay coils released.
 * NOTE: the LPF sits in the RX path too (T/R relay), so LPF_OFF = RX deaf. */
typedef enum {
  LPF_160M   = 3U,   /* A2:A1:A0=011 → Y3 — fc 2.3 MHz  (160m)      */
  LPF_80M    = 2U,   /* A2:A1:A0=010 → Y2 — fc 4.3 MHz  (80m)       */
  LPF_60_40M = 1U,   /* A2:A1:A0=001 → Y1 — fc 7.8 MHz  (60m/40m)   */
  LPF_30_20M = 4U,   /* A2:A1:A0=100 → Y4 — fc 16 MHz   (30m/20m)   */
  LPF_17_15M = 5U,   /* A2:A1:A0=101 → Y5 — fc 22.5 MHz (17m/15m)   */
  LPF_12_10M = 0U,   /* A2:A1:A0=000 → Y0 — fc 31 MHz   (12m/10m)   */
  LPF_OFF    = 7U,   /* A2:A1:A0=111 → Y7 — all relays released     */
} lpf_band_t;

/* Exported functions prototypes ---------------------------------------------*/

/**
  * @brief  Initialise BPF and LPF GPIO, and bring up the 595 shift chain.
  *         Default: RF_MODE_RX, BPF_160M filter.
  *         Shifts the RX/filter-0 word into the 595 storage register while
  *         BPF_OE is still HIGH (595 outputs Hi-Z), then pulls BPF_OE LOW —
  *         the 3253 mux sides never see anything but the intended word.
  *         T_R_SW=LOW.
  */
void BPF_LPF_Init(void);

/**
  * @brief  Central BPF mux control — the ONLY place the 595 word is built
  *         and shifted out.
  *
  *  Break-before-make sequence, done as two shift+latch cycles:
  *   1. Shift+latch a word with all 4 OE bits HIGH — every mux side off,
  *      filters isolated (bank A and bank B, RX and TX, all disabled).
  *   2. Shift+latch a word with S1:S0 set for the requested filter and
  *      exactly one OE bit LOW (the bank/side being requested).
  *  No settle delay needed between the two latches — CBT3253 FET switches
  *  in nanoseconds and the 595 storage register updates atomically on RCLK.
  *
  * @param  mode    RF_MODE_TX or RF_MODE_RX
  * @param  filter  BPF_160M / BPF_80M / BPF_40M / BPF_30M / BPF_20M /
  *                 BPF_17M / BPF_15_10M
  */
void BPF_Set(rf_mode_t mode, bpf_filter_t filter);

/**
  * @brief  Switch RF mode, keep current filter.
  *         Calls BPF_Set() with the cached filter value.
  */
void BPF_SetMode(rf_mode_t mode);

/**
  * @brief  Select filter for current RF mode from band index.
  *         Maps band_idx → bpf_filter_t, then calls BPF_Set().
  * @param  band_idx  0..BAND_COUNT-1
  */
void BPF_SetBand(uint8_t band_idx);

/**
  * @brief  Central LPF relay control — the ONLY place A0/A1/A2 are written.
  *
  *  Glitch-free sequence (encoder enable pins hardwired, always active):
  *   1. Write A2:A1:A0 = 111 → Y7 (LPF_OFF, unconnected) — all coils released.
  *   2. HAL_Delay(1 ms) — relay armature release time.
  *   3. Write target address → energise exactly one relay coil (or stay at Y7).
  *
  *  Going via Y7 prevents multi-bit address transitions from briefly
  *  energising an intermediate relay during GPIO bit updates.
  *
  *  No-op if the requested band is already active (cached state).
  *  Called from main-loop context only — HAL_Delay() is safe here.
  *
  * @param  band  lpf_band_t value; enum value == decoder A2:A1:A0 address
  */
void LPF_Set(lpf_band_t band);

/**
  * @brief  Select LPF from band index.
  *         Maps band_idx → lpf_band_t, then calls LPF_Set().
  * @param  band_idx  0..BAND_COUNT-1
  */
void LPF_SetBand(uint8_t band_idx);

/**
  * @brief  Select BPF + LPF from frequency (general coverage).
  *
  *  Picks filters by frequency, not by ham band, so a receive frequency
  *  between bands (SWBC, utility, MW…) gets a BPF that covers it and the
  *  LPF with the lowest cutoff still above it — the LPF sits in the RX path
  *  (T/R relay), so keeping the previous band's LPF would deafen anything
  *  above its fc.  Inside a ham band the result equals bpf_map/lpf_map.
  *  BPF keeps the current RF mode; nothing is re-latched / no relay cycles
  *  when the selection is unchanged (safe to call on every tuning step).
  *  Ignored while the BPF is in TX: no filter relay may switch under RF, and
  *  in split the TX filters belong to the TX VFO, not freq_hz.  The RX
  *  selection is re-derived on the TX→RX release (csdr_finish_rx_hw).
  * @param  freq_hz  Listening (RX) or carrier (TX) frequency in Hz
  */
void BPF_LPF_SetFrequency(uint32_t freq_hz);

/**
  * @brief  Select RF mode + BPF + LPF for freq_hz in one go (T/R transitions).
  *         Unlike BPF_LPF_SetFrequency this is NOT blocked while in TX: the
  *         caller (csdr_apply_tx / csdr_finish_rx_hw) guarantees no RF is on
  *         the relays — call it BEFORE T/R closes (RX→TX) or AFTER the drain
  *         released T/R (TX→RX).
  * @retval true if the LPF relay actually changed (caller must allow the
  *         relay operate time before RF is applied through it).
  */
bool BPF_LPF_Select(rf_mode_t mode, uint32_t freq_hz);

/** @brief  BPF channel whose passband covers freq_hz (nearest at the ends). */
bpf_filter_t BPF_FilterForFreq(uint32_t freq_hz);

/** @brief  LPF with the lowest cutoff that still passes freq_hz. */
lpf_band_t LPF_FilterForFreq(uint32_t freq_hz);

/**
  * @brief  Lấy band index từ tần số.
  * @retval 0xFF nếu không thuộc band nào
  */
uint8_t BPF_FreqToBand(uint32_t freq_hz);

/**
  * @brief  Ánh xạ band index → tần số mặc định của band đó.
  */
uint32_t BPF_BandToFreq(uint8_t band_idx);

/**
  * @brief  Band lên/xuống với wrap-around.
  */
uint8_t BPF_BandUp(uint8_t current);
uint8_t BPF_BandDown(uint8_t current);

/**
  * @brief  Return short band name string (e.g. "20m").
  * @retval Pointer to a static string; "??m" for out-of-range index.
  */
const char *BPF_BandName(uint8_t idx);

#ifdef __cplusplus
}
#endif
#endif /* __BPF_LPF_H */
