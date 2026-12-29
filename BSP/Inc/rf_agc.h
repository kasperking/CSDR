/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    rf_agc.h
  * @brief   RF Front-end AGC using PE4302 Digital Step Attenuator
  *
  *  Purpose: overload prevention and dynamic-range extension ONLY.
  *  This is NOT audio-level levelling — the DSP/audio AGC in sdr_dsp.c
  *  is separate and unchanged.
  *
  *  Signal source: raw ADC samples (DSP_TakeAdcLevel), i.e. everything inside
  *  the ADC's +/-24 kHz, NOT the post-FIR S-meter power.  A broadcast station
  *  10 kHz away overloads the ADC while being invisible after the channel
  *  filter.  Not covered: overload of the preamp/mixer by a station that is
  *  outside +/-24 kHz of the LO.
  *
  *  Attack/Release strategy (HF SDR):
  *   Attack  - 1 dB per step while the peaks pass -6 dBFS, 4 dB per step while
  *             the ADC is actually clipping
  *   Release - only after the peaks stayed below -16 dBFS for 2 s, then 5 dB/s,
  *             so speech pauses of a strong SSB station do not pump the gain
  *
  *  Manual override: any CAT/menu att change starts a cooldown period
  *  (RFAGC_MANUAL_COOLDOWN_MS) during which the RF AGC is frozen.
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __RF_AGC_H
#define __RF_AGC_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "sdr_dsp.h"   /* DSP_AdcLevel_t */

/* ── Level thresholds ───────────────────────────────────────────────────────
 *  The attack level (DSP_ADC_HOT_COUNTS, -6 dBFS) and the clip level
 *  (DSP_ADC_CLIP_COUNTS) are counted per sample in DSP_Process.  A minimum
 *  number of samples per window is required so a single click or static crash
 *  does not step the attenuator.
 *  The 10 dB between attack and release is larger than the 6 dB peak swing of
 *  a 100 % modulated AM carrier plus one attack step. */
#define RFAGC_RELEASE_COUNTS    5193U      /* -16 dBFS peak: below = may release */
#define RFAGC_MIN_HOT           8U         /* hot samples per window to attack   */
#define RFAGC_MIN_CLIP          2U         /* clipped samples to flag overload   */

/* ── Step sizes (PE4302 register units: 1 unit = 0.5 dB) ─────────────────── */
#define RFAGC_ATTACK_STEP_X2    2U         /* 1.0 dB: peaks above -6 dBFS */
#define RFAGC_CLIP_STEP_X2      8U         /* 4.0 dB: ADC clipping        */
#define RFAGC_RELEASE_STEP_X2   1U         /* 0.5 dB                      */

/* ── Timing ─────────────────────────────────────────────────────────────────
 *  After an attack step one window is skipped: it still holds samples taken
 *  before the attenuator moved.  Attack is therefore one step per 40 ms. */
#define RFAGC_INTERVAL_MS       20U        /* update period / level window (ms)  */
#define RFAGC_RELEASE_HOLD_MS   2000U      /* quiet time before the first release */
#define RFAGC_RELEASE_PERIOD_MS 100U       /* one release step per 100 ms        */
#define RFAGC_TX_BLANK_MS       100U       /* ignore the ADC after TX -> RX      */
#define RFAGC_OVL_HOLD_MS       1000U      /* overload flag stays this long      */

/* ── Manual-override cooldown ───────────────────────────────────────────────
 *  After any CAT/menu manual att change the RF AGC freezes for this duration
 *  so the user's setting is respected without fighting the feedback loop. */
#define RFAGC_MANUAL_COOLDOWN_MS  5000U    /* 5 seconds                         */

/* ── Return sentinel ────────────────────────────────────────────────────────
 *  RFAGC_Update returns this when attenuation is unchanged (no SPI write). */
#define RFAGC_NO_CHANGE         0xFFU

/* ── State ──────────────────────────────────────────────────────────────────*/
typedef struct {
    bool     enabled;            /*!< RF AGC active flag                       */
    bool     overload;           /*!< ADC clipped recently; valid even when the
                                      RF AGC is off (header OVL tag)           */
    uint8_t  target_x2;          /*!< Tracked PE4302 register value (0-63)     */
    uint8_t  settle;             /*!< Windows still to skip after an attack    */
    uint32_t t_last_strong_ms;   /*!< Last window at or above the release level */
    uint32_t t_last_release_ms;  /*!< Last release step                        */
    uint32_t t_last_clip_ms;     /*!< Last window with clipping                */
    uint32_t t_last_tx_ms;       /*!< Last update made while transmitting      */
    uint32_t t_manual_ms;        /*!< Tick of last manual override             */
} RF_AGC_t;

extern RF_AGC_t g_rfagc;

/* ── API ─────────────────────────────────────────────────────────────────── */

/** Initialise RF AGC state. Call once in CSDR_Init after PE4302_Init. */
void    RFAGC_Init(RF_AGC_t *agc);

/**
  * @brief  Main update - call from CSDR_Loop every RFAGC_INTERVAL_MS, in RX and
  *         in TX (TX only arms the blanking).  Never call from an ISR.
  * @param  lvl      ADC level window from DSP_TakeAdcLevel()
  * @param  tx_mode  True when transmitting - freezes AGC during TX
  * @return New att_x2 value (0-63) if attenuation changed, RFAGC_NO_CHANGE
  *         if unchanged.  Caller writes the returned value to PE4302_SetAttn_Raw.
  */
uint8_t RFAGC_Update(RF_AGC_t *agc, const DSP_AdcLevel_t *lvl, bool tx_mode);

/**
  * @brief  Notify RF AGC that a manual attenuation change was applied.
  *         Syncs internal tracked value and starts the manual-override cooldown.
  *         Call whenever CAT/menu sets g_sdr.att_db directly.
  * @param  att_x2  New PE4302 register value (= att_dB × 2)
  */
void    RFAGC_NotifyManual(RF_AGC_t *agc, uint8_t att_x2);

/**
  * @brief  Enable or disable RF AGC.
  *         On disable, syncs tracked target to current hardware value so
  *         re-enabling starts smoothly without a step change.
  * @param  current_att_x2  Current PE4302 register value (g_att.current_atten_x2)
  */
void    RFAGC_SetEnabled(RF_AGC_t *agc, bool en, uint8_t current_att_x2);

#ifdef __cplusplus
}
#endif
#endif /* __RF_AGC_H */
