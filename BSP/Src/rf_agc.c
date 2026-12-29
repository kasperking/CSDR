/* USER CODE BEGIN Header */
/**
  * @file rf_agc.c
  * @brief RF Front-end AGC — PE4302 digital step attenuator control loop.
  *
  * Strategy (HF SDR overload protection):
  *
  *   This module controls the PE4302 RF attenuator placed before the QSD
  *   mixer to prevent ADC saturation from strong nearby signals.  It is
  *   intentionally conservative: it reacts to sustained overload, not to
  *   momentary peaks, and releases slowly to avoid audible pumping on
  *   band-noise variations and CW QSB.
  *
  *   The DSP audio AGC in sdr_dsp.c operates independently after the ADC
  *   and is not modified by this module.
  *
  * Signal measurement:
  *   Raw ADC samples, collected by DSP_Process and taken once per update with
  *   DSP_TakeAdcLevel().  Until 2026-12-29 this used signal_power_db, which is
  *   measured after the channel filter: a strong station next to the passband
  *   clipped the ADC without the attenuator ever moving.
  *
  * Timing: see rf_agc.h.  Called from CSDR_Loop, never from ISR.
  *
  * Manual override:
  *   Any CAT or menu-driven manual att change calls RFAGC_NotifyManual(),
  *   which freezes the feedback loop for RFAGC_MANUAL_COOLDOWN_MS (5 s).
  */
/* USER CODE END Header */

#include "rf_agc.h"
#include "pe4302.h"          /* PE4302_MAX_ATTN_X2 */
#include "stm32h7xx_hal.h"   /* HAL_GetTick */

RF_AGC_t g_rfagc;

void RFAGC_Init(RF_AGC_t *agc)
{
    *agc = (RF_AGC_t){ 0 };
}

uint8_t RFAGC_Update(RF_AGC_t *agc, const DSP_AdcLevel_t *lvl, bool tx_mode)
{
    uint32_t now = HAL_GetTick();

    /* TX, and the T/R switching transient that follows it */
    if (tx_mode) {
        agc->t_last_tx_ms = now;
        agc->overload     = false;
        return RFAGC_NO_CHANGE;
    }
    if ((now - agc->t_last_tx_ms) < RFAGC_TX_BLANK_MS) return RFAGC_NO_CHANGE;
    if (lvl->samples == 0U) return RFAGC_NO_CHANGE;   /* no DSP block in this window */

    /* Overload flag - independent of the enable switch and the cooldown */
    if (lvl->clip >= RFAGC_MIN_CLIP) {
        agc->overload       = true;
        agc->t_last_clip_ms = now;
    } else if (agc->overload && (now - agc->t_last_clip_ms) >= RFAGC_OVL_HOLD_MS) {
        agc->overload = false;
    }

    if (!agc->enabled) return RFAGC_NO_CHANGE;
    if ((now - agc->t_manual_ms) < RFAGC_MANUAL_COOLDOWN_MS) return RFAGC_NO_CHANGE;
    if (agc->settle > 0U) { agc->settle--; return RFAGC_NO_CHANGE; }

    uint8_t new_x2 = agc->target_x2;

    if (lvl->hot >= RFAGC_MIN_HOT) {
        /* Attack */
        uint16_t step = (lvl->clip >= RFAGC_MIN_HOT) ? RFAGC_CLIP_STEP_X2
                                                     : RFAGC_ATTACK_STEP_X2;
        uint16_t next = (uint16_t)(new_x2 + step);
        new_x2 = (next > (uint16_t)PE4302_MAX_ATTN_X2) ? PE4302_MAX_ATTN_X2
                                                       : (uint8_t)next;
        agc->t_last_strong_ms = now;
        agc->settle           = 1U;
    } else if (lvl->peak >= RFAGC_RELEASE_COUNTS) {
        /* Hysteresis band: hold the attenuation and restart the hold timer */
        agc->t_last_strong_ms = now;
    } else if (new_x2 > 0U &&
               (now - agc->t_last_strong_ms)  >= RFAGC_RELEASE_HOLD_MS &&
               (now - agc->t_last_release_ms) >= RFAGC_RELEASE_PERIOD_MS) {
        new_x2 = (new_x2 <= RFAGC_RELEASE_STEP_X2)
                   ? 0U
                   : (uint8_t)(new_x2 - RFAGC_RELEASE_STEP_X2);
        agc->t_last_release_ms = now;
    }

    if (new_x2 == agc->target_x2) return RFAGC_NO_CHANGE;
    agc->target_x2 = new_x2;
    return new_x2;
}

void RFAGC_NotifyManual(RF_AGC_t *agc, uint8_t att_x2)
{
    agc->target_x2        = att_x2;
    agc->t_manual_ms      = HAL_GetTick();  /* start cooldown */
}

void RFAGC_SetEnabled(RF_AGC_t *agc, bool en, uint8_t current_att_x2)
{
    if (en && !agc->enabled) {
        /* Sync target to current hardware value so the first update
         * does not apply a step change from a stale tracked value. */
        agc->target_x2        = current_att_x2;
        agc->t_last_strong_ms = HAL_GetTick();
        agc->settle           = 0U;
    }
    agc->enabled = en;
}
