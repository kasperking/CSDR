/* USER CODE BEGIN Header */
/**
  * @file  pa_protect.c
  * @brief Centralized PA Protection Manager.
  *        See pa_protect.h for architecture and integration notes.
  *
  *  Sensor pipeline:
  *    INA226 current (PA_OC_ReadCurrent)
  *    NTC temperature (g_analog.temp_c, °C×10)
  *    SWR bridge      (g_analog.swr_prot_x100, SWR×100, no leak subtraction)
  *    → IIR filter → threshold comparison → state machine → drive limit
  *
  *  Foldback steps (k_drive_pct[]):
  *    step 0 → 100%  (NORMAL)
  *    step 1 →  75%  (FOLDBACK entry)
  *    step 2 →  50%  (FOLDBACK sustained)
  *    step 3 →  25%  (LIMIT)
  *    TRIP/COOLDOWN → 0% drive, gate bias off (csdr_apply_tx); with PTT still
  *    held it resumes at step 3 and climbs
  *
  *  Timing:
  *    Called every 20 ms from CSDR_Loop.
  *    IIR τ: SWR/temp ≈200 ms (α=0.1), current ≈67 ms (α=0.3).
  *    100 ms TX-blanking window suppresses relay-click / ramp transients.
  *    Foldback ramps down every 1000 ms, recovers every 2000 ms.
  */
/* USER CODE END Header */

#include "pa_protect.h"
#include "pa_overcurrent.h"   /* PA_OC_ReadCurrent(), g_pa_oc.ina_ok           */
#include "fsdr_analog.h"      /* g_analog: swr_x100 (SWR×100), temp_c (°C×10) */
#include "csdr_app.h"         /* g_sdr: tx_mode, cat_tx_dirty, display_dirty   */
#include "atu.h"              /* ATU_IsTuning()                                */
#include "hw_fault.h"         /* HW_Fault_PASensorMissing()                    */

/* ─── External ALC constants (fixed, professional-radio style) ──────────── */
/* PA0 / ADC1_INP16: external PA feedback voltage, 0-100% of ADC range.
 * Sampled every 1 ms by PA_Protect_FastAlcTick (csdr_fast_alc_tick):
 *   attack  τ ≈ 1.4 ms (α=0.5   per 1 ms sample),
 *   release τ ≈ 500 ms (α=0.002 per 1 ms sample).
 * Reduction is proportional: threshold..100% input → 100..min_drive output.
 * The drive multiplier goes straight into the DSP (g_dsp.tx.ext_alc_gain,
 * 2 ms ramp) — no csdr_apply_tx reapply.
 * HW front-end (inverting buffer, U16 MCP6001 @ VDDA 3.3 V):
 *   EXT_ALC ─ D5 SMAJ15CA ─ R107 100k ─┬─ R106 100k ─ IN−   (C144 4.7n ⏚)
 *   R108 ‖ C61 1n feedback, IN+ = GND, out ─ R109 100Ω ─ PA0 (C143 10n ⏚)
 *   Gain = −R108 / 200k.  R108 is FIXED at 51k → ADC full scale = −12.9 V,
 *   covering every amp type; the menu "ALC Input Range" (g_sdr.ext_alc_range)
 *   tells firmware the amp's ALC full-scale (−4 / −8 / −12 V) and the ADC
 *   reading is rescaled to % of THAT range (ext_alc_pct_of_range) before the
 *   threshold / proportional cut — so a −4 V amp still gets the full 30 %
 *   floor at −4 V.  Idle output ≈ 1 % of ADC (offset × noise gain 1.26 +
 *   output swing to GND) = 0.13 V-equivalent, below every threshold.
 *   If R108 is ever changed, update EXT_ALC_R108_OHM. */
#define EXT_ALC_RIN_OHM    200000.0f  /* R107 + R106                          */
#define EXT_ALC_R108_OHM    51000.0f  /* feedback resistor (fixed)            */
#define EXT_ALC_FS_MV      (3300.0f * EXT_ALC_RIN_OHM / EXT_ALC_R108_OHM)  /* 12941 */
/* Keep in sync with alc_range_strs[] (menu.c) */
static const float k_ext_alc_range_mv[3] = { 4000.0f, 8000.0f, 12000.0f };
#define ALC_THRESHOLD_PCT  10U    /* % of selected range: −0.4/−0.8/−1.2 V    */
#define ALC_MIN_DRIVE_PCT  30U    /* maximum reduction floor (30% drive left)  */
#define ALC_ALPHA_ATK      0.5f   /* Power ALC envelope attack (20 ms tick)   */
#define ALC_ALPHA_REL      0.04f  /* Power ALC envelope release (20 ms tick)  */
#define EXT_ALC_ALPHA_ATK  0.5f   /* ext ALC attack  per 1 ms sample           */
#define EXT_ALC_ALPHA_REL  0.002f /* ext ALC release per 1 ms sample           */

/* ─── Power ALC constants (tandem-match closed-loop leveling) ───────────── */
/* Forward power (g_analog.fwd_power_mw) vs target derived from pa_watts ×
 * tx_power% — the same watt figure shown in the RF Power menu.  Peak-hold
 * envelope (same attack/release profile as external ALC) feeds a slow
 * proportional corrector that trims drive to hit the target, compensating
 * band-to-band PA gain variation and supply-voltage sag.  Always active
 * when pa_watts>0 — unlike external ALC this uses hardware already
 * required for SWR protection, so there is no separate enable flag. */
#define PWR_ALC_DEADBAND      0.05f  /* ±5% of target before correcting    */
#define PWR_ALC_GAIN          8.0f   /* %-point step = err × GAIN           */
#define PWR_ALC_STEP_MAX_PCT  1.0f   /* max %-point change per 20 ms tick  */
#define PWR_ALC_MIN_PCT       50U    /* corrector floor (can't silence TX) */
#define PWR_ALC_MAX_PCT       150U   /* corrector ceiling (compensate sag) */
#define PWR_ALC_CARRIER_MW    50U    /* below this = SSB silence, hold     */

/* ─── Default threshold configuration ───────────────────────────────────── */

PA_Protect_Config_t g_pa_cfg = {
    .swr_warn         = 2.0f,
    .swr_trip         = 4.0f,
    .temp_warn_c10    = 750,     /* 75.0°C */
    .temp_trip_c10    = 900,     /* 90.0°C */
    .temp_recover_c10 = 700,     /* 70.0°C */
    .current_warn_a   = 4.5f,   /* 75% of default OC limit (6A); csdr_app re-derives from pa_oc_limit_idx */
    .current_trip_a   = 5.4f,   /* 90% of default OC limit (6A) */
    .cooldown_ms      = 30000U,  /* 30 s absolute timeout */
};

/* ─── Drive limit lookup: foldback_step → % ─────────────────────────────── */

static const uint8_t k_drive_pct[4] = { 100U, 75U, 50U, 25U };

/* ─── Internal state ─────────────────────────────────────────────────────── */

static PA_State_t s_state         = PA_STATE_NORMAL;
static PA_Fault_t s_fault         = PA_FAULT_NONE;
static uint8_t    s_drive_pct     = 100U;
static uint8_t    s_foldback_step = 0U;   /* 0=100%  1=75%  2=50%  3=25%  */
static uint32_t   s_step_ms       = 0U;   /* timestamp of last foldback step */
static uint32_t   s_cooldown_ms   = 0U;   /* HAL_GetTick() at trip event    */
static uint32_t   s_tx_start_ms   = 0U;   /* HAL_GetTick() at TX start      */

/* IIR-filtered sensor values — updated on every PA_Protect_Update() tick */
static float s_filt_swr  = 100.0f;   /* swr_x100 units; 100 = SWR 1.00    */
static float s_filt_temp = 200.0f;   /* temp_c (°C×10); 200 = 20.0°C      */
static float s_filt_curr = 0.0f;     /* amperes                            */

/* External ALC state */
static float   s_alc_env       = 0.0f;   /* fast-attack / slow-release envelope (%) */
static uint8_t s_alc_drive_pct = 100U;   /* computed continuous drive multiplier     */

/* Power ALC state (tandem-match closed loop) */
static float   s_pwr_env       = 0.0f;   /* peak-held fwd power envelope (mW)       */
static float   s_pwr_corr_pct  = 100.0f; /* continuous drive corrector (%)          */

/* ═══════════════════════════════════════════════════════════════════════════
 *  Internal helpers
 * ═══════════════════════════════════════════════════════════════════════════ */

/* External ALC only has a source when an external amp is fitted — without
 * Ext PA the PA0 input floats/reads noise and must not cut drive. */
static inline bool ext_alc_active(void)
{
    return g_sdr.ext_alc_on && g_sdr.ext_pa_on;
}

/* ADC % of full scale (−12.9 V) → % of the amp's selected ALC range.
 * May exceed 100 when the amp drives past its nominal range; the envelope
 * consumer clamps the excess. */
static inline float ext_alc_pct_of_range(float adc_pct)
{
    uint8_t r = (g_sdr.ext_alc_range <= 2U) ? g_sdr.ext_alc_range : 0U;
    return adc_pct * (EXT_ALC_FS_MV / k_ext_alc_range_mv[r]);
}

/* After a PTT Auto Tune the first SWR windows still hold the search points:
 * keep the tuner's result until a clean window is in. */
#define TUNE_SWR_HOLD_MS  250U
static bool     s_swr_hold    = false;
static uint32_t s_swr_hold_ms = 0U;

static void update_filters(void)
{
    /* swr_prot_x100: coupler REF-gain cal only, no leak subtraction —
     * never reads lower than the true SWR because of an optimistic cal. */
    float new_swr  = (float)g_analog.swr_prot_x100;
    float new_temp = (float)g_analog.temp_c;
    float new_curr = PA_OC_ReadCurrent();

    /* Cap open-antenna / no-load SWR spikes (swr_x100 = 9999 when Vf ≈ 0).
     * SWR 20:1 (2000) is well above any trip threshold; no real-world antenna
     * appears worse to the protection logic than this. */
    if (new_swr > 2000.0f) new_swr = 2000.0f;

    /* SWR and temperature: slow IIR (α=0.1) — τ ≈ 200 ms at 20 ms tick.
     * Suppresses SSB peaks, ADC noise, and relay-switching transients. */
    if (s_swr_hold && (HAL_GetTick() - s_swr_hold_ms) >= TUNE_SWR_HOLD_MS) s_swr_hold = false;
    if (!s_swr_hold)
        s_filt_swr = s_filt_swr * 0.9f + new_swr * 0.1f;
    s_filt_temp = s_filt_temp * 0.9f + new_temp  * 0.1f;

    /* Current: faster IIR (α=0.3) — τ ≈ 67 ms — for quicker soft foldback.
     * Hard overcurrent is handled independently by the INA226 hardware alert
     * in pa_overcurrent.c (< 140 µs response), so this filter can afford
     * to be slightly slower while still catching sustained overload. */
    s_filt_curr = s_filt_curr * 0.7f + new_curr  * 0.3f;
}

/* Power ALC needs a steady envelope to compare against the watt target:
 * CW (key-up samples skipped by PWR_ALC_CARRIER_MW), FM, DIGI (FT8/WSJT-X
 * single tone), TUNE.  SSB/AM PEP from the 100 ms single-sample detector
 * under-reads → the corrector would ratchet drive up into splatter. */
static bool power_alc_mode_ok(void)
{
    if (g_sdr.tune_mode) return true;
    switch (g_sdr.mode) {
        case MODE_CW: case MODE_FM: case MODE_DIGU: case MODE_DIGL: return true;
        default: return false;
    }
}

/* A PA protection sensor is dead: INA226 off the bus (no overcurrent cut-off)
 * or NTC open/shorted (temperature reading meaningless). */
static bool pa_sensor_lost(void)
{
    return g_sdr.pa_watts > 0U && (!g_pa_oc.ina_ok || g_analog.ntc_fault);
}

/* Re-apply audio gain without toggling the T/R relay.
 * Sets cat_tx_dirty → csdr_apply_tx() picks it up within the 10 ms CAT tick. */
static void request_gain_reapply(void)
{
    if (g_sdr.tx_mode) g_sdr.cat_tx_dirty = true;
}

/* Hard trip: zero drive immediately; TX UI stays up — relay stays in TX
 * position (no RF since gain=0), warning appears in INFO zone. */
static void do_trip(PA_Fault_t fault)
{
    s_fault         = fault;
    s_drive_pct     = 0U;
    s_foldback_step = 0U;
    s_cooldown_ms   = HAL_GetTick();
    s_state         = PA_STATE_TRIP;

    /* Trigger immediate gain recompute (drive_pct=0 → audio_gain=0 → silent). */
    request_gain_reapply();
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  Public API
 * ═══════════════════════════════════════════════════════════════════════════ */

void PA_Protect_Init(void)
{
    s_state         = PA_STATE_NORMAL;
    s_fault         = PA_FAULT_NONE;
    s_drive_pct     = 100U;
    s_foldback_step = 0U;
    s_step_ms       = 0U;
    s_cooldown_ms   = 0U;
    s_tx_start_ms   = 0U;
    s_pwr_env       = 0.0f;
    s_pwr_corr_pct  = 100.0f;
}

void PA_Protect_OnTxStart(void)
{
    s_tx_start_ms = HAL_GetTick();
    s_swr_hold    = false;

    /* Seed IIR filters with pre-TX readings so the state machine starts from
     * a known-good baseline rather than the cold-boot defaults.  This prevents
     * the 100 ms blanking window from hiding a genuinely bad condition that was
     * already present before TX started. */
    s_filt_swr  = (float)g_analog.swr_prot_x100;
    s_filt_temp = (float)g_analog.temp_c;
    s_filt_curr = PA_OC_ReadCurrent();

    /* Clamp seeded SWR (RX measurement may legitimately be 9999) */
    if (s_filt_swr > 2000.0f) s_filt_swr = 2000.0f;

    /* Seed ALC envelope from current PA feedback so there is no step-change
     * in drive at TX onset when ALC conditions are already non-zero. */
    s_alc_env = ext_alc_active()
                ? ext_alc_pct_of_range((float)g_analog.alc_percent) : 0.0f;

    /* Power ALC: fresh start each transmission — avoids carrying a stale
     * correction from a different band/frequency into the new TX. */
    s_pwr_env      = 0.0f;
    s_pwr_corr_pct = 100.0f;
}

void PA_Protect_OnTuneDone(uint16_t swr_x100)
{
    s_filt_swr    = (swr_x100 > 2000U) ? 2000.0f : (float)swr_x100;
    s_swr_hold    = true;
    s_swr_hold_ms = HAL_GetTick();
}

void PA_Protect_OnTxStop(void)
{
    /* Voluntary TX→RX: reset foldback so the next TX starts at full power.
     * The foldback steps are accumulated per-transmission; clearing here gives
     * the user a fresh start if they release PTT and try again after conditions
     * have improved. */
    if (s_state == PA_STATE_FOLDBACK || s_state == PA_STATE_LIMIT) {
        s_foldback_step = 0U;
        s_drive_pct     = 100U;
        s_state         = PA_STATE_NORMAL;
        s_fault         = PA_FAULT_NONE;
    }
    /* TRIP / COOLDOWN: no state change here — cooldown timer and sensor
     * values govern recovery.  (Called only on a real TX→RX transition;
     * mid-TX gain reapplies no longer reach OnTxStart/Stop.) */
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  PA_Protect_Update — call every 20 ms from CSDR_Loop
 * ═══════════════════════════════════════════════════════════════════════════ */

void PA_Protect_Update(void)
{
    uint32_t now = HAL_GetTick();

    /* Filters run unconditionally — keeps thermal/SWR state warm during RX
     * so values are accurate the instant TX starts. */
    update_filters();

    /* External ALC: moved to PA_Protect_FastAlcTick (1 ms). */

    /* ── COOLDOWN: checked regardless of TX state ───────────────────────── */
    if (s_state == PA_STATE_COOLDOWN) {
        uint32_t elapsed = now - s_cooldown_ms;
        bool     timeout = (elapsed >= g_pa_cfg.cooldown_ms);
        bool     recover = timeout;

        if (!recover) {
            if (s_fault == PA_FAULT_OVERTEMP) {
                /* Temperature fault: require temp to drop below hysteresis
                 * threshold AND a minimum dwell time to prevent oscillation. */
                bool temp_ok  = (s_filt_temp < (float)g_pa_cfg.temp_recover_c10);
                bool min_wait = (elapsed >= 5000U);
                recover = temp_ok && min_wait;
            } else {
                /* OC / SWR fault: recover when sensor values drop below 90% of
                 * the warn threshold AND a 3 s minimum has elapsed. */
                bool oc_ok  = (s_filt_curr < g_pa_cfg.current_warn_a * 0.9f);
                bool swr_ok = (s_filt_swr  < g_pa_cfg.swr_warn * 90.0f);
                recover = oc_ok && swr_ok && (elapsed >= 3000U);
            }
        }

        /* A dead sensor reads 0 A / a cold heatsink, i.e. "all clear": no
         * drive again until it is back, not even after the timeout. */
        if (pa_sensor_lost()) recover = false;

        if (recover) {
            if (g_sdr.tx_mode) {
                /* PTT still held: the cause may still be there (SWR and current
                 * read "good" only because nothing was transmitted).  Start at
                 * the lowest step and climb through the normal recovery. */
                s_state         = PA_STATE_LIMIT;
                s_foldback_step = 3U;
                s_drive_pct     = k_drive_pct[3];
                s_step_ms       = now;
                s_pwr_env       = 0.0f;
                if (s_pwr_corr_pct > 100.0f) s_pwr_corr_pct = 100.0f;
                request_gain_reapply();
            } else {
                s_state         = PA_STATE_NORMAL;
                s_fault         = PA_FAULT_NONE;
                s_drive_pct     = 100U;
                s_foldback_step = 0U;
            }
            g_sdr.display_dirty = 0xFFU;
        }
        return;
    }

    /* ── TRIP: transient state (~20 ms) — immediately advance to COOLDOWN ─ */
    if (s_state == PA_STATE_TRIP) {
        s_state = PA_STATE_COOLDOWN;
        return;
    }

    /* ── Remaining states (NORMAL / FOLDBACK / LIMIT) apply only during TX ─ */
    if (!g_sdr.tx_mode) return;

    /* 100 ms blanking window after TX start: ignore protection while relay
     * contacts settle, PA bias ramps, and SWR bridge stabilizes.
     * Filters still run above, so state is current when blanking expires. */
    if ((now - s_tx_start_ms) < 100U) return;

    /* ── Power ALC: closed-loop drive correction from tandem-match fwd power ─
     * Target = pa_watts × tx_power% (the same watt figure shown in the RF
     * Power menu).  Peak-hold envelope (fast attack / slow release, same
     * profile as external ALC) tracks SSB syllabic peaks; correction only
     * adjusts while a carrier is actually present so it holds steady
     * through speech pauses instead of drifting toward max. */
    if (g_sdr.pa_watts > 0U) {
        uint32_t target_mw = (uint32_t)g_sdr.pa_watts * 1000U
                              * (uint32_t)g_sdr.tx_power / 100U;
        if (g_sdr.tune_mode) {
            /* TUNE: nominal level is pct = min(tx_power, TUNE_POWER_PCT) of
             * full amplitude, i.e. pa_watts × (pct/100)² (50 % → 5 W on a
             * 20 W PA); csdr_apply_tx starts drive at TUNE_DRIVE_PCT(pct),
             * which lands near that on the compressed PA.  Aiming at
             * pa_watts × tx_power% instead left the corrector pinned at
             * PWR_ALC_MAX_PCT during every tune (audit 2026-12-09):
             * now it only trims band/supply gain spread around the nominal,
             * so tune power — and the ATU's FWD level — is repeatable. */
            uint32_t pct = (g_sdr.tx_power < TUNE_POWER_PCT)
                           ? (uint32_t)g_sdr.tx_power : (uint32_t)TUNE_POWER_PCT;
            target_mw = (uint32_t)g_sdr.pa_watts * 1000U * pct * pct / 10000U;
        }
        if (target_mw > 0U) {
            float meas  = (float)g_analog.fwd_power_mw;
            float alpha = (meas > s_pwr_env) ? ALC_ALPHA_ATK : ALC_ALPHA_REL;
            s_pwr_env   = s_pwr_env + alpha * (meas - s_pwr_env);

            if (!power_alc_mode_ok()) {
                /* SSB/AM: no correction (envelope still tracked for the UI).
                 * Mode switched mid-TX → drop any correction learned in a
                 * constant-envelope mode. */
                if ((uint8_t)s_pwr_corr_pct != 100U) {
                    s_pwr_corr_pct = 100.0f;
                    request_gain_reapply();
                }
            } else if (g_analog.fwd_power_mw > PWR_ALC_CARRIER_MW) {
                float err = ((float)target_mw - s_pwr_env) / (float)target_mw;
                if (err >  1.0f) err =  1.0f;
                if (err < -1.0f) err = -1.0f;
                float abs_err = (err < 0.0f) ? -err : err;
                if (abs_err > PWR_ALC_DEADBAND) {
                    float step = err * PWR_ALC_GAIN;
                    /* External-ALC precedence: while the external amp commands
                     * a drive cut (s_alc_drive_pct < 100), low forward power is
                     * intentional — boosting to "correct" it would fight the
                     * amp's ALC (raising the effective drive floor from 30 % to
                     * 30 %×150 % = 45 %).  Upward steps are blocked, the
                     * corrector holds; downward steps stay allowed since both
                     * loops then agree on reducing drive. */
                    /* Same while the protection itself has reduced drive: the
                     * corrector must not win back what foldback took. */
                    if ((s_alc_drive_pct < 100U || s_drive_pct < 100U) && step > 0.0f)
                        step = 0.0f;
                    if (step >  PWR_ALC_STEP_MAX_PCT) step =  PWR_ALC_STEP_MAX_PCT;
                    if (step < -PWR_ALC_STEP_MAX_PCT) step = -PWR_ALC_STEP_MAX_PCT;
                    float new_corr = s_pwr_corr_pct + step;
                    if (new_corr < (float)PWR_ALC_MIN_PCT) new_corr = (float)PWR_ALC_MIN_PCT;
                    /* ATU search: relays switch under RF every 12 ms, faster
                     * than this loop.  Never boost for a combination that
                     * reads low forward power — the next one would be switched
                     * at up to 2× the tune power. */
                    float max_corr = ATU_IsTuning() ? 100.0f : (float)PWR_ALC_MAX_PCT;
                    if (new_corr > max_corr) new_corr = max_corr;
                    if ((uint8_t)new_corr != (uint8_t)s_pwr_corr_pct) request_gain_reapply();
                    s_pwr_corr_pct = new_corr;
                }
            }
        }
    }

    /* ── Evaluate threshold conditions (priority: INA226 lost > OC > temp > SWR) ──────── */

    bool oc_warn  = (s_filt_curr >= g_pa_cfg.current_warn_a);
    bool oc_trip  = (s_filt_curr >= g_pa_cfg.current_trip_a);
    bool tmp_warn = (s_filt_temp >= (float)g_pa_cfg.temp_warn_c10);
    bool tmp_trip = (s_filt_temp >= (float)g_pa_cfg.temp_trip_c10);
    /* NTC hở/chập giữa lúc TX: nhiệt độ đọc được vô nghĩa → coi như quá nhiệt
     * (TX mới đã bị chặn ở csdr_apply_tx). */
    if (g_sdr.pa_watts > 0U && g_sdr.tx_mode && g_analog.ntc_fault) tmp_trip = true;
    /* SWR mismatch is the expected, intentional condition while TUNE is
     * active (the whole point is adjusting the ATU into a bad match) — so
     * SWR alone must not foldback/trip during TUNE.  OC and thermal limits
     * stay fully active since those are real hardware limits regardless of
     * match quality.  g_sdr.tune_mode is set by the dedicated TUNE button
     * (csdr_tune_start/csdr_tune_stop in csdr_app.c). */
    bool swr_warn = !g_sdr.tune_mode && (s_filt_swr >= g_pa_cfg.swr_warn * 100.0f);
    bool swr_trip = !g_sdr.tune_mode && (s_filt_swr >= g_pa_cfg.swr_trip * 100.0f);

    /* INA226 mất giữa lúc TX: lớp cắt cứng quá dòng không còn → cắt drive. */
    bool ina_trip = (g_sdr.pa_watts > 0U && !g_pa_oc.ina_ok);

    bool any_trip = ina_trip || oc_trip || tmp_trip || swr_trip;
    bool any_warn = oc_warn || tmp_warn || swr_warn;
    PA_Fault_t warn_why = oc_warn  ? PA_FAULT_OVERCURRENT
                        : tmp_warn ? PA_FAULT_OVERTEMP
                        :            PA_FAULT_HIGH_SWR;

    /* ── State machine ───────────────────────────────────────────────────── */

    switch (s_state) {

        /* ── NORMAL: full power, monitoring ────────────────────────────── */
        case PA_STATE_NORMAL:
            if (any_trip) {
                PA_Fault_t f = ina_trip ? PA_FAULT_INA226
                             : oc_trip  ? PA_FAULT_OVERCURRENT
                             : tmp_trip ? PA_FAULT_OVERTEMP
                             :            PA_FAULT_HIGH_SWR;
                do_trip(f);
            } else if (any_warn) {
                s_state         = PA_STATE_FOLDBACK;
                s_fault         = warn_why;            /* shown with the warning */
                s_foldback_step = 1U;                  /* immediately 75%   */
                s_drive_pct     = k_drive_pct[1];
                s_step_ms       = now;
                request_gain_reapply();
            }
            break;

        /* ── FOLDBACK / LIMIT: graduated power reduction ─────────────── */
        case PA_STATE_FOLDBACK:  /* intentional fall-through */
        case PA_STATE_LIMIT:
            if (any_trip) {
                PA_Fault_t f = ina_trip ? PA_FAULT_INA226
                             : oc_trip  ? PA_FAULT_OVERCURRENT
                             : tmp_trip ? PA_FAULT_OVERTEMP
                             :            PA_FAULT_HIGH_SWR;
                do_trip(f);
            } else if (any_warn) {
                /* Ramp drive down: one step every 1000 ms while warn persists.
                 * Prevents rapid oscillation; gives PA time to respond. */
                s_fault = warn_why;
                if ((now - s_step_ms) >= 1000U) {
                    s_step_ms = now;
                    if (s_foldback_step < 3U) {
                        s_foldback_step++;
                        s_drive_pct = k_drive_pct[s_foldback_step];
                        request_gain_reapply();
                    }
                    s_state = (s_foldback_step >= 3U) ? PA_STATE_LIMIT
                                                       : PA_STATE_FOLDBACK;
                }
            } else {
                /* All warn conditions cleared — ramp back up.
                 * 2000 ms step-up rate is slower than step-down (1000 ms) to
                 * avoid oscillation when conditions hover near the threshold. */
                if ((now - s_step_ms) >= 2000U) {
                    s_step_ms = now;
                    if (s_foldback_step > 0U) {
                        s_foldback_step--;
                        s_drive_pct = k_drive_pct[s_foldback_step];
                        s_state     = PA_STATE_FOLDBACK;
                        request_gain_reapply();
                    } else {
                        s_state     = PA_STATE_NORMAL;
                        s_fault     = PA_FAULT_NONE;
                        s_drive_pct = 100U;
                        request_gain_reapply();
                    }
                }
            }
            break;

        default:
            break;
    }
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  PA_Protect_FastAlcTick — external-amp ALC, call every 1 ms (main loop)
 * ═══════════════════════════════════════════════════════════════════════════ */

void PA_Protect_FastAlcTick(void)
{
    if (!ext_alc_active()) {
        s_alc_env       = 0.0f;
        s_alc_drive_pct = 100U;
        return;
    }
    /* RX: no ADC read, no reduction — envelope just decays; OnTxStart
     * re-seeds it from the latest Analog_Update reading. */
    if (!g_sdr.tx_mode) {
        s_alc_env      *= (1.0f - EXT_ALC_ALPHA_REL);
        s_alc_drive_pct = 100U;
        return;
    }

    /* One single-shot conversion on ADC1 (~µs; same main-loop context as
     * Analog_Update, so no ADC1 contention). */
    float pct   = ext_alc_pct_of_range((float)Analog_ReadALC_Raw()
                                       * (100.0f / 65535.0f));
    float alpha = (pct > s_alc_env) ? EXT_ALC_ALPHA_ATK : EXT_ALC_ALPHA_REL;
    s_alc_env  += alpha * (pct - s_alc_env);

    if (s_alc_env >= (float)ALC_THRESHOLD_PCT) {
        float excess = (s_alc_env - (float)ALC_THRESHOLD_PCT)
                       / (float)(100U - ALC_THRESHOLD_PCT);
        if (excess > 1.0f) excess = 1.0f;
        s_alc_drive_pct = (uint8_t)(100.0f - excess * (float)(100U - ALC_MIN_DRIVE_PCT));
    } else {
        s_alc_drive_pct = 100U;
    }
}

/* ─── Accessors ─────────────────────────────────────────────────────────── */

PA_State_t PA_Protect_GetState(void)      { return s_state;         }
PA_Fault_t PA_Protect_GetFault(void)      { return s_fault;         }
uint8_t    PA_Protect_GetDriveLimit(void) { return HW_Fault_PASensorMissing() ? 0U : s_drive_pct; }
uint8_t    PA_Protect_GetALCDrive(void)   { return s_alc_drive_pct; }
uint8_t    PA_Protect_GetPowerALCDrive(void) { return (uint8_t)s_pwr_corr_pct; }
/* First 100 ms are blanked (Tick), then the envelope follows within ~100 ms */
bool       PA_Protect_IsFwdPowerSettled(void) { return g_sdr.tx_mode && (HAL_GetTick() - s_tx_start_ms) >= 250U; }
uint32_t   PA_Protect_GetFwdPowerEnvelope_mW(void) { return (g_sdr.pa_watts > 0U && g_sdr.tx_mode) ? (uint32_t)s_pwr_env : 0U; }

uint16_t PA_Protect_GetSwrX100(void)
{
    /* Meaningful only while transmitting with a fitted PA + working sensor;
     * otherwise report a flat 1.00 so meters rest at zero deflection. */
    if (g_sdr.pa_watts == 0U || !g_sdr.tx_mode || HW_Fault_PASensorMissing()) {
        return 100U;
    }
    float s = s_filt_swr;
    if (s < 100.0f)  s = 100.0f;
    if (s > 2000.0f) s = 2000.0f;
    return (uint16_t)s;
}

uint8_t PA_Protect_GetAlcReductionPct(void)
{
    /* s_alc_drive_pct ∈ [ALC_MIN_DRIVE_PCT, 100]: 100 = ALC idle, 30 = full
     * reduction → reported range 0-70 %-points.  Zero when the external ALC
     * loop is disabled or not transmitting, so meters rest at no deflection. */
    if (!g_sdr.tx_mode || !ext_alc_active()) return 0U;
    return (uint8_t)(100U - s_alc_drive_pct);
}

bool PA_Protect_IsTxAllowed(void)
{
    /* Block TX if any PA protection sensor is absent: operating without
     * overcurrent or thermal protection risks hardware damage. */
    if (HW_Fault_PASensorMissing()) return false;

    return s_state != PA_STATE_TRIP && s_state != PA_STATE_COOLDOWN;
}
