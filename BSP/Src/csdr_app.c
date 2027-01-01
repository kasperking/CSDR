/* USER CODE BEGIN Header */
/**
  * @file  csdr_app.c
  * @brief CSDR Application – dùng handle extern từ CubeMX-generated main.c
  *
  *  Tất cả logic ứng dụng nằm ở đây.
  *  Không cần sửa bất kỳ file nào CubeMX generate.
  */
/* USER CODE END Header */

#include "csdr_app.h"
#include "wm8731.h"
#include "i2c_guard.h"
#include "sdr_ui.h"
#include "sdr_dsp.h"
#include "nr_spec.h"
#include "encoder.h"
#include "input_scan.h"
#include "si5351.h"
#include "pe4302.h"
#include "w25q.h"
#include "bpf_lpf.h"
#include "fsdr_analog.h"
#include "usb_cat.h"
#include "usb_audio.h"
#include "menu.h"
#include "band_sel.h"
#include "mode_sel.h"
#include "cal.h"
#include "sdr_scan.h"
#include "usb_composite.h"  /* Composite_AudioIN_IsStreaming */
#include "runtime_diag.h"
#include "rf_agc.h"
#include "pa_overcurrent.h"
#include "pa_protect.h"
#include "pa_bias.h"
#include "pa_idq_view.h"   /* PA Current Monitor (chỉnh biến trở bias) */
#include "tx_dc_trim.h"
#include "atu.h"
#include "usb_flash_proto.h"
#include "selftest.h"
#include "hw_fault.h"
#include "cw_decode.h"
#include "cw_keyer.h"
#include "rtc_clock.h"
#include "gps_nmea.h"
#include "ft8_mode.h"
#include "ft8_app.h"
#include "rtty_decode.h"
#include "tx_unlock.h"
#include "terms.h"
#include "boot_splash.h"
#include "touch_gt911.h"
#include <string.h>
#include <stdio.h>
#include <math.h>

/* ══════════════════════════════════════════════════════════
 *  Extern HAL handles – được define trong main.c do CubeMX generate
 * ══════════════════════════════════════════════════════════ */
extern SPI_HandleTypeDef  hspi3;    /* Flash */
extern SAI_HandleTypeDef  hsai_BlockA1;
extern SAI_HandleTypeDef  hsai_BlockB1;
extern I2C_HandleTypeDef  hi2c1;
extern I2C_HandleTypeDef  hi2c2;    /* PCA9555 button expander (I2C2: PB10/PB11) */
extern TIM_HandleTypeDef  htim4;    /* Encoder — TIM4 CH1=PD12, CH2=PD13 */
extern TIM_HandleTypeDef  htim8;    /* Backlight — TIM8_CH4 = PC9 */

/* System → Backlight.  Never below 10 %: on a dark screen the menu that turns
 * it up again cannot be read. */
#define BACKLIGHT_MIN_PCT      10U
#define BACKLIGHT_DEFAULT_PCT  80U
static uint8_t s_backlight_pct = BACKLIGHT_DEFAULT_PCT;
#define TX_POWER_STORED_0      0xFFU   /* tx_power = 0 in the settings blob */

void CSDR_SetBacklight(uint8_t pct)
{
  if (pct < BACKLIGHT_MIN_PCT) pct = BACKLIGHT_MIN_PCT;
  if (pct > 100U)              pct = 100U;
  s_backlight_pct = pct;
  __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_4, (uint32_t)pct * 10U);   /* ARR = 999 */
}

uint8_t CSDR_GetBacklight(void) { return s_backlight_pct; }
extern TIM_HandleTypeDef  htim17;   /* Fan — TIM17_CH1 = PB9 */
extern ADC_HandleTypeDef  hadc1;
extern ADC_HandleTypeDef  hadc2;

/* ══════════════════════════════════════════════════════════
 *  Private state
 * ══════════════════════════════════════════════════════════ */
static DSP_State_t      g_dsp;
static CWDec_t          g_cw_dec;
static CWKeyer_t        g_cw_keyer;

BandCal_t g_band_cal[BAND_COUNT] = {
  {0,0,0,100},{0,0,0,100},{0,0,0,100},{0,0,0,100},{0,0,0,100},
  {0,0,0,100},{0,0,0,100},{0,0,0,100},{0,0,0,100},{0,0,0,100}
};

TxIqCal_t g_tx_iq_cal[BAND_COUNT];   /* zero-init = identity until flash load */
SwrCal_t  g_swr_cal[BAND_COUNT];     /* zero-init: gain 0 is out of range → read as ×1.0 (fsdr_analog.c) */

SDR_State_t g_sdr = {
  .freq_hz       = CSDR_FREQ_DEFAULT_HZ,
  .mode          = MODE_USB,
  .band_idx      = 3U,
  .volume        = 20U,
  .bw_hz         = 3000U,
  .if_shift_hz   = 0,
  .squelch       = 0U,
  .step          = STEP_100,
  .agc_speed     = 1U,     /* default FAST */
  .nb_on         = false,   /* NB disabled by default */
  .nb_level      = 50U,     /* moderate intensity; raise for more aggressive blanking */
  .nr_level      = 50U,     /* half dry/wet mix; 100 = pure LMS prediction */
  .display_dirty = DIRTY_ALL,
  /* USB On: same as Factory Reset.  These defaults stand whenever the
   * settings blob fails to load, and the next debounced save persists them;
   * 0 (Off) here once froze USB audio into silence (every ISO IN packet an
   * underrun) until the user re-enabled it in the menu. */
  .usb_mode      = 1U,
  .lo_offset_hz  = LO_OFFSET_DEFAULT,
  .mic_gain      = 50,
  .digi_gain     = 70,
  .tx_power      = 100,
  .pa_watts      = 0,
  .pa_bias_src   = PA_BIAS_SRC_DEFAULT,   /* DAC: trimmer path DNP on PA_PCB */
  .pa_oc_limit_idx = PA_OC_LIMIT_DEFAULT_IDX, /* 6.0A default (stored ×10): 2×RD16HHF1 20 W ≈ 3–3.5 A,
                                  Id max 5 A/con — 10 A cũ = đúng giới hạn tuyệt đối */
  .pwr_scale     = 100U,       /* FWD power cal ×1.00 (no scaling) */
  .tx_audio_low_hz  = 200U,
  .tx_audio_high_hz = 2800U,
  .notch_on  = false,
  .notch_hz  = 1000,
  .vox_on    = false,
  .vox_gain  = 50U,
  .vox_delay = 500U,
  .cw_decode_on   = false,
  .rtty_decode_on = false,
  .rtty_baud_idx  = 0U,   /* 45.45 Bd */
  .rtty_shift_idx = 0U,   /* 170 Hz   */
  .cw_pitch_hz    = 700U,
  .cw_wpm         = 20U,
  .keyer_mode     = 0U,   /* Straight */
  .paddle_reverse = false,
  .sidetone_vol   = 50U,
  .cw_bkin        = 0U,   /* BK-IN Off */
  .cw_bk_delay_ms = 200U,
  .cw_reverse     = false,
  .cw_filter_hz   = 500U,
  .vfo_b         = {
    .freq_hz     = 14200000UL,   /* VFO B default: 20m */
    .mode        = MODE_USB,
    .band_idx    = 5U,
    .step        = STEP_100,
    .rit_hz      = 0,
    .bw_hz       = 3000U,
  },
  .active_vfo    = 0U,
};


/* Audio buffers in SRAM1 (DMA accessible) */
static int32_t s_rx_buf[CSDR_AUDIO_BUF_TOTAL * 2U]
    __attribute__((aligned(32), section(".DMA_SRAM")));
static int32_t s_tx_buf[CSDR_AUDIO_BUF_TOTAL * 2U]
    __attribute__((aligned(32), section(".DMA_SRAM")));

static volatile uint32_t s_rx_ready_seq[2] = { 0U, 0U };
static uint32_t s_rx_done_seq[2] = { 0U, 0U };
static volatile uint8_t s_rx_last_half = 1U;   /* half completed most recently */

/* ════ DEBUG COUNTERS - xóa sau khi FFT chạy ════ */
static volatile uint32_t dbg_sai_init_ret    = 0xFFFF;  /* HAL return of SAI DMA start */
static volatile uint32_t dbg_cb_half_count   = 0;       /* HalfCplt callback fire count */
static volatile uint32_t dbg_cb_full_count   = 0;       /* Cplt callback fire count */
static volatile uint32_t dbg_dsp_process_cnt = 0;       /* DSP_Process call count */
static volatile uint32_t dbg_fft_ready_cnt   = 0;       /* FFT completed count */
static volatile int32_t  dbg_rx_sample_0     = 0;       /* Last sample [0] from DMA */
static volatile int32_t  dbg_rx_sample_1     = 0;       /* Last sample [1] from DMA */
static volatile int32_t  dbg_tx_sample_0     = 0;       /* DSP output to DAC [0] */
static volatile int32_t  dbg_tx_sample_1     = 0;       /* DSP output to DAC [1] */
static volatile int32_t  dbg_tx_peak         = 0;       /* Peak |sample| in last block (proportional to vol) */
static volatile uint32_t dbg_vol_scale_q16   = 0;       /* g_dsp.rx_volume_scale × 65536 (integer view) */
static volatile uint8_t  dbg_force_tone      = 0;       /* set=1 in debugger → 1kHz test tone direct to DAC */
static volatile uint32_t dbg_wm8731_ok         = 0;   /* WM8731 init result */
static volatile uint32_t dbg_wm8731_vol_err    = 0;   /* WM8731_SetVolume fail count */
static volatile uint32_t dbg_wm8731_i2c_err    = 0;   /* hi2c1.ErrorCode at last SetVolume fail */
static volatile uint32_t dbg_wm8731_i2c_state  = 0;   /* hi2c1.State at last SetVolume fail */
static volatile uint32_t dbg_wm8731_postinit_ok = 0;  /* post-SAI re-write: 0=all OK, else bitmask of failed steps */
static volatile uint32_t dbg_si5351_ok       = 0;       /* SI5351 init result */
static volatile uint32_t dbg_sai_error_cnt  = 0;       /* SAI error callback fires */
/* I2C scanner results - xem trong debugger để biết WM8731 thật ở địa chỉ nào */
static volatile uint8_t dbg_i2c_devices[128] = {0};
static volatile uint8_t dbg_i2c_found_count  = 0;

/* USB watchdog counters – defined in usb_composite.c, watched here via extern */
extern volatile uint32_t dbg_usb_sof_cnt;     /* SOF callbacks received from host      */
extern volatile uint32_t dbg_usb_iso_in_cnt;  /* ISO IN packets successfully queued     */
extern volatile uint32_t dbg_usb_stall_cnt;   /* ISO IN queue failures (stall/not-ready)*/
extern volatile uint32_t dbg_usb_reset_cnt;   /* Bus reset count (1=normal attach)      */
extern volatile uint32_t dbg_usb_suspend_cnt; /* Host sent SUSPEND (PC sleep/idle)      */
extern volatile uint32_t dbg_usb_resume_cnt;  /* Host sent RESUME (should pair suspend) */
extern volatile uint32_t dbg_cdc_rx_pkts;     /* CDC OUT packets received from host     */
extern volatile uint32_t dbg_cdc_tx_pkts;     /* CDC IN packets queued to host          */
extern volatile uint32_t dbg_cdc_tx_drop;     /* CDC TX returned USBD_BUSY — deferred   */
extern volatile uint32_t dbg_cdc_busy_max;    /* Max consecutive BUSY run length        */
extern volatile uint32_t dbg_cdc_fail_cnt;    /* USBD_LL_Transmit returned FAIL (not BUSY) */
extern volatile uint32_t dbg_comp_datain_cnt; /* CDC DataIn fire count (must track tx_pkts) */
/* CAT transport counters – defined in usb_cat.c */
extern volatile uint32_t dbg_cat_rx_bytes;         /* Total bytes into CAT_Receive from ISR      */
extern volatile uint32_t dbg_cat_tx_bytes;         /* Total bytes sent to CDC_Transmit_FS        */
extern volatile uint32_t dbg_cat_fifo_drop;        /* Chars dropped: TX FIFO full (512B max)     */
extern volatile uint32_t dbg_cat_parse_calls;      /* CAT_Process calls (≈ 100/s expected)       */
/* CAT protocol diagnostics */
extern volatile uint32_t dbg_cat_unknown_cmds;     /* ?; responses — unrecognised opcode         */
extern volatile uint32_t dbg_cat_malformed_frames; /* ?; responses — known opcode, bad params    */
extern volatile uint32_t dbg_cat_blocked_updates;  /* SET while previous dirty flag still pending*/
extern volatile uint32_t dbg_cat_partial_timeouts; /* partial cmds discarded after 200ms idle    */
extern volatile uint32_t dbg_cat_max_cmd_len;      /* peak parser_len (overflow risk if → 127)   */
extern volatile uint32_t dbg_cat_parse_latency_us; /* last CAT_Process duration µs (DWT-based)   */
extern char              dbg_cat_last_cmd[];        /* last complete command, NUL-terminated       */
extern char              dbg_cat_last_resp[];       /* last non-empty response enqueued            */

/* Debounced freq save: updated on any freq change; csdr_save_settings fires 3s later.
 * s_save_on_disconnect: set by CSDR_CDC_ResetCAT so CSDR_Loop flushes immediately. */
static uint32_t s_freq_save_tick      = 0U;
static volatile bool s_save_on_disconnect = false;
/* Debounced ATU memory flush — armed when a tune result lands, fires 3 s later
 * from CSDR_Loop.  Kept separate from s_freq_save_tick because it writes a
 * different flash sector (FLASH_ADDR_ATU_MEM) on a much rarer cadence. */
static uint32_t s_atu_save_tick       = 0U;
static uint32_t s_tune_start_ms       = 0U;   /* HAL_GetTick() at TUNE start; TUNE_MAX_MS safety */
/* Suppress SAI stop/start volume apply for 500ms after USB connect so flrig
 * init sequence completes before the ~15ms audio gap. 0 = no active window. */
static volatile uint32_t s_usb_connect_tick = 0U;

/* Waterfall adaptive-skip counters */
static volatile uint32_t dbg_wf_skip_count  = 0U; /* waterfall frames suppressed by overload-hysteresis */
static volatile uint8_t  dbg_ui_load_high   = 0U; /* 1 = system load too high for waterfall */
/* Spectrum adaptive-skip counters */
static volatile uint32_t dbg_spec_skip_count = 0U; /* spectrum frames suppressed by overload-hysteresis */

/* USB/SAI drift mitigation */
static volatile uint32_t dbg_rx_drift_corrections    = 0U; /* RX ring trims applied for chronic overrun drift */
static volatile uint32_t dbg_rx_underdrift_corrections = 0U; /* RX ring refills applied for chronic underflow drift */

/* Set to 1 in debugger to stop the spectrum and waterfall (USB audio
 * diagnosis, tools/lcd_shot.py). */
static volatile uint8_t dbg_disable_lcd_dma = 0;

/* Forward declarations for functions used before their definition */
static void csdr_apply_volume(uint8_t vol);
static void csdr_apply_tx(void);
static void csdr_finish_rx_hw(void);
static void csdr_tx_seq_poll(uint32_t now);
static uint8_t csdr_hp_level(uint8_t vol);
static bool csdr_hp_write(uint8_t wm_vol);
static void csdr_factory_reset(void);
static void csdr_tune_start(void);
static void csdr_tune_stop(void);

/* ── T/R sequencing state (see csdr_apply_tx / CSDR_Loop) ─────────────────
 * Keying gate: after T_R_SW asserts, RF is held at zero for ext_pa_delay_ms
 *   so the external amp relay (keyed from T_R_SW via optocoupler) settles
 *   before drive appears.  CSDR_Loop releases it via the gain-reapply path.
 * Release drain: on TX→RX the relays stay in the TX position for
 *   TX_RF_DRAIN_MS while the queued SAI halves (2 × 256 samples ≈ 11 ms)
 *   flush, so the RF tail never hot-switches an opening relay; RX audio
 *   written into s_tx_buf meanwhile is muted via rx_volume_scale.
 *   csdr_finish_rx_hw() then performs the actual hardware release.
 * Both phases are non-blocking — audio DSP runs in this same main loop, so
 * a HAL_Delay here would starve the SAI ping-pong (halves are 5.3 ms). */
#define TX_RF_DRAIN_MS 12U
/* G6K-2F operate time ≤ 3 ms (+ bounce): head start for an LPF relay that
 * changed on key-down (split across LPF groups) before T/R closes. */
#define LPF_SWITCH_SETTLE_MS 5U
/* K300 T/R relay (G6K-2F-Y: operate ≤ 3 ms + bounce).  Every RX→TX key-down
 * holds drive at zero this long so RF never reaches K300 while its contacts
 * fly (PA would see an open load and the contacts would hot-switch).
 * Review PA_PCB GĐ7 2026-12-13. */
#define TR_RELAY_SETTLE_MS   6U
static bool     s_rf_gate_pending  = false;
static uint32_t s_rf_gate_tick     = 0U;
/* Keying-gate length for the current key-down: ext_pa_delay_ms, stretched to
 * cover an ATU/LPF relay that moved on key-down (audit 2026-12-09 F-01 — the
 * relay settle used to be a blocking HAL_Delay that starved the SAI). */
static uint32_t s_rf_gate_ms       = 0U;
static bool     s_rx_drain_pending = false;
/* csdr_apply_tx called from the PTT key handler: the only keying allowed to
 * become an ATU Auto Tune (not VOX, CAT, BK-IN or app-timed TX — F-04). */
static bool     s_tx_from_ptt_key  = false;
/* TX carrier latched at key-down: a mid-TX retune may not leave its BPF/LPF
 * (filters never switch under RF) — see csdr_tx_retune_ok (F-02). */
static uint32_t s_tx_carrier_hz    = 0U;
/* Split latched with it: FT/SP/DC over CAT may change g_cat.split_on while the
 * LO, filters and tuner still carry the old choice.  Valid from key-down until
 * csdr_finish_rx_hw — read it through csdr_tx_split(). */
static bool     s_tx_latched       = false;
static bool     s_tx_split         = false;
/* Mode latched with them (mic input, speaker mute and sidetone follow it). */
static SDR_Mode_t s_tx_mode_latched = MODE_USB;
/* tx_mode was dropped over CAT or by VOX, but csdr_apply_tx has not seen it yet.
 * A TX; in the same CAT batch would hide the release: the LO must then not
 * follow a new freq_hz through the old filters. */
static bool     s_tx_released      = false;
/* Who raised the over on the air.  VOX and the keyer end only their own. */
static bool     s_vox_active       = false;
static uint32_t s_vox_hang_remaining = 0U;
static bool     s_keyer_tx         = false;
/* SWR scan TX frequency override (0 = none) — see CSDR_SetTxFreqOverride. */
static uint32_t s_tx_freq_override = 0U;
static uint32_t s_rx_drain_tick    = 0U;

/* F-02 (audit 2026-12-09): may the TX carrier move to new_hz while keyed?
 * The BPF/LPF were latched for s_tx_carrier_hz at key-down and must not
 * switch under RF, so a retune is only allowed inside the same filter pair —
 * otherwise the carrier would leave through the wrong LPF (unfiltered
 * harmonics) or into its stopband.  The TX band lock is re-checked too, so
 * tuning out of the ham band mid-over is refused like a new key-down.
 * Always true in RX (and during the release drain — RX filters are
 * re-selected for freq_hz by csdr_finish_rx_hw). */
static bool csdr_tx_retune_ok(uint32_t new_hz)
{
  if (!g_sdr.tx_mode) return true;
  bool ok = (LPF_FilterForFreq(new_hz) == LPF_FilterForFreq(s_tx_carrier_hz))
         && (BPF_FilterForFreq(new_hz) == BPF_FilterForFreq(s_tx_carrier_hz))
         && TxUnlock_FreqAllowed(new_hz);
  if (!ok) SDR_UI_ShowMessage("TX: QSY BLOCKED (FILTER/BAND)");
  return ok;
}

/* PTT, TUNE, CAT or a full-screen page keys or takes over the transmitter. */
static void csdr_tx_take_over(void)
{
  s_vox_active         = false;
  s_vox_hang_remaining = 0U;
  s_keyer_tx           = false;
}

/* The mode is part of the T/R setup (mic input, speaker, sidetone, current
 * limit), so it does not change while transmitting. */
static bool csdr_mode_change_ok(void)
{
  if (!g_sdr.tx_mode) return true;
  SDR_UI_ShowMessage("TX: MODE CHANGE BLOCKED");
  return false;
}

/* Carrier of a key-down made now. */
static uint32_t csdr_tx_carrier_wanted(void)
{
  if (s_tx_freq_override != 0U) return s_tx_freq_override;
  return g_cat.split_on ? g_sdr.vfo_b.freq_hz : g_sdr.freq_hz;
}

/* Re-key before the hardware was released: does it need another setup than the
 * one still latched? */
static bool csdr_tx_setup_changed(void)
{
  return csdr_tx_carrier_wanted() != s_tx_carrier_hz
      || g_cat.split_on != s_tx_split
      || g_sdr.mode != s_tx_mode_latched;
}

/* Split state of the over on the air, or of the next one when receiving. */
static bool csdr_tx_split(void)
{
  return s_tx_latched ? s_tx_split : g_cat.split_on;
}

/* In split TX the LO carries VFO B, and in the release drain the last RF is
 * still leaving: RX-side retunes (freq_hz) must leave the LO alone —
 * csdr_finish_rx_hw restores the RX LO on the TX→RX release. */
static bool csdr_lo_follows_freq(void)
{
  if (s_rx_drain_pending || (s_tx_released && s_tx_latched)) return false;
  return !(g_sdr.tx_mode && csdr_tx_split());
}


#define CSDR_UI_SPEC_RX_PERIOD_MS    75U    /* ~13 fps spectrum in RX — decoupled from waterfall */
#define CSDR_UI_WF_RX_PERIOD_MS      100U   /* 10 fps waterfall in RX */
#define UI_OVERLOAD_DECAY_MS         150U   /* suppress waterfall; 2 ticks to enter, 2 to recover */
#define CSDR_UI_DISPLAY_RX_PERIOD_MS 100U   /* 10 fps dirty-zone + meter refresh */
#define CSDR_UI_DISPLAY_TX_PERIOD_MS 1000U  /* 1 Hz compact TX meter refresh */
#define CSDR_UI_TX_DIRTY_MIN_MS      1000U  /* defer knob/menu redraws while TX audio is time-critical */
#define CSDR_UI_TX_SPEC_PERIOD_MS     200U  /* TX mic spectrum ~5 fps */

#define TUNE_MAX_MS     30000U  /* safety auto-stop in case the TUNE button sticks */


/* ── Function key state machines ── */
static Key_t k_menu, k_f1, k_f2, k_f3, k_f4, k_band, k_mode, k_ptt, k_tune;
/* PW key (PB12) doubles as an FN latch: a short tap toggles the FN layer,
 * holding ≥ POWER_OFF_HOLD_MS still powers off (PWR_Poll).  While latched,
 * F1-F4/BAND/MODE/encoder run their alternate functions; PTT/TUNE never do. */
static Key_t k_pw;
static bool  s_fn_active = false;

/* csdr_apply_nco_if only adds RIT while g_cat.rit_on is set, and only CAT RT
 * used to set it — so RIT from the menu / panel / saved settings was silently
 * ignored.  Panel paradigm: a non-zero offset means RIT on.  CAT RT0/RT1 still
 * overrides until the next panel-side RIT change. */
static void csdr_rit_sync(void)
{
  g_cat.rit_on = (g_sdr.rit_hz != 0);
  g_sdr.cat_rit_dirty = true;   /* CSDR_Loop recomputes nco_if */
}

/* ── CAT callbacks ── */
static void     cat_set_freq(uint32_t f);
static void     cat_set_mode(uint8_t m);
static void     cat_set_tx(bool tx);
static void     cat_set_att(uint8_t lv);
static void     cat_set_volume(uint8_t vol);
static void     cat_set_nr(uint8_t mode);
static void     cat_set_nr_level(uint8_t level);
static void     cat_set_bc(uint8_t mode);
static void     cat_set_nb(bool on);
static void     cat_set_bw(uint32_t hz);
static void     cat_set_agc_fast(bool fast);
static void     cat_set_squelch(uint8_t sq);
static void     cat_set_rit_hz(int32_t hz);
static void     cat_set_step(uint32_t hz);
static void     cat_set_if_shift(int32_t hz);
static int32_t  cat_get_if_shift(void);
static uint32_t cat_get_freq(void);
static uint8_t  cat_get_mode(void);
static bool     cat_get_tx(void);
static float    cat_get_signal(void);
static uint8_t  cat_get_att(void);
static uint8_t  cat_get_volume(void);
static uint8_t  cat_get_nr(void);
static uint8_t  cat_get_nr_level(void);
static uint8_t  cat_get_bc(void);
static bool     cat_get_nb(void);
static uint32_t cat_get_bw(void);
static bool     cat_get_agc_fast(void);
static uint8_t  cat_get_squelch(void);
static int32_t  cat_get_rit_hz(void);
static uint32_t cat_get_step(void);

static void csdr_apply_mode_idx(uint8_t m);
static void csdr_apply_band(uint8_t band);
static void csdr_handle_encoder(void);
static void csdr_handle_keys(void);
static void csdr_handle_touch(void);
static void csdr_process_audio_pending(void);
static void csdr_zone_pump(void);
static void csdr_sai_stop(void);
static HAL_StatusTypeDef csdr_sai_start(void);
static void csdr_update_tx_spectrum(void);
static void csdr_update_spectrum(void);
static void csdr_update_waterfall(void);
static void csdr_refresh_display(void);
static void menu_apply_cb(void);
static void csdr_menu_load(void);
static void csdr_restart_poll(void);
/* ATT value the menu was loaded with.  The RF AGC moves g_sdr.att_db while the
 * menu is open, so only a difference from this value is a user edit. */
static uint8_t s_menu_att_ref = 0U;
/* Mode that was active before a deferred (cat_mode_dirty) change.  The CAT
 * callbacks write g_sdr.mode at once, so CSDR_Loop cannot read it back. */
static SDR_Mode_t s_cat_old_mode = MODE_USB;
static void csdr_vox_poll(void);
/* Codec state the codec has accepted / still owes us (see csdr_codec_poll) */
static uint8_t  s_hp_level     = 0xFFU;   /* headphone level; 0xFF = unknown */
static bool     s_codec_mic    = false;   /* wanted input: true = MIC IN     */
static bool     s_codec_in_bad = false;   /* input write refused             */
static uint32_t s_codec_tick   = 0U;
static uint8_t  s_codec_fails  = 0U;
static void csdr_codec_input(bool mic);
static void csdr_clear_tune_flags(void);
/* LO write refused by the Si5351 / the I2C bus (see csdr_lo_poll) */
static bool     s_lo_bad       = false;   /* seen by the last poll           */
static bool     s_lo_held_tx   = false;   /* RF held at zero because of it   */
static uint32_t s_lo_bad_tick  = 0U;
static uint32_t s_lo_try_tick  = 0U;
static bool s_bias_cut = false;   /* gate bias held off by a protection trip */
static void csdr_hp_det_poll(uint32_t now);
static void csdr_spk_set_tx_mute(bool mute);
static uint32_t default_bw_for_mode(SDR_Mode_t m);
static uint32_t csdr_lo_offset_now(void);
static void csdr_apply_nco_if(void);
static int32_t csdr_marker_limit_hz(void);
static void csdr_marker_bounds(int32_t *lo, int32_t *hi);
static void csdr_marker_recenter(void);
static void csdr_marker_clamp_span(void);
static void csdr_vfo_swap(void);
static void csdr_on_mode_changed(SDR_Mode_t old_mode);
static bool csdr_rtty_mode(SDR_Mode_t m);
static void csdr_rtty_apply_reverse(void);
static void csdr_rtty_update_ui_tones(void);
/* CAT VFO-B callbacks */
static void     cat_set_lo_cut(uint32_t hz);
static uint32_t cat_get_lo_cut(void);
static void     cat_set_vfo_b_freq(uint32_t hz);
static void     cat_set_vfo_b_mode(uint8_t m);
static void     cat_set_vfo_b_bw(uint32_t hz);
static void     cat_set_vfo_b_lo_cut(uint32_t hz);
static uint32_t cat_get_vfo_b_freq(void);
static uint8_t  cat_get_vfo_b_mode(void);
static uint32_t cat_get_vfo_b_bw(void);
static uint32_t cat_get_vfo_b_lo_cut(void);
static void     cat_set_active_vfo(uint8_t vfo);
static uint8_t  cat_get_active_vfo(void);
static void     cat_set_rf_agc(bool on);
static bool     cat_get_rf_agc(void);
static void     cat_set_tx_power(uint8_t pct);
static uint8_t  cat_get_tx_power(void);
static uint16_t cat_get_swr_x100(void);
static uint8_t  cat_get_alc_meter_pct(void);
static uint8_t  csdr_alc_meter_update(void);
static void     csdr_alc_meter_reset(void);
static void     csdr_fast_alc_tick(void);
static uint8_t  s_alc_meter_pct = 0U;
static void     cat_set_cw_wpm(uint8_t wpm);
static uint8_t  cat_get_cw_wpm(void);
static void     cat_set_usb_stream(uint8_t m);
static uint8_t  cat_get_usb_stream(void);
static void     cat_set_tune(bool on);
static bool     cat_get_tune(void);

/* ── Settings persistence helper ──────────────────────────
 * Serialises g_sdr to Flash_Settings_t and calls Flash_SaveSettingsAsync.
 * Call from menu_apply_cb and rf_agc_on toggle. */
static void csdr_save_settings(void)
{
  Flash_Settings_t fs;
  memset(&fs, 0, sizeof(fs));

  /* VFO A */
  fs.freq_hz         = g_sdr.freq_hz;
  fs.step            = (uint32_t)g_sdr.step;
  fs.bw_hz           = g_sdr.bw_hz;
  fs.sl_hz           = g_sdr.sl_hz;
  fs.mode            = (uint8_t)g_sdr.mode;
  fs.band_idx        = g_sdr.band_idx;
  fs.volume          = g_sdr.volume;
  fs.squelch         = g_sdr.squelch;
  fs.att_db          = g_sdr.att_db;
  fs.if_shift_hz     = g_sdr.if_shift_hz;

  /* Flags */
  fs.agc_speed       = g_sdr.agc_speed;
  fs.nb_on           = g_sdr.nb_on;
  fs.nr_mode         = g_sdr.nr_mode;
  fs.nb_level        = g_sdr.nb_level;
  fs.nr_level        = g_sdr.nr_level;
  fs.bc_mode         = g_sdr.bc_mode;
  fs.rf_agc_on       = g_sdr.rf_agc_on;
  fs.usb_mode        = g_sdr.usb_mode;
  fs.usb_iq_stream   = g_sdr.usb_iq_stream;
  fs.ext_alc_on      = g_sdr.ext_alc_on;
  fs.ext_alc_range   = g_sdr.ext_alc_range;
  fs.fan_off         = Fan_IsEnabled() ? 0U : 1U;       /* 0 = old blob → AUTO */
  fs.spk_off         = CSDR_IsSpeakerAuto() ? 0U : 1U;  /* 0 = old blob → AUTO */
  fs.backlight       = s_backlight_pct;                 /* 0 = old blob → default */
  fs.ext_pa_on      = g_sdr.ext_pa_on ? 1U : 0U;
  fs.ext_pa_delay_p1 = (uint8_t)(g_sdr.ext_pa_delay_ms + 1U); /* ms+1: 0 = old blob */
  fs.ext_pa_drv      = g_sdr.ext_pa_max_drive;
  fs.pa_bias_src     = (g_sdr.pa_bias_src == PA_BIAS_SRC_DAC) ? PA_BIAS_SRC_EE_DAC
                                                             : PA_BIAS_SRC_EE_FIXED;
  fs.pa_bias1_p1     = (uint8_t)(g_sdr.pa_bias1 + 1U);  /* level+1: 0 = old blob */
  fs.pa_bias2_p1     = (uint8_t)(g_sdr.pa_bias2 + 1U);
  fs.pa_idq_t10      = (uint8_t)(g_sdr.pa_idq_ma / 10U);
  /* ATU: carved from si5351_cal tail — 0 = pre-ATU blob → tuner off */
  fs.atu_enabled     = g_atu.enabled   ? 1U : 0U;
  fs.atu_auto        = g_atu.auto_tune ? 1U : 0U;

  /* TX / audio */
  fs.mic_gain        = g_sdr.mic_gain;
  fs.digi_gain       = g_sdr.digi_gain;
  fs.tx_power           = g_sdr.tx_power ? g_sdr.tx_power : TX_POWER_STORED_0;
  fs.pa_watts           = g_sdr.pa_watts;
  fs.tx_audio_low_hz    = g_sdr.tx_audio_low_hz;
  fs.tx_audio_high_hz   = g_sdr.tx_audio_high_hz;
  fs.notch_on           = g_sdr.notch_on ? 1U : 0U;
  fs.notch_hz           = g_sdr.notch_hz;
  fs.bass_db            = g_sdr.bass_db;
  fs.treble_db          = g_sdr.treble_db;
  fs.vox_on             = g_sdr.vox_on ? 1U : 0U;
  fs.vox_gain           = g_sdr.vox_gain;
  fs.vox_delay_ms       = g_sdr.vox_delay;
  fs.pa_oc_limit_idx = g_sdr.pa_oc_limit_idx;
  fs.pwr_scale       = g_sdr.pwr_scale;
  fs.marker_track    = g_sdr.marker_track ? 1U : 0U;
  /* CW settings */
  fs.cw_pitch_hz    = g_sdr.cw_pitch_hz;
  fs.cw_wpm         = g_sdr.cw_wpm;
  fs.keyer_mode     = g_sdr.keyer_mode;
  fs.paddle_reverse = g_sdr.paddle_reverse ? 1U : 0U;
  fs.sidetone_vol   = g_sdr.sidetone_vol;
  fs.cw_bkin        = g_sdr.cw_bkin;
  fs.cw_bk_delay_ms = g_sdr.cw_bk_delay_ms;
  fs.cw_reverse     = g_sdr.cw_reverse ? 1U : 0U;
  fs.cw_filter_hz   = g_sdr.cw_filter_hz;
  fs.cw_decode_on   = g_sdr.cw_decode_on ? 1U : 0U;
  fs.rtty_decode_on = g_sdr.rtty_decode_on ? 1U : 0U;
  fs.rtty_baud_idx  = g_sdr.rtty_baud_idx;
  fs.rtty_shift_idx = g_sdr.rtty_shift_idx;
  memcpy(fs.ft8_call, g_sdr.ft8_call, sizeof(fs.ft8_call));
  memcpy(fs.ft8_grid, g_sdr.ft8_grid, sizeof(fs.ft8_grid));
  fs.tx_src         = g_sdr.tx_src;
  fs.audio_gain_db   = g_sdr.audio_gain_db;

  /* Calibration */
  fs.xtal_ppm        = g_sdr.xtal_ppb;
  fs.xtal_cal_unit   = 1U;             /* field trên lưu ppb */
  fs.utc_offset_h    = (int8_t)GPS_NMEA_GetUtcOffset();
  fs.dc_i_offset     = g_sdr.dc_i_offset;
  fs.dc_q_offset     = g_sdr.dc_q_offset;
  fs.lo_offset_hz    = g_sdr.lo_offset_hz;
  fs.smeter_offset_db = g_sdr.smeter_offset_db;
  fs.agc_max_gain    = g_sdr.agc_max_gain;
  fs.iq_gain         = g_sdr.iq_gain;
  fs.iq_phase        = g_sdr.iq_phase;

  /* VFO B */
  fs.vfo_b_freq_hz     = g_sdr.vfo_b.freq_hz;
  fs.vfo_b_step        = (uint32_t)g_sdr.vfo_b.step;
  fs.vfo_b_bw_hz       = g_sdr.vfo_b.bw_hz;
  fs.vfo_b_sl_hz       = g_sdr.vfo_b.sl_hz;
  fs.vfo_b_mode        = (uint8_t)g_sdr.vfo_b.mode;
  fs.vfo_b_band_idx    = g_sdr.vfo_b.band_idx;
  fs.vfo_b_if_shift_hz = g_sdr.vfo_b.if_shift_hz;
  fs.active_vfo        = g_sdr.active_vfo;

  /* Async: erase/program advance one step per Flash_SaveTick() in CSDR_Loop —
   * the old synchronous call blocked the main loop 45–400 ms on the sector
   * erase, starving the USB audio pump and the key scan (audit F-03). */
  Flash_SaveSettingsAsync(&g_flash, &fs);
}

/* ══════════════════════════════════════════════════════════
 *  CSDR_Init  – gọi từ main.c USER CODE BEGIN 2
 * ══════════════════════════════════════════════════════════ */

void CSDR_Init(void)
{
  RuntimeDiag_Init();

  /* Power hold */
  PWR_Init();

  /* RTC — must be before flash restore so IsSet() works */
  RTC_Clock_Init();

  /* GPS NMEA time sync — USART2 RX (PD6); không GPS thì im lặng */
  GPS_NMEA_Init();

  /* ═══ I2C BUS SCANNER - find devices on I2C1 ═══
   * Kết quả trong dbg_i2c_devices[addr7bit] = 1 nếu device có mặt.
   * WM8731 thường ở 0x1A (CSB=0) hoặc 0x1B (CSB=1).
   * SI5351 thường ở 0x60.
   * Xem trong debugger: expand dbg_i2c_devices[] để thấy slot nào = 1 */
  for (uint8_t a = 1; a < 128; a++) {
    if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(a << 1), 2, 10) == HAL_OK) {
      dbg_i2c_devices[a] = 1;
      dbg_i2c_found_count++;
    }
  }

  /* Backlight: TIM8_CH4 (PC9).  SAI DMA IRQs: highest priority. */
  HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 0U, 0U);
  HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 0U, 0U);
  HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_4);
  CSDR_SetBacklight(BACKLIGHT_DEFAULT_PCT);   /* until the settings are read */

  /* Default when the settings blob does not load: demodulated audio, as
   * Factory Reset sets it.  (usb_iq_stream IS persisted — a default of IQ
   * here got saved and left WSJT-X & co. hearing raw IQ.) */
  g_sdr.usb_iq_stream = false;

  /* Flash: load settings */
  bool boot_flash_ok = (W25Q_Init(&g_flash, &hspi3, FLASH_CS_GPIO_Port, FLASH_CS_Pin) == HAL_OK);
  if (boot_flash_ok) {
    Flash_Settings_t fs;
    if (Flash_LoadSettings(&g_flash, &fs) == HAL_OK) {
      /* VFO A */
      if (fs.freq_hz >= CSDR_FREQ_MIN_HZ && fs.freq_hz <= CSDR_FREQ_MAX_HZ)
        g_sdr.freq_hz     = fs.freq_hz;
      /* Clamp against MODE_COUNT: an older firmware image may have persisted
       * a mode index (e.g. the now-removed FreeDV=7) that is out of range
       * for the current build's mode table — fall back to USB rather than
       * read past the mode-name/colour arrays. */
      g_sdr.mode          = (fs.mode < (uint8_t)MODE_COUNT) ? (SDR_Mode_t)fs.mode : MODE_USB;
      /* Clamp: band_idx indexes g_band_cal[BAND_COUNT] directly in the RX/TX
       * gain paths — a blob from a build with a different band table must not
       * read out of bounds.  3 = 40 m, the struct-init default. */
      g_sdr.band_idx      = (fs.band_idx < BAND_COUNT) ? fs.band_idx : 3U;
      g_sdr.step          = (FreqStep_t)fs.step;
      g_sdr.bw_hz         = fs.bw_hz;
      g_sdr.sl_hz         = fs.sl_hz;
      g_sdr.if_shift_hz   = fs.if_shift_hz;
      /* Operating controls */
      g_sdr.volume        = fs.volume;
      g_sdr.squelch       = fs.squelch;
      g_sdr.att_db        = fs.att_db;
      g_sdr.agc_speed     = (fs.agc_speed <= 2U) ? fs.agc_speed : 1U;
      g_sdr.nb_on         = fs.nb_on;
      g_sdr.nr_mode       = (fs.nr_mode <= 2U) ? fs.nr_mode : 0U;
      g_sdr.nb_level      = fs.nb_level;
      g_sdr.nr_level      = (fs.nr_level <= 100U) ? fs.nr_level : 50U;
      g_sdr.bc_mode       = (fs.bc_mode <= 2U) ? fs.bc_mode : 0U;
      g_sdr.rf_agc_on     = fs.rf_agc_on;
      g_sdr.usb_mode      = (fs.usb_mode <= 1U) ? fs.usb_mode : 1U;
      g_sdr.usb_iq_stream = fs.usb_iq_stream;
      g_sdr.ext_alc_on    = fs.ext_alc_on;
      /* Carved from si5351_cal tail: old blobs read 0 → −4 V */
      g_sdr.ext_alc_range = (fs.ext_alc_range <= 2U) ? fs.ext_alc_range : 0U;
      Fan_SetEnabled(fs.fan_off != 1U);   /* 0 = old blob → AUTO */
      CSDR_SetSpeakerAuto(fs.spk_off != 1U);   /* 0 = old blob → AUTO */
      CSDR_SetBacklight((fs.backlight >= BACKLIGHT_MIN_PCT && fs.backlight <= 100U)
                        ? fs.backlight : BACKLIGHT_DEFAULT_PCT);
      /* Ext PA: fields carved from si5351_cal tail — 0 = pre-ext-pa blob */
      g_sdr.ext_pa_on       = (fs.ext_pa_on == 1U);
      g_sdr.ext_pa_delay_ms = (fs.ext_pa_delay_p1 >= 1U && fs.ext_pa_delay_p1 <= 51U)
                               ? (uint8_t)(fs.ext_pa_delay_p1 - 1U) : 25U;
      g_sdr.ext_pa_max_drive = (fs.ext_pa_drv >= 5U && fs.ext_pa_drv <= 100U)
                               ? fs.ext_pa_drv : 50U;
      /* PA bias: carved từ si5351_cal tail — 1 = DAC, 2 = FIXED, 0 = blob cũ
       * → PA_BIAS_SRC_DEFAULT (DAC: trimmer DNP trên PA_PCB), level 0 */
      g_sdr.pa_bias_src = (fs.pa_bias_src == PA_BIAS_SRC_EE_DAC)   ? (uint8_t)PA_BIAS_SRC_DAC
                        : (fs.pa_bias_src == PA_BIAS_SRC_EE_FIXED) ? (uint8_t)PA_BIAS_SRC_FIXED
                        : (uint8_t)PA_BIAS_SRC_DEFAULT;
      g_sdr.pa_bias1    = (fs.pa_bias1_p1 >= 1U && fs.pa_bias1_p1 <= 201U)
                          ? (uint8_t)(fs.pa_bias1_p1 - 1U) : 0U;
      g_sdr.pa_bias2    = (fs.pa_bias2_p1 >= 1U && fs.pa_bias2_p1 <= 201U)
                          ? (uint8_t)(fs.pa_bias2_p1 - 1U) : 0U;
      g_sdr.pa_idq_ma   = (fs.pa_idq_t10 >= 5U && fs.pa_idq_t10 <= 200U)
                          ? (uint16_t)(fs.pa_idq_t10 * 10U) : 500U;
      /* ATU: carved từ si5351_cal tail — 0 = blob cũ → tuner tắt, bypass */
      g_atu.enabled     = (fs.atu_enabled == 1U);
      g_atu.auto_tune   = (fs.atu_auto == 1U);
      /* TX / audio */
      g_sdr.mic_gain      = fs.mic_gain;
      g_sdr.digi_gain     = fs.digi_gain;
      /* 0 = old EEPROM → 100; a power the operator set to 0 comes back as 0 */
      g_sdr.tx_power        = (fs.tx_power == TX_POWER_STORED_0) ? 0U
                            : (fs.tx_power == 0U || fs.tx_power > 100U) ? 100U : fs.tx_power;
      g_sdr.pa_watts        = fs.pa_watts;
      g_sdr.pa_oc_limit_idx = (fs.pa_oc_limit_idx >= 10U && fs.pa_oc_limit_idx <= 200U)
                               ? fs.pa_oc_limit_idx : PA_OC_LIMIT_DEFAULT_IDX;
      /* 0 = blob saved by pre-pwr_scale firmware (field was zeroed padding) */
      g_sdr.pwr_scale       = (fs.pwr_scale >= 50U && fs.pwr_scale <= 200U)
                               ? fs.pwr_scale : 100U;
      /* 0 = pre-marker blob → Fix mode default; offset never persisted */
      g_sdr.marker_track    = (fs.marker_track == 1U);
      g_sdr.tx_audio_low_hz  = (fs.tx_audio_low_hz  >= 100U && fs.tx_audio_low_hz  <= 500U)
                               ? fs.tx_audio_low_hz  : 200U;
      g_sdr.tx_audio_high_hz = (fs.tx_audio_high_hz >= 2200U && fs.tx_audio_high_hz <= 3500U)
                               ? fs.tx_audio_high_hz : 2800U;
      g_sdr.notch_on  = (fs.notch_on != 0U);
      g_sdr.notch_hz  = (fs.notch_hz >= 100 && fs.notch_hz <= 4000) ? fs.notch_hz : 1000;
      g_sdr.bass_db   = (fs.bass_db   >= -10 && fs.bass_db   <= 10) ? fs.bass_db   : 0;
      g_sdr.treble_db = (fs.treble_db >= -10 && fs.treble_db <= 10) ? fs.treble_db : 0;
      g_sdr.vox_on    = (fs.vox_on != 0U);
      g_sdr.vox_gain  = (fs.vox_gain  <= 100U) ? fs.vox_gain  : 50U;
      g_sdr.vox_delay = (fs.vox_delay_ms >= 100U && fs.vox_delay_ms <= 2000U) ? fs.vox_delay_ms : 500U;
      g_sdr.audio_gain_db = fs.audio_gain_db;
      /* CW settings */
      g_sdr.cw_pitch_hz    = (fs.cw_pitch_hz  >= 300U && fs.cw_pitch_hz  <= 900U)  ? fs.cw_pitch_hz    : 700U;
      g_sdr.cw_wpm         = (fs.cw_wpm        >= 5U   && fs.cw_wpm        <= 40U)  ? fs.cw_wpm          : 20U;
      g_sdr.keyer_mode     = (fs.keyer_mode    <= 2U)                               ? fs.keyer_mode      : 0U;
      g_sdr.paddle_reverse = (fs.paddle_reverse != 0U);
      g_sdr.sidetone_vol   = (fs.sidetone_vol  <= 100U)                             ? fs.sidetone_vol    : 50U;
      g_sdr.cw_bkin        = (fs.cw_bkin       <= 2U)                               ? fs.cw_bkin         : 0U;
      g_sdr.cw_bk_delay_ms = (fs.cw_bk_delay_ms >= 50U && fs.cw_bk_delay_ms <= 2000U) ? fs.cw_bk_delay_ms : 200U;
      g_sdr.cw_reverse     = (fs.cw_reverse    != 0U);
      g_sdr.cw_filter_hz   = (fs.cw_filter_hz  >= 50U  && fs.cw_filter_hz  <= 500U) ? fs.cw_filter_hz   : 500U;
      g_sdr.cw_decode_on   = (fs.cw_decode_on  != 0U);
      /* Reused ft8_reserved byte: old blobs always wrote 0 → off */
      g_sdr.rtty_decode_on = (fs.rtty_decode_on == 1U);
      /* Carved from the si5351_cal tail: old blobs read 0 → 45.45/170 */
      g_sdr.rtty_baud_idx  = (fs.rtty_baud_idx  < RTTY_BAUD_COUNT)  ? fs.rtty_baud_idx  : 0U;
      g_sdr.rtty_shift_idx = (fs.rtty_shift_idx < RTTY_SHIFT_COUNT) ? fs.rtty_shift_idx : 0U;
      /* FT8 station: copy with forced termination; reject non-printable
       * garbage from old blobs (fields read 0 there → stay empty). */
      memcpy(g_sdr.ft8_call, fs.ft8_call, sizeof(g_sdr.ft8_call));
      memcpy(g_sdr.ft8_grid, fs.ft8_grid, sizeof(g_sdr.ft8_grid));
      g_sdr.ft8_call[sizeof(g_sdr.ft8_call) - 1U] = '\0';
      g_sdr.ft8_grid[sizeof(g_sdr.ft8_grid) - 1U] = '\0';
      for (uint8_t ci = 0U; ci < sizeof(g_sdr.ft8_call); ci++) {
        char cch = g_sdr.ft8_call[ci];
        if (cch != '\0' && (cch < ' ' || cch > 'Z')) { g_sdr.ft8_call[0] = '\0'; break; }
      }
      for (uint8_t ci = 0U; ci < sizeof(g_sdr.ft8_grid); ci++) {
        char cch = g_sdr.ft8_grid[ci];
        if (cch != '\0' && (cch < ' ' || cch > 'Z')) { g_sdr.ft8_grid[0] = '\0'; break; }
      }
      g_sdr.tx_src         = (fs.tx_src <= 1U) ? fs.tx_src : 0U;
      /* Calibration — blob cũ lưu ppm nguyên (unit=0), blob mới lưu ppb */
      g_sdr.xtal_ppb         = (fs.xtal_cal_unit == 1U)
                               ? fs.xtal_ppm : fs.xtal_ppm * 1000;
      GPS_NMEA_SetUtcOffset(fs.utc_offset_h);  /* clamp trong setter; blob cũ = 0 */
      g_sdr.dc_i_offset      = fs.dc_i_offset;
      g_sdr.dc_q_offset      = fs.dc_q_offset;
      g_sdr.lo_offset_hz     = fs.lo_offset_hz;
      g_sdr.smeter_offset_db = fs.smeter_offset_db;
      g_sdr.agc_max_gain     = (fs.agc_max_gain <= 200U) ? fs.agc_max_gain : 0U;
      g_sdr.iq_gain          = fs.iq_gain;
      g_sdr.iq_phase         = fs.iq_phase;
      /* VFO B */
      g_sdr.vfo_b.freq_hz     = fs.vfo_b_freq_hz;
      g_sdr.vfo_b.mode        = (fs.vfo_b_mode < (uint8_t)MODE_COUNT) ? (SDR_Mode_t)fs.vfo_b_mode : MODE_USB;
      g_sdr.vfo_b.band_idx    = (fs.vfo_b_band_idx < BAND_COUNT) ? fs.vfo_b_band_idx : 5U;
      g_sdr.vfo_b.step        = (FreqStep_t)fs.vfo_b_step;
      g_sdr.vfo_b.bw_hz       = fs.vfo_b_bw_hz;
      g_sdr.vfo_b.sl_hz       = fs.vfo_b_sl_hz;
      g_sdr.vfo_b.if_shift_hz = fs.vfo_b_if_shift_hz;
      g_sdr.active_vfo        = fs.active_vfo;
    }
    Flash_LoadBandCal(&g_flash, g_band_cal);  /* defaults kept on failure */
    Flash_LoadTxIqCal(&g_flash, g_tx_iq_cal); /* blank sector → identity */
    Flash_LoadSwrCal(&g_flash, g_swr_cal);    /* blank sector → no correction */
    ATU_MemLoad();   /* blank sector (no ATU ever fitted) → empty memory */
    /* Restore out-of-band TX unlock state + audit log (own flash sector,
     * survives Factory Reset).  Blank/invalid sector → locked, no history. */
    TxUnlock_Init(&g_flash);
  }
  SDR_UI_Init();

  /* Boot splash — logo ảnh từ SPI flash nếu có (flash_tool.py logo-upload),
   * không thì splash dựng sẵn.  Ở lại suốt phần init bên dưới với thanh
   * tiến trình; BootSplash_Finish() + SDR_UI_DrawFrame chạy TRƯỚC CAT/USB
   * Audio/SAI nên thời gian giữ màn hình không chạm pipeline audio/USB. */
  BootSplash_Begin(&g_flash, boot_flash_ok, g_sdr.ft8_call);
  BootSplash_Step(10U, "AUDIO CODEC");

  /* Delay nhỏ trước I2C để bus settle sau power-on */
  HAL_Delay(10);

  /* WM8731 */
  /* Compute LHPVOL from flash-loaded volume.  Same formula as csdr_apply_volume.
   * Boot recovery below guards vol=0; wm_out_vol is reused in the BYPASS-fix WM8731_Init. */
  if (g_sdr.volume == 0U) g_sdr.volume = 20U;  /* recover vol=0 before formula */
  uint8_t wm_out_vol = (uint8_t)(90U + ((uint16_t)g_sdr.volume * 31U / 100U));
  WM8731_Config_t wm = {
    .hi2c = &hi2c1, .i2c_addr = WM8731_I2C_ADDR,
    .sample_rate = CSDR_AUDIO_SAMPLE_RATE,
    .input_volume = 23U, .output_volume = wm_out_vol, .line_in = true
  };
  dbg_wm8731_ok = (uint32_t)WM8731_Init(&wm);  /* 0 = HAL_OK */
  if (dbg_wm8731_ok != HAL_OK) RuntimeDiag_SetFault(FAULT_CODEC);

  BootSplash_Step(20U, "LO SYNTHESIZER");
  /* SI5351 */
  dbg_si5351_ok = (uint32_t)SI5351_Init(&g_si5351, &hi2c1, SI5351_I2C_ADDR, SI5351_XTAL_HZ);
  if (dbg_si5351_ok == HAL_OK) {
    g_sdr.si5351_ok = true;
    SI5351_SetCorrection(&g_si5351, g_sdr.xtal_ppb);  /* cal từ EEPROM */
    SI5351_SetQSDFrequency(&g_si5351, g_sdr.freq_hz + CSDR_RxLoOffset());
  } else {
    RuntimeDiag_SetFault(FAULT_PLL);
  }

  BootSplash_Step(30U, "RF FRONT-END");
  /* PE4302 Attenuator */
  PE4302_Init(&g_att);
  PE4302_SetAttn_dB(&g_att, g_sdr.att_db);

  /* RF AGC — syncs tracked target to the hardware value set above */
  RFAGC_Init(&g_rfagc);
  g_rfagc.target_x2 = g_att.current_atten_x2;   /* no step-change on first update */
  RFAGC_SetEnabled(&g_rfagc, g_sdr.rf_agc_on, g_att.current_atten_x2);

  BootSplash_Step(40U, "PA PROTECTION");
  /* PA bias source: fixed trimmer hoặc MCP4822 trên shared control bus.
   * Init ép DAC về 0 (soft-reset không reset DAC), rồi nạp cấu hình đã load. */
  PA_Bias_Init();
  PA_Bias_Configure(g_sdr.pa_bias_src, g_sdr.pa_bias1, g_sdr.pa_bias2);

  /* QSE carrier-null DC trim (TIM1 PWM PA8/PA9) — g_tx_iq_cal đã load ở trên */
  TxDcTrim_Init();
  TxDcTrim_FollowBand(g_sdr.band_idx);
  if (g_sdr.pa_idq_ma < 50U || g_sdr.pa_idq_ma > 2000U)
    g_sdr.pa_idq_ma = 500U;   /* no-blob boot path: g_sdr zero-init */

  /* PA overcurrent protection: INA226 trên I2C2, ALERT hardware-gate bias line */
  PA_OC_Init(&hi2c2);
  { float _lim = (float)g_sdr.pa_oc_limit_idx * 0.1f;
    PA_OC_SetCurrentLimit(_lim);
    g_pa_cfg.current_warn_a = _lim * 0.75f;
    g_pa_cfg.current_trip_a = _lim * 0.90f; }

  /* PA protection manager: centralized state machine (foldback, trip, cooldown) */
  PA_Protect_Init();

  BootSplash_Step(50U, "FILTERS + ATU");
  /* BPF + LPF */
  BPF_LPF_Init();
  /* Filters only: the LO is already on the restored freq_hz.  Not
   * csdr_apply_band: it jumps to the band's default frequency, which threw the
   * saved one away at every power-on (G-09). */
  BPF_LPF_SetFrequency(g_sdr.freq_hz);

  /* ATU: 595 chain on the PA board, shared CTL bus + own RCLK/OE (atu.h).  Parks the relays in bypass
   * and, when the tuner is enabled, recalls the stored solution for the
   * restored frequency — the recall is keyed off freq_hz. */
  ATU_Init();
  if (g_atu.enabled) ATU_OnFreqChange(g_sdr.freq_hz);

  BootSplash_Step(60U, "DSP ENGINE");
  /* DSP */
  DSP_Init(&g_dsp, CSDR_AUDIO_SAMPLE_RATE);
  DSP_SetTxPassband(&g_dsp, (float)g_sdr.tx_audio_low_hz, (float)g_sdr.tx_audio_high_hz);
  DSP_SetNotch(&g_dsp, g_sdr.notch_on, (float)g_sdr.notch_hz);
  DSP_SetTone(&g_dsp, g_sdr.bass_db, g_sdr.treble_db);
  DSP_SetFrequency(&g_dsp, CSDR_RxLoOffset(), CSDR_AUDIO_SAMPLE_RATE);
  DSP_SetIFShift(&g_dsp, (int32_t)g_sdr.if_shift_hz, CSDR_AUDIO_SAMPLE_RATE);
  DSP_SetMode(&g_dsp, g_sdr.mode, CSDR_AUDIO_SAMPLE_RATE);
  DSP_SetBW(&g_dsp, (float)g_sdr.bw_hz);
  DSP_SetIQCorr(&g_dsp, g_sdr.iq_gain, g_sdr.iq_phase);
  g_dsp.agc.max_gain = AGC_MAX_GAIN(g_sdr.agc_max_gain);
  DSP_SetDCOffset(&g_dsp, g_sdr.dc_i_offset, g_sdr.dc_q_offset);
  AGC_SetMode(&g_dsp.agc, g_sdr.mode, g_sdr.agc_speed, CSDR_AUDIO_SAMPLE_RATE);
  DSP_NB_Set(&g_dsp, g_sdr.nb_on, g_sdr.nb_level);
  NRSpec_Init();  /* build NR2 FFT/window tables before any DSP_NR_Set */
  DSP_NR_Set(&g_dsp, g_sdr.nr_mode, g_sdr.nr_level);
  DSP_BC_Set(&g_dsp, g_sdr.bc_mode);
  DSP_SetSquelch(&g_dsp, g_sdr.squelch);
  /* LHPVOL is set by wm_out_vol in the WM8731_Init BYPASS-fix block below (after SAI start).
   * csdr_apply_volume is NOT called here — SAI has not started yet. */
  g_dsp.rx_volume_scale = (g_sdr.volume == 0U) ? 0.0f : 1.0f;
  /* CW-specific DSP init (after DSP_Init which seeds 700 Hz) */
  DSP_SetCWPitch(&g_dsp, g_sdr.cw_pitch_hz, CSDR_AUDIO_SAMPLE_RATE);
  DSP_SetCWReverse(&g_dsp, g_sdr.cw_reverse);
  if (g_sdr.mode == MODE_CW)
    DSP_SetBW(&g_dsp, (float)g_sdr.cw_filter_hz);
  BootSplash_Step(75U, "DECODERS");
  CWDec_Init(&g_cw_dec);
  g_cw_dec.dit_ms = 1200U / (uint32_t)g_sdr.cw_wpm;
  /* FT8 decoder — needs D2 SRAM clocks + FFT tables.  Stays disabled here;
   * only the full-screen FT8 app enables it (and disables it on exit). */
  FT8_Init();
  /* RTTY decoder — filter coefficients + framer; the tap gate itself is
   * recomputed every CSDR_Loop pass (mode + RX + enable). */
  RTTY_Init(CSDR_AUDIO_SAMPLE_RATE);
  RTTY_Configure(g_rtty_baud_x100[g_sdr.rtty_baud_idx],
                 g_rtty_shift_hz[g_sdr.rtty_shift_idx]);
  if (csdr_rtty_mode(g_sdr.mode))
    csdr_rtty_apply_reverse();
  /* [DEC] placeholder (SDR_UI_SetCWDecActive) vẽ lên INFO strip → arm sau
   * SDR_UI_DrawFrame, xem cuối phần splash bên dưới. */
  /* Keyer init */
  g_cw_keyer.mode          = (CWKeyerMode_t)g_sdr.keyer_mode;
  g_cw_keyer.paddle_reverse= g_sdr.paddle_reverse;
  g_cw_keyer.wpm           = g_sdr.cw_wpm;
  g_cw_keyer.bkin          = (CWBkin_t)g_sdr.cw_bkin;
  g_cw_keyer.bk_delay_ms   = g_sdr.cw_bk_delay_ms;
  CWKeyer_Init(&g_cw_keyer);

  BootSplash_Step(85U, "CONTROLS");
  /* Encoder – TIM4 quadrature (PD12/PD13), initialised as encoder in MX_TIM4_Init */
  Encoder_Init(&g_encoder, &htim4);

  /* PCA9555 button expander – all function keys on I2C2. */
  Input_Init();
  /* GT911 touch: RST/INT on PCA9555 P0.4/P0.3.  Only arms the state machine;
   * the ~90 ms reset sequence runs tick-gated from Touch_Task(). */
  Touch_Init();
  /* Selftest: when HAS_PCA9555=1 the init result is captured in the dbg counters;
   * when HAS_PCA9555=0 the driver is a no-op so probe directly to detect presence. */
#if HAS_PCA9555
  bool boot_keys_ok = (dbg_pca_timeout_count == 0U && dbg_pca_init_attempts > 0U);
#else
  bool boot_keys_ok = (HAL_I2C_IsDeviceReady(&hi2c2,
                           (uint16_t)INPUT_PCA9555_ADDR, 2U, 5U) == HAL_OK);
#endif
  Key_InitPCA(&k_menu, &g_pca9555_raw, PCA_BIT_MENU);
  Key_InitPCA(&k_f1,   &g_pca9555_raw, PCA_BIT_F1);
  Key_InitPCA(&k_f2,   &g_pca9555_raw, PCA_BIT_F2);
  Key_InitPCA(&k_f3,   &g_pca9555_raw, PCA_BIT_F3);
  Key_InitPCA(&k_f4,   &g_pca9555_raw, PCA_BIT_F4);
  Key_InitPCA(&k_band, &g_pca9555_raw, PCA_BIT_BAND);
  Key_InitPCA(&k_mode, &g_pca9555_raw, PCA_BIT_MODE);
  Key_InitPCA(&k_tune, &g_pca9555_raw, PCA_BIT_TUNE);
  Key_Init(&k_ptt, PTT_GPIO_Port, PTT_Pin);   /* PE1 – direct MCU */
  Key_Init(&k_pw,  PW_GPIO_Port,  PW_Pin);    /* PB12 – synced at end of init */

  /* Analog subsystem */
  Analog_Init();
  Fan_Init();

  /* Kết thúc splash: giữ đủ BOOT_SPLASH_MIN_MS (tính từ lúc hiện, init đã chạy
   * bên dưới), rồi vẽ khung UI.  Đặt TRƯỚC CAT/USB Audio/SAI: phần chờ và
   * LCD_Clear (~18 ms CPU) không rơi vào lúc pipeline audio/USB đã chạy. */
  BootSplash_Finish();
  SDR_UI_DrawFrame(CSDR_AUDIO_SAMPLE_RATE, DSP_FFT_SIZE, NULL);
  SDR_UI_SetYield(csdr_zone_pump);
  SDR_UI_SetFooterFreq((uint32_t)((int32_t)g_sdr.freq_hz - g_sdr.marker_offset_hz),
                         (uint32_t)g_sdr.step);  /* footer ruler follows the LO center */
  /* Booting straight into CW/RTTY: arm the INFO-strip [DEC] placeholder (it
   * is otherwise only set on mode change / F3 toggle). */
  if (g_sdr.mode == MODE_CW)
    SDR_UI_SetCWDecActive(g_sdr.cw_decode_on);
  else if (csdr_rtty_mode(g_sdr.mode))
    SDR_UI_SetCWDecActive(g_sdr.rtty_decode_on);

  /* USB CAT */
  CAT_Callbacks_t cb = {
    .set_freq        = cat_set_freq,
    .set_mode        = cat_set_mode,
    .set_tx          = cat_set_tx,
    .set_att         = cat_set_att,
    .set_volume      = cat_set_volume,
    .set_nr          = cat_set_nr,
    .set_nr_level    = cat_set_nr_level,
    .set_bc          = cat_set_bc,
    .set_nb          = cat_set_nb,
    .set_bw          = cat_set_bw,
    .set_agc_fast    = cat_set_agc_fast,
    .set_squelch     = cat_set_squelch,
    .set_rit_hz      = cat_set_rit_hz,
    .set_step        = cat_set_step,
    .get_freq        = cat_get_freq,
    .get_mode        = cat_get_mode,
    .get_tx          = cat_get_tx,
    .get_signal_db   = cat_get_signal,
    .get_att         = cat_get_att,
    .get_volume      = cat_get_volume,
    .get_nr          = cat_get_nr,
    .get_nr_level    = cat_get_nr_level,
    .get_bc          = cat_get_bc,
    .get_nb          = cat_get_nb,
    .get_bw          = cat_get_bw,
    .get_agc_fast    = cat_get_agc_fast,
    .get_squelch     = cat_get_squelch,
    .get_rit_hz      = cat_get_rit_hz,
    .get_step        = cat_get_step,
    .set_if_shift    = cat_set_if_shift,
    .get_if_shift    = cat_get_if_shift,
    .set_lo_cut      = cat_set_lo_cut,
    .get_lo_cut      = cat_get_lo_cut,
    /* VFO B + active-VFO selection */
    .set_vfo_b_freq  = cat_set_vfo_b_freq,
    .set_vfo_b_mode  = cat_set_vfo_b_mode,
    .set_vfo_b_bw    = cat_set_vfo_b_bw,
    .set_vfo_b_lo_cut = cat_set_vfo_b_lo_cut,
    .get_vfo_b_freq  = cat_get_vfo_b_freq,
    .get_vfo_b_mode  = cat_get_vfo_b_mode,
    .get_vfo_b_bw    = cat_get_vfo_b_bw,
    .get_vfo_b_lo_cut = cat_get_vfo_b_lo_cut,
    .set_active_vfo  = cat_set_active_vfo,
    .get_active_vfo  = cat_get_active_vfo,
    .set_rf_agc      = cat_set_rf_agc,
    .get_rf_agc      = cat_get_rf_agc,
    .set_tx_power    = cat_set_tx_power,
    .get_tx_power    = cat_get_tx_power,
    .get_swr_x100    = cat_get_swr_x100,
    .get_alc_meter_pct = cat_get_alc_meter_pct,
    .set_cw_wpm      = cat_set_cw_wpm,
    .get_cw_wpm      = cat_get_cw_wpm,
    .set_usb_stream  = cat_set_usb_stream,
    .get_usb_stream  = cat_get_usb_stream,
    .set_tune        = cat_set_tune,
    .get_tune        = cat_get_tune,
  };
  CAT_Init(&g_cat, &cb);
  csdr_rit_sync();   /* re-arm RIT restored from settings (CAT_Init clears rit_on) */

  /* USB Audio */
  USB_Audio_Init(&g_usb_audio);

  /* Menu */
  Menu_Init(&g_menu);
  Menu_SetReloadCb(csdr_menu_load);   /* the PC may ask before the menu is first opened */

  /* Start SAI DMA (provides BCLK/LRCK to WM8731) */
  HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
  /* Start TX first - it's MASTER and generates BCLK/LRCK for RX */
  (void)csdr_sai_start();
  HAL_Delay(10U);

  /* WM8731 BYPASS fix: WM8731 resets ALL registers (incl BYPASS=1, DACPD, IWL) on first MCLK.
   * (The "NACK while MCLK is active" seen on the breadboard was I2C noise, not
   * the codec — audit 12-09 F-11; runtime writes with SAI running work on the PCB.)
   * Fix: stop SAI (MCLK off) → full WM8731_Init (all 9 registers) → restart SAI.
   * Second MCLK start retains the registers written during MCLK-off. */
  {
    csdr_sai_stop();
    HAL_Delay(5U);  /* let MCLK line discharge */

    WM8731_Config_t wm_fix = {
      .hi2c         = &hi2c1,
      .i2c_addr     = WM8731_I2C_ADDR,
      .sample_rate  = CSDR_AUDIO_SAMPLE_RATE,
      .input_volume = 23U,
      .output_volume = wm_out_vol,
      .line_in      = true
    };
    dbg_wm8731_postinit_ok = (uint32_t)WM8731_Init(&wm_fix);  /* 0=HAL_OK */
    if (dbg_wm8731_postinit_ok == (uint32_t)HAL_OK) s_hp_level = wm_out_vol;

    (void)csdr_sai_start();
  }

  /* ── Self-test: record hardware presence, trigger top-bar warning if any fail ──
   * Results come from init return values already captured above — no extra I/O.
   * Boot continues normally regardless; no peripheral is disabled or retried. */
  SelfTest_Run(
    boot_flash_ok,
    (dbg_wm8731_ok    == (uint32_t)HAL_OK),
    g_sdr.si5351_ok,
    g_pa_oc.ina_ok,
    (dbg_sai_init_ret == (uint32_t)HAL_OK),
    boot_keys_ok
  );
  /* ── Critical fault reinit: one attempt for CODEC, PLL, INA ─────────────
   * These three make the radio non-functional or unsafe without them.
   * Runs unconditionally — independent of HW_FAULT_WARN.
   * SAI DMA is already running; all reinits are pure I2C, no audio impact.
   * On persistent failure HW_FAULT_* is set; CSDR_Loop will halt audio/RF. */
  {
    /* CODEC (WM8731) — audio codec */
    if (!g_selftest.items[1].ok) {
      uint8_t wm_vol2 = (g_sdr.volume == 0U) ? 0x2FU
                        : (uint8_t)(90U + ((uint16_t)g_sdr.volume * 31U / 100U));
      WM8731_Config_t wm2 = {
        .hi2c = &hi2c1, .i2c_addr = WM8731_I2C_ADDR,
        .sample_rate = CSDR_AUDIO_SAMPLE_RATE,
        .input_volume = 23U, .output_volume = wm_vol2, .line_in = true
      };
      dbg_wm8731_ok = (uint32_t)WM8731_Init(&wm2);
      if (dbg_wm8731_ok == HAL_OK) {
        uint8_t act[2] = { 0x12U, 0x01U };
        HAL_I2C_Master_Transmit(&hi2c1, WM8731_I2C_ADDR, act, 2U, 100U);
        g_selftest.items[1].ok = true;
      } else {
        HW_Fault_Set(HW_FAULT_CODEC);
      }
    }

    /* PLL (SI5351) — VFO / LO synthesis */
    if (!g_selftest.items[2].ok) {
      dbg_si5351_ok = (uint32_t)SI5351_Init(&g_si5351, &hi2c1,
                                              SI5351_I2C_ADDR, SI5351_XTAL_HZ);
      if (dbg_si5351_ok == HAL_OK) {
        g_sdr.si5351_ok = true;
        SI5351_SetCorrection(&g_si5351, g_sdr.xtal_ppb);
        SI5351_SetQSDFrequency(&g_si5351, g_sdr.freq_hz + CSDR_RxLoOffset());
        g_selftest.items[2].ok = true;
      } else {
        HW_Fault_Set(HW_FAULT_PLL);
      }
    }

  }

  /* SAI absent → no DMA audio stream → RX non-functional: treat as critical.
   * Set unconditionally so HW_Fault_IsCritical() always catches it. */
  if (!g_selftest.items[4].ok) HW_Fault_Set(HW_FAULT_SAI);

  /* INA226 absent → RX OK, TX blocked via PA_Protect_IsTxAllowed().
   * Set unconditionally so the TX guard fires regardless of HW_FAULT_WARN. */
  if (!g_selftest.items[3].ok) HW_Fault_Set(HW_FAULT_INA226);

#if HW_FAULT_WARN
  /* Truly non-critical: RX unaffected, warning header only. */
  if (!g_selftest.items[0].ok) HW_Fault_Set(HW_FAULT_FLASH);   /* FLASH */
  if (!g_selftest.items[5].ok) HW_Fault_Set(HW_FAULT_KEYS);    /* KEYS  */
#endif
  if (SelfTest_AnyFail()) g_sdr.display_dirty |= DIRTY_HDR;

  /* PW is typically still held from the power-on press: swallow it so its
   * release doesn't latch the FN layer. */
  Key_Sync(&k_pw);

  if (g_crash.code != CRASH_NONE)
    SDR_UI_ShowMessage(g_crash.code == CRASH_WATCHDOG ? "RESTARTED: SYSTEM HANG"
                                                      : "RESTARTED: SYSTEM FAULT");
  g_sdr.pwr_hold = true;
}

/* ══════════════════════════════════════════════════════════
 *  CSDR_Loop  – gọi trong while(1) của main.c
 * ══════════════════════════════════════════════════════════ */

/* ── SAI start / stop ─────────────────────────────────────────────────────
 * Main-loop context only: HAL_SAI_* wait on DMA locks and HAL_GetTick, neither
 * of which moves inside a priority-0 interrupt. */
static volatile bool     s_sai_restart_req = false;   /* set by HAL_SAI_ErrorCallback */
static volatile uint32_t dbg_sai_restart_cnt = 0U;

static void csdr_sai_stop(void)
{
  /* Abort, not DMAStop: it also clears the error flags and masks.  Slave first,
   * its disable completes at the end of a frame and needs the master's clock. */
  (void)HAL_SAI_Abort(&hsai_BlockB1);
  (void)HAL_SAI_Abort(&hsai_BlockA1);
}

static HAL_StatusTypeDef csdr_sai_start(void)
{
  memset(s_tx_buf, 0, sizeof(s_tx_buf));   /* no stale audio while it restarts */
  RuntimeDiag_TxHalfFilled(0U);
  RuntimeDiag_TxHalfFilled(1U);
  /* TX master first (BCLK/LRCK), RX slave right after: both DMA streams then
   * run in step, which gives every block the full 5.33 ms. */
  HAL_StatusTypeDef r = HAL_SAI_Transmit_DMA(&hsai_BlockA1, (uint8_t*)s_tx_buf,
                                             CSDR_AUDIO_BUF_TOTAL * 2U);
  for (volatile uint32_t i = 0U; i < 4800U; i++) { __NOP(); }
  if (r == HAL_OK)
    r = HAL_SAI_Receive_DMA(&hsai_BlockB1, (uint8_t*)s_rx_buf,
                            CSDR_AUDIO_BUF_TOTAL * 2U);
  dbg_sai_init_ret = (uint32_t)r;
  return r;
}

/* Restart after a SAI/DMA error, retried every 20 ms until it works. */
static void csdr_sai_service(void)
{
  static uint32_t s_try_ms = 0U;
  if (!s_sai_restart_req || (HAL_GetTick() - s_try_ms) < 20U) return;
  s_try_ms = HAL_GetTick();
  s_sai_restart_req = false;
  dbg_sai_restart_cnt++;
  csdr_sai_stop();
  if (csdr_sai_start() != HAL_OK) s_sai_restart_req = true;
}

/* Render slot.  A waterfall or spectrum push holds the main loop for 3-4 ms and
 * an audio block arrives every 5.33 ms: a push started at a random moment could
 * leave the next block ready only 5 µs before the TX DMA plays it.  So a long
 * render starts only right behind an audio block, one render per block; it is
 * then done about when the next block arrives.  A block that was itself late,
 * or other work since (encoder → SI5351 I2C), makes it wait for the next one. */
#define RENDER_SLOT_LATE_US     1000U   /* block start delay + time since its end */
#define RENDER_SLOT_MAX_SKIP    3U      /* the 3rd late slot in a row is used anyway */
#define RENDER_SLOT_NO_AUDIO_MS 12U     /* SAI stopped: do not hold the screen */
static bool     s_render_slot       = false;   /* cleared at the top of CSDR_Loop */
static uint8_t  s_render_skips      = 0U;
static uint32_t s_render_delay_us   = 0U;
static uint32_t s_render_open_cyc   = 0U;
static uint32_t s_render_audio_ms   = 0U;

static void csdr_render_slot_open(uint32_t delay_us)
{
  s_render_delay_us = delay_us;
  s_render_open_cyc = DWT->CYCCNT;
  s_render_audio_ms = HAL_GetTick();
  s_render_slot     = true;
}

/* Test the timer first: every call uses the slot up. */
static bool csdr_render_slot_take(void)
{
  if (!s_render_slot)
    return (HAL_GetTick() - s_render_audio_ms) >= RENDER_SLOT_NO_AUDIO_MS;
  s_render_slot = false;
  uint32_t late_us = s_render_delay_us
                   + (DWT->CYCCNT - s_render_open_cyc) / (SystemCoreClock / 1000000U);
  if (late_us > RENDER_SLOT_LATE_US && ++s_render_skips < RENDER_SLOT_MAX_SKIP)
    return false;
  s_render_skips = 0U;
  return true;
}

/* Next due time.  Adding the period keeps the average frame rate although each
 * frame waits for a slot; after a long pause the timer starts over. */
static uint32_t csdr_render_next(uint32_t t, uint32_t now, uint32_t period)
{
  return (now - t >= 2U * period) ? now : (t + period);
}

/* Process one ready half (0 = ping, 1 = pong) of the SAI buffers. */
static void csdr_process_audio_half(uint8_t half)
{
  uint32_t rx_seq = s_rx_ready_seq[half];
  if (rx_seq == s_rx_done_seq[half]) return;

  /* Byte offset 0 or 2048, size 256 × 2 × 4 = 2048 B: both 32-byte aligned. */
  int32_t *rx = s_rx_buf + (uint32_t)half * CSDR_AUDIO_BLOCK_SIZE * 2U;
  int32_t *tx = s_tx_buf + (uint32_t)half * CSDR_AUDIO_BLOCK_SIZE * 2U;

  uint32_t delay_us = RuntimeDiag_AudioHalfStart(half);
  /* The buffers are in .DMA_SRAM (MPU: NON_CACHEABLE), so the cache calls here
   * are no-ops.  Kept for safety if the MPU config ever changes. */
  SCB_InvalidateDCache_by_Addr((uint32_t*)rx,
      CSDR_AUDIO_BLOCK_SIZE * 2 * (int32_t)sizeof(int32_t));
  /* Feed USB ring from main-loop context, not ISR, to avoid starving the
   * USB OTG interrupt handler when the host opens the audio stream. */
  if (g_usb_audio.rx_streaming && g_sdr.usb_iq_stream && g_sdr.usb_mode != 0U)
    USB_Audio_WriteRX(&g_usb_audio, rx, CSDR_AUDIO_BLOCK_SIZE);
  if (half == 0U) {
    dbg_rx_sample_0 = rx[0];
    dbg_rx_sample_1 = rx[1];
  }
  RuntimeDiag_AudioBlockBegin();
  if (g_sdr.tx_mode) {
    /* Mic source: the modulator must read the half that has just been
     * recorded.  A fixed s_rx_buf pointer sent the ping half twice and
     * dropped every pong half. */
    if (g_dsp.mic_buf != NULL) g_dsp.mic_buf = rx;
    DSP_ProcessTX(&g_dsp, tx, CSDR_AUDIO_BLOCK_SIZE);
  } else {
    /* Track mode: tuning moves the marker, not the centre. */
    DSP_SetDisplayCentre((uint32_t)((int32_t)g_sdr.freq_hz - g_sdr.marker_offset_hz));
    DSP_Process(&g_dsp, rx, tx, CSDR_AUDIO_BLOCK_SIZE);
  }
  /* Every codec write stops the SAI clock for 76 µs (WM8731_QuietSai), i.e. a
   * T/R cycle takes ~58 B out of the RX ring and quick switching ran it dry.
   * While transmitting the PC gets silence, so top the ring up here, one packet
   * per block, where nobody hears it. */
  if (g_sdr.tx_mode && g_usb_audio.rx_streaming && g_sdr.usb_mode != 0U
      && g_usb_audio.rx_count < USB_AUDIO_RX_CUSHION_BYTES
           - CSDR_AUDIO_BLOCK_SIZE * USB_AUDIO_CHANNELS * USB_AUDIO_BYTES_PER_SAMPLE)
    USB_Audio_WriteRX(&g_usb_audio, NULL, 48U);
  /* TX: the buffer holds the modulator output, so send silence instead.  The
   * host keeps reading 1 packet/ms; skipping the write drained the ring and
   * counted ~1000 rx_underrun/s, and RX then resumed with no cushion. */
  if (g_usb_audio.rx_streaming && !g_sdr.usb_iq_stream && g_sdr.usb_mode != 0U)
    USB_Audio_WriteRX(&g_usb_audio, g_sdr.tx_mode ? NULL : tx,
                       CSDR_AUDIO_BLOCK_SIZE);
  RuntimeDiag_AudioBlockEnd();
  if (half == 0U) {
    dbg_dsp_process_cnt++;
    /* Force 1kHz test tone directly into TX buffer when dbg_force_tone=1.
     * Set this flag in debugger to verify SAI TX → WM8731 DAC path. */
    if (dbg_force_tone) {
      static uint32_t s_tone_ph = 0U;
      for (uint16_t i = 0U; i < CSDR_AUDIO_BLOCK_SIZE; i++) {
        s_tone_ph += 89478485U;  /* 1000/48000 * 2^32 = 89478485 → 1kHz */
        float sv = sinf(6.28318530f * (float)s_tone_ph * (1.0f/4294967296.0f));
        int32_t w = (int32_t)((uint32_t)(uint16_t)(int16_t)(int32_t)(sv * 16383.0f) << 16U);
        tx[i * 2U + 0U] = w;
        tx[i * 2U + 1U] = w;
      }
    }
    dbg_tx_sample_0 = tx[0];
    dbg_tx_sample_1 = tx[1];
    dbg_vol_scale_q16 = (uint32_t)(g_dsp.rx_volume_scale * 65536.0f);
    int32_t pk = 0;
    for (uint32_t i = 0U; i < CSDR_AUDIO_BLOCK_SIZE * 2U; i++) {
      int32_t v = tx[i]; if (v < 0) v = -v;
      if (v > pk) pk = v;
    }
    dbg_tx_peak = pk;
  }
  SCB_CleanDCache_by_Addr((uint32_t*)tx,
      CSDR_AUDIO_BLOCK_SIZE * 2 * (int32_t)sizeof(int32_t));
  RuntimeDiag_TxHalfFilled(half);
  RuntimeDiag_RxHalfConsumed(half, rx_seq);
  RuntimeDiag_AudioHalfEnd(half);
  s_rx_done_seq[half] = rx_seq;
  csdr_render_slot_open(delay_us);
}

static void csdr_process_audio_pending(void)
{
  csdr_sai_service();
  /* Older half first.  After a stall of more than 5.33 ms both halves wait, and
   * a fixed ping-then-pong order would swap two 5 ms blocks. */
  uint8_t older = (uint8_t)(s_rx_last_half ^ 1U);
  csdr_process_audio_half(older);
  csdr_process_audio_half((uint8_t)(older ^ 1U));
}

/* RX ring drift trim.  Called from CSDR_Loop and from CSDR_ProcessAudioPending,
 * because a full-screen page (FT8) can stay open for hours. */
static void csdr_usb_ring_trim(uint32_t now)
{
  /* ── E1. Host gone (cable pulled, PC asleep) ─────────────────────────────
   * No SET_INTERFACE arrives, so the capture stream still looks open while
   * nobody drains the RX ring; it filled up and the ring-pressure guard froze
   * spectrum + waterfall until the PC came back.  The 1 kHz SOF count tells
   * whether a host is there (the suspend event does not fire in every case).
   * BASEPRI 0x20 keeps the USB IRQ (SET_INTERFACE, ReadRXPacket) out. */
  {
    static uint32_t s_sof_check_ms = 0U;
    static uint32_t s_sof_last     = 0U;
    if (now - s_sof_check_ms >= 100U) {
      s_sof_check_ms = now;
      uint32_t sof   = dbg_usb_sof_cnt;
      /* USB Mode Off stops the producer: same treatment, so switching it back
       * on starts from a full cushion instead of an empty ring. */
      bool     alive = (sof != s_sof_last) && (g_sdr.usb_mode != 0U);
      s_sof_last     = sof;
      __set_BASEPRI(0x20U);
      if (g_usb_audio.rx_streaming && !alive)
        USB_Audio_SetRxStreaming(&g_usb_audio, false);
      else if (!g_usb_audio.rx_streaming && alive && Composite_AudioIN_IsStreaming())
        USB_Audio_SetRxStreaming(&g_usb_audio, true);
      __set_BASEPRI(0U);
    }
  }

  /* ── E2. USB/SAI RX ring hard trim (backstop) ────────────────────────────
   * USB_Audio_WriteRX holds the level sample by sample (USB_AUDIO_RX_LOW/HIGH),
   * so E2 and E3 should not fire in normal use; each E2 loses ≥ 4 ms of audio.
   * The RX ring (SAI→USB host) fills slightly faster than the host consumes
   * when the MCU PLL2 audio clock runs above the USB host's reference.
   * At ±50 ppm mismatch: ~9.6 bytes/sec drift → ring reaches the 40-packet
   * overrun threshold in ~12 minutes, causing sustained rx_overrun events.
   *
   * Detection: rx_count above 18 packets (3456 B) for 2 consecutive seconds
   *   while the USB host is actively receiving (usb_tx_frames ≥ 900/sec).
   * Correction: under BASEPRI = 0x20, advance rx_rd to discard the excess
   *   and restore rx_count to 14 packets (2688 B).  The trigger is only met
   *   near the top of the 1024-B sawtooth (just after a WriteRX), so the
   *   target is a peak, not a mean: 14 packets leaves ≈ 1664 B (8.7 ms)
   *   before the next WriteRX.  The former 8-packet target left 512 B
   *   (2.7 ms), less than one worst-case UI render (4.4 ms measured).
   * Before the sample-wise control this ran every 131 s at +39 ppm.
   *
   * rx_rd is ordinarily owned by the USB OTG IRQ (ReadRXPacket).  Writing it
   * here under BASEPRI = 0x20 is safe: that IRQ (priority 2, encoded 0x20)
   * is masked for the duration of the update.  SAI/DMA (priority 0) never
   * touch rx_rd.  re-check rx_count inside the CS to avoid uint16 underflow
   * if the IRQ drained the ring between the outer check and the CS entry. */
  {
    static uint32_t s_rx_drift_check_ms        = 0U;
    static uint32_t s_rx_drift_last_tx_frames  = 0U;
    static uint8_t  s_rx_drift_high_streak     = 0U;

    if (g_usb_audio.usb_streaming && now - s_rx_drift_check_ms >= 1000U) {
      s_rx_drift_check_ms = now;
      uint32_t tx_frames_this_sec = g_usb_audio.usb_tx_frames - s_rx_drift_last_tx_frames;
      s_rx_drift_last_tx_frames   = g_usb_audio.usb_tx_frames;

      if (tx_frames_this_sec >= 900U &&
          g_usb_audio.rx_count > (USB_AUDIO_RX_CUSHION_BYTES + 4U * USB_AUDIO_BYTES_PER_FRAME)) {
        if (++s_rx_drift_high_streak >= 2U) {
          __set_BASEPRI(0x20U);
          if (g_usb_audio.rx_count > USB_AUDIO_RX_CUSHION_BYTES) {
            uint16_t excess =
              (uint16_t)(g_usb_audio.rx_count - USB_AUDIO_RX_CUSHION_BYTES);
            g_usb_audio.rx_rd =
              (uint16_t)((g_usb_audio.rx_rd + excess) % USB_AUDIO_RING_SIZE);
            g_usb_audio.rx_count = (uint16_t)USB_AUDIO_RX_CUSHION_BYTES;
            g_usb_audio.rx_level_x64 = 0U;
            dbg_rx_drift_corrections++;
          }
          __set_BASEPRI(0U);
          s_rx_drift_high_streak = 0U;
        }
      } else {
        s_rx_drift_high_streak = 0U;
      }
    }
  }

  /* ── E3. RX ring underflow drift correction ──────────────────────────────
   * Mirror of E2 for the opposite drift direction: when the SAI PLL2 runs
   * slightly slower than the USB host's reference, rx_count drains to zero
   * and rx_underrun fires at ~1000 Hz indefinitely.
   *
   * Detection: rx_count < 2 packets (384 B) for 2 consecutive 1-second
   *   windows while the USB host is actively receiving (usb_tx_frames ≥ 900/sec).
   *   The 2-second streak avoids false triggers during normal startup or a
   *   momentary main-loop stall.
   *
   * Correction: under BASEPRI = 0x20, zero-fill the first 14 packets of the
   *   ring and reset rx_wr / rx_rd / rx_count to the same state as the
   *   SetStreaming prefill.  The 2688-B silent cushion keeps rx_count above
   *   the 192-B underrun threshold until the next WriteRX block arrives.
   *
   * Why reset to offset 0: the ring is nearly empty so there is nothing
   * worth preserving; starting at 0 avoids any partial-overlap with stale
   * data past the old rx_wr. */
  {
    static uint32_t s_rx_underdrift_check_ms     = 0U;
    static uint32_t s_rx_underdrift_tx_frames    = 0U;
    static uint8_t  s_rx_underdrift_low_streak   = 0U;

    if (g_usb_audio.usb_streaming && now - s_rx_underdrift_check_ms >= 1000U) {
      s_rx_underdrift_check_ms = now;
      uint32_t tx_frames_this_sec = g_usb_audio.usb_tx_frames - s_rx_underdrift_tx_frames;
      s_rx_underdrift_tx_frames   = g_usb_audio.usb_tx_frames;

      if (tx_frames_this_sec >= 900U &&
          g_usb_audio.rx_count < (2U * USB_AUDIO_BYTES_PER_FRAME)) {
        if (++s_rx_underdrift_low_streak >= 2U) {
          __set_BASEPRI(0x20U);
          if (g_usb_audio.rx_count < (2U * USB_AUDIO_BYTES_PER_FRAME)) {
            const uint16_t prefill = (uint16_t)USB_AUDIO_RX_CUSHION_BYTES;
            memset(g_usb_audio.rx_ring, 0, prefill);
            g_usb_audio.rx_wr    = prefill;
            g_usb_audio.rx_rd    = 0U;
            g_usb_audio.rx_count = prefill;
            g_usb_audio.rx_level_x64 = 0U;
            dbg_rx_underdrift_corrections++;
          }
          __set_BASEPRI(0U);
          s_rx_underdrift_low_streak = 0U;
        }
      } else {
        s_rx_underdrift_low_streak = 0U;
      }
    }
  }
}

/* ── PTT held by the PC ───────────────────────────────────────────────────
 * TX; over CAT keys the radio until RX; arrives.  With the cable pulled, the
 * PC asleep or USB Mode switched off, RX; can never arrive: release the over.
 * Only an over keyed by CAT; PTT key, VOX, keyer and TUNE have their own end.
 * A CAT program that hangs while the PC keeps the bus alive is NOT detected;
 * the PC tool keys with a lease instead (CSDR_RemotePtt). */
#define CAT_TX_USB_LOST_MS  1000U
static bool              s_tx_from_cat    = false;
static volatile bool     s_cat_link_reset = false;   /* set in the USB IRQ */
static volatile uint32_t dbg_cat_tx_released = 0U;
static bool              s_ptt_leased     = false;   /* the over ends at s_ptt_lease_ms + lease */
static uint32_t          s_ptt_lease_ms   = 0U;

static void csdr_cat_ptt_guard(uint32_t now)
{
  static uint32_t s_sof_last = 0U, s_sof_ms = 0U;
  uint32_t sof = dbg_usb_sof_cnt;
  if (sof != s_sof_last) { s_sof_last = sof; s_sof_ms = now; }
  if (!g_sdr.tx_mode || !s_tx_from_cat) {
    s_cat_link_reset = false;
    s_ptt_leased     = false;
    if (!g_sdr.tx_mode) s_tx_from_cat = false;   /* also when the key-down was refused */
    return;
  }
  bool usb_lost = s_cat_link_reset || g_sdr.usb_mode == 0U
               || (now - s_sof_ms) >= CAT_TX_USB_LOST_MS;
  /* signed: the lease may have been renewed after the caller read `now` */
  bool pc_lost  = s_ptt_leased && (int32_t)(now - s_ptt_lease_ms) >= (int32_t)CSDR_PTT_LEASE_MS;
  if (!usb_lost && !pc_lost) return;
  s_cat_link_reset = false;
  s_ptt_leased     = false;
  dbg_cat_tx_released++;
  cat_set_tx(false);
  SDR_UI_ShowMessage(usb_lost ? "TX OFF: USB LOST" : "TX OFF: PC LOST");
}

uint8_t CSDR_RemotePtt(CSDR_RemotePttOp_t op)
{
  if (op == CSDR_PTT_ON && g_sdr.usb_mode != 0U && !HW_Fault_IsCritical()) {
    cat_set_tx(true);          /* an over the operator has keyed stays theirs */
    s_ptt_leased = s_tx_from_cat;
  } else if (op == CSDR_PTT_OFF && g_sdr.tx_mode && s_tx_from_cat) {
    cat_set_tx(false);
  }
  /* KEEP never keys: an over the radio has ended stays ended. */
  bool held = g_sdr.tx_mode && s_tx_from_cat && s_ptt_leased;
  if (held) s_ptt_lease_ms = HAL_GetTick();
  return (uint8_t)((g_sdr.tx_mode ? 1U : 0U) | (held ? 2U : 0U));
}

/* CSDR_ProcessAudioPending — public wrapper around csdr_process_audio_pending.
 *
 * SAFE call sites: top-level CSDR_Loop body, or equivalent main-loop context
 *   where no LCD window is half written and no outer audio call is active.
 *
 * DO NOT call from inside LCD strip loops (spec_push_partial, SDR_UI_DrawSpectrum
 * full-push loop, or any tight render loop).  Doing so caused a runaway overrun
 * explosion in testing: repeated calls within a single render trip the USB
 * ring throttle path hundreds of times per second. */
void CSDR_ProcessAudioPending(void)
{
  RuntimeDiag_WatchdogKick();   /* full-screen pages and waits pump through here */
  csdr_process_audio_pending();
#if LCD_SHOT_ENABLE
  LCD_ShotPoll();
#endif
  if (LCD_HealthPoll(HAL_GetTick())) g_sdr.display_dirty |= DIRTY_ALL;
  Flash_SaveTick(&g_flash);   /* saves queued by a full-screen page */
  /* PCA9555 keys (F1-F4/BAND/MODE/TUNE) are only refreshed by Input_Scan()
   * (INT-driven since 06-22).  Full-screen loops that pump here but never
   * scanned (TX Unlock, Terms, GPS cal) saw g_pca9555_raw frozen — the TX
   * Unlock screen could not be left without the code (audit 2026-12-09 F-07).
   * Cheap: I2C only on a pending INT; fault state retries ≥100 ms apart. */
  Input_Scan();
  /* Every blocking full-screen loop (Cal, FT8, SWR scan, Terms, TX unlock)
   * pumps through here and never reaches CSDR_Loop — poll the power key at
   * the same 100 ms cadence so hold-to-power-off works on those screens too. */
  static uint32_t s_pwr_poll_ms = 0U;
  uint32_t now = HAL_GetTick();
  csdr_usb_ring_trim(now);
  csdr_cat_ptt_guard(now);
  if ((now - s_pwr_poll_ms) >= 100U) { s_pwr_poll_ms = now; PWR_Poll(); }
}

/* Draw a one-shot hardware-missing warning covering the SPEC+WF zone.
 * Builds the component list dynamically from g_hw_fault_mask so any
 * combination of failures is shown correctly.  Subsequent calls are
 * no-ops (s_drawn flag); display persists until reboot.
 *
 * Always compiled — called unconditionally from the critical-halt path in
 * CSDR_Loop regardless of HW_FAULT_WARN.  The non-critical call site in the
 * spectrum timer block is still gated by #if HW_FAULT_WARN. */
static void csdr_draw_hw_fault_warning(void)
{
  static bool s_drawn = false;
  if (s_drawn) return;
  s_drawn = true;

  LCD_FillRect(SPEC_X, SPEC_Y,
               (uint16_t)(SPEC_X + SPEC_W - 1U),
               (uint16_t)(WF_Y  + WF_H  - 1U),
               0x0000U);

  /* Build "FLASH CODEC PLL INA226 SAI KEYS" from active fault bits */
  char components[48] = "";
  if (g_hw_fault_mask & HW_FAULT_FLASH)  { strcat(components, "FLASH ");  }
  if (g_hw_fault_mask & HW_FAULT_CODEC)  { strcat(components, "CODEC ");  }
  if (g_hw_fault_mask & HW_FAULT_PLL)    { strcat(components, "PLL ");    }
  if (g_hw_fault_mask & HW_FAULT_INA226) { strcat(components, "INA226 "); }
  if (g_hw_fault_mask & HW_FAULT_SAI)    { strcat(components, "SAI ");    }
  if (g_hw_fault_mask & HW_FAULT_KEYS)   { strcat(components, "KEYS ");   }
  /* trim trailing space */
  size_t clen = strlen(components);
  if (clen > 0U) components[clen - 1U] = '\0';

  static uint16_t s_ln[LCD_W];
  /* Raw RGB565 — LCD_LineText/LCD_LineFill apply SWAP16 internally.
   * Do NOT pre-wrap with SWAP16 here; double-SWAP produces wrong colours. */
  const uint16_t FG1 = 0xF800U;   /* red      */
  const uint16_t FG2 = 0xF040U;   /* dark red */
  const uint16_t BG  = 0x0000U;

  const struct { const char *s; const AAFont_t *f; uint16_t fg; } ln[4] = {
    { "! HARDWARE NOT FOUND",       &AA_Med,    FG1 },
    { components,                   &AA_SmallB, FG2 },
    { "TRY REBOOT TO FIX",          &AA_Small,  UI_STATUS_LBL },
    { "IF NOT DONE CHECK HARDWARE", &AA_Small,  UI_STATUS_LBL },
  };
  uint16_t total_h = 0U;
  for (uint8_t i = 0U; i < 4U; i++) total_h = (uint16_t)(total_h + ln[i].f->height + (i ? 4U : 0U));
  uint16_t y = (uint16_t)(SPEC_Y + (SPEC_H + WF_H - total_h) / 2U);

  for (uint8_t i = 0U; i < 4U; i++) {
    uint16_t tw = LCD_TextWidth(ln[i].s, ln[i].f);
    uint16_t x  = tw < SPEC_W ? (uint16_t)((SPEC_W - tw) / 2U) : 0U;
    for (uint16_t r = 0U; r < ln[i].f->height; r++) {
      LCD_LineFill(s_ln, 0U, SPEC_W, BG);
      LCD_LineText(s_ln, x, r, ln[i].s, ln[i].f, ln[i].fg, BG);
      LCD_PushWindow(SPEC_X, (uint16_t)(y + r),
                     (uint16_t)(SPEC_X + SPEC_W - 1U), (uint16_t)(y + r),
                     s_ln, SPEC_W);
    }
    y = (uint16_t)(y + ln[i].f->height + 4U);
  }
}

void CSDR_PrepareShutdown(void)
{
  /* Re-entrancy guard: blocking helpers below may pump
   * CSDR_ProcessAudioPending → PWR_Poll while PW is still held. */
  static bool s_shutting_down = false;
  if (s_shutting_down) return;
  s_shutting_down = true;

  /* Power-off may now arrive from a blocking screen mid-TX (FT8 slot, SWR
   * scan carrier, TUNE): unkey first so RF stops before the 800 ms animation. */
  if (g_sdr.tx_mode || g_sdr.tune_mode) {
    g_sdr.tune_mode      = false;
    g_dsp.tx.tune_active = false;
    g_dsp.cw_key_out     = false;
    g_sdr.tx_mode        = false;
    csdr_apply_tx();
  }
  /* Let the RF tail leave before the relay opens (TX_RF_DRAIN_MS; bounded). */
  for (uint32_t t0 = HAL_GetTick(); s_rx_drain_pending && (HAL_GetTick() - t0) < 50U; ) {
    csdr_process_audio_pending();
    CSDR_PollTxSequencing();
  }
  HAL_GPIO_WritePin(T_R_SW_GPIO_Port, T_R_SW_Pin, GPIO_PIN_RESET);
  /* Kill PA bias in any case: Q6 turns off slowly (R123 30k × C61 1 µF ≈ 30 ms
   * through its linear region) — keep the PA drawing no idle current then. */
  PA_Bias_SetEnable(false);
  /* The flash writes below hold up the audio, and the DMA then repeats its last
   * block: speaker amp and headphone output off first. */
  csdr_spk_set_tx_mute(true);
  (void)csdr_hp_write(csdr_hp_level(0U));

  csdr_save_settings();
  /* Save is asynchronous (Flash_SaveSettingsAsync) and the animation below
   * never runs Flash_SaveTick — force completion before power drops. */
  Flash_SaveFlush(&g_flash);

  /* The out-of-band TX audit log too, when oob_tx_count moved this session.
   * It reads its flash sector first: no save may be running then. */
  TxUnlock_PersistCounters();
  Flash_SaveFlush(&g_flash);

  LCD_Clear(0x0000U);

  static uint16_t s_ln[LCD_W];
  const uint16_t FG  = 0xF800U;   /* red */
  const uint16_t DIM = 0x4A49U;   /* dim grey */
  const uint16_t BG  = 0x0000U;

  const char *title = "POWERING OFF";
  const AAFont_t *F = &AA_Med;
  uint16_t tw = LCD_TextWidth(title, F);
  uint16_t x0 = tw < LCD_W ? (uint16_t)((LCD_W - tw) / 2U) : 0U;

  uint16_t total_h = (uint16_t)(F->height + 8U + F->height);
  uint16_t y0 = (uint16_t)((LCD_H - total_h) / 2U);
  uint16_t y1 = (uint16_t)(y0 + F->height + 8U);

  for (uint16_t r = 0U; r < F->height; r++) {
    LCD_LineFill(s_ln, 0U, LCD_W, BG);
    LCD_LineText(s_ln, x0, r, title, F, FG, BG);
    LCD_PushWindow(0U, y0 + r, (uint16_t)(LCD_W - 1U), y0 + r, s_ln, LCD_W);
  }

  static const char *const dots[] = { "...", "..", "." };
  for (uint8_t i = 0U; i < 3U; i++) {
    uint16_t dw = LCD_TextWidth(dots[i], F);
    uint16_t xd = dw < LCD_W ? (uint16_t)((LCD_W - dw) / 2U) : 0U;
    for (uint16_t r = 0U; r < F->height; r++) {
      LCD_LineFill(s_ln, 0U, LCD_W, BG);
      LCD_LineText(s_ln, xd, r, dots[i], F, DIM, BG);
      LCD_PushWindow(0U, y1 + r, (uint16_t)(LCD_W - 1U), y1 + r, s_ln, LCD_W);
    }
    HAL_Delay(270U);
  }

  PWR_Shutdown();
}

/* RTTY decoder working modes: any linear sideband (voice or data) */
static bool csdr_rtty_mode(SDR_Mode_t m)
{
  return (m == MODE_USB || m == MODE_LSB || m == MODE_DIGU || m == MODE_DIGL);
}

/* Mark = higher RF tone; in USB/DIGU the audio spectrum is inverted vs the
 * LSB convention (mark on 2125 Hz), so the decoder bit sense swaps there. */
static void csdr_rtty_apply_reverse(void)
{
  RTTY_SetReverse(g_sdr.mode == MODE_USB || g_sdr.mode == MODE_DIGU);
}

/* Spectrum tuning markers at the expected tone pair — audio offsets are
 * signed by sideband (below the carrier in LSB/DIGL).  Cleared when the
 * decoder tap is off. */
static void csdr_rtty_update_ui_tones(void)
{
  if (g_rtty_tap_enable) {
    uint16_t shift = g_rtty_shift_hz[g_sdr.rtty_shift_idx];
    int32_t m = (int32_t)RTTY_MarkHz(shift);
    int32_t s = m + (int32_t)shift;
    if (g_sdr.mode == MODE_LSB || g_sdr.mode == MODE_DIGL) { m = -m; s = -s; }
    SDR_UI_SetRttyTones(m, s);
  } else {
    SDR_UI_SetRttyTones(0, 0);
  }
}

/* Called after any DSP_SetMode to sync CW decoder + UI strip */
static void csdr_on_mode_changed(SDR_Mode_t old_mode)
{
    /* AM low-IF: entering or leaving AM moves the RX LO by AM_LOW_IF_HZ,
     * which shifts the raw-ADC-safe marker window too (csdr_marker_bounds)
     * — reclamp first so a marker parked near the old window's edge can't
     * land in the alias zone once the LO moves, then retune nco_if/DSP NCO
     * (cheap) and finally SI5351 (blocking I2C — all callers are main-loop
     * context).  Skipped during TX and its drain: the LO is on the carrier;
     * csdr_finish_rx_hw re-derives the RX LO on release. */
    if ((old_mode == MODE_AM) != (g_sdr.mode == MODE_AM)) {
        int32_t lo_lim, hi_lim;
        csdr_marker_bounds(&lo_lim, &hi_lim);
        if (g_sdr.marker_offset_hz > hi_lim) g_sdr.marker_offset_hz = hi_lim;
        if (g_sdr.marker_offset_hz < lo_lim) g_sdr.marker_offset_hz = lo_lim;
        SDR_UI_SetSpecMarker(g_sdr.marker_offset_hz);
        csdr_apply_nco_if();
        DSP_SetFrequency(&g_dsp, CSDR_RxLoOffset(), CSDR_AUDIO_SAMPLE_RATE);
        if (g_sdr.si5351_ok && !CSDR_TxHwActive())
            SI5351_SetQSDFrequency(&g_si5351,
              (uint32_t)((int32_t)g_sdr.freq_hz - g_sdr.marker_offset_hz)
              + CSDR_RxLoOffset());
    }
    CWDec_Reset(&g_cw_dec, &g_dsp.cw_env);
    if (g_sdr.mode == MODE_CW) {
        /* Entering CW: apply CW-specific filter and pitch */
        DSP_SetBW(&g_dsp, (float)g_sdr.cw_filter_hz);
        g_sdr.bw_hz = (float)g_sdr.cw_filter_hz;
        DSP_SetCWPitch(&g_dsp, g_sdr.cw_pitch_hz, CSDR_AUDIO_SAMPLE_RATE);
        /* Seed the decoder WPM */
        g_cw_dec.dit_ms = 1200U / (uint32_t)g_sdr.cw_wpm;
    }
    /* Reset keyer — avoids phantom key-down from previous mode */
    CWKeyer_Reset(&g_cw_keyer);
    DSP_CwKeyFlush(&g_dsp);
    g_dsp.cw_key_out = false;
    if (g_sdr.mode == MODE_CW) {
        SDR_UI_SetCWDecActive(g_sdr.cw_decode_on);
    }
    if (old_mode == MODE_CW && g_sdr.mode != MODE_CW) {
        g_sdr.cw_decode_on = false;
        SDR_UI_SetCWDecActive(false);
        SDR_UI_ClearCWText();
    }
    /* RTTY decoder follows the CW decoder lifecycle: framing state never
     * survives a mode change; the enable flag survives moves within the
     * four working modes and auto-clears when leaving them. */
    RTTY_Reset();
    if (csdr_rtty_mode(g_sdr.mode)) {
        csdr_rtty_apply_reverse();
        SDR_UI_SetCWDecActive(g_sdr.rtty_decode_on);
        /* Sideband change flips the marker signs; tap-enable transitions
         * are handled by the CSDR_Loop gate block. */
        csdr_rtty_update_ui_tones();
    } else if (csdr_rtty_mode(old_mode)) {
        g_sdr.rtty_decode_on = false;
        /* Entering CW: the CW branch above already armed the strip */
        if (g_sdr.mode != MODE_CW) SDR_UI_SetCWDecActive(false);
        SDR_UI_ClearCWText();
        SDR_UI_SetRttyTones(0, 0);
    }
}

/* Launch the full-screen FT8 monitor app (menu root ACTION "FT8").
 * The decoder tap only runs in DIGU/USB, so force DIGU first when needed —
 * same call sequence as a menu mode change.  The mode intentionally stays
 * DIGU after exit (the user is on an FT8 frequency).  On return, encoder
 * counts/button events accumulated while the app owned the input are
 * discarded so the VFO does not jump (same residue class as the Cal app). */
static void csdr_ft8_app_launch(void)
{
  /* Always force DIGU (not just from non-USB modes): DIGU bypasses RX AGC
   * (better decode) and the TX compressor (clean beacon tone), and the TX
   * drive comes from digi_gain — exactly the WSJT-X path. */
  if (g_sdr.mode != MODE_DIGU) {
    SDR_Mode_t old_mode = g_sdr.mode;
    g_sdr.mode  = MODE_DIGU;
    g_sdr.bw_hz = default_bw_for_mode(MODE_DIGU);
    g_sdr.sl_hz = 0U;
    DSP_SetMode(&g_dsp, MODE_DIGU, CSDR_AUDIO_SAMPLE_RATE);
    DSP_SetBW(&g_dsp, (float)g_sdr.bw_hz);
    AGC_SetMode(&g_dsp.agc, MODE_DIGU, g_sdr.agc_speed, CSDR_AUDIO_SAMPLE_RATE);
    csdr_apply_nco_if();
    csdr_on_mode_changed(old_mode);
  }
  /* The app pumps the DSP itself; keep the RTTY tap out of its audio path
   * and off its INFO strip.  CSDR_Loop re-arms the gate after return. */
  g_rtty_tap_enable = false;
  FT8_App_Run();
  (void)Encoder_GetDelta(&g_encoder);
  (void)Encoder_GetButton(&g_encoder);
  (void)Encoder_GetLongPress(&g_encoder);
  /* The app painted the FULL screen (incl. the static skeleton, which is
   * otherwise drawn only once at boot — DIRTY_ALL repaints dynamic zones
   * only).  Repaint the frame + footer ruler; the caller's DIRTY_ALL then
   * restores the rest against the caches the app already invalidated. */
  SDR_UI_DrawFrame(CSDR_AUDIO_SAMPLE_RATE, DSP_FFT_SIZE, csdr_zone_pump);
  SDR_UI_RedrawFooter();
}

/* System → Calibration (menu ACTION, dispatched from both the ENC and the F3
 * path).  Runs the blocking cal.c screen, applies + persists on Save, and
 * then starts a PA Bias tool picked inside it (PA Current Monitor / Bias
 * Calibration run non-blocking in CSDR_Loop, so Cal hands them back here). */
static void csdr_run_calibration(void)
{
  Cal_Params_t cp = {
    .xtal_ppb        = g_sdr.xtal_ppb,
    .iq_gain         = g_sdr.iq_gain,
    .iq_phase        = g_sdr.iq_phase,
    .dc_i_offset     = g_sdr.dc_i_offset,
    .dc_q_offset     = g_sdr.dc_q_offset,
    .audio_gain_db   = g_sdr.audio_gain_db,
    .mic_gain        = g_sdr.mic_gain,
    .smeter_offset_db= g_sdr.smeter_offset_db,
    .agc_max_gain    = g_sdr.agc_max_gain,
    .lo_offset_hz    = g_sdr.lo_offset_hz,
    .pa_watts        = g_sdr.pa_watts,
    .pa_oc_limit_idx = g_sdr.pa_oc_limit_idx,
    .pwr_scale       = g_sdr.pwr_scale,
    .pa_bias_src     = g_sdr.pa_bias_src,
    .pa_bias1        = g_sdr.pa_bias1,
    .pa_bias2        = g_sdr.pa_bias2,
    .pa_idq_ma       = g_sdr.pa_idq_ma,
  };
  csdr_marker_recenter();  /* full-screen overlay: LO must sit at freq_hz */
  if (Cal_Run(&cp, &g_dsp)) {
    g_sdr.xtal_ppb        = cp.xtal_ppb;
    g_sdr.iq_gain         = cp.iq_gain;
    g_sdr.iq_phase        = cp.iq_phase;
    g_sdr.dc_i_offset     = cp.dc_i_offset;
    g_sdr.dc_q_offset     = cp.dc_q_offset;
    g_sdr.audio_gain_db   = cp.audio_gain_db;
    g_sdr.mic_gain        = cp.mic_gain;
    g_sdr.smeter_offset_db= cp.smeter_offset_db;
    g_sdr.agc_max_gain    = cp.agc_max_gain;
    g_dsp.agc.max_gain    = AGC_MAX_GAIN(g_sdr.agc_max_gain);
    g_sdr.lo_offset_hz    = cp.lo_offset_hz;
    g_sdr.pa_watts        = cp.pa_watts;
    g_sdr.pa_oc_limit_idx = cp.pa_oc_limit_idx;
    g_sdr.pwr_scale       = cp.pwr_scale;
    { float _lim = (float)cp.pa_oc_limit_idx * 0.1f;
      PA_OC_SetCurrentLimit(_lim);
      g_pa_cfg.current_warn_a = _lim * 0.75f;
      g_pa_cfg.current_trip_a = _lim * 0.90f; }
    /* PA bias: Configure only on change (it re-targets the DAC ramp) */
    if (cp.pa_bias_src != g_sdr.pa_bias_src || cp.pa_bias1 != g_sdr.pa_bias1 ||
        cp.pa_bias2 != g_sdr.pa_bias2) {
      g_sdr.pa_bias_src = cp.pa_bias_src;
      g_sdr.pa_bias1    = cp.pa_bias1;
      g_sdr.pa_bias2    = cp.pa_bias2;
      PA_Bias_Configure(g_sdr.pa_bias_src, g_sdr.pa_bias1, g_sdr.pa_bias2);
    }
    g_sdr.pa_idq_ma = cp.pa_idq_ma;
    DSP_SetIQCorr(&g_dsp, g_sdr.iq_gain, g_sdr.iq_phase);
    DSP_SetDCOffset(&g_dsp, g_sdr.dc_i_offset, g_sdr.dc_q_offset);
    DSP_SetFrequency(&g_dsp, CSDR_RxLoOffset(), CSDR_AUDIO_SAMPLE_RATE);
    if (g_sdr.si5351_ok) {
      csdr_process_audio_pending();   /* I2C + 1 ms PLL wait, then a full redraw */
      SI5351_SetCorrection(&g_si5351, g_sdr.xtal_ppb);
      SI5351_SetQSDFrequency(&g_si5351, g_sdr.freq_hz + CSDR_RxLoOffset());
      csdr_process_audio_pending();
    }
    csdr_save_settings();

    if (cp.post_action == CAL_POST_IDQ_MONITOR) {
      PA_IdqView_Open();
    } else if (cp.post_action == CAL_POST_BIAS_CAL) {
      if (PA_BiasCal_Start(g_sdr.pa_idq_ma))
        SDR_UI_DrawCWText("IDQ CAL RUNNING...");
      else
        SDR_UI_ShowMessage("IDQ CAL: NEED DAC MODE+INA226");
    }
  } else {
    /* Cancelled — restore live DSP state from saved settings.
     * GPS Cal/Apply có thể đã nạp correction thử → trả về giá trị lưu. */
    DSP_SetIQCorr(&g_dsp, g_sdr.iq_gain, g_sdr.iq_phase);
    DSP_SetDCOffset(&g_dsp, g_sdr.dc_i_offset, g_sdr.dc_q_offset);
    g_dsp.agc.max_gain = AGC_MAX_GAIN(g_sdr.agc_max_gain);
    if (g_sdr.si5351_ok) {
      csdr_process_audio_pending();   /* I2C + 1 ms PLL wait, then a full redraw */
      SI5351_SetCorrection(&g_si5351, g_sdr.xtal_ppb);
      SI5351_SetQSDFrequency(&g_si5351, g_sdr.freq_hz + CSDR_RxLoOffset());
      csdr_process_audio_pending();
    }
  }
}

/* Public wrappers for full-screen apps (CSDR_Loop-equivalent context only) */
void CSDR_RequestTX(bool tx)
{
  if (g_sdr.tx_mode == tx) return;
  csdr_tx_take_over();
  g_sdr.tx_mode = tx;
  g_sdr.display_dirty |= DIRTY_ALL;
  csdr_apply_tx();
}

void CSDR_SaveSettings(void)
{
  csdr_save_settings();
}

/* RF AGC: update PE4302 attenuation from the raw ADC level.
 * Runs at RFAGC_INTERVAL_MS (20 ms), also in TX so the level window is
 * drained and the T/R transient gets blanked.  All SPI writes are bit-bang
 * and complete in < 2 µs — negligible main-loop impact. */
void CSDR_RfAgcPoll(void)
{
  static uint32_t t_rfagc = 0U;
  uint32_t now = HAL_GetTick();
  if (now - t_rfagc < RFAGC_INTERVAL_MS) return;
  t_rfagc = now;
  DSP_AdcLevel_t lvl;
  DSP_TakeAdcLevel(&g_dsp, &lvl);
  bool    ovl_was = g_rfagc.overload;
  uint8_t new_x2  = RFAGC_Update(&g_rfagc, &lvl, g_sdr.tx_mode);
  if (g_rfagc.overload != ovl_was) g_sdr.display_dirty |= DIRTY_HDR;
  if (new_x2 != RFAGC_NO_CHANGE) {
    PE4302_SetAttn_Raw(&g_att, new_x2);
    g_sdr.att_db = g_att.current_atten_db;  /* keep integer field in sync for CAT */
    g_sdr.display_dirty |= DIRTY_SBR | DIRTY_HDR;
  }
}

void CSDR_Loop(void)
{
  RuntimeDiag_MainLoopBeat();
#if LCD_SHOT_ENABLE
  LCD_ShotPoll();
#endif
  if (LCD_HealthPoll(HAL_GetTick())) g_sdr.display_dirty |= DIRTY_ALL;

  /* PA overcurrent: xử lý fault từ EXTI ISR (tắt TX, báo lỗi UI, xóa INA226 latch) */
  PA_OC_HandleFaultInLoop();

  /* ── Critical hardware fault: CODEC / PLL / SAI absent after reinit ──
   * Audio and RF are non-functional.  Skip the DSP/audio/RF pipeline;
   * keep fault overlay, watchdog, power management, and CAT/CDC alive so
   * the flash tool and remote diagnostics still work over USB. */
  if (HW_Fault_IsCritical()) {
    static uint32_t s_crit_disp_ms = 0U;
    static uint32_t s_crit_cat_ms  = 0U;
    uint32_t now_c = HAL_GetTick();
    if ((now_c - s_crit_disp_ms) >= 500U) {
      s_crit_disp_ms = now_c;
      csdr_draw_hw_fault_warning();
    }
    RuntimeDiag_ServiceSlow(now_c);
    RuntimeDiag_WatchdogKick();
    PWR_Poll();
    FlashProto_Process();
    csdr_restart_poll();
    if (g_sdr.usb_mode != 0U) {
      if ((now_c - s_crit_cat_ms) >= 10U) {
        s_crit_cat_ms = now_c;
        CAT_Process(&g_cat);
      }
      CAT_FlushTX(&g_cat);
    }
    return;
  }

  s_render_slot = false;   /* a slot left from the last pass is stale by now */
  csdr_process_audio_pending();

  /* Input: refresh PCA9555 once, then dispatch encoder + keys */
  Input_Scan();
  /* GT911 touch: 20 ms poll of 0x814E, no I2C while transmitting. */
  Touch_Task(HAL_GetTick(), g_sdr.tx_mode != 0);
  csdr_handle_encoder();
  csdr_handle_keys();
  csdr_handle_touch();

  /* CW keyer: its key-down/key-up events go to the DSP, which plays them on the
   * sample clock.  TUNE owns the key while it runs (cw_key_out). */
  g_dsp.cw_key_out = g_sdr.tune_mode;
  if (!g_sdr.tune_mode && g_sdr.mode == MODE_CW) {
    CWKeyer_Update(&g_cw_keyer);
    for (uint8_t i = 0U; i < g_cw_keyer.ev_n; i++)
      DSP_CwKeyPush(&g_dsp, g_cw_keyer.ev[i].t_ms, g_cw_keyer.ev[i].down);
  }
  /* BK-IN PTT.  Leaving CW or switching BK-IN off counts as a key release, and
   * the keyer ends only an over that it has raised.  The over lasts until the last
   * element is out: keying runs behind the paddle by the relay settling time. */
  if (!g_sdr.tune_mode) {
    static bool s_keyer_ptt_prev = false;
    bool ptt = (g_sdr.mode == MODE_CW) && (g_sdr.cw_bkin != BKIN_OFF)
               && (g_cw_keyer.ptt_out || (s_keyer_tx && g_sdr.tx_mode && DSP_CwKeyBusy(&g_dsp)));
    if (ptt != s_keyer_ptt_prev) {
      s_keyer_ptt_prev = ptt;
      bool manual_ptt = (k_ptt.state == KS_PRESSED || k_ptt.state == KS_HELD);
      if (ptt && !g_sdr.tx_mode && !manual_ptt) {
        csdr_tx_take_over();
        s_keyer_tx    = true;
        g_sdr.tx_mode = true;
        g_sdr.display_dirty |= (uint8_t)(DIRTY_HDR | DIRTY_VFO | DIRTY_SBR);
        csdr_apply_tx();
      } else if (!ptt && s_keyer_tx && g_sdr.tx_mode) {
        g_sdr.tx_mode = false;
        g_sdr.display_dirty |= (uint8_t)DIRTY_ALL;
        csdr_apply_tx();
      }
    }
  }

  { /* Keying without a transmission (paddle touched in RX, TX refused) is dropped.
     * A key already down when the transmission starts still counts. */
    static bool s_cw_tx_prev = false;
    bool cw_tx = g_sdr.tx_mode && g_sdr.mode == MODE_CW && !g_sdr.tune_mode;
    if (!cw_tx)
      DSP_CwKeyFlush(&g_dsp);
    else if (!s_cw_tx_prev && g_cw_keyer.key_down && !DSP_CwKeyBusy(&g_dsp))
      DSP_CwKeyPush(&g_dsp, HAL_GetTick(), true);
    s_cw_tx_prev = cw_tx;
  }

  /* CW decoder – main-loop timing decoder, runs every loop iteration.
   * CWDec_Update is cheap (a few compares); no timer guard needed.
   * Decoded text is pushed to the INFO strip when the buffer changes. */
  static bool s_cwdec_run = false;
  bool cwdec_run = g_sdr.cw_decode_on && g_sdr.mode == MODE_CW && !CSDR_TxHwActive();
  if (cwdec_run && !s_cwdec_run)
    CWDec_Reset(&g_cw_dec, &g_dsp.cw_env);   /* never across a gap (TX, decoder off) */
  s_cwdec_run = cwdec_run;
  if (cwdec_run) {
    if (CWDec_Update(&g_cw_dec, &g_dsp.cw_env)) {
      char cw_buf[CWDEC_TEXT_LEN + 1U];
      /* Reserve the persistent "[DEC] " prefix width so the newest chars
       * (tail of the ring) are not clipped at the right edge.  Text region
       * ends at SBR_X (RSSI column) — SBR_X == LCD_W without that column. */
      CWDec_GetText(&g_cw_dec, cw_buf,
                    (uint8_t)(SBR_X / 6U - SDR_UI_CW_PREFIX_CHARS));
      SDR_UI_DrawCWText(cw_buf);
    }
  }

  /* RTTY decoder – recompute the DSP tap gate (enable + working mode + RX;
   * also re-arms after the FT8 app or a TX cleared it), then run the framer.
   * RTTY_Poll is cheap: a few compares per queued edge, ~6 chars/s. */
  {
    bool want = g_sdr.rtty_decode_on && !g_sdr.tx_mode
                && csdr_rtty_mode(g_sdr.mode);
    if (want != g_rtty_tap_enable) {
      g_rtty_tap_enable = want;
      if (want) {
        csdr_rtty_apply_reverse();
        RTTY_Reset();          /* never resume mid-character across a gap */
      }
      csdr_rtty_update_ui_tones();   /* spectrum tone markers follow the tap */
    }
    if (g_rtty_tap_enable && RTTY_Poll()) {
      char rtty_buf[RTTY_TEXT_LEN + 1U];
      RTTY_GetText(rtty_buf,
                   (uint8_t)(SBR_X / 6U - SDR_UI_CW_PREFIX_CHARS));
      SDR_UI_DrawCWText(rtty_buf);
    }
  }

  /* FT8 decoder – cooperative tick, ≤~1.5 ms of STFT/search/LDPC work per
   * call; self-gates on DIGU/USB + RX and drives the INFO strip itself. */
  FT8_Poll();

  /* GPS NMEA → RTC: drain UART ring + parse; no-op tức thì khi không GPS */
  GPS_NMEA_Poll();

  /* Headphone jack detect — chỉ đọc GPIO + chống dội, không chạm I2C/audio */
  csdr_hp_det_poll(HAL_GetTick());

  /* Timed tasks */
  static uint32_t t_analog=0, t_fan=0, t_pwr=0, t_disp=0, t_cat=0, t_wf=0, t_spec=0, t_tx_spec=0;
  static uint32_t t_pa_prot = 0U;
  static uint32_t t_vox = 0U;
  static uint32_t t_tx_meter = 0U;
  static uint32_t t_pa_warn = 0U;
  uint32_t now = HAL_GetTick();

  csdr_fast_alc_tick();   /* ext-amp ALC, 1 ms (self rate-limited) */

  if (now - t_analog >= 100U) {
    t_analog = now;
    Analog_Update();
    SDR_UI_UpdateSMeter_SetVoltage((int16_t)(g_analog.voltage_mv / 100));
  }
  if (now - t_fan    >= 1000U){ t_fan    = now; Fan_Update(g_analog.temp_c); }
  if (now - t_pwr    >= 100U) { t_pwr    = now; PWR_Poll(); }

  /* PA protection manager: runs every 20 ms, independent of UI/audio rate.
   * Evaluates IIR-filtered SWR + temperature + current, drives foldback/trip
   * state machine, and applies power limits via request_gain_reapply(). */
  if (now - t_pa_prot >= 20U) {
    t_pa_prot = now;
    PA_Protect_Update();
  }

  /* VOX poll: every 20 ms; non-destructive peek at USB TX ring level. */
  if (now - t_vox >= 20U) {
    t_vox = now;
    csdr_vox_poll();
  }

  CSDR_RfAgcPoll();

  /* Spectrum: ~15 fps in RX.  Independent timer from waterfall — allows fast
   * peak-trace responsiveness without pulling the slower waterfall scroll rate.
   * Adaptive suppression mirrors the waterfall policy:
   *  a) rx_overrun_pending — ring overflow flagged this tick (read, not cleared —
   *     the waterfall block owns the clear on its 100 ms tick)
   *  b) rx ring occupancy > 75% — main-loop is falling behind
   *  c) RuntimeDiag UI-overload flag (set by waterfall hysteresis)
   * Hysteresis: once triggered, suppression holds for UI_OVERLOAD_DECAY_MS. */
  if (!g_sdr.tx_mode && (now - t_spec >= CSDR_UI_SPEC_RX_PERIOD_MS)
      && csdr_render_slot_take()) {
    t_spec = csdr_render_next(t_spec, now, CSDR_UI_SPEC_RX_PERIOD_MS);
#if HW_FAULT_WARN
    if (HW_Fault_Any()) { csdr_draw_hw_fault_warning(); } else
#endif
    if (!dbg_disable_lcd_dma) {
      static uint32_t s_spec_overload_ms = 0U;
      /* rx_streaming qualifier: ring occupancy is only meaningful while the
       * host holds AS-IN open.  Without it, a host that opens AS-OUT alone
       * (CSDR selected as the PC's playback device) leaves a ring that nobody
       * drains, and the pressure test would suppress the spectrum forever. */
      bool spec_ring_pressure = g_usb_audio.rx_streaming &&
                                (g_usb_audio.rx_overrun_pending ||
                                 (g_usb_audio.rx_count > USB_AUDIO_OVERRUN_BYTES));
      /* Do NOT use the waterfall load flag (dbg_ui_load_high) here: it reflects waterfall
       * suppression state and creates a circular feedback loop that permanently
       * kills spectrum whenever waterfall is suppressed (even spuriously). */
      if (spec_ring_pressure) {
        s_spec_overload_ms = UI_OVERLOAD_DECAY_MS;
      } else if (s_spec_overload_ms > CSDR_UI_SPEC_RX_PERIOD_MS) {
        s_spec_overload_ms -= CSDR_UI_SPEC_RX_PERIOD_MS;
      } else {
        s_spec_overload_ms = 0U;
      }
      if (s_spec_overload_ms > 0U) {
        /* Suppressed: yield audio but skip the 8 ms FMC render. */
        csdr_process_audio_pending();
        dbg_spec_skip_count++;
      } else {
        csdr_process_audio_pending();
        RuntimeDiag_UiRenderBegin();
        csdr_update_spectrum();
        RuntimeDiag_UiRenderEnd();
      }
    }
  } else if (g_sdr.tx_mode) {
    /* Do NOT reset t_spec here: let the RX spectrum timer run down so it fires
     * immediately (or nearly so) when TX ends, rather than waiting a full
     * 75 ms period after the transition. */
    if (now - t_tx_spec >= CSDR_UI_TX_SPEC_PERIOD_MS && csdr_render_slot_take()) {
      t_tx_spec = now;
      if (!dbg_disable_lcd_dma) {
        csdr_process_audio_pending();
        RuntimeDiag_UiRenderBegin();
        csdr_update_tx_spectrum();
        RuntimeDiag_UiRenderEnd();
      }
    }
    /* TX meter (ALC/SWR): update at 5 Hz — fast enough to track voice peaks. */
    if (now - t_tx_meter >= 200U) {
      t_tx_meter = now;
      SDR_UI_UpdateTXMeters((int32_t)csdr_alc_meter_update(),
                            (int32_t)(g_analog.swr_x100 / 10));
    }
  } else {
    t_tx_meter = now;  /* reset so meter fires immediately on next TX */
    csdr_alc_meter_reset();  /* drop stale compressor peak from last TX */
  }

  /* PA protection warning in the INFO zone: refresh at 500 ms.
   * Runs in both TX and RX mode so warning persists after a TRIP clears TX. */
  if (now - t_pa_warn >= 500U) {
    t_pa_warn = now;
    SDR_UI_UpdatePAWarn(PA_Protect_GetState(), PA_Protect_GetFault());
  }

  /* Waterfall: 10 fps in RX.  Frozen in TX to avoid the 480×72 FMC push
   * (8.06ms) competing with SAI TX DMA fill at WSJT-X audio deadlines. */
  if (!g_sdr.tx_mode && (now - t_wf >= CSDR_UI_WF_RX_PERIOD_MS)
      && csdr_render_slot_take()) {
    t_wf = csdr_render_next(t_wf, now, CSDR_UI_WF_RX_PERIOD_MS);
    /* Adaptive waterfall skip: suppress FMC push only under sustained ring load.
     *
     * Sole trigger: rx ring occupancy > 75% (real-time, same 100 ms tick).
     * Entry requires 2 consecutive high-pressure ticks (≥200 ms) to filter
     * isolated spikes.  Recovery: 150 ms (2 ticks) after pressure clears.
     *
     * rx_overrun_per_sec was removed: it updates once per second, so a brief
     * burst causes up to 2 s of false suppression after the cause clears.
     * rx_overrun_pending is consumed here only to drain the flag. */
    {
      static uint32_t s_wf_overload_ms   = 0U;
      static uint8_t  s_wf_overload_hits = 0U;  /* consecutive high-pressure ticks */

      /* Ring occupancy: sole suppression trigger.
       * rx_overrun_per_sec was removed — it is updated once per second so
       * even a brief overrun burst keeps waterfall suppressed for an entire
       * second after the cause clears.  ring_pressure is instantaneous (same
       * 100 ms tick) and the 2-hit hysteresis below already filters spikes.
       * tx_underrun_per_sec is irrelevant: waterfall is frozen during TX. */
      bool ring_pressure = g_usb_audio.rx_streaming &&
                           (g_usb_audio.rx_count > USB_AUDIO_OVERRUN_BYTES);
      if (g_usb_audio.rx_overrun_pending) g_usb_audio.rx_overrun_pending = false;

      if (ring_pressure) {
        if (s_wf_overload_hits < 2U) s_wf_overload_hits++;
        if (s_wf_overload_hits >= 2U) {
          s_wf_overload_ms = UI_OVERLOAD_DECAY_MS;
          dbg_ui_load_high = 1U;
        }
      } else {
        s_wf_overload_hits = 0U;
        if (s_wf_overload_ms > CSDR_UI_WF_RX_PERIOD_MS) {
          s_wf_overload_ms -= CSDR_UI_WF_RX_PERIOD_MS;
        } else {
          s_wf_overload_ms = 0U;
          dbg_ui_load_high = 0U;
        }
      }
      bool wf_suppressed = (s_wf_overload_ms > 0U);
      if (wf_suppressed) dbg_wf_skip_count++;
      SDR_UI_SetWaterfallSuppressed(wf_suppressed);
      RuntimeDiag_WfSkipReport(dbg_wf_skip_count, wf_suppressed);
    }
#if HW_FAULT_WARN
    if (!HW_Fault_Any())
#endif
    if (!dbg_disable_lcd_dma) {
      csdr_process_audio_pending();
      RuntimeDiag_UiRenderBegin();
      csdr_update_waterfall();
      RuntimeDiag_UiRenderEnd();
    }
  }
  /* Do NOT reset t_wf in TX mode: let the waterfall timer fire as soon as
   * TX ends rather than waiting another full 100 ms period. */

  uint32_t disp_period = g_sdr.tx_mode ? CSDR_UI_DISPLAY_TX_PERIOD_MS
                                       : CSDR_UI_DISPLAY_RX_PERIOD_MS;
  bool disp_due = (now - t_disp >= disp_period);
  bool dirty_due = g_sdr.display_dirty && !g_sdr.tx_mode;
  if (g_sdr.display_dirty && g_sdr.tx_mode &&
      (now - t_disp >= CSDR_UI_TX_DIRTY_MIN_MS)) {
    dirty_due = true;
  }
  if ((disp_due || dirty_due) && csdr_render_slot_take()) {
    t_disp = now;
    /* Piggyback the PW badge (measured fwd power) on the existing 1 Hz TX
     * meter cadence — same budget already spent on SWR/ALC, no new timer. */
    if (disp_due && g_sdr.tx_mode) g_sdr.display_dirty |= (uint8_t)DIRTY_VFO;
    if (!dbg_disable_lcd_dma) {
      csdr_process_audio_pending();
      RuntimeDiag_UiRenderBegin();
      csdr_refresh_display();
      RuntimeDiag_UiRenderEnd();
    }
  }
  csdr_usb_ring_trim(now);   /* E1..E3 */
  csdr_cat_ptt_guard(now);

  RuntimeDiag_ServiceSlow(now);
  RuntimeDiag_WatchdogKick();

  if (now - t_cat    >= 10U) {
    t_cat = now;
    if (g_sdr.usb_mode != 0U) CAT_Process(&g_cat); else CAT_DropPending(&g_cat);
    /* Before the dirty-flag consumers, so a re-key queued in the same tick
     * lands on up-to-date hardware state. */
    csdr_tx_seq_poll(now);
    { /* Split is switched over CAT: the VFO panel shows which VFO transmits. */
      static bool s_split_shown = false;
      if (csdr_tx_split() != s_split_shown) {
        s_split_shown = !s_split_shown;
        g_sdr.display_dirty |= DIRTY_VFO;
      }
    }
    /* Apply hardware changes deferred by CAT handlers — all blocking I2C/SPI/GPIO
     * happens here in main-loop context, never inside the CAT parser. */
    if (g_sdr.cat_freq_dirty) {
      g_sdr.cat_freq_dirty = false;
      DSP_SetFrequency(&g_dsp, CSDR_RxLoOffset(), CSDR_AUDIO_SAMPLE_RATE);
      if (g_sdr.si5351_ok && csdr_lo_follows_freq())
        /* RX: LO center = listening freq - marker offset (+ AM low-IF).
         * TX: the carrier must sit exactly at freq_hz (marker offset only
         * shapes the RX view; csdr_apply_tx restores it on TX→RX).
         * Split TX: the LO stays on VFO B (csdr_lo_follows_freq). */
        SI5351_SetQSDFrequency(&g_si5351,
          (uint32_t)((int32_t)g_sdr.freq_hz
                     - (g_sdr.tx_mode ? 0 : g_sdr.marker_offset_hz))
          + csdr_lo_offset_now());
      /* Filters follow the frequency, not the band: between ham bands the
       * LPF (in the RX path) must still pass freq_hz — general coverage.
       * Also covers a CAT VFO swap, where band_idx already changed. */
      BPF_LPF_SetFrequency(g_sdr.freq_hz);
      uint8_t _b = BPF_FreqToBand(g_sdr.freq_hz);
      if (_b != 0xFFU && _b != g_sdr.band_idx) {
        g_sdr.band_idx = _b;
        g_sdr.display_dirty |= DIRTY_SBL;
      }
    }
    if (g_sdr.cat_vol_dirty) {
      /* Defer SAI stop/start for 500ms after USB connect — keeps CAT responses timely
       * during flrig init sequence; dirty flag stays set and fires after window closes.
       * Also defer for as long as TX is active — csdr_apply_volume() re-arms
       * cat_vol_dirty itself in that case, so this just retries every tick. */
      if (!g_sdr.tx_mode &&
          (!s_usb_connect_tick || (now - s_usb_connect_tick) >= 500U)) {
        csdr_apply_volume(g_sdr.volume);
      }
    }
    if (g_sdr.cat_mode_dirty) {
      g_sdr.cat_mode_dirty = false;
      /* The real previous mode: csdr_on_mode_changed moves the LO and the NCO
       * only when it sees AM being entered or left. */
      SDR_Mode_t old_mode = s_cat_old_mode;
      /* Programs repeat MD with the same mode; that must not mute the audio. */
      if (g_dsp.mode != g_sdr.mode)
        DSP_SetMode(&g_dsp, g_sdr.mode, CSDR_AUDIO_SAMPLE_RATE);
      DSP_SetBW(&g_dsp, (float)g_sdr.bw_hz);
      AGC_SetMode(&g_dsp.agc, g_sdr.mode, g_sdr.agc_speed, CSDR_AUDIO_SAMPLE_RATE);
      csdr_on_mode_changed(old_mode);
      g_sdr.cat_rit_dirty = true;  /* recompute nco_if with updated sl_sign for new mode */
    }
    if (g_sdr.cat_tx_dirty) {
      g_sdr.cat_tx_dirty = false;
      csdr_apply_tx();
    }
    if (g_sdr.cat_att_dirty) {
      g_sdr.cat_att_dirty = false;
      PE4302_SetAttn_dB(&g_att, g_sdr.att_db);
      g_sdr.att_db = g_att.current_atten_db;
      /* Manual change: notify RF AGC so it respects the cooldown */
      RFAGC_NotifyManual(&g_rfagc, g_att.current_atten_x2);
      g_sdr.display_dirty |= DIRTY_SBR | DIRTY_HDR;
    }
    if (g_sdr.cat_rit_dirty) {
      g_sdr.cat_rit_dirty = false;
      /* nco_if = marker offset + IF shift + RIT + SL contribution.
       * SL (low-cut) shifts the passband centre away from DC:
       *   USB/CW/DIGU: +sl_hz (passband starts above carrier)
       *   LSB/DIGL:    -sl_hz (passband starts below carrier)
       *   AM/FM:        0     (symmetric / fixed filter, no low cut) */
      csdr_apply_nco_if();
    }
    /* Debounced freq save: write flash 3 s after the last freq change,
     * or immediately if flrig disconnected with a pending unsaved change.
     * Fresh tick: CAT_Process above may have armed it after `now` was read, and
     * the difference would wrap and save on every CAT step. */
    if (s_save_on_disconnect || (s_freq_save_tick && (HAL_GetTick() - s_freq_save_tick) >= 3000U)) {
      s_freq_save_tick      = 0U;
      s_save_on_disconnect  = false;
      csdr_save_settings();
    }
    /* ATU solution memory: same 3 s debounce.  ATU_MemFlush refuses while
     * transmitting or tuning, so keep the tick armed until it is queued. */
    if (s_atu_save_tick && (now - s_atu_save_tick) >= 3000U) {
      ATU_MemFlush();
      if (!ATU_MemDirty()) s_atu_save_tick = 0U;
    }
    /* Discard buffered PC TX audio when not transmitting.
     * Without this the ring fills to 9216 bytes and stays there,
     * causing every subsequent USB OUT packet to hit the overrun path.
     * BASEPRI = 0x20: masks USB OTG IRQ (priority 2 → 0x20) that writes
     * tx_wr via USB_Audio_WriteTX; SAI/DMA (priority 0) unmasked. */
    if (!g_sdr.tx_mode) g_usb_audio.tx_primed = false;   /* next key-down primes afresh */
    if (!g_sdr.tx_mode && g_usb_audio.tx_count > 0U) {
      __set_BASEPRI(0x20U);
      g_usb_audio.tx_rd    = g_usb_audio.tx_wr;
      g_usb_audio.tx_count = 0U;
      __set_BASEPRI(0U);
    }
  }

  /* Async settings save: advance one flash step (erase poll / next page).
   * No-op when idle; one 2-byte SR1 read per tick while a save is in flight. */
  Flash_SaveTick(&g_flash);

  /* DAC bias ramp + bù nhiệt — no-op khi FIXED hoặc đã tới target */
  PA_Bias_Tick();

  /* Carrier-null trim theo band RX; lúc TX giữ nguyên mức csdr_apply_tx đặt
   * (split khác band).  Chỉ ghi CCR khi đổi band/giá trị. */
  if (!g_sdr.tx_mode) TxDcTrim_FollowBand(g_sdr.band_idx);

  /* Auto-cal Idq: bơm máy trạng thái; khi xong commit mức mới + arm save.
   * Kết quả in ra dòng INFO (CW text) — decoder sẽ ghi đè sau. */
  PA_BiasCal_Tick();
  { uint8_t _lvl_a, _lvl_b; uint16_t _ma;
    uint8_t _st = PA_BiasCal_Poll(&_lvl_a, &_lvl_b, &_ma);
    if (_st == 1U) {
      /* Cả hai nửa push-pull (A=Q302, B=Q301) — xem pa_bias.h */
      g_sdr.pa_bias1 = _lvl_a;
      g_sdr.pa_bias2 = _lvl_b;
      PA_Bias_Configure(g_sdr.pa_bias_src, g_sdr.pa_bias1, g_sdr.pa_bias2);
      s_freq_save_tick = HAL_GetTick();  /* arm debounced save */
      char _msg[40];
      snprintf(_msg, sizeof(_msg), "IDQ OK %umA B1=%u B2=%u",
               (unsigned)_ma, (unsigned)_lvl_a, (unsigned)_lvl_b);
      SDR_UI_ShowMessage(_msg);
      g_sdr.display_dirty |= DIRTY_ALL;
    } else if (_st == 2U) {
      SDR_UI_ShowMessage("IDQ CAL FAILED");
      g_sdr.display_dirty |= DIRTY_ALL;
    } }

  /* PA Current Monitor: đo INA226 + vẽ lại một vùng mỗi nhịp (non-blocking) */
  PA_IdqView_Tick();

  /* ATU solution recall on frequency change.  Watching freq_hz here catches
   * every source at once — encoder, CAT, band key, band overlay, VFO swap,
   * marker re-center — instead of sprinkling hooks through each of them.
   * Only a change of 100 kHz bucket matters, so tuning across a band costs
   * nothing; ATU_OnFreqChange itself defers the relay write when the change
   * lands mid-transmission. */
  { static uint32_t s_atu_bucket = 0xFFFFFFFFU;
    uint32_t _b = g_sdr.freq_hz / ATU_MEM_BUCKET_HZ;
    if (_b != s_atu_bucket) { s_atu_bucket = _b; ATU_OnFreqChange(g_sdr.freq_hz); } }

  /* ATU: cooperative tune state machine (one relay move + one SWR reading per
   * ATU_SETTLE_MS) plus the deferred relay write parked by a mid-TX frequency
   * change.  No-op when the tuner is idle. */
  ATU_Poll();
  /* Live progress on the INFO line — a tune takes ~2 s and moves relays the
   * whole time, so show it advancing rather than leaving the operator
   * wondering whether the radio has locked up. */
  { static uint32_t t_atu_ui = 0U;
    if (ATU_IsTuning() && (now - t_atu_ui) >= 250U) {
      t_atu_ui = now;
      SDR_UI_DrawCWText(ATU_StatusText());
    } }
  if (ATU_TakeRetuneNotice()) {      /* Auto Tune: high SWR this over */
    SDR_UI_ShowMessage("ATU: RETUNE ON NEXT TX");
  }
  { uint16_t _swr;
    uint8_t  _ast = ATU_PollResult(&_swr);
    if (_ast != 0U) {
      char _msg[28];
      if (_ast == 1U) {
        /* printf %f is disabled (newlib-nano) — split the fixed-point SWR */
        snprintf(_msg, sizeof(_msg), "ATU %s SWR %u.%02u",
                 g_atu.bypass ? "BYPASS" : "TUNED",
                 (unsigned)(_swr / 100U), (unsigned)(_swr % 100U));
        s_atu_save_tick = HAL_GetTick();   /* arm debounced memory flush */
      } else {
        snprintf(_msg, sizeof(_msg), "ATU TUNE FAILED");
      }
      SDR_UI_ShowMessage(_msg);
      g_sdr.display_dirty |= DIRTY_ALL;
    } }

  /* Flash protocol: execute any pending command and send response.
   * Runs before CAT_FlushTX so the CDC TX is free when CAT needs it. */
  FlashProto_Process();
  csdr_restart_poll();

  /* CAT TX flush — single call site, runs every main-loop tick (~1 ms).
   * Positioned AFTER CAT_Process so new responses are drained on the same
   * tick they are enqueued.  On non-Process ticks this retries any remaining
   * FIFO bytes that were deferred by a previous busy-guard hit. */
  if (g_sdr.usb_mode != 0U) CAT_FlushTX(&g_cat);
}

/* ══════════════════════════════════════════════════════════
 *  CSDR_SysTickCallback – gọi từ SysTick_Handler
 * ══════════════════════════════════════════════════════════ */
void CSDR_SysTickCallback(void)
{
  /* Guard: chỉ gọi sau khi CSDR_Init() hoàn thành.
   * Tránh HardFault khi HAL_Delay() được gọi trong quá trình
   * USB init (HAL_PCD_Init) trước khi g_encoder được khởi tạo. */
  if (g_sdr.pwr_hold)
    Encoder_Poll(&g_encoder);
}

/* ══════════════════════════════════════════════════════════
 *  CSDR_CDC_Receive – gọi từ usbd_cdc_if.c CDC_Receive_FS
 * ══════════════════════════════════════════════════════════ */
void CSDR_CDC_Receive(uint8_t *buf, uint32_t len)
{
  bool fp = FlashProto_IsActive();   /* first: it also ends a stale frame */
  if (len > 0U && (fp || buf[0] == FLASH_PROTO_MAGIC)) {
      FlashProto_Receive(buf, (uint16_t)len);
  } else if (g_sdr.usb_mode != 0U) {   /* Off: an old TX; must not wait for On */
      CAT_Receive(&g_cat, buf, (uint16_t)len);
  }
}

/* FP_CMD_STATE: memory reads only, no bus access. */
void CSDR_GetRemoteState(CSDR_RemoteState_t *s)
{
  float db = cat_get_signal();
  if (!(db > -200.0f)) db = -200.0f;    /* also NaN */
  if (db > 100.0f)     db = 100.0f;
  RuntimeDiag_Snapshot_t d;
  RuntimeDiag_GetSnapshot(&d);

  s->freq_hz       = g_sdr.freq_hz;
  s->other_freq_hz = g_sdr.vfo_b.freq_hz;
  s->rx_lo_hz      = (uint32_t)((int32_t)g_sdr.freq_hz - g_sdr.marker_offset_hz) + CSDR_RxLoOffset();
  s->bw_hz         = g_sdr.bw_hz;
  s->sl_hz         = g_sdr.sl_hz;
  s->fwd_mw        = g_analog.fwd_power_mw;
  s->marker_hz     = g_sdr.marker_offset_hz;
  s->rit_hz        = g_sdr.rit_hz;
  s->if_shift_hz   = g_sdr.if_shift_hz;
  s->signal_dbm10  = (int16_t)(db * 10.0f);
  s->cw_pitch_hz   = g_sdr.cw_pitch_hz;
  s->swr_x100      = PA_Protect_GetSwrX100();
  s->supply_mv     = g_analog.voltage_mv;
  s->pa_temp_c10   = g_analog.ntc_fault ? INT16_MIN : g_analog.temp_c;
  s->mcu_temp_c    = g_analog.mcu_temp_valid ? g_analog.mcu_temp_c : INT16_MIN;
  s->flags = (uint16_t)((g_sdr.tx_mode       ? CSDR_RS_TX      : 0U)
                      | (g_sdr.tune_mode     ? CSDR_RS_TUNE    : 0U)
                      | (g_cat.rit_on        ? CSDR_RS_RIT     : 0U)
                      | (g_cat.split_on      ? CSDR_RS_SPLIT   : 0U)
                      | (g_sdr.usb_iq_stream ? CSDR_RS_IQ      : 0U)
                      | (g_sdr.marker_track  ? CSDR_RS_TRACK   : 0U)
                      | (g_sdr.cw_reverse    ? CSDR_RS_CW_REV  : 0U)
                      | (Menu_IsOpen(&g_menu) ? CSDR_RS_MENU   : 0U)
                      | (g_rfagc.overload    ? CSDR_RS_OVL     : 0U)
                      | (g_sdr.usb_mode == 0U ? CSDR_RS_USB_OFF : 0U));
  s->mode       = (uint8_t)g_sdr.mode;
  s->band_idx   = g_sdr.band_idx;
  s->active_vfo = g_sdr.active_vfo;
  s->att_x2     = g_att.current_atten_x2;
  s->tx_power   = g_sdr.tx_power;
  s->alc_pct    = cat_get_alc_meter_pct();
  s->cpu_pct    = d.cpu_load_percent;
}

/* While transmitting only the drive settings may change, as the operator needs
 * them then; everything else waits for RX. */
bool CSDR_RemoteMenuSetOk(uint8_t slot)
{
  if (Menu_IsOpen(&g_menu) || HW_Fault_IsCritical()) return false;
  return !CSDR_TxHwActive() || slot == MENU_IDX_RFPOWER || slot == MENU_IDX_MICGAIN
      || slot == MENU_IDX_DIGIDRIVE;
}

_Static_assert(sizeof(RuntimeDiag_Audio_t) == 19U * 4U && sizeof(RuntimeDiag_Crash_t) == 7U * 4U,
               "CSDR_RemoteDiag_t no longer matches");
/* One answer fits in a frame and does not end on a full 64 B packet. */
_Static_assert(sizeof(CSDR_RemoteDiag_t) <= 252U && (sizeof(CSDR_RemoteDiag_t) + 4U) % 64U != 0U,
               "CSDR_RemoteDiag_t size");

void CSDR_GetRemoteDiag(CSDR_RemoteDiag_t *d, bool zero_audio)
{
  volatile uint32_t *a = (volatile uint32_t *)&g_audio_diag;
  const volatile uint32_t *c = (const volatile uint32_t *)&g_crash;

  d->uptime_ms  = HAL_GetTick();
  d->uid[0]     = HAL_GetUIDw0();
  d->uid[1]     = HAL_GetUIDw1();
  d->uid[2]     = HAL_GetUIDw2();
  d->cyc_per_us = SystemCoreClock / 1000000U;
  for (uint32_t i = 0U; i < 19U; i++) {
    d->audio[i] = a[i];
    if (zero_audio) a[i] = 0U;
  }
  d->sai_lost = rx_overrun_count;
  d->usb[0]   = g_usb_audio.rx_overrun;
  d->usb[1]   = g_usb_audio.rx_overrun_write;
  d->usb[2]   = g_usb_audio.rx_underrun;
  d->usb[3]   = g_usb_audio.tx_overrun;
  d->usb[4]   = g_usb_audio.tx_underrun;
  d->usb[5]   = g_usb_audio.dropped_packets;
  for (uint32_t i = 0U; i < 7U; i++) d->crash[i] = c[i];
  d->stack_free = RuntimeDiag_StackFree();
  d->hw_faults  = g_hw_fault_mask;
  d->pa_state   = (uint8_t)PA_Protect_GetState();
  d->pa_fault   = (uint8_t)PA_Protect_GetFault();
}

void CSDR_GetRemoteText(CSDR_RemoteText_t *t)
{
  _Static_assert(CSDR_REMOTE_TEXT_LEN == CWDEC_TEXT_LEN && CSDR_REMOTE_TEXT_LEN == RTTY_TEXT_LEN,
                 "text rings of another size");
  char buf[CSDR_REMOTE_TEXT_LEN + 1U] = {0};
  memset(t, 0, sizeof(*t));
  if (g_sdr.cw_decode_on && g_sdr.mode == MODE_CW) {
    t->source = 1U;
    t->head   = g_cw_dec.head;
    CWDec_GetText(&g_cw_dec, buf, (uint8_t)sizeof(buf));
  } else if (g_sdr.rtty_decode_on && csdr_rtty_mode(g_sdr.mode)) {
    t->source = 2U;
    t->head   = RTTY_TextHead();
    RTTY_GetText(buf, (uint8_t)sizeof(buf));
  }
  t->count = (uint8_t)strlen(buf);
  memcpy(t->text, buf, sizeof(t->text));
}

/* The PC has written settings or calibration to the flash: the radio reads them
 * only at boot, and its next save would overwrite them.  Restart without saving;
 * the delay lets the answer leave. */
#define RESTART_DELAY_MS  100U
static uint32_t s_restart_ms = 0U;       /* 0 = none asked for */

bool CSDR_RemoteRestart(void)
{
  if (CSDR_TxHwActive() || Flash_SaveBusy()) return false;
  s_restart_ms = HAL_GetTick() | 1U;
  return true;
}

static void csdr_restart_poll(void)
{
  if (s_restart_ms == 0U || (HAL_GetTick() - s_restart_ms) < RESTART_DELAY_MS) return;
  if (CSDR_TxHwActive()) { s_restart_ms = 0U; return; }      /* keyed meanwhile */
  PA_Bias_SetEnable(false);
  csdr_spk_set_tx_mute(true);            /* no click from the stopping codec clocks */
  (void)csdr_hp_write(csdr_hp_level(0U));
  NVIC_SystemReset();
}

/* Called from CDC_Close (USB disconnect) to flush stale parser state so the
 * reconnecting host does not see partial commands or queued responses from
 * the previous session. */
void CSDR_CDC_ResetCAT(void)
{
  /* Snapshot callbacks before CAT_Init wipes them via memset.
   * CAT_Init(&g_cat, &g_cat.cb) would zero g_cat.cb first and then copy
   * the already-zeroed struct back — losing all function pointers.
   * BASEPRI = 0x20: masks USB OTG IRQ (CAT_Receive appends to rx_len);
   * SAI/DMA (priority 0) unmasked — audio continues during this copy. */
  s_cat_link_reset = true;   /* the PC lost the port: see csdr_cat_ptt_guard */
  FlashProto_Init();
  CAT_Callbacks_t saved_cb;
  __set_BASEPRI(0x20U);
  saved_cb     = g_cat.cb;
  g_cat.rx_len = 0U;
  /* RIT and split belong to the radio, not to the USB connection. */
  bool rit = g_cat.rit_on, split = g_cat.split_on;
  __set_BASEPRI(0U);
  CAT_Init(&g_cat, &saved_cb);
  g_cat.rit_on   = rit;
  g_cat.split_on = split;
  /* If a freq change was pending (not yet flushed by debounce timer), save on next loop tick */
  if (s_freq_save_tick) s_save_on_disconnect = true;
  /* Open a 500ms window to suppress SAI stop/start volume apply during flrig init */
  s_usb_connect_tick = HAL_GetTick();
}

/* ══════════════════════════════════════════════════════════
 *  HAL Callbacks
 *  (ghi đè weak symbols từ HAL – không conflict với CubeMX)
 * ══════════════════════════════════════════════════════════ */
/* Time until the TX DMA starts to play this half; ideal = 5333 µs. */
static uint32_t csdr_tx_due_us(uint8_t half)
{
  const uint32_t n = CSDR_AUDIO_BUF_TOTAL * 2U;   /* words in the ring */
  uint32_t pos = n - __HAL_DMA_GET_COUNTER(hsai_BlockA1.hdmatx);
  uint32_t due = ((uint32_t)half * n / 2U + n - pos) % n;
  return due / 2U * 125U / 6U;                    /* 2 words per 48 kHz sample */
}

void HAL_SAI_RxHalfCpltCallback(SAI_HandleTypeDef *h)
{
  if (h->Instance == SAI1_Block_B) {
    s_rx_ready_seq[0] = RuntimeDiag_RxHalfIsr(0U);
    s_rx_last_half = 0U;
    g_audio_diag.tx_due_us = csdr_tx_due_us(0U);
    dbg_cb_half_count++;
    /* USB_Audio_WriteRX is intentionally NOT called here.
     * Calling USB functions from a DMA ISR starves the USB OTG IRQ when the
     * host opens a stream, causing the USB audio endpoint to hard-lock.
     * The main loop (CSDR_Loop) calls WriteRX after the RX sequence advances. */
  }
}

void HAL_SAI_RxCpltCallback(SAI_HandleTypeDef *h)
{
  if (h->Instance == SAI1_Block_B) {
    s_rx_ready_seq[1] = RuntimeDiag_RxHalfIsr(1U);
    s_rx_last_half = 1U;
    g_audio_diag.tx_due_us = csdr_tx_due_us(1U);
    dbg_cb_full_count++;
    /* USB_Audio_WriteRX moved to CSDR_Loop – see HAL_SAI_RxHalfCpltCallback. */
  }
}

void HAL_SAI_TxHalfCpltCallback(SAI_HandleTypeDef *h)
{
  if (h->Instance == SAI1_Block_A) {
    RuntimeDiag_TxHalfConsumedIsr(0U, g_sdr.tx_mode);
  }
}

void HAL_SAI_TxCpltCallback(SAI_HandleTypeDef *h)
{
  if (h->Instance == SAI1_Block_A) {
    RuntimeDiag_TxHalfConsumedIsr(1U, g_sdr.tx_mode);
  }
}

void HAL_SAI_ErrorCallback(SAI_HandleTypeDef *h)
{
  (void)h;
  dbg_sai_error_cnt++;
  RuntimeDiag_SetFault(FAULT_CODEC);
  /* Restarting here failed (DMA stream still locked by its own abort interrupt)
   * and left the radio silent until the next power cycle. */
  s_sai_restart_req = true;
}

/* ══════════════════════════════════════════════════════════
 *  Private functions
 * ══════════════════════════════════════════════════════════ */
static void csdr_apply_mode_idx(uint8_t m)
{
  SDR_Mode_t new_mode = (m < MODE_COUNT) ? (SDR_Mode_t)m : g_sdr.mode;
  SDR_Mode_t old_mode = g_sdr.mode;
  if (new_mode == old_mode) { g_sdr.display_dirty |= DIRTY_ALL; return; }
  if (!csdr_mode_change_ok()) return;
  g_sdr.mode  = new_mode;
  g_sdr.bw_hz = default_bw_for_mode(new_mode);
  g_sdr.sl_hz = 0U;
  DSP_SetMode(&g_dsp, g_sdr.mode, CSDR_AUDIO_SAMPLE_RATE);
  DSP_SetBW(&g_dsp, (float)g_sdr.bw_hz);
  AGC_SetMode(&g_dsp.agc, g_sdr.mode, g_sdr.agc_speed, CSDR_AUDIO_SAMPLE_RATE);
  csdr_apply_nco_if();
  csdr_on_mode_changed(old_mode);
  g_sdr.display_dirty |= (DIRTY_VFO | DIRTY_SBL | DIRTY_SBR);
}

static void csdr_apply_band(uint8_t band)
{
  uint32_t f = BPF_BandToFreq(band);
  /* Keyed non-split: a band jump would move the carrier off its filters. */
  if (csdr_lo_follows_freq() && !csdr_tx_retune_ok(f)) return;
  BPF_LPF_SetFrequency(f);   /* = bpf_map/lpf_map in band; no-op mid-TX (no hot switch) */
  g_sdr.freq_hz = f; g_sdr.band_idx = band;
  /* Band jump always re-centers the marker (LO retuned to f below) */
  if (g_sdr.marker_offset_hz != 0) {
    g_sdr.marker_offset_hz = 0;
    SDR_UI_SetSpecMarker(0);
    csdr_apply_nco_if();
  }
  DSP_SetFrequency(&g_dsp, CSDR_RxLoOffset(), CSDR_AUDIO_SAMPLE_RATE);
  if (g_sdr.si5351_ok && csdr_lo_follows_freq())
    SI5351_SetQSDFrequency(&g_si5351, f + csdr_lo_offset_now());
  g_sdr.display_dirty |= (DIRTY_HDR | DIRTY_VFO | DIRTY_SBL | DIRTY_SBR);
}

static void csdr_factory_reset(void)
{
  /* Preserve hardware calibration — these survive factory reset */
  int32_t  sv_xtal_ppb        = g_sdr.xtal_ppb;
  int32_t  sv_dc_i_offset     = g_sdr.dc_i_offset;
  int32_t  sv_dc_q_offset     = g_sdr.dc_q_offset;
  uint32_t sv_lo_offset_hz    = g_sdr.lo_offset_hz;
  int16_t  sv_smeter_offset   = g_sdr.smeter_offset_db;   /* agc_max_gain: not touched below */
  int16_t  sv_iq_gain         = g_sdr.iq_gain;
  int16_t  sv_iq_phase        = g_sdr.iq_phase;
  int16_t  sv_audio_gain_db   = g_sdr.audio_gain_db;
  uint8_t  sv_pa_watts        = g_sdr.pa_watts;
  uint8_t  sv_pa_oc_limit_idx = g_sdr.pa_oc_limit_idx;
  uint8_t  sv_pwr_scale       = g_sdr.pwr_scale;
  SDR_Mode_t old_mode         = g_sdr.mode;

  /* Reset operating state to factory defaults */
  g_sdr.freq_hz          = CSDR_FREQ_DEFAULT_HZ;
  g_sdr.mode             = MODE_USB;
  g_sdr.band_idx         = 3U;
  g_sdr.volume           = 20U;
  g_sdr.bw_hz            = 3000U;
  g_sdr.sl_hz            = 0U;
  g_sdr.if_shift_hz      = 0;
  g_sdr.squelch          = 0U;
  g_sdr.att_db           = 0U;
  g_sdr.step             = STEP_100;
  g_sdr.agc_speed        = 1U;
  g_sdr.nb_on            = false;
  g_sdr.nb_level         = 50U;
  g_sdr.nr_mode          = 0U;
  g_sdr.nr_level         = 50U;
  g_sdr.bc_mode          = 0U;
  g_sdr.rf_agc_on        = false;
  g_sdr.ext_alc_on       = false;
  g_sdr.ext_alc_range    = 0U;      /* −4 V */
  g_sdr.ext_pa_on        = false;
  g_sdr.ext_pa_delay_ms  = 25U;
  g_sdr.ext_pa_max_drive = 50U;
  /* ATU back to "not fitted": relays released, network out of the RF path.
   * The solution memory lives in its own flash sector and is cleared through
   * the ATU menu, not here — a factory reset of the radio's settings should
   * not silently discard hours of antenna tuning data. */
  ATU_SetEnabled(false);
  ATU_SetAuto(false);
  Fan_SetEnabled(true);   /* AUTO is the safe default: harmless with no fan fitted */
  CSDR_SetSpeakerAuto(true);
  CSDR_SetBacklight(BACKLIGHT_DEFAULT_PCT);
  g_sdr.mic_gain         = 50;
  g_sdr.digi_gain        = 70;
  g_sdr.tx_power         = 100U;
  g_sdr.tx_audio_low_hz  = 200U;
  g_sdr.tx_audio_high_hz = 2800U;
  g_sdr.notch_on         = false;
  g_sdr.notch_hz         = 1000;
  g_sdr.vox_on           = false;
  g_sdr.vox_gain         = 50U;
  g_sdr.vox_delay        = 500U;
  g_sdr.rit_hz           = 0;
  g_sdr.marker_track     = false;
  g_sdr.marker_offset_hz = 0;
  g_sdr.active_vfo       = 0U;
  g_cat.active_vfo       = 0U;
  g_cat.split_on         = false;
  g_sdr.bass_db          = 0;
  g_sdr.treble_db        = 0;
  g_sdr.vfo_b.freq_hz    = 14200000UL;
  g_sdr.vfo_b.mode       = MODE_USB;
  g_sdr.vfo_b.band_idx   = 5U;
  g_sdr.vfo_b.step       = STEP_100;
  g_sdr.vfo_b.rit_hz     = 0;
  g_sdr.vfo_b.bw_hz      = 3000U;
  g_sdr.vfo_b.sl_hz      = 0U;
  g_sdr.vfo_b.if_shift_hz = 0;
  g_sdr.usb_mode         = 1U;   /* On */
  g_sdr.usb_iq_stream    = false;
  g_sdr.tx_src           = 0U;   /* USB */
  g_sdr.cw_decode_on     = false;
  g_sdr.rtty_decode_on   = false;
  g_sdr.rtty_baud_idx    = 0U;
  g_sdr.rtty_shift_idx   = 0U;
  g_sdr.cw_pitch_hz      = 700U;
  g_sdr.cw_wpm           = 20U;
  g_sdr.keyer_mode       = 0U;
  g_sdr.paddle_reverse   = false;
  g_sdr.sidetone_vol     = 50U;
  g_sdr.cw_bkin          = 0U;
  g_sdr.cw_bk_delay_ms  = 200U;
  g_sdr.cw_reverse       = false;
  g_sdr.cw_filter_hz     = 500U;

  /* Restore calibration */
  g_sdr.xtal_ppb         = sv_xtal_ppb;
  g_sdr.dc_i_offset      = sv_dc_i_offset;
  g_sdr.dc_q_offset      = sv_dc_q_offset;
  g_sdr.lo_offset_hz     = sv_lo_offset_hz;
  g_sdr.smeter_offset_db = sv_smeter_offset;
  g_sdr.iq_gain          = sv_iq_gain;
  g_sdr.iq_phase         = sv_iq_phase;
  g_sdr.audio_gain_db    = sv_audio_gain_db;
  g_sdr.pa_watts         = sv_pa_watts;
  g_sdr.pa_oc_limit_idx  = sv_pa_oc_limit_idx;
  g_sdr.pwr_scale        = sv_pwr_scale;

  /* Apply to hardware and DSP */
  csdr_apply_band(3U);
  PE4302_SetAttn_dB(&g_att, 0U);
  RFAGC_SetEnabled(&g_rfagc, false, g_att.current_atten_x2);
  DSP_SetTxPassband(&g_dsp, 200.0f, 2800.0f);
  DSP_SetNotch(&g_dsp, false, 1000.0f);
  DSP_SetFrequency(&g_dsp, CSDR_RxLoOffset(), CSDR_AUDIO_SAMPLE_RATE);
  DSP_SetIFShift(&g_dsp, 0, CSDR_AUDIO_SAMPLE_RATE);
  DSP_SetMode(&g_dsp, MODE_USB, CSDR_AUDIO_SAMPLE_RATE);
  DSP_SetBW(&g_dsp, 3000.0f);
  AGC_SetMode(&g_dsp.agc, MODE_USB, true, CSDR_AUDIO_SAMPLE_RATE);
  DSP_NB_Set(&g_dsp, false, 50U);
  DSP_NR_Set(&g_dsp, 0U, 50U);
  DSP_BC_Set(&g_dsp, 0U);
  DSP_SetSquelch(&g_dsp, 0U);
  DSP_SetCWPitch(&g_dsp, 700U, CSDR_AUDIO_SAMPLE_RATE);
  DSP_SetCWReverse(&g_dsp, false);
  DSP_SetTone(&g_dsp, 0, 0);
  RTTY_Configure(g_rtty_baud_x100[0], g_rtty_shift_hz[0]);
  csdr_on_mode_changed(old_mode);   /* decoder strip, RTTY tones, keyer */
  SDR_UI_SetCWDecActive(false);
  SDR_UI_ClearCWText();
  csdr_rit_sync();
  SDR_UI_SetSpecMarker(0);
  g_cw_keyer.mode           = (CWKeyerMode_t)0U;
  g_cw_keyer.paddle_reverse = false;
  g_cw_keyer.wpm            = 20U;
  g_cw_keyer.bkin           = (CWBkin_t)0U;
  g_cw_keyer.bk_delay_ms   = 200U;
  g_cw_dec.dit_ms           = 1200U / 20U;
  csdr_apply_volume(20U);
  csdr_save_settings();
  g_sdr.display_dirty |= DIRTY_ALL;
}

/* ── PW-key FN layer ─────────────────────────────────────────────────────── */
#define FN_RIT_STEP_HZ   10
#define FN_RIT_MAX_HZ    9999   /* same range as the menu and CAT */
#define FN_SQL_STEP      5U

static void csdr_fn_set(bool on)
{
  if (s_fn_active == on) return;
  s_fn_active = on;
  g_sdr.display_dirty |= DIRTY_HDR;
}

static void csdr_fn_set_rit(int32_t hz)
{
  if (hz >  FN_RIT_MAX_HZ) hz =  FN_RIT_MAX_HZ;
  if (hz < -FN_RIT_MAX_HZ) hz = -FN_RIT_MAX_HZ;
  g_sdr.rit_hz = (int16_t)hz;
  csdr_rit_sync();
  g_sdr.display_dirty |= (DIRTY_VFO | DIRTY_SBR);   /* RIT is not persisted */
}

static void csdr_fn_set_squelch(int16_t sq)
{
  if (sq < 0)   sq = 0;
  if (sq > 100) sq = 100;
  g_sdr.squelch = (uint8_t)sq;
  DSP_SetSquelch(&g_dsp, g_sdr.squelch);
  g_sdr.display_dirty |= DIRTY_SBL;
  s_freq_save_tick = HAL_GetTick();
}

/* A=B: copy the active VFO into the inactive one (shown on the VFO sub-line) */
static void csdr_fn_vfo_copy(void)
{
  g_sdr.vfo_b.freq_hz     = g_sdr.freq_hz;
  g_sdr.vfo_b.mode        = g_sdr.mode;
  g_sdr.vfo_b.band_idx    = g_sdr.band_idx;
  g_sdr.vfo_b.step        = g_sdr.step;
  g_sdr.vfo_b.rit_hz      = g_sdr.rit_hz;
  g_sdr.vfo_b.bw_hz       = g_sdr.bw_hz;
  g_sdr.vfo_b.sl_hz       = g_sdr.sl_hz;
  g_sdr.vfo_b.if_shift_hz = g_sdr.if_shift_hz;
  g_sdr.display_dirty |= DIRTY_VFO;
  s_freq_save_tick = HAL_GetTick();
}

static void csdr_fn_cycle_nr(void)
{
  g_sdr.nr_mode = (uint8_t)((g_sdr.nr_mode + 1U) % 3U);   /* off → NR1 → NR2 */
  DSP_NR_Set(&g_dsp, g_sdr.nr_mode, g_sdr.nr_level);
  g_sdr.display_dirty |= DIRTY_SBL;
  s_freq_save_tick = HAL_GetTick();
}

/* Track-mode retune (RX only): the spectrum (LO) stays put and the demod
 * marker moves via nco_if.  Past the span edge the marker pins there and the
 * LO scrolls under it (edge-pinned scrolling — no center jump; at most one
 * SI5351 write per call, only when the LO actually moves).  Shared by the
 * encoder and the touch tap/drag.  Main-loop context only (I2C).  Caller
 * sets DIRTY_VFO and arms the debounced save. */
static void csdr_track_tune(uint32_t f)
{
  uint32_t lo_old = (uint32_t)((int32_t)g_sdr.freq_hz - g_sdr.marker_offset_hz);
  int32_t new_off = g_sdr.marker_offset_hz
                  + (int32_t)((int64_t)f - (int64_t)g_sdr.freq_hz);
  g_sdr.freq_hz = f;
  int32_t lo_lim, hi_lim;
  csdr_marker_bounds(&lo_lim, &hi_lim);
  if (new_off >  hi_lim) new_off =  hi_lim;
  if (new_off < lo_lim)  new_off =  lo_lim;
  g_sdr.marker_offset_hz = new_off;
  uint32_t lo_new = (uint32_t)((int32_t)g_sdr.freq_hz - new_off);
  if (lo_new != lo_old && g_sdr.si5351_ok && !CSDR_TxHwActive())   /* drain: LO restored after it */
    SI5351_SetQSDFrequency(&g_si5351, lo_new + csdr_lo_offset_now());
  csdr_apply_nco_if();
  SDR_UI_SetSpecMarker(g_sdr.marker_offset_hz);
  uint8_t b = BPF_FreqToBand(g_sdr.freq_hz);
  if (b != 0xFFU && b != g_sdr.band_idx) {
    /* Band edge crossed: re-center so BPF bank and LO stay consistent */
    csdr_marker_recenter();
    g_sdr.band_idx = b;
  }
  BPF_LPF_SetFrequency(g_sdr.freq_hz);
}

/* Spectrum zoom (display-only decimation): UI span + DSP decimator, then
 * pin a Track-mode marker that fell outside the new span to its edge (LO
 * shifts, listening frequency stays).  Encoder long-press, menu Span and
 * touch pinch all come through here.  Main-loop context only (I2C). */
static void csdr_apply_zoom(uint8_t z)
{
  static const uint8_t c_zoom_decim[SPEC_ZOOM_COUNT] = {1U, 2U, 4U, 8U};
  z %= SPEC_ZOOM_COUNT;
  SDR_UI_SetSpecZoom(z);
  DSP_SetSpecDecim(&g_dsp, c_zoom_decim[z]);
  csdr_marker_clamp_span();
}

/* After a blocking full-screen page: swallow every key that is still held and
 * any encoder residue.  Without this the F4 that closed Calibration or Terms
 * was seen as a new press here and started an SWR scan, i.e. a transmission. */
static void csdr_input_flush(void)
{
  Key_t *const all[] = { &k_menu, &k_f1, &k_f2, &k_f3, &k_f4,
                         &k_band, &k_mode, &k_ptt, &k_tune };
  for (uint8_t i = 0U; i < (uint8_t)(sizeof all / sizeof all[0]); i++)
    Key_Sync(all[i]);
  (void)Encoder_GetDelta(&g_encoder);
  (void)Encoder_GetButton(&g_encoder);
  (void)Encoder_GetLongPress(&g_encoder);
}

/* A full-screen page owns the main loop, so CAT is not serviced meanwhile:
 * RX; from the PC could not end an over.  Refuse such a page during TX. */
static bool csdr_page_refused_in_tx(void)
{
  if (!CSDR_TxHwActive()) return false;
  SDR_UI_ShowMessage("TX: STOP TX FIRST");
  return true;
}

/* A full-screen page has returned: nothing that arrived meanwhile may act now,
 * neither keys nor CAT commands (an old TX; would start a transmission). */
static void csdr_page_done(void)
{
  csdr_input_flush();
  CAT_DropPending(&g_cat);
}

/* Run an ACTION menu item (ENC button and F3).  Closes the menu first. */
static void csdr_run_menu_action(const char *name)
{
  Menu_Toggle(&g_menu);
  bool page = (strcmp(name, "Calibration") == 0) || (strcmp(name, "SWR Scan") == 0)
           || (strcmp(name, "FT8") == 0) || (strcmp(name, "Terms & Disclaimer") == 0);
  bool rx_only = page || (strcmp(name, "Factory Reset") == 0);
  if (rx_only && csdr_page_refused_in_tx()) {
    csdr_input_flush();
    g_sdr.display_dirty |= DIRTY_ALL;
    return;
  }
  if (strcmp(name, "Calibration") == 0) {
    csdr_run_calibration();
  } else if (strcmp(name, "SWR Scan") == 0) {
    csdr_marker_recenter();  /* scan retunes + restores LO to freq_hz */
    SWR_Scan_Run();
  } else if (strcmp(name, "FT8") == 0) {
    csdr_ft8_app_launch();
  } else if (strcmp(name, "Tune Now") == 0) {
    /* Keys a low-power carrier itself and runs asynchronously —
     * ATU_Poll drives it, the result lands via ATU_PollResult. */
    if (ATU_StartTune())
      SDR_UI_DrawCWText("ATU TUNING...");
    else
      SDR_UI_ShowMessage("ATU: NEED PA + TUNER ON");
  } else if (strcmp(name, "Clear ATU Memory") == 0) {
    ATU_MemClear();
    s_atu_save_tick = HAL_GetTick();   /* debounced flush */
    SDR_UI_ShowMessage("ATU MEMORY CLEARED");
  } else if (strcmp(name, "Factory Reset") == 0) {
    csdr_factory_reset();
  } else if (strcmp(name, "Terms & Disclaimer") == 0) {
    Terms_ShowDisclaimer();
  }
  if (page) csdr_page_done(); else csdr_input_flush();
  g_sdr.display_dirty |= DIRTY_ALL;
}

static void csdr_handle_encoder(void)
{
  /* PA Current Monitor owns the encoder: rotate = DRIVER/ALL or the selected
   * Bias 1/2 level, push = re-zero */
  if (PA_IdqView_IsOpen()) {
    int32_t n = Encoder_GetSteps(&g_encoder);
    if (n != 0) PA_IdqView_OnEncoder(n);
    if (Encoder_GetButton(&g_encoder)) PA_IdqView_OnButton();
    (void)Encoder_GetLongPress(&g_encoder);
    return;
  }

  /* FN layer: rotate = RIT (raw detents, no acceleration), push = RIT clear.
   * Long-press is drained so it can't fire a zoom change after FN drops. */
  if (s_fn_active && !BandSel_IsOpen() && !ModeSel_IsOpen() && !Menu_IsOpen(&g_menu)) {
    int32_t n = Encoder_GetSteps(&g_encoder);
    if (n != 0) csdr_fn_set_rit((int32_t)g_sdr.rit_hz + n * FN_RIT_STEP_HZ);
    if (Encoder_GetButton(&g_encoder)) csdr_fn_set_rit(0);
    (void)Encoder_GetLongPress(&g_encoder);
    return;
  }

  int32_t delta = Encoder_GetDelta(&g_encoder);
  if (delta != 0) {
    if (BandSel_IsOpen()) {
      if (delta > 0) BandSel_CursorDown(); else BandSel_CursorUp();
      BandSel_Render();
      return;
    }
    if (ModeSel_IsOpen()) {
      if (delta > 0) ModeSel_CursorDown(); else ModeSel_CursorUp();
      ModeSel_Render();
      return;
    }
    if (Menu_IsOpen(&g_menu)) { Menu_EncoderEdit(&g_menu, delta); return; }
    int64_t f = (int64_t)g_sdr.freq_hz + (int64_t)delta*(int64_t)g_sdr.step;
    if (f < CSDR_FREQ_MIN_HZ) f = CSDR_FREQ_MIN_HZ;
    if (f > CSDR_FREQ_MAX_HZ) f = CSDR_FREQ_MAX_HZ;
    if (g_sdr.marker_track && !g_sdr.tx_mode) {
      csdr_track_tune((uint32_t)f);
    } else {
      /* Keyed, non-split: freq_hz IS the carrier — keep it on its filters. */
      if (csdr_lo_follows_freq() && !csdr_tx_retune_ok((uint32_t)f)) return;
      g_sdr.freq_hz = (uint32_t)f;
      DSP_SetFrequency(&g_dsp, CSDR_RxLoOffset(), CSDR_AUDIO_SAMPLE_RATE);
      if (g_sdr.si5351_ok && csdr_lo_follows_freq())
        SI5351_SetQSDFrequency(&g_si5351, g_sdr.freq_hz + csdr_lo_offset_now());
      BPF_LPF_SetFrequency(g_sdr.freq_hz);   /* BPF + LPF, general coverage */
      uint8_t b = BPF_FreqToBand(g_sdr.freq_hz);
      if (b != 0xFFU && b != g_sdr.band_idx) { g_sdr.band_idx = b; }
    }
    g_sdr.display_dirty |= DIRTY_VFO;
    s_freq_save_tick = HAL_GetTick();  /* arm debounced save */
  }
  if (Encoder_GetButton(&g_encoder)) {
    if (BandSel_IsOpen()) {
      uint8_t b = BandSel_Cursor();
      BandSel_Close();
      csdr_apply_band(b);
      g_sdr.display_dirty |= DIRTY_ALL;
      return;
    }
    if (ModeSel_IsOpen()) {
      uint8_t m = ModeSel_Cursor();
      ModeSel_Close();
      csdr_apply_mode_idx(m);
      g_sdr.display_dirty |= DIRTY_ALL;
      return;
    }
    if (Menu_IsOpen(&g_menu)) {
      /* Check if selected item is ACTION type (Calibration or SWR Scan) */
      { MenuItem_t *_cur = Menu_CurrentItem(&g_menu);
      if (_cur && _cur->type == MENU_TYPE_ACTION) {
        csdr_run_menu_action(_cur->label);
      } else {
        Menu_Select(&g_menu);
      }
      } /* end MenuItem_t *_cur block */
      return;
    }
    static const FreqStep_t step_cycle[] = {
      STEP_1, STEP_10, STEP_100, STEP_1K, STEP_10K, STEP_100K
    };
    uint8_t si = 0U;
    for (uint8_t i = 0U; i < 6U; i++) { if (step_cycle[i] == g_sdr.step) { si = i; break; } }
    g_sdr.step = step_cycle[(si + 1U) % 6U];
    g_sdr.display_dirty |= (DIRTY_VFO | DIRTY_SBL | DIRTY_SBR);
    s_freq_save_tick = HAL_GetTick();  /* arm debounced save */
  }
  if (Encoder_GetLongPress(&g_encoder)) {
    /* Long press: cycle spectrum zoom ±24k → ±12k → ±6k → ±3k → ±24k */
    csdr_apply_zoom((uint8_t)(SDR_UI_GetSpecZoom() + 1U));
  }
}

/* ── Touch on the spectrum / waterfall ───────────────────────────────────────
 * TAP  (DOWN → UP, finger moved < TOUCH_TAP_SLOP_PX): the tapped column
 *      becomes the listening frequency.
 *        column → Hz from the display center (= freq_hz − marker_offset_hz,
 *        the footer ruler center) via SDR_UI_SpecColToHz (follows zoom);
 *        CW: the passband sits at dial ± pitch, so the dial is placed pitch
 *        away and the tapped carrier lands on the pitch tone (CW-R mirrored).
 * DRAG (horizontal move > slop, before any vertical one): fine tuning.
 *        Finger right = frequency up (knob sense), at 1/TOUCH_DRAG_FINE_DIV
 *        of the display scale — zoom 0 (96 Hz/px) → 12 Hz/px, zoom 3 →
 *        ~1.6 Hz/px.  Relative to the frequency at drag start, so rounding
 *        never accumulates; anchored where the drag was recognised, so it
 *        starts without a jump.  A vertical move first cancels everything.
 * PINCH (two fingers, midpoint starting in SPEC/WF): spread the fingers
 *        ×TOUCH_PINCH_RATIO from the reference spacing → zoom in one level
 *        (±24 → 12 → 6 → 3 kHz), squeeze ÷ratio → zoom out; the reference
 *        resets after each step, so one long gesture can walk several levels.
 *        Clamped at both ends (no wrap, unlike the encoder long-press).
 *        Zoom stays centred on the LO (display decimation) — in Track mode
 *        csdr_apply_zoom pins a marker that falls outside the new span.
 * Grid: AM/FM round to the tuning step (channel grid), others to 10 Hz.
 * Retunes go through csdr_touch_set_freq(): Track mode = csdr_track_tune
 * (edge-pinned marker, LO scrolls past the span edge — same as the encoder);
 * Fix mode = cat_set_freq (cat_freq_dirty → 10 ms consumer retunes
 * SI5351/BPF/band, debounced settings save).  Ignored while any overlay owns the screen
 * and in TX (the driver already locks touch there). */
#define TOUCH_TAP_SLOP_PX    20
#define TOUCH_DRAG_FINE_DIV   8
#define TOUCH_PINCH_RATIO_X10 15  /* ×1.5 spacing change per zoom level */
#define TOUCH_PINCH_MIN_PX    30  /* reference floor: noisy near-touching fingers */
#ifndef TOUCH_DRAG_INVERT
#  define TOUCH_DRAG_INVERT   0   /* 1 = finger right lowers the frequency */
#endif

static int64_t csdr_touch_round(int64_t f)
{
  int64_t grid = 10;
  if (g_sdr.mode == MODE_AM || g_sdr.mode == MODE_FM)
    grid = ((int64_t)g_sdr.step > 0) ? (int64_t)g_sdr.step : 10;
  f = ((f + grid / 2) / grid) * grid;
  if (f < CSDR_FREQ_MIN_HZ) f = CSDR_FREQ_MIN_HZ;
  if (f > CSDR_FREQ_MAX_HZ) f = CSDR_FREQ_MAX_HZ;
  return f;
}

/* Apply a touch retune.  Track mode (RX): edge-pinned marker move, same as
 * the encoder — a drag past the span edge scrolls the LO instead of jumping
 * back to center.  Fix mode: CAT FA path (cat_freq_dirty → 10 ms consumer). */
static void csdr_touch_set_freq(uint32_t f)
{
  if (f == g_sdr.freq_hz) return;
  if (g_sdr.marker_track && !g_sdr.tx_mode) {
    csdr_track_tune(f);
    g_sdr.display_dirty |= DIRTY_VFO;
    s_freq_save_tick = HAL_GetTick();  /* arm debounced save */
  } else {
    cat_set_freq(f);
  }
}

static void csdr_handle_touch(void)
{
  enum { TG_IDLE = 0, TG_ARMED, TG_DRAG, TG_PINCH };
  static uint8_t  s_tg = TG_IDLE;
  static uint16_t s_tap_x, s_tap_y;
  static uint16_t s_drag_x0;       /* column where the drag was recognised */
  static uint32_t s_drag_f0;       /* freq_hz at that moment */
  static uint16_t s_pinch_ref;     /* spacing at the last zoom step */
  TouchEvent_t ev;

  bool blocked = g_sdr.tx_mode || Menu_IsOpen(&g_menu) || BandSel_IsOpen()
              || ModeSel_IsOpen() || PA_IdqView_IsOpen()
              || SDR_UI_IsOverlayActive();

  while (Touch_GetEvent(&ev)) {
    if (blocked) { s_tg = TG_IDLE; continue; }
    switch (ev.type) {
    case TOUCH_EV_DOWN:
      s_tg = (ev.y >= SPEC_Y && ev.y < WF_Y2) ? TG_ARMED : TG_IDLE;
      s_tap_x = ev.x; s_tap_y = ev.y;
      break;

    case TOUCH_EV_MOVE:
      if (s_tg == TG_ARMED) {
        int32_t dx = (int32_t)ev.x - (int32_t)s_tap_x;
        int32_t dy = (int32_t)ev.y - (int32_t)s_tap_y;
        int32_t adx = dx < 0 ? -dx : dx, ady = dy < 0 ? -dy : dy;
        if (adx > TOUCH_TAP_SLOP_PX && adx > ady) {
          s_tg      = TG_DRAG;          /* horizontal: fine-tune drag */
          s_drag_x0 = ev.x;
          s_drag_f0 = g_sdr.freq_hz;
        } else if (ady > TOUCH_TAP_SLOP_PX) {
          s_tg = TG_IDLE;               /* vertical swipe: ignore */
        }
      } else if (s_tg == TG_DRAG) {
        /* Display span across the SPEC_W columns at the current zoom. */
        int64_t span = (int64_t)SDR_UI_SpecColToHz((uint16_t)(SPEC_W - 1U))
                     - (int64_t)SDR_UI_SpecColToHz(0U);
        int64_t dx = (int64_t)ev.x - (int64_t)s_drag_x0;
#if TOUCH_DRAG_INVERT
        dx = -dx;
#endif
        int64_t df = (dx * span) / ((int64_t)(SPEC_W - 1U) * TOUCH_DRAG_FINE_DIV);
        csdr_touch_set_freq((uint32_t)csdr_touch_round((int64_t)s_drag_f0 + df));
      }
      break;

    case TOUCH_EV_UP:
      if (s_tg == TG_ARMED) {
        int64_t f = (int64_t)g_sdr.freq_hz - g_sdr.marker_offset_hz
                  + SDR_UI_SpecColToHz(s_tap_x);
        if (g_sdr.mode == MODE_CW)
          f += g_sdr.cw_reverse ? (int64_t)g_sdr.cw_pitch_hz
                                : -(int64_t)g_sdr.cw_pitch_hz;
        csdr_touch_set_freq((uint32_t)csdr_touch_round(f));
      }
      s_tg = TG_IDLE;                   /* drag end: nothing more to do */
      break;

    case TOUCH_EV_PINCH_START:
      /* Supersedes any tap/drag in progress (driver sends no UP for it). */
      s_tg = (ev.y >= SPEC_Y && ev.y < WF_Y2) ? TG_PINCH : TG_IDLE;
      s_pinch_ref = (ev.dist > TOUCH_PINCH_MIN_PX) ? ev.dist : TOUCH_PINCH_MIN_PX;
      break;

    case TOUCH_EV_PINCH:
      if (s_tg == TG_PINCH) {
        uint32_t d10   = (uint32_t)ev.dist * 10U;
        uint32_t ref   = s_pinch_ref;
        uint8_t  z     = SDR_UI_GetSpecZoom();
        if (d10 >= ref * TOUCH_PINCH_RATIO_X10) {          /* spread: zoom in */
          if (z + 1U < SPEC_ZOOM_COUNT) csdr_apply_zoom((uint8_t)(z + 1U));
          s_pinch_ref = ev.dist;
        } else if (d10 * TOUCH_PINCH_RATIO_X10 <= ref * 100U) { /* squeeze: out */
          if (z > 0U) csdr_apply_zoom((uint8_t)(z - 1U));
          s_pinch_ref = (ev.dist > TOUCH_PINCH_MIN_PX) ? ev.dist : TOUCH_PINCH_MIN_PX;
        }
      }
      break;

    case TOUCH_EV_PINCH_END:
      s_tg = TG_IDLE;
      break;

    default:
      break;
    }
  }
  if (blocked) s_tg = TG_IDLE;
}

/* Live radio state → menu values.  The menu calls it before and after every
 * edit, so a setting that the PC has changed meanwhile is not written back. */
static void csdr_menu_load(void)
{
  Menu_SetReloadCb(csdr_menu_load);
  Menu_SetExtAlcRange(g_sdr.ext_alc_range);
  Menu_SetRfAgc(g_sdr.rf_agc_on);
  s_menu_att_ref = g_sdr.att_db;
  Menu_LoadFromSDR(&g_menu,
    g_sdr.agc_speed, g_sdr.nb_on, g_sdr.nr_mode, g_sdr.rit_hz,
    g_sdr.volume, (uint8_t)g_sdr.mic_gain, (uint8_t)g_sdr.digi_gain,
    g_sdr.squelch, (uint32_t)g_sdr.step, g_sdr.bw_hz,
    g_sdr.att_db, g_sdr.band_idx, (uint8_t)g_sdr.mode,
    g_sdr.usb_mode, SDR_UI_GetSpecZoom(),
    g_sdr.ext_alc_on, g_sdr.tx_power, g_sdr.pa_watts,
    g_sdr.ext_pa_on, g_sdr.ext_pa_delay_ms, g_sdr.ext_pa_max_drive,
    g_sdr.tx_audio_low_hz, g_sdr.tx_audio_high_hz,
    g_sdr.if_shift_hz, g_sdr.notch_on, g_sdr.notch_hz,
    g_sdr.vox_on, g_sdr.vox_gain, g_sdr.vox_delay,
    g_sdr.cw_decode_on, g_sdr.rtty_decode_on,
    g_sdr.rtty_baud_idx, g_sdr.rtty_shift_idx,
    g_sdr.cw_pitch_hz, g_sdr.cw_wpm,
    g_sdr.keyer_mode, g_sdr.paddle_reverse,
    g_sdr.sidetone_vol, g_sdr.cw_bkin,
    g_sdr.cw_bk_delay_ms, g_sdr.cw_reverse,
    g_sdr.cw_filter_hz,
    g_sdr.usb_iq_stream,
    g_sdr.tx_src,
    g_sdr.nb_level,
    g_sdr.nr_level,
    g_sdr.bc_mode,
    g_sdr.marker_track ? 1U : 0U,
    g_sdr.bass_db, g_sdr.treble_db,
    menu_apply_cb);
}

/* PTT and TUNE.  Runs before the FN layer, the menu and the BAND/MODE lists, so
 * none of them can hold back a release or the TUNE time limit. */
static void csdr_handle_tx_keys(void)
{
  /* TUNE: dedicated momentary push-to-tune button on its own PCA9555 line
   * (PCA_BIT_TUNE) — continuous low-power carrier for as long as it's held.
   * See csdr_tune_start/csdr_tune_stop. A press is ignored while the menu is
   * open.
   *
   * With the internal ATU fitted and "Auto Tune" enabled, the same button
   * instead launches a full automatic tune cycle: press starts it, and the
   * cycle owns the carrier until it finishes, so the release must NOT cut it
   * short.  A second press while tuning aborts — the button stays the way out.
   * ATU_StartTune keys TX itself (tune_mode, so the same TUNE drive cap and
   * SWR-trip suppression apply as for a manual tune). */
  bool atu_key = g_atu.enabled && g_atu.auto_tune;
  if (Key_Press(&k_tune)) {
    if (atu_key && ATU_IsTuning())       { ATU_AbortTune();   }
    else if (Menu_IsOpen(&g_menu))       { /* ignored */      }
    else if (!atu_key || !ATU_StartTune()) { csdr_tune_start(); } /* refused → plain carrier */
  }
  /* Only drop a carrier TUNE actually raised: a press refused because PTT/
   * CAT/VOX/keyer was already transmitting must not cut that over on
   * release (audit 2026-12-09 F-12a). */
  if (Key_Release(&k_tune) && !ATU_IsTuning() && g_sdr.tune_mode) { csdr_tune_stop(); }

  /* TUNE safety auto-stop: in case the button sticks or input glitches and
   * Key_Release never fires, force-stop after TUNE_MAX_MS regardless.
   * Skipped while the ATU owns the carrier — it runs its own, much shorter
   * ATU_TIMEOUT_MS and drops TX itself when the cycle ends. */
  if (g_sdr.tune_mode && !ATU_IsTuning()
      && (HAL_GetTick() - s_tune_start_ms) >= TUNE_MAX_MS) {
    csdr_tune_stop();
  }

  if (Key_Press(&k_ptt)) {
    s_tx_from_cat = false;       /* the operator takes over */
    csdr_tx_take_over();
    g_sdr.tx_mode = true;
    g_sdr.display_dirty |= (uint8_t)(DIRTY_HDR | DIRTY_VFO | DIRTY_SBR);
    s_tx_from_ptt_key = true;    /* only this keying may start ATU Auto Tune */
    csdr_apply_tx();
    s_tx_from_ptt_key = false;
  } else if (Key_Release(&k_ptt)) {
    g_sdr.tx_mode = false;       /* csdr_apply_tx also drops a TUNE carrier held under this PTT */
    g_sdr.display_dirty |= (uint8_t)DIRTY_ALL;
    csdr_apply_tx();
  }
}

static void csdr_handle_keys(void)
{
  /* Hidden out-of-band TX unlock gesture — intentionally NOT in any menu.
   * Hold F1 + F2 together for 3 s while the menu/overlays are closed and
   * receiving to open the code-entry / audit screen (tx_unlock.c).  Read from
   * the raw PCA9555 bits (active-low, 0 = pressed); while the chord is held all
   * normal key handling is suppressed so the volume keys stop tracking. The
   * secret code is still required inside the screen — this only opens it. */
  {
    static uint32_t s_ul_t0    = 0U;
    static bool     s_ul_fired = false;
    bool ul_chord = !Menu_IsOpen(&g_menu) && !BandSel_IsOpen() && !ModeSel_IsOpen()
                    && !PA_IdqView_IsOpen() && !g_sdr.tx_mode
                    && ((g_pca9555_raw & ((1U << PCA_BIT_F1) | (1U << PCA_BIT_F2))) == 0U);
    if (ul_chord) {
      if (s_ul_t0 == 0U) s_ul_t0 = HAL_GetTick();
      if (!s_ul_fired && (HAL_GetTick() - s_ul_t0) >= 3000U) {
        s_ul_fired = true;
        TxUnlock_Run();
        g_sdr.display_dirty |= DIRTY_ALL;
        /* Swallow every key still held from the gesture so nothing fires on
         * release (F1/F2 volume, etc.). */
        csdr_page_done();
      }
      return;   /* consume: no normal key handling while the chord is held */
    }
    s_ul_t0 = 0U; s_ul_fired = false;
  }

  Key_Poll(&k_menu); Key_Poll(&k_f1);   Key_Poll(&k_f2); Key_Poll(&k_f3);
  Key_Poll(&k_f4);   Key_Poll(&k_band); Key_Poll(&k_mode); Key_Poll(&k_ptt);
  Key_Poll(&k_tune);
  Key_Poll(&k_pw);

  /* PW tap (released before KEY_HOLD_MS) toggles the FN latch.  A hold is
   * the power-off gesture owned by PWR_Poll and must never toggle FN. */
  { static bool s_pw_pending = false;
    bool fn_allowed = !g_sdr.tx_mode && !Menu_IsOpen(&g_menu)
                      && !BandSel_IsOpen() && !ModeSel_IsOpen();
    if (Key_Press(&k_pw))   { s_pw_pending = true; }
    if (Key_Hold(&k_pw))    { s_pw_pending = false; }
    if (Key_Release(&k_pw)) {
      if (s_pw_pending && fn_allowed) csdr_fn_set(!s_fn_active);
      s_pw_pending = false;
    }
    if (!fn_allowed) csdr_fn_set(false);   /* TX / menu / overlay drops FN */
  }

  /* PA Current Monitor (full-screen, keyed by itself): F1 = select field
   * (MODE / BIAS 1 / BIAS 2), F2 = save bias, F3 = re-zero / TX again,
   * F4 / MENU / PTT = exit.  Every other key is swallowed so nothing
   * (volume, band, PTT release) acts behind the screen. */
  if (PA_IdqView_IsOpen()) {
    csdr_fn_set(false);
    bool exit_req = Key_Press(&k_f4) | Key_Press(&k_menu) | Key_Press(&k_ptt);
    if (Key_Press(&k_f1)) PA_IdqView_OnSelect();
    if (Key_Press(&k_f2)) PA_IdqView_OnSave();
    if (Key_Press(&k_f3)) PA_IdqView_OnButton();
    Key_t *const all[] = { &k_menu, &k_f1, &k_f2, &k_f3, &k_f4,
                           &k_band, &k_mode, &k_ptt, &k_tune };
    if (exit_req) {
      PA_IdqView_Close();
      /* Keys still held (PTT/F4) must not act on release or keep keying. */
      for (uint8_t i = 0U; i < (uint8_t)(sizeof all / sizeof all[0]); i++)
        Key_Sync(all[i]);
    } else {
      /* Drain events only — Key_Sync every loop would eat new presses. */
      for (uint8_t i = 0U; i < (uint8_t)(sizeof all / sizeof all[0]); i++) {
        (void)Key_Press(all[i]);  (void)Key_Hold(all[i]);
        (void)Key_Repeat(all[i]); (void)Key_Release(all[i]);
      }
    }
    return;
  }

  csdr_handle_tx_keys();

  /* FN layer: consumes F1-F4/BAND/MODE events before the normal handlers
   * below see them.  PTT and TUNE are deliberately not part of it.  Single-
   * shot keys are Key_Sync'd so their hold/release can't fire the normal
   * action (VFO swap, band/mode overlay) afterwards. */
  if (s_fn_active) {
    if (Key_PressOrRepeat(&k_f1)) csdr_fn_set_squelch((int16_t)g_sdr.squelch - (int16_t)FN_SQL_STEP);
    if (Key_PressOrRepeat(&k_f2)) csdr_fn_set_squelch((int16_t)g_sdr.squelch + (int16_t)FN_SQL_STEP);
    if (Key_Press(&k_f3))   { csdr_fn_vfo_copy();  Key_Sync(&k_f3); }
    if (Key_Press(&k_f4))   { csdr_fn_cycle_nr();  Key_Sync(&k_f4); }
    if (Key_Press(&k_band)) { csdr_apply_band(BPF_BandDown(g_sdr.band_idx)); Key_Sync(&k_band); }
    if (Key_Press(&k_mode)) {
      csdr_apply_mode_idx((uint8_t)((g_sdr.mode + MODE_COUNT - 1U) % MODE_COUNT));
      Key_Sync(&k_mode);
    }
    /* Drain hold/release left over from presses that began before FN latched */
    (void)Key_Hold(&k_f3);   (void)Key_Release(&k_f3);
    (void)Key_Hold(&k_band); (void)Key_Release(&k_band);
    (void)Key_Hold(&k_mode); (void)Key_Release(&k_mode);
  }

  if (Key_Press(&k_menu)) {
    g_sdr.display_dirty = 0U;  /* prevent status panel overwriting menu */
    if (!Menu_IsOpen(&g_menu)) csdr_menu_load();
    Menu_Toggle(&g_menu);
    if (!Menu_IsOpen(&g_menu)) g_sdr.display_dirty |= DIRTY_ALL;
  }

  /* Band-sel overlay input — intercepts F1/F2/F3/F4 and band key */
  if (BandSel_IsOpen()) {
    if (Key_PressOrRepeat(&k_f1)) { BandSel_CursorUp();   BandSel_Render(); }
    if (Key_PressOrRepeat(&k_f2)) { BandSel_CursorDown(); BandSel_Render(); }
    if (Key_Press(&k_f3)) {
      uint8_t b = BandSel_Cursor();
      BandSel_Close();
      csdr_apply_band(b);
      g_sdr.display_dirty |= DIRTY_ALL;
    }
    if (Key_Press(&k_f4) || Key_Press(&k_band)) {
      BandSel_Close();
      g_sdr.display_dirty |= DIRTY_ALL;
    }
    return;  /* consume all remaining key processing this frame */
  }

  /* Mode-sel overlay input — intercepts F1/F2/F3/F4 and mode key */
  if (ModeSel_IsOpen()) {
    if (Key_PressOrRepeat(&k_f1)) { ModeSel_CursorUp();   ModeSel_Render(); }
    if (Key_PressOrRepeat(&k_f2)) { ModeSel_CursorDown(); ModeSel_Render(); }
    if (Key_Press(&k_f3)) {
      uint8_t m = ModeSel_Cursor();
      ModeSel_Close();
      csdr_apply_mode_idx(m);
      g_sdr.display_dirty |= DIRTY_ALL;
    }
    if (Key_Press(&k_f4) || Key_Press(&k_mode)) {
      ModeSel_Close();
      g_sdr.display_dirty |= DIRTY_ALL;
    }
    return;
  }

  /* F1: menu UP / Volume Down */
  if (Key_PressOrRepeat(&k_f1)) {
    if (Menu_IsOpen(&g_menu)) {
      Menu_Up(&g_menu);
    } else {
      uint8_t v = (g_sdr.volume >= 1U) ? (g_sdr.volume - 1U) : 0U;
      csdr_apply_volume(v);
    }
  }

  /* F2: menu DOWN / Volume Up (hold-repeat while held) */
  if (Key_PressOrRepeat(&k_f2)) {
    if (Menu_IsOpen(&g_menu)) Menu_Down(&g_menu);
    else {
      uint8_t v = (g_sdr.volume <= 99U) ? (g_sdr.volume + 1U) : 100U;
      csdr_apply_volume(v);
    }
  }

  /* F3: menu confirm / VFO A↔B swap (short) / CW decode toggle (hold, CW mode only)
   * Uses pending pattern: Press sets pending; Hold cancels pending and fires hold
   * action; Release fires swap only if pending (not consumed by hold). */
  { static bool s_f3_pending = false;
    if (Key_Press(&k_f3)) {
      if (Menu_IsOpen(&g_menu)) {
        MenuItem_t *_cur2 = Menu_CurrentItem(&g_menu);
        if (_cur2 && _cur2->type == MENU_TYPE_ACTION) {
          csdr_run_menu_action(_cur2->label);
        } else {
          Menu_Confirm(&g_menu);
        }
      } else {
        s_f3_pending = true;  /* arm — wait for release or hold */
      }
    }
    if (!Menu_IsOpen(&g_menu) && Key_Hold(&k_f3)) {
      s_f3_pending = false;   /* hold consumed — cancel swap */
      if (g_sdr.mode == MODE_CW) {
        g_sdr.cw_decode_on = !g_sdr.cw_decode_on;
        SDR_UI_SetCWDecActive(g_sdr.cw_decode_on);
        if (!g_sdr.cw_decode_on) SDR_UI_ClearCWText();
        CWDec_Reset(&g_cw_dec, &g_dsp.cw_env);
        g_sdr.display_dirty |= DIRTY_ALL; /* refresh INFO: hints or [DEC] placeholder */
      } else if (csdr_rtty_mode(g_sdr.mode)) {
        /* Same hold gesture in the RTTY working modes toggles that decoder */
        g_sdr.rtty_decode_on = !g_sdr.rtty_decode_on;
        SDR_UI_SetCWDecActive(g_sdr.rtty_decode_on);
        if (!g_sdr.rtty_decode_on) SDR_UI_ClearCWText();
        RTTY_Reset();
        s_freq_save_tick = HAL_GetTick();  /* persisted field changed outside the menu */
        g_sdr.display_dirty |= DIRTY_ALL;
      }
    }
    if (!Menu_IsOpen(&g_menu) && Key_Release(&k_f3)) {
      if (s_f3_pending) { csdr_vfo_swap(); }
      s_f3_pending = false;
    }
  }

  /* F4: Back / Exit menu  –or–  quick SWR scan */
  if (Key_Press(&k_f4)) {
    if (Menu_IsOpen(&g_menu)) {
      Menu_Back(&g_menu);
      if (!Menu_IsOpen(&g_menu)) g_sdr.display_dirty |= DIRTY_ALL;
    } else if (!csdr_page_refused_in_tx()) {
      csdr_marker_recenter();  /* scan retunes + restores LO to freq_hz */
      SWR_Scan_Run();
      csdr_page_done();
      g_sdr.display_dirty |= DIRTY_ALL;
    }
  }

  /* BAND key: short press = BandUp on release; long hold = open overlay.
   * Key_Press fires ~20ms into a press; Key_Hold fires at 600ms.
   * Using pending flag so BandUp only applies if no hold fired (short press). */
  { static bool s_band_pending = false;
    if (Key_Press(&k_band))   { s_band_pending = true; }
    if (Key_Hold(&k_band))    { s_band_pending = false;
                                 if (!csdr_page_refused_in_tx()) {
                                   g_sdr.display_dirty = 0U;
                                   BandSel_Open(g_sdr.band_idx, g_sdr.band_idx);
                                   BandSel_Render(); } }
    if (Key_Release(&k_band)) { if (s_band_pending) {
                                   csdr_apply_band(BPF_BandUp(g_sdr.band_idx)); }
                                 s_band_pending = false; }
  }

  /* MODE key: short press = ModeUp on release; long hold = cancel.
   * Same pending-flag pattern as BAND key: action fires on release only
   * if no hold fired, preventing accidental mode change when holding. */
  { static bool s_mode_pending = false;
    if (Key_Press(&k_mode))   { s_mode_pending = true; }
    if (Key_Hold(&k_mode))    { s_mode_pending = false;
                                 if (!csdr_page_refused_in_tx()) {
                                   g_sdr.display_dirty = 0U;
                                   ModeSel_Open(g_sdr.mode, g_sdr.mode);
                                   ModeSel_Render(); } }
    if (Key_Release(&k_mode)) {
      if (s_mode_pending) {
        csdr_apply_mode_idx((uint8_t)((g_sdr.mode + 1U) % MODE_COUNT));
      }
      s_mode_pending = false;
    }
  }
}

static void csdr_update_tx_spectrum(void)
{
  if (!g_sdr.tx_mode || !g_dsp.fft_ready) return;
  g_dsp.fft_ready = false;
  RuntimeDiag_UiSectionBegin(RUNTIME_DIAG_UI_SPECTRUM);
  SDR_UI_DrawTXSpectrum(g_dsp.fft_mag_db, DSP_FFT_SIZE,
                        (uint8_t)g_sdr.mode, g_dsp.sample_rate);
  RuntimeDiag_UiSectionEnd(RUNTIME_DIAG_UI_SPECTRUM);
}

static void csdr_update_spectrum(void)
{
  if (g_sdr.tx_mode || !g_dsp.fft_ready || Menu_IsOpen(&g_menu) || BandSel_IsOpen() || ModeSel_IsOpen()) return;

  /* Race-window guard: do_trip() sets tx_mode=false immediately but
   * csdr_apply_tx() (which calls SetTXMode(false)) runs up to 10 ms later
   * via cat_tx_dirty.  If the SPEC zone is still in TX-blanked state while
   * we are already in RX mode, force SetTXMode(false) now so that the delta-
   * skip cache is cleared and the full RX spectrum is drawn rather than
   * comparing new peaks against stale pre-TX reference values. */
  if (SDR_UI_IsTXZoneBlanked()) {
    SDR_UI_SetTXMode(false);   /* idempotent if already called */
  }

  g_dsp.fft_ready = false;

  /* Ratios are signed extents from the carrier column: bw_lo = extent LEFT,
   * bw_hi = extent RIGHT; a negative extent places that edge on the opposite
   * side (used by CW whose passband is offset to pitch ± bw/2). */
  float bw_lo_ratio = 0.0f, bw_hi_ratio = 0.0f;
  if (g_dsp.sample_rate > 0U && g_sdr.bw_hz > 0U) {
    float sr   = (float)g_dsp.sample_rate;
    float full = (float)g_sdr.bw_hz / sr;
    float half = full * 0.5f;
    switch (g_sdr.mode) {
      case MODE_LSB:
      case MODE_DIGL: bw_lo_ratio = full; bw_hi_ratio = 0.0f; break;
      case MODE_USB:
      case MODE_DIGU: bw_lo_ratio = 0.0f; bw_hi_ratio = full; break;
      case MODE_CW: {
        /* Passband centred on the pitch (bw_hz = full CW filter width):
         * pitch − bw/2 .. pitch + bw/2 above the dial (mirrored for CW-R). */
        float p = (float)g_sdr.cw_pitch_hz / sr;
        if (g_sdr.cw_reverse) { bw_lo_ratio = p + half;    bw_hi_ratio = -(p - half); }
        else                  { bw_lo_ratio = -(p - half); bw_hi_ratio = p + half;    }
        break;
      }
      default:        bw_lo_ratio = half; bw_hi_ratio = half;  break;
    }
  }
  RuntimeDiag_UiSectionBegin(RUNTIME_DIAG_UI_SPECTRUM);
  uint32_t centre;
  const float *fft = DSP_TakeFftAvg(DSP_AVG_SPEC, &centre);
  SDR_UI_SetSpecCentre(centre);
  SDR_UI_DrawSpectrum(fft, DSP_FFT_SIZE, bw_lo_ratio, bw_hi_ratio, NULL);
  RuntimeDiag_UiSectionEnd(RUNTIME_DIAG_UI_SPECTRUM);
}

static void csdr_update_waterfall(void)
{
  if (g_sdr.tx_mode || Menu_IsOpen(&g_menu) || BandSel_IsOpen() || ModeSel_IsOpen()) return;
  RuntimeDiag_UiSectionBegin(RUNTIME_DIAG_UI_WATERFALL);
  g_dsp.wf_lines = 0U;                   /* consume pending lines: one row holds their mean */
  uint32_t centre;
  const float *fft = DSP_TakeFftAvg(DSP_AVG_WF, &centre);
  SDR_UI_DrawWaterfall(fft, DSP_FFT_SIZE, centre);
  RuntimeDiag_UiSectionEnd(RUNTIME_DIAG_UI_WATERFALL);
}

/* Between two zones of a redraw: a full repaint takes longer than one audio
 * block. */
static void csdr_zone_pump(void)
{
  csdr_process_audio_pending();
}

static void csdr_refresh_display(void)
{
  bool menu_open = Menu_IsOpen(&g_menu);

  /* Clock: redraw the header when the RTC second changes, so HH:MM:SS follows
   * the RTC and never skips one.  HAL_GetTick only covers a stopped RTC: its
   * second starts at another moment and drifts against the RTC. */
  if (!menu_open) {
    static uint8_t  s_clk_sec = 0xFFU;
    static uint32_t s_clk_ms  = 0U;
    uint8_t h, m, sec;
    RTC_Clock_GetTime(&h, &m, &sec);
    if (sec != s_clk_sec || (HAL_GetTick() - s_clk_ms) >= 1500U) {
      s_clk_sec = sec;
      s_clk_ms  = HAL_GetTick();
      g_sdr.display_dirty |= DIRTY_HDR;
    }
  }

  uint8_t dirty = g_sdr.display_dirty;
  if (dirty != 0U) {
    g_sdr.display_dirty = 0U;
    SDR_UI_State_t ui = {0};
    ui.freq_hz   = g_sdr.freq_hz;       ui.mode      = (uint8_t)g_sdr.mode;
    ui.band_idx  = g_sdr.band_idx;      ui.volume    = g_sdr.volume;
    ui.squelch   = g_sdr.squelch;       ui.step      = (uint32_t)g_sdr.step;
    ui.agc_speed = g_sdr.agc_speed;     ui.nb_on     = g_sdr.nb_on;
    ui.nr_on     = (g_sdr.nr_mode > 0U); ui.rit_hz    = g_sdr.rit_hz;
    ui.tx_mode   = g_sdr.tx_mode;
    ui.si5351_ok = g_sdr.si5351_ok;
    ui.signal_db = g_dsp.signal_power_db
                 + (float)g_att.current_atten_x2 * 0.5f  /* antenna-referenced: add back front-end att */
                 + (float)g_sdr.smeter_offset_db
                 + (float)(g_band_cal[g_sdr.band_idx].rx_gain_trim
                          + g_band_cal[g_sdr.band_idx].noise_floor_off);
    ui.bw_hz     = g_sdr.bw_hz;         ui.voltage_x10 = (int16_t)(g_analog.voltage_mv / 100);
    ui.att_db    = g_sdr.att_db;
    ui.att_x2    = g_att.current_atten_x2;   /* 0.5 dB precision for sidebar display */
    ui.rf_agc_on = g_sdr.rf_agc_on;
    ui.rx_overload = g_rfagc.overload;
    ui.mic_gain  = (g_sdr.mode == MODE_DIGU || g_sdr.mode == MODE_DIGL)
                   ? g_sdr.digi_gain : g_sdr.mic_gain;
    ui.tx_power  = g_sdr.tx_power;
    ui.pa_watts  = g_sdr.pa_watts;
    ui.fwd_power_mw = PA_Protect_GetFwdPowerEnvelope_mW();
    ui.fwd_valid    = PA_Protect_IsFwdPowerSettled();
    ui.freq_b_hz = g_sdr.vfo_b.freq_hz; /* inactive VFO shown in sub-line */
    ui.active_vfo = g_sdr.active_vfo;
    ui.split      = csdr_tx_split();
    if (ui.split && g_sdr.tx_mode) {    /* the large reading is what is on the air */
      ui.freq_hz     = g_sdr.vfo_b.freq_hz;
      ui.freq_b_hz   = g_sdr.freq_hz;
      ui.active_vfo ^= 1U;
    }
    ui.fn_active  = s_fn_active;
    /* Speaker = OFF: audio cũng chỉ ra jack → nhãn "HP", khỏi tưởng loa hỏng */
    ui.hp_inserted = CSDR_HeadphoneInserted() || !CSDR_IsSpeakerAuto();

    if (BandSel_IsOpen()) {
      BandSel_Render();
    } else if (ModeSel_IsOpen()) {
      ModeSel_Render();
    } else if (menu_open) {
      /* Menu đang mở: re-render để đảm bảo không bị xóa */
      Menu_Render(&g_menu);
    } else if (g_sdr.tx_mode) {
      /* TX: redraw Header, VFO (PW badge lives here), and sidebar */
      if (dirty & DIRTY_HDR) {
        RuntimeDiag_UiSectionBegin(RUNTIME_DIAG_UI_VOLUME_MODE);
        SDR_UI_DrawHeader(&ui);
        RuntimeDiag_UiSectionEnd(RUNTIME_DIAG_UI_VOLUME_MODE);
        csdr_zone_pump();
      }
      if (dirty & DIRTY_VFO) {
        SDR_UI_SetFooterFreq((uint32_t)((int32_t)g_sdr.freq_hz - g_sdr.marker_offset_hz),
                         (uint32_t)g_sdr.step);  /* footer ruler follows the LO center */
        SDR_UI_DrawVFO(&ui);
        csdr_zone_pump();
      }
      if (dirty & DIRTY_SBR) {
        SDR_UI_DrawSidebarRight(&ui);
        csdr_zone_pump();
      }
      /* SBL is cache-gated (no-op when unchanged); needed after the
       * full-screen menu closes mid-TX, which invalidated that cache. */
      if (dirty & DIRTY_SBL) {
        SDR_UI_DrawSidebarLeft(&ui);
        csdr_zone_pump();
      }
    } else {
      /* RX: redraw only zones flagged dirty */
      if (dirty & DIRTY_HDR) {
        RuntimeDiag_UiSectionBegin(RUNTIME_DIAG_UI_STATUS_BAR);
        SDR_UI_DrawHeader(&ui);
        RuntimeDiag_UiSectionEnd(RUNTIME_DIAG_UI_STATUS_BAR);
        csdr_zone_pump();
      }
      if (dirty & DIRTY_VFO) {
        RuntimeDiag_UiSectionBegin(RUNTIME_DIAG_UI_STATUS_BAR);
        SDR_UI_SetFooterFreq((uint32_t)((int32_t)g_sdr.freq_hz - g_sdr.marker_offset_hz),
                         (uint32_t)g_sdr.step);  /* footer ruler follows the LO center */
        SDR_UI_DrawVFO(&ui);
        RuntimeDiag_UiSectionEnd(RUNTIME_DIAG_UI_STATUS_BAR);
        csdr_zone_pump();
      }
      if (dirty & DIRTY_MTR) {
        RuntimeDiag_UiSectionBegin(RUNTIME_DIAG_UI_STATUS_BAR);
        SDR_UI_DrawMeter(&ui);
        RuntimeDiag_UiSectionEnd(RUNTIME_DIAG_UI_STATUS_BAR);
        csdr_zone_pump();
      }
      if (dirty & DIRTY_SBL) {
        RuntimeDiag_UiSectionBegin(RUNTIME_DIAG_UI_STATUS_BAR);
        SDR_UI_DrawSidebarLeft(&ui);
        RuntimeDiag_UiSectionEnd(RUNTIME_DIAG_UI_STATUS_BAR);
        csdr_zone_pump();
      }
      if (dirty & DIRTY_SBR) {
        RuntimeDiag_UiSectionBegin(RUNTIME_DIAG_UI_STATUS_BAR);
        SDR_UI_DrawSidebarRight(&ui);
        RuntimeDiag_UiSectionEnd(RUNTIME_DIAG_UI_STATUS_BAR);
        csdr_zone_pump();
      }
    }
  } else if (menu_open && !BandSel_IsOpen() && !ModeSel_IsOpen()) {
    Menu_LiveRefresh(&g_menu);
  } else if (!BandSel_IsOpen() && !ModeSel_IsOpen()) {
    if (g_sdr.tx_mode) {
      RuntimeDiag_UiSectionBegin(RUNTIME_DIAG_UI_VOLUME_MODE);
      /* Full redraw: show the last computed value — don't consume the
       * compressor peak hold here (the 5 Hz updater owns it). */
      SDR_UI_UpdateTXMeters((int32_t)cat_get_alc_meter_pct(),
                            (int32_t)(g_analog.swr_x100 / 10));
      RuntimeDiag_UiSectionEnd(RUNTIME_DIAG_UI_VOLUME_MODE);
    } else {
      RuntimeDiag_UiSectionBegin(RUNTIME_DIAG_UI_VOLUME_MODE);
      SDR_UI_UpdateSMeter(g_dsp.signal_power_db
                        + (float)g_att.current_atten_x2 * 0.5f
                        + (float)g_sdr.smeter_offset_db
                        + (float)(g_band_cal[g_sdr.band_idx].rx_gain_trim
                                 + g_band_cal[g_sdr.band_idx].noise_floor_off));
      RuntimeDiag_UiSectionEnd(RUNTIME_DIAG_UI_VOLUME_MODE);
    }
  }

  /* PA warning: draw immediately after every refresh so it survives
   * dirty redraws (including the DIRTY_ALL triggered by PA TRIP). */
  SDR_UI_InfoTick();
  SDR_UI_UpdatePAWarn(PA_Protect_GetState(), PA_Protect_GetFault());
}

static uint32_t default_bw_for_mode(SDR_Mode_t m)
{
  switch (m) {
    case MODE_AM:   return 6000U;
    case MODE_FM:   return 15000U;
    case MODE_USB:
    case MODE_LSB:
    case MODE_DIGU:
    case MODE_DIGL:   return 3000U;
    case MODE_CW:     return 500U;
    default:          return 4000U;
  }
}

/* Effective RX LO offset: user cal offset plus the AM low-IF (AM_LOW_IF_HZ).
 * At zero-IF the AM carrier lands at 0 Hz where the AC-coupled QSD→codec
 * path and the WM8731 ADC HPF notch it out, collapsing envelope demod into
 * |m(t)| distortion.  Parking the LO +10 kHz away (NCO mixes back digitally,
 * the digital chain is DC-transparent) keeps the carrier clear of the notch.
 * Public — sdr_scan.c uses it to restore the RX LO after a SWR sweep. */
uint32_t CSDR_RxLoOffset(void)
{
  return g_sdr.lo_offset_hz + ((g_sdr.mode == MODE_AM) ? AM_LOW_IF_HZ : 0U);
}

/* TX-aware variant for SI5351 retunes that can also fire mid-TX (CAT freq
 * change, encoder tune, marker helpers).  TX: LO on the carrier, except in AM
 * and FM, where the modulator puts the carrier TX_CARRIER_IF_HZ above the LO
 * (whatever it sends, TUNE included).  The sum with a frequency wraps back. */
static uint32_t csdr_lo_offset_now(void)
{
  if (!g_sdr.tx_mode) return CSDR_RxLoOffset();
  return g_sdr.lo_offset_hz
       - ((g_sdr.mode == MODE_AM || g_sdr.mode == MODE_FM) ? TX_CARRIER_IF_HZ : 0U);
}

static void menu_apply_cb(void)
{
  uint8_t agc_speed; bool nb, ext_alc, notch_en, vox_en, cw_dec, rtty_dec, paddle_rev, cw_rev, iq_stream; int16_t rit, rxshift, notch_f;
  uint8_t rtty_baud, rtty_shift;
  uint8_t vol, mic, digi, sq, att, band, mode, usb, zoom, rfpwr, vox_gain, tx_src_new; uint32_t step, bw;
  uint16_t tx_low, tx_high, vox_delay;
  uint16_t cw_pitch, cw_filter, cw_bk_delay; uint8_t cw_wpm, keyer_mode, sidetone, cw_bkin;
  uint8_t nb_level, nr_level, nr, bc, marker_trk;
  bool ext_pa; uint8_t ext_pa_dly, ext_pa_drv;
  int8_t bass_db, treble_db;
  Menu_SaveToSDR(&g_menu, &agc_speed, &nb, &nr, &rit,
                  &vol, &mic, &digi, &sq, &step, &bw, &att, &band, &mode, &usb, &zoom,
                  &ext_alc, &rfpwr, &ext_pa, &ext_pa_dly, &ext_pa_drv,
                  &tx_low, &tx_high, &rxshift, &notch_en, &notch_f,
                  &vox_en, &vox_gain, &vox_delay, &cw_dec, &rtty_dec,
                  &rtty_baud, &rtty_shift,
                  &cw_pitch, &cw_wpm, &keyer_mode, &paddle_rev,
                  &sidetone, &cw_bkin, &cw_bk_delay, &cw_rev, &cw_filter, &iq_stream,
                  &tx_src_new, &nb_level, &nr_level, &bc, &marker_trk,
                  &bass_db, &treble_db);
  if (bass_db != g_sdr.bass_db || treble_db != g_sdr.treble_db) {
    g_sdr.bass_db   = bass_db;
    g_sdr.treble_db = treble_db;
    DSP_SetTone(&g_dsp, bass_db, treble_db);
  }
  if ((marker_trk != 0U) != g_sdr.marker_track) {
    g_sdr.marker_track = (marker_trk != 0U);
    /* Leaving Track mode: park the marker back at center (retunes LO to
     * the listening frequency, so what you hear does not change). */
    if (!g_sdr.marker_track) csdr_marker_recenter();
  }
  if (tx_low != g_sdr.tx_audio_low_hz || tx_high != g_sdr.tx_audio_high_hz) {
    g_sdr.tx_audio_low_hz  = tx_low;
    g_sdr.tx_audio_high_hz = tx_high;
    DSP_SetTxPassband(&g_dsp, (float)tx_low, (float)tx_high);
  }
  if (rxshift != g_sdr.if_shift_hz) {
    g_sdr.if_shift_hz = rxshift;
    csdr_apply_nco_if();
  }
  if (notch_en != g_sdr.notch_on || notch_f != g_sdr.notch_hz) {
    g_sdr.notch_on = notch_en;
    g_sdr.notch_hz = notch_f;
    DSP_SetNotch(&g_dsp, notch_en, (float)notch_f);
  }
  g_sdr.vox_on    = vox_en;
  g_sdr.vox_gain  = vox_gain;
  g_sdr.vox_delay = vox_delay;
  g_sdr.ext_alc_on = ext_alc;
  g_sdr.ext_alc_range = Menu_GetExtAlcRange();   /* read live by the 1 ms tick */
  /* Ext PA: drive-cap changes must reach a live TX via the gain-reapply path */
  if (ext_pa != g_sdr.ext_pa_on || ext_pa_drv != g_sdr.ext_pa_max_drive) {
    if (g_sdr.tx_mode) g_sdr.cat_tx_dirty = true;
  }
  g_sdr.ext_pa_on        = ext_pa;
  g_sdr.ext_pa_delay_ms  = ext_pa_dly;
  g_sdr.ext_pa_max_drive = ext_pa_drv;
  if (rfpwr != g_sdr.tx_power) {
    g_sdr.tx_power = rfpwr;
    g_sdr.display_dirty |= DIRTY_SBR;
    if (g_sdr.tx_mode) g_sdr.cat_tx_dirty = true;
  }
  /* Mic/digi gain changes must reach a live TX via the gain-reapply path,
   * same as tx_power/ext_pa above — otherwise adjusting Digi Drive mid-TX
   * (e.g. WSJT-X tune) has no effect until the next TX start. */
  if ((int16_t)mic != g_sdr.mic_gain || (int16_t)digi != g_sdr.digi_gain) {
    if (g_sdr.tx_mode) g_sdr.cat_tx_dirty = true;
  }
  g_sdr.mic_gain  = (int16_t)mic;
  g_sdr.digi_gain = (int16_t)digi;
  if (agc_speed != g_sdr.agc_speed)
    AGC_SetMode(&g_dsp.agc, g_sdr.mode, agc_speed, CSDR_AUDIO_SAMPLE_RATE);
  g_sdr.agc_speed = agc_speed; g_sdr.nb_on = nb; g_sdr.nr_mode = nr;
  g_sdr.nb_level  = nb_level;
  g_sdr.nr_level  = nr_level;
  g_sdr.bc_mode   = bc;
  DSP_NB_Set(&g_dsp, nb, nb_level);
  DSP_NR_Set(&g_dsp, nr, nr_level);
  DSP_BC_Set(&g_dsp, bc);
  if (rit != g_sdr.rit_hz) {   /* only on change: don't override a CAT RT0 */
    g_sdr.rit_hz = rit;
    csdr_rit_sync();           /* apply new RIT offset to nco_if via CSDR_Loop */
  }
  if (vol != g_sdr.volume) csdr_apply_volume(vol);
  g_sdr.squelch = sq; DSP_SetSquelch(&g_dsp, sq);
  g_sdr.step = (FreqStep_t)step;
  if (Menu_GetRfAgc() != g_sdr.rf_agc_on) {
    g_sdr.rf_agc_on = Menu_GetRfAgc();
    RFAGC_SetEnabled(&g_rfagc, g_sdr.rf_agc_on, g_att.current_atten_x2);
    g_sdr.display_dirty |= DIRTY_SBR | DIRTY_HDR;
  }
  if (att != s_menu_att_ref) {
    s_menu_att_ref = att;
    PE4302_SetAttn_dB(&g_att, att);
    g_sdr.att_db = att;
    RFAGC_NotifyManual(&g_rfagc, g_att.current_atten_x2);  /* freeze RF AGC cooldown */
  }
  if (band != g_sdr.band_idx) csdr_apply_band(band);
  /* RX → BW is the CW filter while in CW. */
  if (mode == (uint8_t)g_sdr.mode && g_sdr.mode == MODE_CW && bw != g_sdr.bw_hz)
    cw_filter = (uint16_t)((bw < 50U) ? 50U : (bw > 500U) ? 500U : bw);
  if (mode != (uint8_t)g_sdr.mode && csdr_mode_change_ok()) {
    SDR_Mode_t old_mode_menu = g_sdr.mode;
    g_sdr.mode  = (SDR_Mode_t)mode;
    g_sdr.bw_hz = default_bw_for_mode(g_sdr.mode);
    g_sdr.sl_hz = 0U;
    DSP_SetMode(&g_dsp, g_sdr.mode, CSDR_AUDIO_SAMPLE_RATE);
    DSP_SetBW(&g_dsp, (float)g_sdr.bw_hz);
    AGC_SetMode(&g_dsp.agc, g_sdr.mode, g_sdr.agc_speed, CSDR_AUDIO_SAMPLE_RATE);
    csdr_apply_nco_if();
    csdr_on_mode_changed(old_mode_menu);
  } else if (mode == (uint8_t)g_sdr.mode && g_sdr.mode != MODE_CW && bw != g_sdr.bw_hz) {
    g_sdr.bw_hz = bw;
    DSP_SetBW(&g_dsp, (float)bw);
    g_sdr.display_dirty |= DIRTY_SBR;
  }
  g_sdr.usb_mode      = usb;
  g_sdr.usb_iq_stream = iq_stream;
  if (tx_src_new != g_sdr.tx_src) {
    g_sdr.tx_src = tx_src_new;
    /* Nếu đang RX: cập nhật WM8731 input source ngay.
     * Nếu đang TX: csdr_apply_tx sẽ apply khi TX kết thúc hoặc bắt đầu lại. */
    if (!g_sdr.tx_mode)
      csdr_codec_input(false); /* về LINE IN khi RX */
  }
  if (zoom != SDR_UI_GetSpecZoom())
    csdr_apply_zoom(zoom);
  if (cw_dec != g_sdr.cw_decode_on) {
    /* CW decode can only be enabled when in CW mode */
    bool effective = cw_dec && (g_sdr.mode == MODE_CW);
    g_sdr.cw_decode_on = effective;
    SDR_UI_SetCWDecActive(effective);
    if (!effective) SDR_UI_ClearCWText();
  }
  if (rtty_dec != g_sdr.rtty_decode_on) {
    /* RTTY decode only works in the linear sideband modes */
    bool effective = rtty_dec && csdr_rtty_mode(g_sdr.mode);
    g_sdr.rtty_decode_on = effective;
    if (csdr_rtty_mode(g_sdr.mode)) SDR_UI_SetCWDecActive(effective);
    if (!effective) SDR_UI_ClearCWText();
    RTTY_Reset();
  }
  if (rtty_baud != g_sdr.rtty_baud_idx || rtty_shift != g_sdr.rtty_shift_idx) {
    g_sdr.rtty_baud_idx  = rtty_baud;
    g_sdr.rtty_shift_idx = rtty_shift;
    RTTY_Configure(g_rtty_baud_x100[rtty_baud], g_rtty_shift_hz[rtty_shift]);
    csdr_rtty_update_ui_tones();   /* space marker follows the shift */
  }
  /* CW settings apply.  Pitch/reverse also move the eff_if pre-shift that
   * centres the IF LPF on the tuned signal — recompute nco_if in CW mode. */
  if (cw_pitch != g_sdr.cw_pitch_hz) {
    g_sdr.cw_pitch_hz = cw_pitch;
    DSP_SetCWPitch(&g_dsp, cw_pitch, CSDR_AUDIO_SAMPLE_RATE);
    if (g_sdr.mode == MODE_CW) csdr_apply_nco_if();
  }
  if (cw_rev != g_sdr.cw_reverse) {
    g_sdr.cw_reverse = cw_rev;
    DSP_SetCWReverse(&g_dsp, cw_rev);
    if (g_sdr.mode == MODE_CW) csdr_apply_nco_if();
  }
  g_sdr.sidetone_vol = sidetone;   /* used at the next CW key-down */
  if (cw_filter != g_sdr.cw_filter_hz) {
    g_sdr.cw_filter_hz = cw_filter;
    if (g_sdr.mode == MODE_CW) {
      g_sdr.bw_hz = cw_filter;   /* keep sidebar BW readout in sync */
      DSP_SetBW(&g_dsp, (float)cw_filter);
      g_sdr.display_dirty |= DIRTY_SBR;
    }
  }
  if (cw_wpm != g_sdr.cw_wpm) {
    g_sdr.cw_wpm    = cw_wpm;
    g_cw_dec.dit_ms = 1200U / (uint32_t)cw_wpm;
    CWKeyer_SetWPM(&g_cw_keyer, cw_wpm);
  }
  g_sdr.keyer_mode      = keyer_mode;
  g_sdr.paddle_reverse  = paddle_rev;
  g_sdr.cw_bkin         = cw_bkin;
  g_sdr.cw_bk_delay_ms  = cw_bk_delay;
  g_cw_keyer.mode          = (CWKeyerMode_t)keyer_mode;
  g_cw_keyer.paddle_reverse= paddle_rev;
  g_cw_keyer.bkin          = (CWBkin_t)cw_bkin;
  g_cw_keyer.bk_delay_ms   = cw_bk_delay;
  g_sdr.display_dirty |= DIRTY_ALL;
  csdr_save_settings();
}

/* ══════════════════════════════════════════════════════════
 *  VOX (Voice-Operated eXchange)
 * ══════════════════════════════════════════════════════════ */
#define VOX_MIN_LEVEL  4.0f   /* gain 100 would be threshold 0: silence would key */

static float csdr_vox_peek_level(void)
{
  uint16_t avail = g_usb_audio.tx_count;
  if (avail < 4U) return 0.0f;
  uint32_t n_samp = avail / 4U;
  if (n_samp > 48U) n_samp = 48U;
  float peak = 0.0f;
  uint16_t rd = g_usb_audio.tx_rd;
  for (uint32_t i = 0U; i < n_samp; i++) {
    uint16_t pos = (uint16_t)((rd + i * 4U) % USB_AUDIO_RING_SIZE);
    uint16_t pos1 = (uint16_t)((pos + 1U) % USB_AUDIO_RING_SIZE);
    int16_t s = (int16_t)((uint16_t)g_usb_audio.tx_ring[pos]
                         | ((uint16_t)g_usb_audio.tx_ring[pos1] << 8U));
    float fs = (s < 0) ? -(float)s : (float)s;
    if (fs > peak) peak = fs;
  }
  return peak;
}

/* ── Headphone detect (HP_DET = PD3) ─────────────────────────────────────
 * Mạch (PCB 2026-12-02): tai nghe = LHPOUT→C41 220µ→L_OUT→R142 33Ω→PHONE1
 * (tip+ring chung); loa = RHPOUT→C26→R_OUT→C37→R25→U4 TPA6211.
 * L_OUT kéo lên AVDD_CODEC qua R28 47k → R29 100k + C42 1µF (τ≈0.1 s, lọc
 * audio) → base Q2 MMBT3904 (E=GND); collector Q2 = HP_DET, pull-up R30 100k
 * lên AVDD_CODEC.
 *   Không cắm: L_OUT ≈ 2.5 V DC (R28/R29, Vbe) → Q2 dẫn → HP_DET LOW.
 *   Cắm tai nghe: tải 16–32 Ω kéo L_OUT ≈ 0 → Q2 tắt → HP_DET HIGH.
 *   Cắm phích bất kỳ (kể cả line-in), PCB 2026-12-31: PHONE1.2 chạm thân phích
 *   = GND → R166 0Ω → base Q2 = 0 → HP_DET HIGH.
 * C42 trước đây 1nF (τ 0.1 ms) → audio trên L_OUT làm HP_DET nháy; đổi 1µF.
 * Hai kênh HP mang cùng audio RX (sdr_dsp L=R, RLHPBOTH) nên đảo L/R không ảnh hưởng FW.
 * CHƯA test HW — nếu đo thấy ngược thì đổi HP_DET_INSERTED_LEVEL. */
#ifndef HP_DET_INSERTED_LEVEL
#define HP_DET_INSERTED_LEVEL  GPIO_PIN_SET
#endif
#define HP_DET_DEBOUNCE_MS     30U

static bool     s_hp_inserted    = false;
static bool     s_hp_raw_last    = false;
static bool     s_hp_primed      = false;
static uint32_t s_hp_raw_edge_ms = 0U;
static bool     s_spk_tx_mute    = false;
static bool     s_spk_auto       = true;   /* menu System → Speaker: false = OFF */

/* Speaker amp gate (SPK_SD = PC13).  Mạch (PCB 2026-12-02):
 *   SPK_SD (pull-up R13 47k lên MCU_VDD) → R27 10k → base Q1 (S8050 NPN,
 *   E=GND); collector Q1 = U4.1 (TPA6211 SHUTDOWN, active-LOW) + R24 100k
 *   lên SPK_VCC 5V.
 * Q1 ĐẢO CỰC:  SPK_SD HIGH → Q1 bão hòa → SHUTDOWN≈0V → amp TẮT;
 *              SPK_SD LOW  → Q1 tắt → SHUTDOWN=5V → amp BẬT.
 * Loa chỉ bật khi menu Speaker = AUTO, KHÔNG TX-mute và KHÔNG cắm tai nghe
 * (HP_DET).
 * PHONE1.2 KHÔNG nối SPK_SD mà vào base Q2 (HP_DET).  Chỉ ghi GPIO — không I2C,
 * không chạm SAI/USB. */
static void csdr_spk_apply(void)
{
  bool on = s_spk_auto && !s_spk_tx_mute && !s_hp_inserted;
  HAL_GPIO_WritePin(AUDIO_SD_GPIO_Port, AUDIO_SD_Pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static void csdr_spk_set_tx_mute(bool mute)
{
  s_spk_tx_mute = mute;
  csdr_spk_apply();
}

void CSDR_SetSpeakerAuto(bool on)
{
  s_spk_auto = on;
  /* Nạp cài đặt lúc boot chạy trước khi codec sẵn sàng: chỉ ghi nhớ, amp vẫn
   * tắt; csdr_hp_det_poll() lần đầu sẽ áp (tránh bụp loa). */
  if (!s_hp_primed) return;
  csdr_spk_apply();
  g_sdr.display_dirty |= DIRTY_SBL;
}

bool CSDR_IsSpeakerAuto(void)
{
  return s_spk_auto;
}

static void csdr_hp_det_poll(uint32_t now)
{
  bool raw = (HAL_GPIO_ReadPin(HP_DET_GPIO_Port, HP_DET_Pin) == HP_DET_INSERTED_LEVEL);
  if (!s_hp_primed) {           /* lần đầu: nhận trạng thái ngay, khỏi nháy loa lúc boot */
    s_hp_primed = true;
    s_hp_raw_last = raw;
    s_hp_raw_edge_ms = now;
    s_hp_inserted = raw;
    /* MX_GPIO_Init để SPK_SD HIGH (amp TẮT) → bật loa ở đây, sau khi codec
     * đã init xong (tránh bụp lúc boot), trừ khi đang cắm tai nghe. */
    csdr_spk_apply();
    if (raw) g_sdr.display_dirty |= DIRTY_SBL;
    return;
  }
  if (raw != s_hp_raw_last) {
    s_hp_raw_last    = raw;
    s_hp_raw_edge_ms = now;
    return;
  }
  if (raw != s_hp_inserted && (now - s_hp_raw_edge_ms) >= HP_DET_DEBOUNCE_MS) {
    s_hp_inserted = raw;
    csdr_spk_apply();
    g_sdr.display_dirty |= DIRTY_SBL;
  }
}

bool CSDR_HeadphoneInserted(void)
{
  return s_hp_inserted;
}

static void csdr_vox_poll(void)
{
  bool release = false;
  if (!g_sdr.vox_on) {
    release = s_vox_active;            /* switched off during its own over */
  } else {
    float t = 1.0f - (float)g_sdr.vox_gain / 100.0f;
    float threshold = t * t * t * 32767.0f;
    if (threshold < VOX_MIN_LEVEL) threshold = VOX_MIN_LEVEL;
    if (csdr_vox_peek_level() >= threshold) {
      s_vox_hang_remaining = (uint32_t)g_sdr.vox_delay;
      if (!s_vox_active && !g_sdr.tx_mode) {
        s_vox_active = true;
        s_keyer_tx   = false;
        g_sdr.tx_mode = true;
        g_sdr.cat_tx_dirty = true;
      }
    } else if (s_vox_active) {
      if (s_vox_hang_remaining > 20U) s_vox_hang_remaining -= 20U;
      else                            release = true;
    }
  }
  if (!release) return;
  s_vox_active         = false;
  s_vox_hang_remaining = 0U;
  if (!g_sdr.tx_mode) return;          /* already ended by something else */
  g_sdr.tx_mode = false;
  s_tx_released = true;
  g_sdr.cat_tx_dirty = true;
  g_sdr.display_dirty |= DIRTY_ALL;
}

/* ══════════════════════════════════════════════════════════
 *  Dual-VFO helpers
 * ══════════════════════════════════════════════════════════ */

/* Recompute and apply DSP nco_if from current g_sdr state.
 * Call whenever mode, sl_hz, if_shift_hz, rit, or marker_offset changes via a
 * direct (non-deferred) path — e.g. physical key presses, VFO swap.
 * CAT-deferred path uses cat_rit_dirty. */
static void csdr_apply_nco_if(void)
{
  int32_t sl_sign = 0;
  if (g_sdr.mode == MODE_USB || g_sdr.mode == MODE_DIGU)
      sl_sign = +1;
  else if (g_sdr.mode == MODE_LSB || g_sdr.mode == MODE_DIGL)
      sl_sign = -1;
  /* CW: pre-shift by −pitch (CW-N; +pitch for CW-R) so the IF LPF is centred
   * on the correctly-tuned signal at dial±pitch; DSP_Process step 5d shifts
   * the filtered baseband back, so the audio tone mapping is unchanged.
   * Computed statelessly from g_sdr.mode/pitch on every call — no stale term
   * can leak into other modes.  SL (SSB lo-cut) is excluded in CW: it would
   * drag the signal off the filter centre. */
  int32_t cw_shift = 0;
  if (g_sdr.mode == MODE_CW)
      cw_shift = g_sdr.cw_reverse ? +(int32_t)g_sdr.cw_pitch_hz
                                  : -(int32_t)g_sdr.cw_pitch_hz;
  /* Marker sign: NCO_Step applies exp(−j·ω·t) (see DSP_SetFrequency), so
   * listening at +offset ABOVE the LO (right of spectrum center) requires
   * programming −offset into nco_if. */
  int32_t eff_if = -g_sdr.marker_offset_hz
                 + (int32_t)g_sdr.if_shift_hz
                 + (g_cat.rit_on ? (int32_t)g_sdr.rit_hz : 0)
                 + sl_sign * (int32_t)g_sdr.sl_hz
                 + cw_shift;
  DSP_SetIFShift(&g_dsp, eff_if, CSDR_AUDIO_SAMPLE_RATE);
}

/* ── Spectrum marker (Track mode) helpers ─────────────────────
 * freq_hz stays the listening frequency; LO center = freq_hz - marker_offset.
 * Moving the marker inside the visible span only changes nco_if (no I2C);
 * the SI5351 retunes only on re-center. */

/* Max |marker_offset| for the current zoom: 7/8 of the visible half-span
 * (21000/10500/5250/2625 Hz) keeps the passband clear of the display edge
 * and the codec anti-alias roll-off near Nyquist. */
static int32_t csdr_marker_limit_hz(void)
{
  static const uint8_t c_zoom_decim[SPEC_ZOOM_COUNT] = {1U, 2U, 4U, 8U};
  uint8_t z = SDR_UI_GetSpecZoom() % SPEC_ZOOM_COUNT;
  int32_t half = (int32_t)(CSDR_AUDIO_SAMPLE_RATE / 2U) / (int32_t)c_zoom_decim[z];
  return half - half / 8;
}

/* Marker offset bounds: the marker must stay on screen AND on the usable part
 * of the ADC band.
 *   visible: ±csdr_marker_limit_hz(), which shrinks with the zoom.
 *   ADC:     the raw frequency of the tuned signal is marker_offset − the AM
 *            term of CSDR_RxLoOffset() (in AM the LO is parked AM_LOW_IF_HZ
 *            above the dial), so in AM this window sits AM_LOW_IF_HZ to the
 *            right.  Its width is that of the ADC and does NOT follow the zoom.
 * In AM only the low side at zoom 0 is cut by the ADC (−11 kHz, further down it
 * would alias); all other limits, and every other mode, are ±visible. */
static void csdr_marker_bounds(int32_t *lo, int32_t *hi)
{
  int32_t lim      = csdr_marker_limit_hz();
  int32_t half     = (int32_t)(CSDR_AUDIO_SAMPLE_RATE / 2U);
  int32_t adc      = half - half / 8;
  int32_t am_shift = (g_sdr.mode == MODE_AM) ? (int32_t)AM_LOW_IF_HZ : 0;
  *lo = (am_shift - adc > -lim) ? (am_shift - adc) : -lim;
  *hi = (am_shift + adc <  lim) ? (am_shift + adc) :  lim;
}

/* Retune the LO to the listening frequency and zero the marker.
 * Main-loop context only (blocking I2C). */
static void csdr_marker_recenter(void)
{
  if (g_sdr.marker_offset_hz == 0) return;
  g_sdr.marker_offset_hz = 0;
  if (g_sdr.si5351_ok && csdr_lo_follows_freq())
    SI5351_SetQSDFrequency(&g_si5351, g_sdr.freq_hz + csdr_lo_offset_now());
  csdr_apply_nco_if();
  SDR_UI_SetSpecMarker(0);
  g_sdr.display_dirty |= DIRTY_VFO;
}

/* After a zoom change: if the marker fell outside the new span, pin it to
 * the span edge and shift the LO instead — the listening frequency (and
 * audio) stays put, no center jump.  Main-loop context only (I2C). */
static void csdr_marker_clamp_span(void)
{
  int32_t lo_lim, hi_lim;
  csdr_marker_bounds(&lo_lim, &hi_lim);
  int32_t off = g_sdr.marker_offset_hz;
  if (off >  hi_lim) off =  hi_lim;
  if (off < lo_lim)  off =  lo_lim;
  if (off == g_sdr.marker_offset_hz) return;
  g_sdr.marker_offset_hz = off;
  /* Transmitting: the LO is on the carrier; csdr_finish_rx_hw applies the offset. */
  if (g_sdr.si5351_ok && !CSDR_TxHwActive())
    SI5351_SetQSDFrequency(&g_si5351,
      (uint32_t)((int32_t)g_sdr.freq_hz - off) + csdr_lo_offset_now());
  csdr_apply_nco_if();
  SDR_UI_SetSpecMarker(off);
  g_sdr.display_dirty |= DIRTY_VFO;
}

static bool s_rit_on_other = false;   /* g_cat.rit_on of the inactive VFO */

/* Swap active ↔ inactive VFO and apply new active state to hardware */
static void csdr_vfo_swap(void)
{
  /* Never mid-over: the swap moves the carrier and the mode at once (F-02). */
  if (g_sdr.tx_mode) { SDR_UI_ShowMessage("TX: VFO SWAP BLOCKED"); return; }
  /* Marker is a live tuning aid, not per-VFO state: reset on swap.
   * nco_if + SI5351 are reapplied below with offset = 0. */
  g_sdr.marker_offset_hz = 0;
  SDR_UI_SetSpecMarker(0);
  VFO_State_t tmp = {
    .freq_hz      = g_sdr.freq_hz,
    .mode         = g_sdr.mode,
    .band_idx     = g_sdr.band_idx,
    .step         = g_sdr.step,
    .rit_hz       = g_sdr.rit_hz,
    .bw_hz        = g_sdr.bw_hz,
    .sl_hz        = g_sdr.sl_hz,
    .if_shift_hz  = g_sdr.if_shift_hz,
  };

  g_sdr.freq_hz     = g_sdr.vfo_b.freq_hz;
  g_sdr.mode        = g_sdr.vfo_b.mode;
  g_sdr.band_idx    = g_sdr.vfo_b.band_idx;
  g_sdr.step        = g_sdr.vfo_b.step;
  g_sdr.rit_hz      = g_sdr.vfo_b.rit_hz;
  g_sdr.bw_hz       = g_sdr.vfo_b.bw_hz;
  g_sdr.sl_hz       = g_sdr.vfo_b.sl_hz;
  g_sdr.if_shift_hz = g_sdr.vfo_b.if_shift_hz;

  g_sdr.vfo_b    = tmp;
  g_sdr.active_vfo ^= 1U;
  /* Keep CAT routing state in sync so VS; query and AI IF-frame reflect reality */
  g_cat.active_vfo = g_sdr.active_vfo;
  s_rit_on_other = g_cat.rit_on;
  csdr_rit_sync();   /* RIT on/off follows the swapped-in VFO's offset */
  SDR_Mode_t old_mode = g_sdr.vfo_b.mode;

  BPF_LPF_SetFrequency(g_sdr.freq_hz);   /* swapped-in VFO may be between bands */
  DSP_SetMode(&g_dsp, g_sdr.mode, CSDR_AUDIO_SAMPLE_RATE);
  DSP_SetBW(&g_dsp, (float)g_sdr.bw_hz);
  AGC_SetMode(&g_dsp.agc, g_sdr.mode, g_sdr.agc_speed, CSDR_AUDIO_SAMPLE_RATE);
  if (g_sdr.mode != old_mode) csdr_on_mode_changed(old_mode);   /* decoders, CW filter, keyer */
  csdr_apply_nco_if();
  DSP_SetFrequency(&g_dsp, CSDR_RxLoOffset(), CSDR_AUDIO_SAMPLE_RATE);
  if (g_sdr.si5351_ok && csdr_lo_follows_freq())   /* drain: LO restored after it */
    SI5351_SetQSDFrequency(&g_si5351, g_sdr.freq_hz + csdr_lo_offset_now());
  g_sdr.display_dirty |= (DIRTY_VFO | DIRTY_SBL | DIRTY_SBR);
}

/* ── VFO-B + active-VFO CAT callbacks ──────────────────────────────────────
 * These keep g_sdr.vfo_b and g_sdr.active_vfo in sync with CAT commands
 * so UI state and Hamlib/flrig/WSJT-X always agree.
 * ─────────────────────────────────────────────────────────────────────────*/
static void     cat_set_vfo_b_freq(uint32_t hz)
{
  uint8_t b = BPF_FreqToBand(hz);
  g_sdr.vfo_b.freq_hz = hz;
  if (b != 0xFFU) g_sdr.vfo_b.band_idx = b;
  g_sdr.display_dirty |= DIRTY_VFO;
}
static void     cat_set_vfo_b_mode(uint8_t m)
{
    g_sdr.vfo_b.mode  = (SDR_Mode_t)m;
    g_sdr.vfo_b.bw_hz = default_bw_for_mode((SDR_Mode_t)m);  /* reset stale BW from prior mode */
    g_sdr.vfo_b.sl_hz = 0U;                                   /* reset low-cut for new mode */
    g_sdr.display_dirty |= DIRTY_VFO;
}
static void     cat_set_vfo_b_bw(uint32_t hz)      { g_sdr.vfo_b.bw_hz = hz;    g_sdr.display_dirty |= DIRTY_VFO; }
static void     cat_set_vfo_b_lo_cut(uint32_t hz)  { g_sdr.vfo_b.sl_hz = hz;    g_sdr.display_dirty |= DIRTY_VFO; }
static uint32_t cat_get_vfo_b_freq(void)           { return g_sdr.vfo_b.freq_hz; }
static uint8_t  cat_get_vfo_b_mode(void)           { return (uint8_t)g_sdr.vfo_b.mode; }
static uint32_t cat_get_vfo_b_bw(void)             { return g_sdr.vfo_b.bw_hz; }
static uint32_t cat_get_vfo_b_lo_cut(void)         { return g_sdr.vfo_b.sl_hz; }

/* VS/FR/DC handler: real VFO swap with deferred hardware update.
 * Same logic as csdr_vfo_swap() but non-blocking (dirty flags, not direct I2C).
 * In split the receiver moves too and TX goes to the other VFO: a label change
 * alone left A and B with each other's frequency. */
static void cat_set_active_vfo(uint8_t vfo)
{
  if (vfo == g_sdr.active_vfo) return;
  if (g_sdr.tx_mode) {
    /* Full swap mid-over would move carrier + mode (F-02): refuse, and keep
     * the CAT view (set by the parser before this callback) truthful. */
    g_cat.active_vfo = g_sdr.active_vfo;
    return;
  }
  /* Full swap: exchange active ↔ inactive VFO storage, then defer hardware */
  VFO_State_t tmp = {
    .freq_hz      = g_sdr.freq_hz,
    .mode         = g_sdr.mode,
    .band_idx     = g_sdr.band_idx,
    .step         = g_sdr.step,
    .rit_hz       = g_sdr.rit_hz,
    .bw_hz        = g_sdr.bw_hz,
    .sl_hz        = g_sdr.sl_hz,
    .if_shift_hz  = g_sdr.if_shift_hz,
  };
  if (!g_sdr.cat_mode_dirty) s_cat_old_mode = g_sdr.mode;
  g_sdr.freq_hz     = g_sdr.vfo_b.freq_hz;
  g_sdr.mode        = g_sdr.vfo_b.mode;
  g_sdr.band_idx    = g_sdr.vfo_b.band_idx;
  g_sdr.step        = g_sdr.vfo_b.step;
  g_sdr.rit_hz      = g_sdr.vfo_b.rit_hz;
  g_sdr.bw_hz       = g_sdr.vfo_b.bw_hz;
  g_sdr.sl_hz       = g_sdr.vfo_b.sl_hz;
  g_sdr.if_shift_hz = g_sdr.vfo_b.if_shift_hz;
  g_sdr.vfo_b       = tmp;
  g_sdr.active_vfo ^= 1U;
  g_cat.active_vfo   = g_sdr.active_vfo;
  bool rit = g_cat.rit_on;       /* RIT on/off goes with its VFO */
  g_cat.rit_on  = s_rit_on_other;
  s_rit_on_other = rit;

  g_sdr.marker_offset_hz = 0;    /* marker resets on VFO swap (live aid, not per-VFO) */
  SDR_UI_SetSpecMarker(0);
  g_sdr.cat_freq_dirty = true;   /* retune SI5351 to new freq_hz */
  g_sdr.cat_mode_dirty = true;   /* reapply DSP mode + BW */
  g_sdr.display_dirty  |= (DIRTY_VFO | DIRTY_SBL | DIRTY_SBR);
}
static uint8_t cat_get_active_vfo(void) { return g_sdr.active_vfo; }

/* CAT callbacks */
static void     cat_set_freq(uint32_t f)
{
  /* Keyed non-split: FA would move the carrier — refuse a QSY that leaves
   * its filters / the TX band (F-02); the rig keeps reporting the old freq. */
  if (csdr_lo_follows_freq() && !csdr_tx_retune_ok(f)) return;
  if (g_sdr.cat_freq_dirty) dbg_cat_blocked_updates++;
  if (g_sdr.marker_track && !g_sdr.tx_mode) {
    /* Track mode: a QSY inside the visible span only moves the marker —
     * no SI5351 retune.  Out-of-span jumps fall through to a re-center. */
    int32_t off = (int32_t)((int64_t)f
                - ((int64_t)g_sdr.freq_hz - g_sdr.marker_offset_hz));
    int32_t lo_lim, hi_lim;
    csdr_marker_bounds(&lo_lim, &hi_lim);
    if (off >= lo_lim && off <= hi_lim) {
      g_sdr.freq_hz = f;
      g_sdr.marker_offset_hz = off;
      g_sdr.cat_rit_dirty = true; /* nco_if recomputed with marker term by CSDR_Loop */
      SDR_UI_SetSpecMarker(off);
      g_sdr.display_dirty |= DIRTY_VFO;
      s_freq_save_tick = HAL_GetTick();  /* arm debounced save */
      return;
    }
    g_sdr.marker_offset_hz = 0;
    SDR_UI_SetSpecMarker(0);
  }
  g_sdr.freq_hz = f;
  g_sdr.cat_freq_dirty = true; /* SI5351 + DSP NCO applied by CSDR_Loop */
  g_sdr.display_dirty |= DIRTY_VFO;
  s_freq_save_tick = HAL_GetTick();  /* arm debounced save */
}
static void     cat_set_mode(uint8_t m)
{
  /* Not during an over, not even the same mode: that would reset the filters
   * and the keyer under it.  The PC reads back the mode still in use. */
  if (g_sdr.tx_mode) return;
  if (g_sdr.cat_mode_dirty) dbg_cat_blocked_updates++;
  SDR_Mode_t new_mode = (SDR_Mode_t)m;
  /* bw_hz: reset to default when mode changes OR when the new mode is NOT AM/FM.
   *
   * Asymmetric rule justified by two conflicting requirements:
   *   AM/FM: flrig polls MD5;/MD4; every cycle.  Resetting bw_hz on every poll
   *     would undo any custom bandwidth the user had set → only reset on actual
   *     mode change.
   *   USB/LSB/CW/DIGI: WSJT-X / Hamlib expects a predictable default passband when
   *     it asserts the mode.  A stale bw_hz (e.g. 2200 Hz from a prior flrig session)
   *     makes Hamlib report an unexpected width → WSJT-X triggers extra code paths
   *     that expose the Hamlib VFO_NONE bug (kenwood_set_freq: unsupported VFO None).
   *     Resetting to 3000 Hz on every MD2; is safe — it is what WSJT-X would set. */
  bool mode_changed = (new_mode != g_sdr.mode);
  bool is_am_fm     = (new_mode == MODE_AM || new_mode == MODE_FM);
  if (mode_changed || !is_am_fm) {
    g_sdr.bw_hz = default_bw_for_mode(new_mode);
  }
  /* sl_hz unconditional: stale lo-cut shifts eff_if and breaks FT8 decode. */
  g_sdr.sl_hz = 0U;
  if (!g_sdr.cat_mode_dirty) s_cat_old_mode = g_sdr.mode;
  g_sdr.mode = new_mode;
  g_sdr.cat_mode_dirty = true; /* DSP mode + BW applied by CSDR_Loop */
  g_sdr.display_dirty |= (DIRTY_VFO | DIRTY_SBL | DIRTY_SBR);
}
/* CAT callback — deferred: sets dirty flag, hardware applied by CSDR_Loop.
 * Physical PTT key goes through csdr_apply_tx() for immediate switching. */
static void cat_set_tx(bool tx)
{
  if (tx == g_sdr.tx_mode) {
    /* TX; during a VOX or BK-IN over: the PC owns it from now on. */
    if (tx && (s_vox_active || s_keyer_tx)) { csdr_tx_take_over(); s_tx_from_cat = true; }
    return;
  }
  if (tx) csdr_tx_take_over();
  else    s_tx_released = true;
  /* RX; while TUNE carrier active (AC111 or physical key): drop the tune
   * state too — leaving tune_active/cw_key_out set would key a stray CW
   * carrier on the next PTT TX. */
  if (!tx && g_sdr.tune_mode) {
    g_sdr.tune_mode      = false;
    g_dsp.tx.tune_active = false;
    g_dsp.cw_key_out     = false;
  }
  if (g_sdr.cat_tx_dirty) dbg_cat_blocked_updates++;
  g_sdr.tx_mode    = tx;
  s_tx_from_cat    = tx;
  g_sdr.cat_tx_dirty = true;
  g_sdr.display_dirty |= tx ? (uint8_t)(DIRTY_HDR | DIRTY_VFO | DIRTY_SBR) : (uint8_t)DIRTY_ALL;
}
static void     cat_set_att(uint8_t lv)
{
  if (g_sdr.cat_att_dirty) dbg_cat_blocked_updates++;
  static const uint8_t m[] = {0, 6, 12, 18};
  g_sdr.att_db = (lv < 4U) ? m[lv] : 0U;
  g_sdr.cat_att_dirty = true; /* PE4302 applied by CSDR_Loop */
  g_sdr.display_dirty |= DIRTY_HDR;
}

/* Fallback for csdr_apply_volume: stop the SAI, re-init the codec, restart.
 * Costs ~39 ms without audio (measured), so only used when the codec does not
 * acknowledge a plain register write. */
static bool csdr_codec_reinit(uint8_t wm_vol)
{
  bool ok;
  g_dsp.rx_volume_scale = 0.0f;
  csdr_sai_stop();
  HAL_Delay(5U);

  { WM8731_Config_t wm_v = {
      .hi2c = &hi2c1, .i2c_addr = WM8731_I2C_ADDR,
      .sample_rate = CSDR_AUDIO_SAMPLE_RATE,
      .input_volume = 23U, .output_volume = wm_vol, .line_in = true
    };
    ok = (WM8731_Init(&wm_v) == HAL_OK);
  }

  if (csdr_sai_start() != HAL_OK) s_sai_restart_req = true;
  if (ok) { s_hp_level = wm_vol; s_codec_in_bad = false; }
  return ok;
}

/* PE2 MCLK, PE5 BCLK, PE6 SD_A: parked low as GPIOs for one codec write.  The
 * DMA keeps running, but the bit clock stands still for the ~76 µs of the write:
 * no block is lost, the audio is just stretched by ~4 samples and the RX ring
 * loses 14 B each time (topped up during TX, see csdr_process_audio_half).  PE4 (LRCK) must keep running: block B
 * takes its frame sync from that pin and stops with a sync error without it. */
#define SAI_PINS_MODER_MSK  (GPIO_MODER_MODE2 | GPIO_MODER_MODE5 | GPIO_MODER_MODE6)
#define SAI_PINS_MODER_OUT  (GPIO_MODER_MODE2_0 | GPIO_MODER_MODE5_0 | GPIO_MODER_MODE6_0)
void WM8731_QuietSai(bool quiet)
{
  static uint32_t s_moder = 0U;
  if (quiet) {
    s_moder = GPIOE->MODER & SAI_PINS_MODER_MSK;
    GPIOE->BSRR = (uint32_t)(GPIO_PIN_2 | GPIO_PIN_5 | GPIO_PIN_6) << 16U;
    MODIFY_REG(GPIOE->MODER, SAI_PINS_MODER_MSK, SAI_PINS_MODER_OUT);
  } else {
    MODIFY_REG(GPIOE->MODER, SAI_PINS_MODER_MSK, s_moder);
  }
}

static volatile uint32_t dbg_vol_reinit_cnt = 0U;   /* volume writes that needed the fallback */

/* Headphone level register (LHPOUT, 1 dB per step, 121 = 0 dB, < 0x30 mute)
 * for a volume of 0..100 %. */
static uint8_t csdr_hp_level(uint8_t vol)
{
  return (vol == 0U) ? 0x2FU : (uint8_t)(90U + ((uint16_t)vol * 31U / 100U));
}

/* 0..100 % maps to 31 codec steps: skip writes that would change nothing. */
static bool csdr_hp_write(uint8_t level)
{
  if (level == s_hp_level) return true;
  if (WM8731_SetVolume(&hi2c1, WM8731_I2C_ADDR, level, level) != HAL_OK) {
    s_hp_level = 0xFFU;
    return false;
  }
  s_hp_level = level;
  return true;
}

/* Codec input: QSD on LINE IN, or the hand mic while a MIC over is on the air.
 * A write the codec refused is repeated by csdr_codec_poll: a lost "back to
 * LINE IN" after an over left the receiver deaf until the next one. */
static void csdr_codec_input(bool mic)
{
  s_codec_mic    = mic;
  s_codec_in_bad = (WM8731_SetInputSource(&hi2c1, WM8731_I2C_ADDR, mic) != HAL_OK);
  s_codec_tick   = HAL_GetTick();
  s_codec_fails  = 0U;
}

#define CODEC_RETRY_MS       100U
#define CODEC_RETRY_SLOW_MS  1000U
#define CODEC_REINIT_AT      5U     /* failed retries before one full re-init */

static void csdr_codec_poll(uint32_t now)
{
  bool rx      = !g_sdr.tx_mode && !s_rx_drain_pending;
  bool vol_bad = (s_hp_level == 0xFFU) && rx && !g_sdr.cat_vol_dirty;
  if (!s_codec_in_bad && !vol_bad) return;
  if ((now - s_codec_tick) < ((s_codec_fails < CODEC_REINIT_AT) ? CODEC_RETRY_MS
                                                                : CODEC_RETRY_SLOW_MS)) return;
  s_codec_tick = now;

  bool ok = true;
  if (s_codec_in_bad) {
    ok = (WM8731_SetInputSource(&hi2c1, WM8731_I2C_ADDR, s_codec_mic) == HAL_OK);
    s_codec_in_bad = !ok;
  }
  if (ok && vol_bad) ok = csdr_hp_write(csdr_hp_level(g_sdr.volume));
  if (ok) { s_codec_fails = 0U; return; }

  if (s_codec_fails < CODEC_REINIT_AT + 1U) s_codec_fails++;
  /* The bus is free but the codec still refuses: reset it, once. */
  if (s_codec_fails == CODEC_REINIT_AT && rx && I2C_BusFree(&hi2c1)) {
    dbg_vol_reinit_cnt++;
    (void)csdr_codec_reinit(csdr_hp_level(g_sdr.volume));
    g_dsp.rx_volume_scale = (g_sdr.volume == 0U) ? 0.0f : 1.0f;
  }
}

/* The chip does not carry the LO we asked for: it still runs on the previous
 * frequency, or its output is off. */
static bool csdr_lo_bad(void)
{
  return g_sdr.si5351_ok && !SI5351_LoOk(&g_si5351);
}

/* Repeat a refused LO write until it gets through: one lost write used to leave
 * the radio on the old frequency until the next retune.  During an over
 * csdr_apply_tx holds RF at zero meanwhile (it would leave on the wrong
 * frequency), and the over ends if the LO does not come back. */
#define LO_RETRY_MS       20U
#define LO_RETRY_SLOW_MS  200U
#define LO_TX_GIVEUP_MS   500U

static void csdr_lo_poll(uint32_t now)
{
  if (!csdr_lo_bad()) {
    s_lo_bad = false;
  } else if (!s_lo_bad) {
    s_lo_bad      = true;
    s_lo_bad_tick = now;
    s_lo_try_tick = now;
  } else if ((now - s_lo_try_tick) >= (((now - s_lo_bad_tick) < LO_TX_GIVEUP_MS)
                                       ? LO_RETRY_MS : LO_RETRY_SLOW_MS)) {
    s_lo_try_tick = now;
    (void)SI5351_SetQSDFrequency(&g_si5351, g_si5351.want_hz);
  }

  if (!g_sdr.tx_mode || g_sdr.pa_watts == 0U) return;
  bool bad = csdr_lo_bad();
  if (bad && (now - s_lo_bad_tick) >= LO_TX_GIVEUP_MS) {
    csdr_clear_tune_flags();
    g_sdr.tx_mode        = false;
    g_sdr.cat_tx_dirty   = true;
    g_sdr.display_dirty |= DIRTY_ALL;
    SDR_UI_ShowMessage("TX OFF: LO ERROR");
  } else if (bad != s_lo_held_tx) {
    g_sdr.cat_tx_dirty = true;   /* gain-only reapply closes / opens RF */
  }
}

/* CW key-down: headphone level for the sidetone.  The keyed carrier is its own
 * monitor signal (same DAC), so its loudness is set here, on the headphone
 * output only; the line outputs to the QSE stay as they are.  Sidetone % is
 * relative to the main volume, and drive_pct is taken out again so that the
 * sidetone does not get quieter with the RF power (up to the codec's +6 dB).
 * csdr_finish_rx_hw puts the main volume back. */
static void csdr_apply_sidetone(uint8_t drive_pct)
{
  uint8_t level = csdr_hp_level(g_sdr.volume);
  if (g_sdr.sidetone_vol == 0U || g_sdr.volume == 0U) {
    level = csdr_hp_level(0U);
  } else if (drive_pct > 0U) {
    int32_t l = (int32_t)level
              + lroundf(20.0f * log10f((float)g_sdr.sidetone_vol / (float)drive_pct));
    if (l > 127)  l = 127;
    if (l < 0x30) l = 0x30;
    level = (uint8_t)l;
  }
  (void)csdr_hp_write(level);   /* on failure the main volume simply stays */
}

/* Volume = WM8731 headphone level (LHPOUT); the level sent to the PC does not
 * change.  One register write with the SAI kept running (WM8731_WriteReg quiets
 * its pins for ~76 µs): stopping the SAI here cost 39 ms of audio and ~31 USB
 * packets per step.  The stop/re-init/restart path is the last resort.
 * Deferred during TX: that path would drop the QSE feed and reset the codec
 * input.  cat_vol_dirty stays set and CSDR_Loop retries when TX ends. */
static void csdr_apply_volume(uint8_t vol)
{
  if (vol > 100U) vol = 100U;
  g_sdr.volume = vol;
  if (g_sdr.tx_mode) { g_sdr.cat_vol_dirty = true; return; }
  g_sdr.cat_vol_dirty = false;

  uint8_t wm_vol = csdr_hp_level(vol);
  /* Bus held by a fault: a re-init cannot get through either and would only cut
   * the audio; csdr_codec_poll repeats the write. */
  if (!csdr_hp_write(wm_vol) && I2C_BusFree(&hi2c1)) {
    dbg_vol_reinit_cnt++;
    (void)csdr_codec_reinit(wm_vol);
  }

  /* Restore DSP scale: 1.0 for vol>0 (LHPVOL handles attenuation), 0 for mute */
  if (!s_rx_drain_pending)   /* still muted after TX: csdr_finish_rx_hw restores it */
    g_dsp.rx_volume_scale = (vol == 0U) ? 0.0f : 1.0f;

  g_sdr.display_dirty |= DIRTY_SBL;
}

/* Deferred TX→RX hardware release — runs from CSDR_Loop once the RF tail
 * has drained (TX_RF_DRAIN_MS after csdr_apply_tx saw the TX→RX transition).
 * Order preserved from the original inline block: open T/R relay first, then
 * BPF bank back to RX, then LO restore, then codec unmute. */
static void csdr_finish_rx_hw(void)
{
  bool pa_fitted = (g_sdr.pa_watts != 0U);
  PA_Protect_OnTxStop();
  PA_Bias_OnRxFinish();   /* DAC bias về 0 — sau drain, trước khi relay nhả */
  if (pa_fitted) {
    HAL_GPIO_WritePin(T_R_SW_GPIO_Port, T_R_SW_Pin, GPIO_PIN_RESET);
    /* RX side + filters for the listening frequency: split may have TXed
     * through another band's BPF/LPF.  RF is drained and bias is off, so an
     * LPF relay swap here (overlapping the T/R release) switches cold. */
    (void)BPF_LPF_Select(RF_MODE_RX, g_sdr.freq_hz);
    ATU_OnTxEnd(g_sdr.freq_hz);   /* split: back to the RX frequency's match */
  }
  /* Restore RX LO = freq_hz − marker_offset + RX offset (covers split return,
   * a retune held back during split TX or the drain, the marker-track TX hop
   * and the AM low-IF hop; the mode is re-checked here so a mid-TX mode change
   * still lands on the right LO).  Compared with what the chip carries now:
   * the over may have moved it (QSY), or not (no PA, retune held back). */
  uint32_t rx_lo = (uint32_t)((int32_t)g_sdr.freq_hz - g_sdr.marker_offset_hz)
                 + CSDR_RxLoOffset();
  if (rx_lo != g_si5351.freq_hz && g_sdr.si5351_ok)
    SI5351_SetQSDFrequency(&g_si5351, rx_lo);
  s_tx_latched = false;
  g_dsp.mic_buf = NULL;  /* TX → RX: DSP_ProcessTX sẽ không được gọi, clear cho an toàn */
  csdr_spk_set_tx_mute(false); /* amp enable (trừ khi đang cắm tai nghe) */
  csdr_codec_input(false);                           /* TX → RX: quay về LINE IN (QSD) */
  (void)csdr_hp_write(csdr_hp_level(g_sdr.volume));  /* after a CW sidetone; retried by csdr_codec_poll */
  /* Lift the drain mute (mirrors csdr_apply_volume's mute convention) */
  g_dsp.rx_volume_scale = (g_sdr.volume == 0U) ? 0.0f : 1.0f;
  csdr_process_audio_pending();   /* the I2C above + the redraw that follows add up */
}

/* T/R sequencing timers (see the state block near the forward declarations):
 * open RF once the keying gate has expired, release the hardware once the drain
 * has flushed the RF tail.  A re-key that had to wait for the drain (new
 * carrier, split or mode, see csdr_apply_tx) gets its key-down right after. */
static void csdr_tx_seq_poll(uint32_t now)
{
  csdr_codec_poll(now);
  csdr_lo_poll(now);
  if (s_rf_gate_pending) {
    if (!g_sdr.tx_mode) {
      s_rf_gate_pending = false;   /* TX aborted before the gate expired */
    } else if ((now - s_rf_gate_tick) >= s_rf_gate_ms) {
      s_rf_gate_pending = false;
      g_sdr.cat_tx_dirty = true;   /* gain-only reapply opens RF */
    }
  }
  if (s_rx_drain_pending && (now - s_rx_drain_tick) >= TX_RF_DRAIN_MS) {
    s_rx_drain_pending = false;
    csdr_finish_rx_hw();
    if (g_sdr.tx_mode) g_sdr.cat_tx_dirty = true;
  }
}

/* T/R sequencing poll for full-screen apps driving TX via CSDR_RequestTX
 * (ft8_app beacon).  Mirrors the three steps CSDR_Loop runs in its 10 ms
 * CAT tick — ext-PA keying gate, TX→RX drain release, deferred gain
 * reapply — which otherwise never execute while an app owns the loop
 * (without this, ext-PA RF never opens and the radio stays half-keyed and
 * muted after the app's TX ends).  All three consume shared flags
 * idempotently, so both this and the CSDR_Loop block may run. */
/* External-amp ALC fast path — 1 ms cadence, main-loop context.
 * PA_Protect_FastAlcTick samples PA0 and runs the attack/release envelope;
 * the resulting multiplier goes straight into the DSP (ramped there) instead
 * of the cat_tx_dirty → csdr_apply_tx reapply path, so the amp's ALC acts
 * within ~1-3 ms.  Called from CSDR_Loop and CSDR_PollTxSequencing so the
 * full-screen app loops (FT8, Cal) keep it running too. */
static void csdr_fast_alc_tick(void)
{
  static uint32_t t_last = 0U;
  uint32_t now = HAL_GetTick();
  if (now == t_last) return;
  t_last = now;
  /* SWR FWD/REF peak hold for SSB (fsdr_analog.c) — every 2 ms while TX.
   * Runs here so full-screen apps (FT8, Cal) that call
   * CSDR_PollTxSequencing get it too. */
  if (g_sdr.tx_mode && (now & 1U) == 0U) Analog_SwrPeakTick();
  PA_Protect_FastAlcTick();
  g_dsp.tx.ext_alc_gain = (float)PA_Protect_GetALCDrive() * (1.0f / 100.0f);
}

void CSDR_PollTxSequencing(void)
{
  csdr_fast_alc_tick();
  PA_Bias_Tick();   /* bias ramp phải tiếp tục khi app toàn màn hình giữ loop */
  csdr_tx_seq_poll(HAL_GetTick());
  if (g_sdr.cat_tx_dirty) {
    g_sdr.cat_tx_dirty = false;
    csdr_apply_tx();
  }
}

/* TX/RX apply — RX→TX hardware switches synchronously here; TX→RX arms the
 * release drain and the hardware release runs in csdr_finish_rx_hw() from
 * CSDR_Loop TX_RF_DRAIN_MS later (see the sequencing-state comment block).
 * Called from physical PTT key handler and from the cat_tx_dirty path in CSDR_Loop.
 * Caller must have already set g_sdr.tx_mode to the desired state.
 *
 * The hardware block (relay/BPF/WM8731/INA226/SI5351 + PA_Protect_OnTxStart/
 * Stop) runs only on a real RX↔TX transition.  Mid-TX calls — gain reapplies
 * from request_gain_reapply() (fired every 20 ms tick while the ALC/foldback
 * multipliers move) and redundant CAT TX;/RX; — recompute only the gain block:
 * re-entering PA_Protect_OnTxStart would restart the 100 ms protection
 * blanking window (blinding the SWR/OC/temp state machine), reset the
 * Power-ALC corrector before it can converge, and spam I2C mid-TX.
 *
 * LO switching (split takes precedence over marker-track):
 *   Split:        TX on vfo_b.freq_hz (inactive slot is always the TX VFO).
 *   Marker-track: RX parks the LO at freq_hz − marker_offset; TX must carry
 *                 at freq_hz, so the LO hops there for the over and back.
 *   AM low-IF:    RX parks the LO at freq_hz + AM_LOW_IF_HZ (CSDR_RxLoOffset).
 *   AM and FM TX: LO TX_CARRIER_IF_HZ below the carrier (csdr_lo_offset_now).
 *   On RX all restore to freq_hz − marker_offset + CSDR_RxLoOffset().
 * The SI5351 call here is synchronous and safe — this function runs in main-loop
 * context (cat_tx_dirty path) or from the physical PTT key, never from an ISR. */
/* A refused key-down leaves no TUNE state behind (audit 2026-12-09 F-12b):
 * "Tune Now" / CAT AC have no key release to clean up, so a stale tune_mode
 * would turn the next PTT over into a TUNE-level CW carrier. */
static void csdr_clear_tune_flags(void)
{
  if (!g_sdr.tune_mode) return;   /* keyer-owned cw_key_out left alone */
  g_sdr.tune_mode      = false;
  g_dsp.tx.tune_active = false;
  g_dsp.cw_key_out     = false;
}

/* A protection trip with PTT still held: drive is zero, but the finals would
 * keep drawing Idq and heating.  Gate bias off until the protection lets drive
 * back in; RF then waits for the bias ramp (~32 ms). */
#define BIAS_RESUME_GATE_MS  40U
static void csdr_bias_follow_trip(void)
{
  bool trip = (PA_Protect_GetDriveLimit() == 0U);
  if (trip == s_bias_cut) return;
  s_bias_cut = trip;
  if (trip) { PA_Bias_OnFault(); return; }
  PA_Bias_OnTxStart();
  if (!s_rf_gate_pending) {
    s_rf_gate_ms      = BIAS_RESUME_GATE_MS;
    s_rf_gate_tick    = HAL_GetTick();
    s_rf_gate_pending = true;
  }
}

static void csdr_apply_tx(void)
{
  /* pa_watts=0 means no PA fitted; BPF and T/R relay must not switch.
   * All other features (VOX, CW keyer, TX UI, mic spectrum) run normally. */
  bool pa_fitted = (g_sdr.pa_watts != 0U);
  bool released  = s_tx_released;
  s_tx_released  = false;
  if (!g_sdr.tx_mode) {
    s_tx_from_cat = false;
    s_keyer_tx    = false;
    csdr_clear_tune_flags();   /* whatever ended the over, TUNE ends with it */
  } else if (BandSel_IsOpen() || ModeSel_IsOpen()) {
    BandSel_Close();           /* the TX panel takes their place */
    ModeSel_Close();
    SDR_UI_RedrawFooter();
    g_sdr.display_dirty |= DIRTY_ALL;
  }

  /* PA protection gate removed: TRIP/COOLDOWN zeroes drive via
   * PA_Protect_GetDriveLimit()=0 in the gain block below.
   * tx_mode stays true so TX UI (spectrum/meters) keeps running. */

  /* Last hardware-applied TX state — boot default RX matches bpf_lpf/GPIO
   * init.  SWR scan keys through here too (TUNE carrier + TX freq override,
   * audit 2026-12-09 F-10) — no path drives T/R around this function. */
  static bool s_tx_applied = false;

  /* Overcurrent cut-off still being handled (200 ms, pa_overcurrent.c): no RF. */
  if (g_sdr.tx_mode && g_pa_oc.fault_pending) {
    g_sdr.tx_mode = false;
    csdr_clear_tune_flags();
    g_sdr.display_dirty |= DIRTY_ALL;
  }

  /* Re-key before the hardware was released.  With the same carrier, split and
   * mode the over simply goes on (below).  Otherwise the filters, relays or
   * audio routing have to change: no RF until the drain is over, then a full
   * release and a normal key-down (csdr_tx_seq_poll). */
  if (g_sdr.tx_mode && s_tx_latched && (released || !s_tx_applied)
      && csdr_tx_setup_changed()) {
    if (!s_rx_drain_pending) {
      s_rx_drain_pending = true;
      s_rx_drain_tick    = HAL_GetTick();
    }
    s_rf_gate_pending     = false;
    s_tx_applied          = false;
    g_dsp.rx_volume_scale = 0.0f;
    g_dsp.tx.keyq.hold    = true;
    g_dsp.tx.audio_gain   = 0.0f;
    g_dsp.tx.drive_gain   = 0.0f;
    DSP_TxResetForKeyDown(&g_dsp);   /* drive ramp to zero at once, not in 2 ms */
    return;
  }

  /* INA226 chết I2C → ALERT open-drain thả nổi → pullup giữ Q1 ON → lớp cắt
   * cứng OC biến mất KHÔNG dấu hiệu.  Policy: chặn TX MỚI khi PA có gắn; mất
   * giữa lúc phát thì pa_protect cắt drive về 0 (PA_FAULT_INA226).  Một chốt
   * duy nhất ở đây phủ mọi nguồn keying: PTT, CAT, VOX, keyer, TUNE, FT8 app,
   * bias cal. */
  if (g_sdr.tx_mode && !s_tx_applied && pa_fitted && !g_pa_oc.ina_ok) {
    g_sdr.tx_mode = false;
    csdr_clear_tune_flags();   /* refused TUNE must not linger (F-12b) */
    if (s_tx_freq_override == 0U) SDR_UI_ShowMessage("TX BLOCKED: INA226 FAULT");
    g_sdr.display_dirty |= DIRTY_ALL;
  }
  /* NTC hở/chập → bảo vệ nhiệt mù (hở đọc ~−40 °C, chập → fallback 25 °C).
   * Cùng chính sách chặn TX MỚI như INA226; TX đang chạy do pa_protect trip. */
  if (g_sdr.tx_mode && !s_tx_applied && pa_fitted && g_analog.ntc_fault) {
    g_sdr.tx_mode = false;
    csdr_clear_tune_flags();
    if (s_tx_freq_override == 0U) SDR_UI_ShowMessage("TX BLOCKED: NTC FAULT");
    g_sdr.display_dirty |= DIRTY_ALL;
  }

  /* Out-of-band TX limit (MARS/CAP-style).  TX carrier = split→VFO-B else the
   * operating frequency (marker-track/AM both hop the LO to freq_hz on TX).
   * A NEW keying outside every ham-band edge is refused unless the operator
   * has entered the unlock code (System → TX Band Unlock).  Same new-TX-only
   * gate as the INA226 block; an in-progress TX is never cut mid-over. */
  uint32_t tx_carrier_hz = csdr_tx_carrier_wanted();
  if (g_sdr.tx_mode && !s_tx_applied && !TxUnlock_FreqAllowed(tx_carrier_hz)) {
    g_sdr.tx_mode = false;
    csdr_clear_tune_flags();   /* refused TUNE must not linger (F-12b) */
    if (s_tx_freq_override == 0U) SDR_UI_ShowMessage("TX BLOCKED: OUT OF HAM BAND");
    g_sdr.display_dirty |= DIRTY_ALL;
  }

  /* ATU Auto Tune on key-down (method 1): the TX bucket has no stored match
   * (or the high-SWR watch flagged it) → this key-down becomes a low-power
   * tune cycle first; CSDR_AtuPttTuneDone hands the over back afterwards.
   * Only a PTT key press (s_tx_from_ptt_key): not VOX (would eat the first
   * words), not CAT (WSJT-X/flrig keying — a TUNE carrier would fill the
   * FT8 slot), not BK-IN/CW (the keyer owns cw_key_out), not full-screen
   * apps (CSDR_RequestTX: FT8 slot timing, no ATU_Poll there), not a re-key
   * inside the release drain (relays still hot). */
  bool atu_pre_moved = false;
  if (g_sdr.tx_mode && !s_tx_applied && pa_fitted && !g_sdr.tune_mode
      && !s_rx_drain_pending && s_tx_from_ptt_key && g_sdr.mode != MODE_CW
      && ATU_AutoTuneWanted(tx_carrier_hz)
      && ATU_BeginPttTune(&atu_pre_moved)) {
    g_sdr.tune_mode      = true;
    g_dsp.tx.tune_active = true;
    g_dsp.cw_key_out     = true;
    s_tune_start_ms      = HAL_GetTick();
  }

  bool tx_transition = (g_sdr.tx_mode != s_tx_applied);
  s_tx_applied = g_sdr.tx_mode;

  /* Trace: an out-of-band transmission actually started (only reachable while
   * unlocked — otherwise the gate above cleared tx_mode).  RAM counter only;
   * persisted to the flash audit log on the next unlock/relock and at shutdown
   * so nothing blocks the hot TX path here. */
  if (tx_transition && g_sdr.tx_mode && BPF_FreqToBand(tx_carrier_hz) == 0xFFU)
    TxUnlock_NoteOobTx();

  if (tx_transition && g_sdr.tx_mode && s_rx_drain_pending) {
    /* Re-key while the TX→RX release drain still holds the relays in TX:
     * hardware never left TX — just cancel the pending release.  Skip
     * OnTxStart (one continuous transmission as far as protection goes)
     * and skip the ext-PA keying gate (the amp relay never dropped).
     * rx_volume_scale stays muted; csdr_finish_rx_hw restores it on the
     * eventual real release. */
    s_rx_drain_pending = false;
  } else if (tx_transition && g_sdr.tx_mode) {
    uint32_t relay_settle_ms = 0U;      /* ATU/LPF relay moved on this key-down */
    s_tx_carrier_hz = tx_carrier_hz;    /* filters chosen for this carrier (F-02) */
    s_tx_split      = g_cat.split_on;
    s_tx_mode_latched = g_sdr.mode;
    s_tx_latched    = true;
    PA_Protect_OnTxStart();
    /* Drive ramps up from 0 (2 ms soft start), TX ALC / meter state fresh. */
    DSP_TxResetForKeyDown(&g_dsp);
    g_dsp.tx.ext_alc_gain = 1.0f;
    s_alc_meter_pct = 0U;
    /* QSE IQ pre-correction for the band actually carrying RF (split may TX
     * on another band than the RX one); out-of-band → current band's cal. */
    { uint8_t tb = BPF_FreqToBand(tx_carrier_hz);
      if (tb >= BAND_COUNT) tb = g_sdr.band_idx;
      DSP_SetTxIQCorr(&g_dsp, g_tx_iq_cal[tb].gain_millis,
                      g_tx_iq_cal[tb].phase_mrad);
      /* No-op trừ split khác band: khi đó trim đổi lúc key, lọc RC ~18 ms
       * → carrier leak chưa tối ưu vài chục ms đầu — chấp nhận. */
      TxDcTrim_FollowBand(tb); }
    /* Nạp ngưỡng INA226: base từ cài đặt, CW/DIGI thấp hơn 0.5/0.3A */
    { float base = (float)g_sdr.pa_oc_limit_idx * 0.1f;
      float lim  = (g_sdr.mode == MODE_CW)                                ? base - 0.5f :
                   (g_sdr.mode == MODE_DIGU || g_sdr.mode == MODE_DIGL)   ? base - 0.3f : base;
      if (lim < 1.0f) lim = 1.0f;
      PA_OC_SetCurrentLimit(lim); }
    /* DAC bias ramp 0→target (~32 ms) — sau khi ngưỡng INA226 đã nạp, nằm
     * trong blanking 100 ms của pa_protect.  No-op khi pa_bias_src=FIXED.
     * Đang chờ nguội sau một lần ngắt: bias giữ tắt (csdr_bias_follow_trip). */
    s_bias_cut = (PA_Protect_GetDriveLimit() == 0U);
    if (!s_bias_cut) PA_Bias_OnTxStart();
    /* RX → TX: switch WM8731 input nếu tx_src==MIC, shutdown headphone amp (non-CW).
     * DACMU is NOT used here: the same WM8731 DAC output (SAI1 Block A1 / s_tx_buf)
     * that feeds the headphone jack also feeds the QSE mixer during TX (see
     * FIRMWARE_NOTES.md) — muting the DAC would silence the RF path along with the
     * headphone.  AUDIO_SD alone gates the headphone power amp without touching
     * the DAC feed, so the QSE keeps receiving IQ. CW skips this shutdown by
     * design — the keyed carrier doubles as the operator's sidetone monitor. */
    bool use_mic_tx = (g_sdr.tx_src == 1U) && (g_sdr.mode != MODE_CW);
    csdr_codec_input(use_mic_tx);
    g_dsp.mic_buf = use_mic_tx ? s_rx_buf : NULL;
    if (g_sdr.mode != MODE_CW) {
      csdr_spk_set_tx_mute(true); /* amp shutdown */
    }
    if (pa_fitted) {
      /* TX BPF side + LPF for the TX carrier (split may TX on another band
       * than the RX one).  Done BEFORE T/R closes: K300 COM feeds the LPF,
       * so PA power can only reach the LPF relays once T/R has operated —
       * a changed LPF relay gets LPF_SWITCH_SETTLE_MS head start to make
       * sure it has closed first (never hot-switched). */
      bool lpf_moved = BPF_LPF_Select(RF_MODE_TX, tx_carrier_hz);
      /* ATU follows the TX carrier too (split): same rule — relays move
       * before T/R closes, so they never switch under RF. */
      bool atu_moved = ATU_PrepareTx(tx_carrier_hz, g_sdr.freq_hz);
      /* Relay settle WITHOUT blocking (a HAL_Delay here starves the SAI
       * ping-pong): T/R closes now, but the keying gate below holds drive at
       * zero until the moved relay has closed, so no RF reaches it in flight. */
      if (atu_moved || atu_pre_moved) relay_settle_ms = ATU_SETTLE_MS;
      else if (lpf_moved)             relay_settle_ms = LPF_SWITCH_SETTLE_MS;
      /* T/R itself closes on every key-down from RX (a re-key inside the
       * release drain takes the branch above and never gets here). */
      if (relay_settle_ms < TR_RELAY_SETTLE_MS) relay_settle_ms = TR_RELAY_SETTLE_MS;
      /* Retune LO to the TX frequency before gating RF:
       * split → TX VFO (inactive slot); marker-track → freq_hz (RX had the
       * LO parked at freq_hz − marker_offset; marker/view stay untouched);
       * AM, FM → TX_CARRIER_IF_HZ below the carrier (csdr_lo_offset_now). */
      uint32_t tx_lo = tx_carrier_hz + csdr_lo_offset_now();
      if (g_sdr.si5351_ok && tx_lo != g_si5351.freq_hz)
        SI5351_SetQSDFrequency(&g_si5351, tx_lo);
      HAL_GPIO_WritePin(T_R_SW_GPIO_Port, T_R_SW_Pin, GPIO_PIN_SET);
    }
    /* Keying gate: relay contacts (internal + ext amp via optocoupler, or
     * an ATU/LPF relay moved above) are still flying — hold RF at zero until
     * CSDR_Loop re-opens it after the longer of the two settle times. */
    uint32_t gate_ms = g_sdr.ext_pa_on ? (uint32_t)g_sdr.ext_pa_delay_ms : 0U;
    if (relay_settle_ms > gate_ms) gate_ms = relay_settle_ms;
    if (gate_ms > 0U) {
      s_rf_gate_ms      = gate_ms;
      s_rf_gate_pending = true;
      s_rf_gate_tick    = HAL_GetTick();
    }
  } else if (tx_transition) {  /* TX → RX: begin release drain, defer hardware */
    /* Queued SAI halves may still carry TX audio (≈11 ms worst case) and the
     * codec line-out keeps feeding the QSE while the relay sits in TX — mute
     * the RX audio now being written into s_tx_buf and let CSDR_Loop run
     * csdr_finish_rx_hw() after TX_RF_DRAIN_MS, so no relay opens under RF. */
    s_rf_gate_pending     = false;   /* abort an unexpired keying gate */
    g_dsp.rx_volume_scale = 0.0f;
    s_rx_drain_pending    = true;
    s_rx_drain_tick       = HAL_GetTick();
  }
  if (g_sdr.tx_mode && pa_fitted) csdr_bias_follow_trip();
  /* Select gain source: digi_gain for digital modes, mic_gain for voice.
   * CW/TUNE use a fixed 100% base instead — carrier amplitude is governed by
   * drive alone (constant CW_TX_AMP), not mic_gain, so mic_gain must not
   * couple into CW/TUNE drive.
   * Scale by tx_power (0-100%; TUNE_DRIVE_PCT() start level while tuning), PA
   * protection stepped foldback (100/75/50/25/0 %), external ALC continuous
   * multiplier (30-100% when ext_alc_on), and the Power ALC closed-loop
   * corrector (50-150%, tandem-match forward power vs pa_watts × tx_power%
   * target — see pa_protect.h).
   * Clamped to [0.01, 1.0]. Zero when no PA fitted (pa_watts=0). */
  {
    bool digi    = (g_sdr.mode == MODE_DIGU || g_sdr.mode == MODE_DIGL);
    bool cw_like = (g_sdr.mode == MODE_CW) || g_sdr.tune_mode;
    uint8_t gain_src_pct = cw_like ? 100U : (digi ? g_sdr.digi_gain : g_sdr.mic_gain);
    /* TUNE: fixed reduced drive (TUNE_DRIVE_PCT), independent of the normal
     * tx_power setting — minimizes PA stress while the antenna is mismatched. */
    uint8_t pwr_pct = g_sdr.tune_mode
                       ? (uint8_t)TUNE_DRIVE_PCT((g_sdr.tx_power < TUNE_POWER_PCT)
                                                 ? g_sdr.tx_power : TUNE_POWER_PCT)
                       : g_sdr.tx_power;
    /* Ext-PA drive cap: hard ceiling protecting the amp input stage —
     * applies over tx_power and TUNE alike. */
    if (g_sdr.ext_pa_on && pwr_pct > g_sdr.ext_pa_max_drive)
      pwr_pct = g_sdr.ext_pa_max_drive;
    if (tx_transition && g_sdr.tx_mode && g_sdr.mode == MODE_CW)
      csdr_apply_sidetone(pwr_pct);   /* drive is still 0 here: no RF to disturb */
    /* Trim of the band carrying RF: split may TX on another band than RX. */
    int16_t tx_trim = g_band_cal[CSDR_SwrBandIdx()].tx_drive_trim;
    /* drive = everything except the mic/digi gain source — constant-envelope
     * modes (FM) use it directly as carrier amplitude so PA foldback and
     * tx_power act on real RF power while mic gain only sets deviation. */
    float drive = pa_fitted
              ? (((float)pwr_pct                        * (1.0f / 100.0f))
                 /* External ALC NOT here: the 1 ms fast tick writes it
                  * straight to g_dsp.tx.ext_alc_gain (csdr_fast_alc_tick). */
                 * ((float)PA_Protect_GetPowerALCDrive() * (1.0f / 100.0f))
                 * ((float)(100 + tx_trim)               * (1.0f / 100.0f)))
              : 0.0f;
    if (drive < 0.0f) drive = 0.0f;
    if (drive > 1.0f) drive = 1.0f;
    /* A negative TX Drive Trim is a hard ceiling for the band: Power ALC may
     * correct below it but must not raise drive back over it.  The 20 W PA is
     * compressed at +17 dBm, so extra drive adds almost no power, only drain
     * voltage (46-50 V peak on 10 m at +23..+26 dBm, tools/pa_sim s2h). */
    if (tx_trim < 0) {
      float drive_cap = (float)(100 + tx_trim) * (1.0f / 100.0f);
      if (drive > drive_cap) drive = drive_cap;
    }
    /* Protection foldback last, after the clamps: 75 % must mean 75 % of the
     * drive really used, also when Power ALC asked for more than full scale. */
    drive *= (float)PA_Protect_GetDriveLimit() * (1.0f / 100.0f);
    /* audio_gain = source gain only (pre-compressor); drive is applied by the
     * DSP after the modulator with a ~2 ms ramp (see DSP_ProcessTX step 5b). */
    float g = (float)gain_src_pct * (1.0f / 100.0f);
    if (g > 1.0f) g = 1.0f;
    /* Ext-PA keying gate active: relays still settling — hold RF at zero.
     * CSDR_Loop re-enters this block via cat_tx_dirty when the gate expires.
     * Same while the LO is not on the TX frequency (csdr_lo_poll).
     * Idq auto-cal: TX keyed nhưng RF phải bằng 0 tuyệt đối suốt phiên cal. */
    s_lo_held_tx = pa_fitted && g_sdr.tx_mode && csdr_lo_bad();
    bool gate = s_rf_gate_pending || s_lo_held_tx;
    if ((gate || PA_BiasCal_Active() || PA_IdqView_HoldsTx())
        && g_sdr.tx_mode)
      { g = 0.0f; drive = 0.0f; }
    g_dsp.tx.keyq.hold  = gate && g_sdr.tx_mode;  /* keying waits for RF */
    g_dsp.tx.audio_gain = g;
    g_dsp.tx.drive_gain = drive;
  }
  /* All T/R state is set: give the audio its turn between the I2C work above
   * and the drawing below (together they started a block 5.9 ms late). */
  if (tx_transition) csdr_process_audio_pending();
  /* SWR scan owns the full screen: no spectrum blank / TX meters (F-10). */
  if (s_tx_freq_override != 0U) return;
  SDR_UI_UpdateSMeter_SetTX(g_sdr.tx_mode);
  SDR_UI_SetTXMode(g_sdr.tx_mode);
  if (tx_transition) csdr_process_audio_pending();
  /* Replace the S-meter immediately on TX start — don't wait for the 1 Hz
   * refresh tick.  UpdateTXMeters is idempotent and uses LCD_PushWindow
   * (synchronous), safe to call here in main-loop context.  Transition-gated:
   * mid-TX gain reapplies must not zero the ALC bar under the 5 Hz updater. */
  if (tx_transition && g_sdr.tx_mode) {
    SDR_UI_UpdateTXMeters(0, (int32_t)(g_analog.swr_x100 / 10));
  }
}

/* TUNE: dedicated low-power continuous-carrier mode for external ATU tuning.
 * Forces a fixed reduced drive (TUNE_POWER_PCT, see csdr_apply_tx) and tells
 * PA_Protect to ignore SWR warn/trip (see pa_protect.c) — a bad match is the
 * expected condition while tuning. OC/thermal protection stays fully active.
 * Bound to the TUNE key (csdr_handle_tx_keys) and CAT AC; auto-stops after
 * TUNE_MAX_MS in case the button sticks. */
static void csdr_tune_start(void)
{
  if (g_sdr.tx_mode) return;   /* already transmitting (PTT/keyer) — ignore */
  csdr_tx_take_over();
  g_sdr.tune_mode      = true;
  g_dsp.tx.tune_active = true;
  g_dsp.cw_key_out     = true;
  g_sdr.tx_mode        = true;
  s_tune_start_ms      = HAL_GetTick();
  g_sdr.display_dirty |= (uint8_t)(DIRTY_HDR | DIRTY_VFO | DIRTY_SBR);
  csdr_apply_tx();
}

static void csdr_tune_stop(void)
{
  g_sdr.tune_mode      = false;
  g_dsp.tx.tune_active = false;
  g_dsp.cw_key_out     = false;
  g_sdr.tx_mode        = false;
  g_sdr.display_dirty |= DIRTY_ALL;
  csdr_apply_tx();
}

/* Public handle on the same low-power tune carrier the TUNE button raises.
 * atu.c needs it to key TX for a tune cycle but cannot set tune_active /
 * cw_key_out itself — g_dsp is file-static here.  Routing the ATU through
 * this wrapper also guarantees it gets the identical drive cap and
 * PA_Protect SWR-suppression behaviour as a manual tune, rather than a
 * second, drifting copy of the same flag sequence. */
uint32_t CSDR_TxCarrierHz(void)
{
  if (s_tx_freq_override != 0U) return s_tx_freq_override;
  /* Keyed in split the LO stays where the key-down put it: FB; moves VFO B only. */
  if (s_tx_latched && s_tx_split) return s_tx_carrier_hz;
  return csdr_tx_split() ? g_sdr.vfo_b.freq_hz : g_sdr.freq_hz;
}

void CSDR_SetTxFreqOverride(uint32_t hz)
{
  if (CSDR_TxHwActive()) return;   /* never move the carrier under RF */
  s_tx_freq_override = hz;
}

bool CSDR_RfGatePending(void)
{
  return s_rf_gate_pending || s_lo_held_tx;
}

uint8_t CSDR_SwrBandIdx(void)
{
  if (CSDR_TxHwActive()) {
    uint8_t b = BPF_FreqToBand(CSDR_TxCarrierHz());
    if (b < BAND_COUNT) return b;
  }
  return (g_sdr.band_idx < BAND_COUNT) ? g_sdr.band_idx : 0U;
}

bool CSDR_TxHwActive(void)
{
  return g_sdr.tx_mode || s_rx_drain_pending;
}

void CSDR_AtuPttTuneDone(void)
{
  /* Clear tune state whatever happened — VOX release only drops tx_mode,
   * a lingering tune_mode would key a carrier on the next over. */
  g_sdr.tune_mode      = false;
  g_dsp.tx.tune_active = false;
  g_dsp.cw_key_out     = false;
  if (g_sdr.tx_mode) {
    /* Key still held: same over at normal drive.  The relays have only just
     * moved to the result: keying gate first.  The SWR protection is armed again
     * (tune_mode off) and starts from the SWR measured with that result. */
    if (g_atu.status != (uint8_t)ATU_STATUS_FAILED)
      PA_Protect_OnTuneDone(g_atu.swr_x100);
    s_rf_gate_ms      = ATU_SETTLE_MS;
    s_rf_gate_tick    = HAL_GetTick();
    s_rf_gate_pending = true;
    g_sdr.display_dirty |= (uint8_t)(DIRTY_HDR | DIRTY_VFO | DIRTY_SBR);
    csdr_apply_tx();
  }
}

void CSDR_RequestTuneCarrier(bool on)
{
  if (on) csdr_tune_start();   /* no-op if already transmitting */
  else    csdr_tune_stop();
}

/* CAT callback — AC command (antenna tuner start/stop).  Same TUNE state as
 * csdr_tune_start/stop but deferred like cat_set_tx: csdr_apply_tx (I2C/GPIO)
 * runs in CSDR_Loop via cat_tx_dirty, never in the CAT handler.
 * The TUNE_MAX_MS safety auto-stop in csdr_handle_keys covers CAT-started
 * tuning too — s_tune_start_ms is armed here as well. */
static void cat_set_tune(bool on)
{
  if (on == g_sdr.tune_mode) return;
  if (on) {
    if (g_sdr.tx_mode) return;   /* already transmitting (PTT/keyer) — ignore */
    csdr_tx_take_over();
    g_sdr.tune_mode      = true;
    g_dsp.tx.tune_active = true;
    g_dsp.cw_key_out     = true;
    g_sdr.tx_mode        = true;
    s_tune_start_ms      = HAL_GetTick();
    g_sdr.display_dirty |= (uint8_t)(DIRTY_HDR | DIRTY_VFO | DIRTY_SBR);
  } else {
    g_sdr.tune_mode      = false;
    g_dsp.tx.tune_active = false;
    g_dsp.cw_key_out     = false;
    g_sdr.tx_mode        = false;
    s_tx_released        = true;
    g_sdr.display_dirty |= DIRTY_ALL;
  }
  if (g_sdr.cat_tx_dirty) dbg_cat_blocked_updates++;
  g_sdr.cat_tx_dirty = true;
}

static bool cat_get_tune(void) { return g_sdr.tune_mode; }

/* CAT callback — deferred: sets dirty flag, WM8731 applied by CSDR_Loop. */
static void cat_set_volume(uint8_t vol)
{
  if (vol > 100U) vol = 100U;
  g_sdr.volume = vol;
  g_sdr.cat_vol_dirty = true;
  g_sdr.display_dirty |= DIRTY_SBL;
}
static void     cat_set_nr(uint8_t mode)
{
  if (mode > 2U) mode = 2U;
  g_sdr.nr_mode = mode;
  DSP_NR_Set(&g_dsp, mode, g_sdr.nr_level);
  g_sdr.display_dirty |= DIRTY_SBL;
}
static void     cat_set_nr_level(uint8_t level)
{
  if (level > 100U) level = 100U;
  g_sdr.nr_level = level;
  DSP_NR_Set(&g_dsp, g_sdr.nr_mode, level);
}
static void     cat_set_bc(uint8_t mode)
{
  if (mode > 2U) mode = 2U;
  g_sdr.bc_mode = mode;
  DSP_BC_Set(&g_dsp, mode);
}
static void     cat_set_nb(bool on)       { g_sdr.nb_on = on; DSP_NB_Set(&g_dsp, on, g_sdr.nb_level); g_sdr.display_dirty |= DIRTY_SBL; }
/* BW command diagnostics — watch in Live Expressions.
 *  dbg_last_bw_value:      raw Hz value received from CAT before mode-dependent clamping
 *  dbg_last_bw_mode:       g_sdr.mode (SDR enum) when the BW SET arrived
 *  dbg_last_bw_applied_hz: Hz actually written to DSP after clamping
 *  dbg_bw_invalid_count:   reserved (was FM-rejection counter; FM now accepts BW changes)
 *  dbg_bw_clamped_count:   SETs adjusted to mode bounds (FM 5000–15000, AM 1500–9000, SSB 100–24000) */
volatile uint32_t dbg_last_bw_value      = 0U;
volatile uint32_t dbg_last_bw_mode       = 0U;
volatile uint32_t dbg_last_bw_applied_hz = 0U;
volatile uint32_t dbg_bw_invalid_count   = 0U;
volatile uint32_t dbg_bw_clamped_count   = 0U;

static void cat_set_bw(uint32_t hz)
{
    dbg_last_bw_value = hz;
    dbg_last_bw_mode  = (uint32_t)g_sdr.mode;

    switch (g_sdr.mode) {
        case MODE_FM:
            /* FM accepts BW changes — map to practical [5000, 15000] Hz range.
             * FW GET returns min(bw_hz, 9999) for the 4-digit field; round-trip is
             * stable for any stored value ≤ 9999, and 15000 (default) reports as FW9999. */
            if (hz < 5000U)       { hz = 5000U;  dbg_bw_clamped_count++; }
            else if (hz > 15000U) { hz = 15000U; dbg_bw_clamped_count++; }
            break;
        case MODE_AM:
            /* AM bandwidth via FW only (SH is not applicable to AM in TS-2000).
             * Accepts [1500, 9000] Hz: covers narrow presets some clients send (~2400 Hz)
             * as well as Hamlib normal (9000 Hz) and narrow (6000 Hz) AM filters. */
            if (hz < 1500U)       { hz = 1500U;  dbg_bw_clamped_count++; }
            else if (hz > 9000U)  { hz = 9000U;  dbg_bw_clamped_count++; }
            break;
        case MODE_CW:
            /* CW: FW is the full passband width centred on the pitch
             * (DSP_SetBW halves it into the one-sided IF LPF cutoff).
             * Mirror into cw_filter_hz so menu display and CW mode
             * re-entry keep using the CAT-set width. */
            if (hz < 50U)         { hz = 50U;    dbg_bw_clamped_count++; }
            else if (hz > 500U)   { hz = 500U;   dbg_bw_clamped_count++; }
            g_sdr.cw_filter_hz = (uint16_t)hz;
            break;
        default:
            if (hz < 100U)        { hz = 100U;   dbg_bw_clamped_count++; }
            else if (hz > 24000U) { hz = 24000U; dbg_bw_clamped_count++; }
            break;
    }

    dbg_last_bw_applied_hz = hz;
    g_sdr.bw_hz = hz;
    DSP_SetBW(&g_dsp, (float)hz);
    g_sdr.display_dirty |= (DIRTY_VFO | DIRTY_SBL | DIRTY_SBR);
}
static void     cat_set_agc_fast(bool f)  { g_sdr.agc_speed = f ? 1U : 0U; AGC_SetMode(&g_dsp.agc, g_sdr.mode, g_sdr.agc_speed, CSDR_AUDIO_SAMPLE_RATE); g_sdr.display_dirty |= DIRTY_SBL | DIRTY_HDR; }
static void     cat_set_squelch(uint8_t s){ g_sdr.squelch = s; DSP_SetSquelch(&g_dsp, s); g_sdr.display_dirty |= DIRTY_SBL; }

static uint32_t cat_get_freq(void)        { return g_sdr.freq_hz; }
static uint8_t  cat_get_mode(void)        { return (uint8_t)g_sdr.mode; }
static bool     cat_get_tx(void)          { return g_sdr.tx_mode; }
/* Antenna-referenced: add back front-end attenuation so SM does not drop
 * when the RF AGC / manual ATT engages.  Must NOT be fed to RFAGC_Update —
 * the RF AGC loop protects the ADC and needs the post-attenuator level. */
static float    cat_get_signal(void)      { return g_dsp.signal_power_db + (float)g_att.current_atten_x2 * 0.5f; }
static uint8_t  cat_get_att(void)         { return g_sdr.att_db; }
static uint8_t  cat_get_volume(void)      { return g_sdr.volume; }
static uint8_t  cat_get_nr(void)          { return g_sdr.nr_mode; }
static uint8_t  cat_get_nr_level(void)    { return g_sdr.nr_level; }
static uint8_t  cat_get_bc(void)          { return g_sdr.bc_mode; }
static bool     cat_get_nb(void)          { return g_sdr.nb_on; }
static uint32_t cat_get_bw(void)          { return g_sdr.bw_hz; }
static bool     cat_get_agc_fast(void)    { return (g_sdr.agc_speed >= 1U); }  /* FAST or AUTO → true */
static uint8_t  cat_get_squelch(void)     { return g_sdr.squelch; }
static int32_t  cat_get_rit_hz(void)      { return (int32_t)g_sdr.rit_hz; }
static uint32_t cat_get_step(void)        { return (uint32_t)g_sdr.step; }
static void cat_set_rit_hz(int32_t hz)
{
  if (g_sdr.cat_rit_dirty) dbg_cat_blocked_updates++;
  if (hz > 9999)  hz = 9999;
  if (hz < -9999) hz = -9999;
  g_sdr.rit_hz = (int16_t)hz;
  g_sdr.cat_rit_dirty = true;  /* recompute nco_if = if_shift_hz + (rit_on ? rit_hz : 0) */
  g_sdr.display_dirty |= (DIRTY_VFO | DIRTY_SBR);
}
static void cat_set_step(uint32_t hz)
{
  /* Map to nearest valid FreqStep_t value */
  FreqStep_t st;
  if      (hz >= 100000U) st = STEP_100K;
  else if (hz >=  10000U) st = STEP_10K;
  else if (hz >=   1000U) st = STEP_1K;
  else if (hz >=    100U) st = STEP_100;
  else if (hz >=     10U) st = STEP_10;
  else                    st = STEP_1;
  g_sdr.step = st;
  g_sdr.display_dirty |= DIRTY_VFO;
  s_freq_save_tick = HAL_GetTick();  /* arm debounced save */
}

static void cat_set_if_shift(int32_t hz)
{
  if (hz >  9999) hz =  9999;
  if (hz < -9999) hz = -9999;
  g_sdr.if_shift_hz = (int16_t)hz;
  g_sdr.cat_rit_dirty = true;  /* nco_if = if_shift_hz + (rit_on ? rit_hz : 0) */
  g_sdr.display_dirty |= DIRTY_VFO;
}

static int32_t cat_get_if_shift(void) { return (int32_t)g_sdr.if_shift_hz; }

static void cat_set_lo_cut(uint32_t hz)
{
  if (hz > 9999U) hz = 9999U;
  g_sdr.sl_hz = hz;
  g_sdr.cat_rit_dirty = true;  /* nco_if recomputed with updated sl_sign * sl_hz */
  g_sdr.display_dirty |= DIRTY_VFO;
}
static uint32_t cat_get_lo_cut(void) { return g_sdr.sl_hz; }

static void cat_set_rf_agc(bool on)
{
  if (on != g_sdr.rf_agc_on) s_freq_save_tick = HAL_GetTick();  /* arm debounced save */
  RFAGC_SetEnabled(&g_rfagc, on, g_att.current_atten_x2);
  g_sdr.rf_agc_on = on;
  g_sdr.display_dirty |= DIRTY_SBR | DIRTY_HDR;
}
static bool cat_get_rf_agc(void) { return g_sdr.rf_agc_on; }

static void cat_set_tx_power(uint8_t pct)
{
  if (pct > 100U) pct = 100U;
  if (pct != g_sdr.tx_power) s_freq_save_tick = HAL_GetTick();  /* arm debounced save */
  g_sdr.tx_power = pct;
  g_sdr.display_dirty |= DIRTY_SBR;
  if (g_sdr.tx_mode) g_sdr.cat_tx_dirty = true; /* re-apply gain mid-TX */
}
static uint8_t cat_get_tx_power(void) { return g_sdr.tx_power; }

/* RM1 SWR meter — pa_protect's filtered SWR, the same figure the protection
 * state machine acts on (returns 100 = 1.00 flat when not transmitting). */
static uint16_t cat_get_swr_x100(void) { return PA_Protect_GetSwrX100(); }

/* Unified ALC meter (0-100 %) — single source for the TX meter bar and CAT
 * RM3, so the display and flrig/Hamlib always agree.
 *   internal: peak compressor×limiter gain reduction over the last meter
 *             period, 0..10 dB → 0..100 % (DSP_TxTakeGainReduction_dB10);
 *   external: ext-amp ALC drive cut, 0..70 %-pts → 0..100 %
 *             (0 unless ext_alc_on AND ext_pa_on).
 * Meter = max of the two, with a 20 %/update fall so the needle is readable.
 * Any DAC clamp hit in the last period (should be impossible with the DSP
 * TX ALC at step 5c) pins the meter at 100 % as an overdrive alarm. */

static uint8_t csdr_alc_meter_update(void)
{
  uint32_t int_pct = DSP_TxTakeGainReduction_dB10(&g_dsp);   /* dB×10 → % of 10 dB */
  if (int_pct > 100U) int_pct = 100U;
  uint32_t ext_pct = (uint32_t)PA_Protect_GetAlcReductionPct() * 100U / 70U;
  if (ext_pct > 100U) ext_pct = 100U;
  uint32_t v = (int_pct > ext_pct) ? int_pct : ext_pct;
  if (DSP_TxTakeClips(&g_dsp) != 0U) v = 100U;
  uint32_t fall = (s_alc_meter_pct > 20U) ? (uint32_t)s_alc_meter_pct - 20U : 0U;
  if (v < fall) v = fall;
  s_alc_meter_pct = (uint8_t)v;
  return s_alc_meter_pct;
}

static void csdr_alc_meter_reset(void)
{
  if (s_alc_meter_pct != 0U || g_dsp.tx.alc_gr_min < 1.0f || g_dsp.tx.clip_count != 0U) {
    (void)DSP_TxTakeGainReduction_dB10(&g_dsp);
    (void)DSP_TxTakeClips(&g_dsp);
    s_alc_meter_pct = 0U;
  }
}

static uint8_t cat_get_alc_meter_pct(void) { return g_sdr.tx_mode ? s_alc_meter_pct : 0U; }

static void cat_set_cw_wpm(uint8_t wpm)
{
  if (wpm < 5U)  wpm = 5U;
  if (wpm > 40U) wpm = 40U;
  if (wpm != g_sdr.cw_wpm) s_freq_save_tick = HAL_GetTick();  /* arm debounced save */
  g_sdr.cw_wpm = wpm;
  CWKeyer_SetWPM(&g_cw_keyer, wpm);
  g_cw_dec.dit_ms = 1200U / wpm;
}
static uint8_t cat_get_cw_wpm(void) { return g_sdr.cw_wpm; }

static void    cat_set_usb_stream(uint8_t m) { g_sdr.usb_iq_stream = (m == 0U); g_sdr.display_dirty |= DIRTY_SBR; }
static uint8_t cat_get_usb_stream(void)      { return g_sdr.usb_iq_stream ? 0U : 1U; }

/* Called from main() AFTER MX_USB_DEVICE_Init() so OTG_FS priority is live.
 * Priority encoding (STM32H7, NVIC_PRIORITYGROUP_4):
 *   HAL_NVIC_SetPriority(x, N, 0) → N in IPR; lower N = higher urgency.
 *   Required: SAI1/DMA1_Str0-1 < OTG_FS (0 < 2). */
void CSDR_VerifyIRQConfig(void)
{
  uint32_t sai_prio  = NVIC_GetPriority(SAI1_IRQn);
  uint32_t dma0_prio = NVIC_GetPriority(DMA1_Stream0_IRQn);
  uint32_t dma1_prio = NVIC_GetPriority(DMA1_Stream1_IRQn);
  uint32_t otg_prio  = NVIC_GetPriority(OTG_FS_IRQn);
  if (sai_prio >= otg_prio || dma0_prio >= otg_prio || dma1_prio >= otg_prio) {
    RuntimeDiag_SetFault(FAULT_IRQ_CFG);
#if !defined(NDEBUG)
    /* Check usbd_conf.c USER CODE USB_OTG_FS_MspInit 1 for the
     * HAL_NVIC_SetPriority(OTG_FS_IRQn, 2, 0) override — first thing
     * CubeMX regen silently removes. */
    while ((CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk) != 0U) { __BKPT(0); }
#endif
  }
}
