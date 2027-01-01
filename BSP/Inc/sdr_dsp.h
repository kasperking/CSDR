/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    sdr_dsp.h
  * @brief   SDR DSP Engine – NCO · FIR · AGC · FFT · Demodulators
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __SDR_DSP_H
#define __SDR_DSP_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "csdr_app.h"
#include "cw_decode.h"
#include <stdint.h>
#include <stdbool.h>

/* Exported defines ----------------------------------------------------------*/
#define DSP_FFT_SIZE    512U
#define DSP_FFT_HALF    (DSP_FFT_SIZE / 2U)
#define FIR_MAX_TAPS    64U

/* Exported types ------------------------------------------------------------*/

/** Số phức floating-point */
typedef struct { float re; float im; } Complex_f;

/** NCO – Numerically Controlled Oscillator */
typedef struct {
  uint32_t phase_acc;   /*!< Bộ tích lũy pha 32-bit      */
  uint32_t phase_inc;   /*!< Bước pha = f·2³²/Fs         */
  float    cos_val;     /*!< cos(ωt) – kênh I             */
  float    sin_val;     /*!< -sin(ωt) – kênh Q (xuống tần)*/
} NCO_t;

/** FIR Filter (vòng tròn) */
typedef struct {
  float    coeff[FIR_MAX_TAPS];  /*!< Hệ số lọc     */
  float    buf[FIR_MAX_TAPS];    /*!< Circular buffer*/
  uint16_t taps;                 /*!< Số taps        */
  uint16_t idx;                  /*!< Con trỏ ghi    */
} FIR_Filter_t;

/** RX channel filter: linear-phase low-pass on the complex IQ pair.
 *  I and Q share one coefficient set and one index.  Every sample is stored
 *  twice, CHF_TAPS apart, so the newest CHF_TAPS samples are always one
 *  contiguous run and the symmetric halves can be folded: 255 taps cost 128
 *  multiplies per channel.  Group delay = 127 samples = 2.65 ms at 48 kHz. */
#define CHF_TAPS        255U               /* odd: Type I, exact linear phase */
#define CHF_HALF        (CHF_TAPS / 2U)
typedef struct {
  float    coeff[CHF_HALF + 1U];           /*!< [0] = edge ... [CHF_HALF] = centre */
  float    buf_i[2U * CHF_TAPS];
  float    buf_q[2U * CHF_TAPS];
  uint16_t idx;                            /*!< Next write slot, 0..CHF_TAPS-1 */
} ChanFilter_t;

/** IIR Biquad (DC block hoặc de-emphasis) */
typedef struct {
  float b0, b1, b2;
  float a1, a2;
  float x1, x2, y1, y2;
} IIR_Biquad_t;

/** AGC – Automatic Gain Control (peak-hold + hang) */
typedef struct {
  float    gain;        /*!< Current gain                       */
  float    attack;      /*!< Attack coeff  (~1 ms)              */
  float    decay;       /*!< Release coeff (mode-dependent)     */
  float    target;      /*!< Target output level (0–1)          */
  float    max_gain;
  float    min_gain;
  float    level;       /*!< Peak envelope estimate             */
  float    env_smooth;  /*!< Pre-smoothed envelope (α=0.9, ~0.2 ms) */
  uint32_t hang_timer;  /*!< Samples remaining in hang hold     */
  uint32_t hang_time;   /*!< Hang duration (samples)            */
  bool     bypass;      /*!< true = FM/DIGI: unity gain, no AGC */
  /* AUTO mode (speed=2): adapt decay/hang by signal rate-of-change */
  bool     auto_mode;   /*!< Adaptive timing active             */
  float    decay_fast;  /*!< Fast release coeff (blend ref)     */
  float    decay_slow;  /*!< Slow release coeff (blend ref)     */
  uint32_t hang_fast;   /*!< Fast hang samples  (blend ref)     */
  uint32_t hang_slow;   /*!< Slow hang samples  (blend ref)     */
  float    prev_level;  /*!< Level from previous sample         */
  float    drate;       /*!< IIR |d(level)|/level, τ≈70ms       */
} AGC_t;

/* Stored gain ceiling (1..200, 0 = not calibrated) -> agc.max_gain */
#define AGC_MAX_GAIN(v)  (((v) >= 1 && (v) <= 200) ? (float)(v) : 64.0f)

/* ── Calibration measurement accumulator ──────────────────────────────────── */
typedef enum {
  DSP_CAL_IDLE = 0,
  DSP_CAL_DC,   /*!< Accumulate raw ADC mean (static I/Q bias)        */
  DSP_CAL_IQ,   /*!< Accumulate I²/Q²/IQ cross for mismatch estimate  */
} DSP_CalMode_t;

typedef struct {
  DSP_CalMode_t     mode;
  uint32_t          n_target;
  volatile uint32_t n_count;
  float             acc_i,  acc_q;           /*!< DC: raw ADC count sums  */
  float             acc_ii, acc_qq, acc_iq;  /*!< IQ: power + cross-term  */
  float             result_dc_i;             /*!< ADC count units          */
  float             result_dc_q;
  float             result_iq_gain;          /*!< × 1000 (millis)          */
  float             result_iq_phase;         /*!< milliradians             */
  volatile bool     done;
} DSP_CalMeas_t;

/** Noise Blanker – time-domain impulse suppressor for HF (PSU spikes, ignition).
 *  Blanked samples are replaced with a linear ramp between the last good
 *  sample before the impulse and the first good sample after it (soft /
 *  interpolating blanker), instead of hard-zeroing.  This needs the "after"
 *  endpoint before the blanked window is read back out, so IQ runs through
 *  a small fixed delay line (NB_RING_LEN samples, ~167 us at 48 kHz) while
 *  NB is enabled; NB disabled adds zero latency. */
#define NB_RING_LEN 8U  /* power-of-2, > max blank_width (6) so the "after" anchor is always captured before its ring slot is read out */
typedef struct {
  bool     enabled;               /*!< Runtime on/off toggle (disabled by default) */
  uint8_t  level;                 /*!< Intensity 0-100; higher = lower threshold   */
  float    floor_sq;              /*!< IIR-tracked background power (I²+Q²), τ≈208ms */
  uint8_t  blank_ctr;            /*!< Samples remaining in current blank window   */
  uint8_t  blank_width;          /*!< Precomputed blanking window width (samples)  */
  float    threshold_ratio_sq;   /*!< Precomputed ratio²; trigger when mag²>floor²×this */
  /* Interpolating-blanker delay line */
  float    ring_i[NB_RING_LEN];  /*!< IQ delay-line ring buffer                    */
  float    ring_q[NB_RING_LEN];
  uint8_t  widx;                 /*!< Ring write index                             */
  uint8_t  blank_start_widx;     /*!< Ring index of the first blanked sample       */
  float    anchor_i, anchor_q;   /*!< Last good IQ sample before the impulse       */
  bool     awaiting_anchor;      /*!< True for one tick after blank_ctr hits 0, until the next live sample supplies the "after" anchor */
  uint8_t  prime_ctr;            /*!< Ring fill countdown after enable; bypass (no delay) while priming so stale ring data is never output */
  /* Debug counters – read in debugger, no UI needed */
  uint32_t trig_count;           /*!< Total blanking events since last init/enable */
  float    peak_mag_sq;          /*!< Largest I²+Q² seen (max impulse power)      */
  float    current_threshold_sq; /*!< floor_sq × threshold_ratio_sq, last sample  */
} NoiseBlanker_t;

/** Shared NLMS adaptive-filter engine (audio domain).
 *  Two uses, differing only in decorrelation delay Δ and output tap:
 *   NR1 line enhancer: Δ small (32) — output = dry/wet blend of prediction y
 *   BC auto-notch:     Δ large (96) — output = error e = in − y (tones removed)
 *  Δ must exceed the noise correlation time (≈ fs/BW samples) so broadband
 *  noise is unpredictable while voice pitch / steady carriers remain
 *  predictable.  Step size is NLMS-normalised by an IIR input-power estimate
 *  so convergence speed is independent of band noise level. */
#define LMS_TAPS      32U
#define LMS_LINE_LEN 128U  /* power of 2, ≥ LMS_TAPS + max Δ (32+96) */
typedef struct {
  float    w[LMS_TAPS];     /*!< Adaptive weight vector               */
  float    x[LMS_LINE_LEN]; /*!< Input delay-line ring                */
  float    pow_est;         /*!< IIR input-power estimate (τ ≈ 2 ms)  */
  float    mu;              /*!< Normalised step size                 */
  float    wet;             /*!< NR1 dry/wet mix 0..1 (unused by BC)  */
  uint16_t widx;            /*!< Ring write index                     */
  uint16_t delay;           /*!< Decorrelation delay Δ (samples)      */
  bool     enabled;
} LMS_t;

/** FM Demodulator (phân biệt pha tức thời) */
typedef struct {
  float        prev_re;
  float        prev_im;
  float        scale;    /*!< rad/sample → audio: polarity fix + makeup gain
                              (AGC bypassed in FM; ±FM_RX_DEV_FS_HZ dev → ±1.0) */
  IIR_Biquad_t de_emph;  /*!< De-emphasis 75µs */
} FM_Demod_t;

/* 90° FIR for the SSB modulator and demodulator: 255 taps, odd-symmetric, every
 * second tap zero → 64 folded multiplies.  Opposite sideband (calculated)
 * −29 dB at 200 Hz, −46 dB or better from 250 Hz; the 63 taps used until
 * 2027-01 gave −7 dB at 300 Hz and −19 dB at 700 Hz. */
#define HILBERT_TAPS    255U
#define HILBERT_DELAY   ((HILBERT_TAPS - 1U) / 2U)   /* group delay: 127 samples */
#define HILBERT_COEFFS  ((HILBERT_DELAY + 1U) / 2U)

typedef struct {
  float    coeff[HILBERT_COEFFS];       /*!< [m] = tap 2m+1 samples from the centre */
  float    buf  [2U * HILBERT_TAPS];    /*!< Every sample twice, as ChanFilter_t    */
  uint16_t idx;
} Hilbert_t;

/* CW keying: key events with their time (ms tick) wait here and are played on the
 * 48 kHz sample clock a fixed time later, so neither the main loop nor the audio
 * block length shows in the elements. */
#define CW_KEYQ_LEN     32U      /* power of two; 1 s of dits at 40 WPM */
#define CW_KEY_DELAY_MS 8U       /* one audio block + a main-loop pass   */
#define CW_KEY_IDLE_MS  300U     /* key up this long: start afresh       */
typedef struct {
  uint32_t t_ms[CW_KEYQ_LEN];
  bool     down[CW_KEYQ_LEN];
  uint8_t  wr, rd;
  bool     key;                  /*!< state now being sent                   */
  bool     hold;                 /*!< RF gate still shut: play nothing yet   */
  bool     anchored;             /*!< a_ms ↔ a_smp is valid                  */
  uint32_t smp;                  /*!< TX samples made, free-running          */
  uint32_t a_ms, a_smp;
  uint32_t last_smp;             /*!< last event played                      */
} CWKeyQ_t;

/* TX state */
typedef struct {
  CWKeyQ_t     keyq;
  /* The audio LPF and the Hilbert FIR (255 taps each) are in sdr_dsp.c. */
  uint32_t     if_phase_acc;               /*!< AM/FM: carrier shift of TX_CARRIER_IF_HZ */
  uint32_t     fm_phase_acc;               /*!< FM modulator NCO phase accumulator   */
  float        fm_dev_scale;               /*!< audio(±1.0) → NCO inc for ±FM_TX_DEV_HZ */
  float        fm_pre_k;                   /*!< TX pre-emphasis: 1-b0 (inverse of RX de-emph) */
  float        fm_pre_gain;                /*!< TX pre-emphasis: 1/b0                */
  float        fm_pre_x1;                  /*!< TX pre-emphasis x[n-1] state         */
  uint32_t     cw_phase_acc;               /*!< CW tone NCO phase accumulator       */
  uint32_t     cw_bfo_inc;                 /*!< CW sidetone NCO increment            */
  float        cw_env_pos;                 /*!< Keying edge position 0..1 (raised cosine)*/
  float        audio_gain;                 /*!< Mic/digi source gain ONLY (0..1), applied
                                                BEFORE the compressor so speech processing
                                                is independent of RF power.  1.0 for CW/TUNE. */
  float        drive_gain;                 /*!< Drive TARGET (0..1): tx_power × foldback ×
                                                ext ALC × power ALC × trim.  Applied AFTER
                                                the modulator via drive_smooth, all modes. */
  float        drive_smooth;               /*!< Per-sample ramped drive (τ≈2 ms) — removes
                                                zipper/clicks on ALC/foldback steps; snaps
                                                to 0 instantly when drive_gain = 0 (trip,
                                                keying gate). */
  float        alc_gr_min;                 /*!< Min (compressor×limiter × TX ALC) gain ratio
                                                (≤1.0) since last DSP_TxTakeGainReduction() —
                                                internal ALC meter source.  Main-loop only. */
  float        alc_gain;                   /*!< TX ALC gain (≤1.0), step 5c: instant attack
                                                to keep final IQ peak ≤ TX_ALC_REF, ~200 ms
                                                release. */
  float        ext_alc_gain;               /*!< External-amp ALC multiplier (0.3..1.0),
                                                written directly by the 1 ms fast ALC tick
                                                (csdr_app.c) — bypasses csdr_apply_tx so the
                                                amp's ALC acts within ~1 ms + 2 ms ramp. */
  uint32_t     clip_count;                 /*!< DAC clamp hits since DSP_TxTakeClips() —
                                                should stay 0 with TX ALC active. */
  bool         tune_active;                /*!< TUNE button held: forces a continuous
                                                  CW-style carrier regardless of mode,
                                                  scaled by drive_gain (see csdr_app.c) */
  float        tx_lp_hz;                  /*!< TX High-cut (LPF) Hz */
  float        tx_hp_hz;                  /*!< TX Low-cut (HPF) Hz  */
  IIR_Biquad_t dc_block;                  /*!< TX-private audio DC blocker (separate from RX) */
  IIR_Biquad_t hp_audio;                  /*!< TX Low-cut HPF (1st-order Butterworth) */
  /* Compressor/limiter – applied after FIR LPF, before modulator.
   * Bypassed automatically when dsp->mode is MODE_DIGU or MODE_DIGL. */
  float        comp_env;     /*!< Compressor peak envelope            */
  float        comp_attack;  /*!< Attack coeff  (~1 ms)               */
  float        comp_decay;   /*!< Release coeff (~50 ms)              */
  /* QSE IQ imbalance pre-correction (per band, DSP_SetTxIQCorr), applied to
   * the final IQ pair in every mode:  Q' = iq_q_gain·Q + iq_q_xi·I. */
  float        iq_q_gain;    /*!< 1 + gain_err  (1.0 = identity)       */
  float        iq_q_xi;      /*!< phase_err, rad (0.0 = identity)      */
} TX_State_t;

/** Raw ADC level over one window, before any filtering (DSP_TakeAdcLevel).
 *  Sees the whole +/-24 kHz the ADC digitises, not just the passband. */
#define DSP_ADC_HOT_COUNTS   16384   /* -6 dBFS                                  */
#define DSP_ADC_CLIP_COUNTS  32000   /* -0.2 dBFS: the WM8731 is at full scale   */
typedef struct {
  uint32_t samples;   /*!< IQ pairs in the window; 0 = no DSP block ran   */
  uint32_t hot;       /*!< Pairs with |I| or |Q| >= DSP_ADC_HOT_COUNTS    */
  uint32_t clip;      /*!< Pairs with |I| or |Q| >= DSP_ADC_CLIP_COUNTS   */
  uint16_t peak;      /*!< Largest |I| or |Q|, ADC counts (0..32768)      */
} DSP_AdcLevel_t;

/** Trạng thái DSP toàn bộ */
typedef struct {
  NCO_t        nco;        /*!< Stage 1: LO offset correction (+lo_offset_hz) */
  NCO_t        nco_if;     /*!< Stage 2: brings the passband centre to 0 Hz (rx_retune) */
  ChanFilter_t chan;       /*!< Channel filter — sets the RX selectivity */
  FIR_Filter_t fir_audio;
  IIR_Biquad_t dc_block_i;
  IIR_Biquad_t dc_block_q;
  IIR_Biquad_t dc_block_audio;
  IIR_Biquad_t dc_postmix_i;   /*!< Post-mix DC removal (LO leakage) */
  IIR_Biquad_t dc_postmix_q;
  /* IQ mismatch correction (Gram-Schmidt, applied to raw IQ before the NCO) */
  float        iq_g_inv;       /*!< 1/(1+gain_err): Q amplitude scale  */
  float        iq_p;           /*!< phase_err (rad): Q -= iq_p * I     */
  FM_Demod_t   fm;
  AGC_t        agc;
  NoiseBlanker_t nb;  /*!< HF impulse noise blanker (disabled by default) */
  LMS_t          nr;  /*!< NR1 — LMS line enhancer (audio domain)         */
  LMS_t          bc;  /*!< BC — LMS auto-notch / beat canceller           */
  uint8_t        nr_mode; /*!< 0 = off, 1 = NR1 (LMS), 2 = NR2 (spectral) */

  /* Static ADC DC offset (from auto-cal, applied pre-IIR in DSP_Process) */
  float         dc_i_static;   /*!< ADC count units subtracted from raw I */
  float         dc_q_static;
  /* Cal measurement accumulator (armed by DSP_CalStart, polled by DSP_CalPoll) */
  DSP_CalMeas_t cal_meas;

  /* Current bandwidth (Hz) và sample rate - dùng cho UI hiển thị BW marker */
  float     bw_hz;
  uint32_t  sample_rate;

  /* FFT */
  Complex_f fft_buf[DSP_FFT_SIZE];
  float     fft_mag_db[DSP_FFT_SIZE];   /* full 512 bins: [-Fs/2 .. +Fs/2] sau fftshift */
  float     fft_window[DSP_FFT_SIZE];
  uint16_t  fft_fill;
  bool      fft_ready;
  uint8_t   wf_lines;   /* pending waterfall lines since last display read */

  /* Spectrum decimation – 3-stage ÷2 cascade, tapped after Noise Blanker */
  FIR_Filter_t spec_dec_i[3];    /*!< Half-band anti-alias FIR I, stages 0-2 */
  FIR_Filter_t spec_dec_q[3];    /*!< Half-band anti-alias FIR Q, stages 0-2 */
  uint8_t      spec_decim;        /*!< Active factor: 1, 2, 4, or 8            */
  uint8_t      spec_decim_cnt[3]; /*!< Subsample counter per stage             */
  uint8_t      spec_decim_flush;  /*!< FFT frames to discard after zoom change */

  /* Trạng thái */
  SDR_Mode_t mode;
  float      signal_power_db;
  DSP_AdcLevel_t adc_lvl;  /*!< Raw ADC level since the last DSP_TakeAdcLevel() */
  uint32_t   sample_count;

  /* Squelch */
  float      squelch_threshold_db;  /* -200 = disabled */
  bool       squelch_open;          /* current gate state */

  /* Software volume scale: 0.0 (silent) .. 1.0 (full). Applied to audio
   * samples before DAC output so volume works regardless of codec path. */
  float      rx_volume_scale;

  /* Notch filter (audio-domain, post-demod, pre-AGC) */
  IIR_Biquad_t notch;
  bool         notch_on;
  float        notch_hz;

  /* RX tone control – low/high shelf, post-AGC (final tone shaping only,
   * does not affect AGC/squelch level detection). Flat (0 dB) by default. */
  IIR_Biquad_t bass_shelf;
  IIR_Biquad_t treble_shelf;

  /* CW RX — demodulated via the same phasing product detector as USB/LSB
   * (see DSP_Process).  The passband is centred on the correctly-tuned signal
   * at dial ± pitch, see chan_set_width. */
  bool          cw_reverse;      /*!< Pick LSB- vs USB-like product detector for CW   */
  volatile bool cw_key_out;      /*!< TUNE carrier key; the keyer uses DSP_CwKeyPush  */
  uint16_t      cw_pitch_hz;

  /* Where the channel filter sits.  nco_if moves the passband centre to 0 Hz,
   * nco_post moves it back after the filter, so low cut, IF shift and CW pitch
   * move the filter only and never the pitch of a signal. */
  NCO_t         nco_post;
  int32_t       tune_hz;         /*!< Listening frequency above dial - LO offset: marker + RIT */
  int32_t       lo_cut_hz;       /*!< SSB/DIGI: lower audio edge, bw_hz is the upper one       */
  int32_t       pb_shift_hz;     /*!< IF shift, + = towards higher RF                          */
  int32_t       pb_centre_hz;    /*!< Filter centre from the listening frequency, + = up       */

  /* CW keying envelope – pre-AGC tap for decoder */
  CWEnv_t    cw_env;

  /* RX phasing SSB demodulator – Hilbert FIR on Q + matched I delay.
   * Hilbert FIR shifts Q by 90° so that (I ± H{Q})*0.5 extracts one
   * sideband.  I is delayed by HILBERT_DELAY samples to compensate the FIR
   * group delay.  Only active in USB/LSB/DIGU/DIGL/CW. */
  Hilbert_t  rx_hilbert;
  float      rx_i_delay[HILBERT_DELAY + 1U];  /* ring buffer */
  uint16_t   rx_delay_idx;

  bool       cw_narrow;   /*!< CW filter below 500 Hz: second filter at 3 kHz is on */
  uint16_t   rx_soft;     /*!< Samples of mute + fade-in left after a mode change   */
  float      rx_last;     /*!< Last RX audio sample, faded out on a mode change   */

  /* TX state */
  TX_State_t tx;

  /* TX MIC input: set to s_rx_buf before DSP_ProcessTX when tx_src==MIC.
   * NULL = use USB audio ring (default). */
  const int32_t *mic_buf;
} DSP_State_t;

/* Exported functions prototypes ---------------------------------------------*/
void DSP_Init(DSP_State_t *dsp, uint32_t sample_rate);
void DSP_SetSquelch(DSP_State_t *dsp, uint8_t sq);
void DSP_SetFrequency(DSP_State_t *dsp, uint32_t lo_offset_hz, uint32_t sample_rate);
void DSP_SetTuning(DSP_State_t *dsp, int32_t tune_hz, int32_t lo_cut_hz, int32_t shift_hz);
void DSP_SetMode(DSP_State_t *dsp, SDR_Mode_t mode, uint32_t sample_rate);
void DSP_SetBW(DSP_State_t *dsp, float bw_hz);
void DSP_SetCWPitch(DSP_State_t *dsp, uint16_t pitch_hz, uint32_t sample_rate);
void DSP_SetCWReverse(DSP_State_t *dsp, bool reverse);
/** Return the raw ADC level gathered since the last call and start a new
 *  window.  Main-loop context only (same as DSP_Process). */
void DSP_TakeAdcLevel(DSP_State_t *dsp, DSP_AdcLevel_t *out);

void DSP_Process(DSP_State_t *dsp,
                  const int32_t *iq_in,
                  int32_t       *audio_out,
                  uint32_t       len);

/**
 * @brief  TX DSP pipeline: audio source → SSB modulate → I/Q → DAC output.
 *         Audio source = USB Audio OUT ring (PC tới radio).
 *         Output = IQ int32 LSB-aligned tới SAI TX DMA (WM8731 → QSE mixer).
 *         Also feeds FFT for display spectrum during TX.
 * @param  dsp       DSP state
 * @param  iq_out    Output buffer (int32 interleaved [I0,Q0, I1,Q1, ...])
 * @param  len       Số cặp I/Q cần tạo
 */
void DSP_ProcessTX(DSP_State_t *dsp, int32_t *iq_out, uint32_t len);
/** Peak compressor+limiter gain reduction since the previous call, in
 *  dB×10 (0 = none, positive = reduction).  Resets the peak hold.
 *  Main-loop context only (same context as DSP_ProcessTX). */
uint16_t DSP_TxTakeGainReduction_dB10(DSP_State_t *dsp);
/** DAC clamp hits since the previous call (resets).  Main-loop only. */
uint32_t DSP_TxTakeClips(DSP_State_t *dsp);
/** RX→TX transition: drive ramp from 0, TX ALC / meter / clip state fresh. */
void     DSP_TxResetForKeyDown(DSP_State_t *dsp);
/* CW keyer → transmitter.  Busy: something is still to be sent or the carrier has
 * not died away yet.  Flush: forget everything, key up. */
void     DSP_CwKeyPush(DSP_State_t *dsp, uint32_t t_ms, bool down);
bool     DSP_CwKeyBusy(const DSP_State_t *dsp);
void     DSP_CwKeyFlush(DSP_State_t *dsp);

/* Hilbert FIR 90° phase shift.  *delayed (may be NULL) = the input delayed by
 * the group delay of the filter, i.e. in step with the result. */
void  Hilbert_Init(Hilbert_t *h);
float Hilbert_Process(Hilbert_t *h, float x, float *delayed);

/* NCO */
void  NCO_SetFrequency(NCO_t *nco, int32_t freq_hz, uint32_t sample_rate);
void  NCO_Step(NCO_t *nco);

/* FIR */
void  FIR_Init_LPF(FIR_Filter_t *fir, float cutoff_norm, uint16_t taps);
float FIR_Process(FIR_Filter_t *fir, float x);

/** Channel filter: SetCutoff only replaces the coefficients (no gap in the
 *  audio), Reset clears the history. */
void  ChanFilter_SetCutoff(ChanFilter_t *f, float cutoff_norm);
void  ChanFilter_Reset(ChanFilter_t *f);
void  ChanFilter_Process(ChanFilter_t *f, float *i, float *q);

/* IIR */
void  IIR_DCBlock_Init(IIR_Biquad_t *f);
float IIR_DCBlock_Process(IIR_Biquad_t *f, float x);
void  IIR_HP1_Init(IIR_Biquad_t *f, float fc_hz, uint32_t sample_rate);
float IIR_Biquad_Process(IIR_Biquad_t *f, float x);
void  Notch_Init(IIR_Biquad_t *f, float fc_hz, uint32_t sample_rate);

/* AGC */
void  AGC_Init(AGC_t *agc, uint32_t sample_rate);
/* speed: 0=SLOW, 1=FAST, 2=AUTO */
void  AGC_SetMode(AGC_t *agc, SDR_Mode_t mode, uint8_t speed, uint32_t sample_rate);
void  AGC_SetSpeed(AGC_t *agc, uint8_t speed, uint32_t sample_rate);
float AGC_Process(AGC_t *agc, float x);

/* TX passband */
void  DSP_SetTxPassband(DSP_State_t *dsp, float hp_hz, float lp_hz);

/* Notch filter */
void  DSP_SetNotch(DSP_State_t *dsp, bool on, float hz);

/* RX tone control: bass/treble shelf gain, -10..+10 dB, 0 = flat */
void  DSP_SetTone(DSP_State_t *dsp, int8_t bass_db, int8_t treble_db);

/* Noise Blanker */
void  DSP_NB_Set(DSP_State_t *dsp, bool enabled, uint8_t level);
/* Noise reduction: mode 0=off, 1=NR1 (LMS line enhancer), 2=NR2 (spectral).
 * level 0-100: NR1 dry/wet mix; NR2 max suppression depth (100 = −24 dB). */
void  DSP_NR_Set(DSP_State_t *dsp, uint8_t mode, uint8_t level);
/* Beat canceller (LMS auto-notch): mode 0=off, 1/2=on (BC1/BC2 both map to on) */
void  DSP_BC_Set(DSP_State_t *dsp, uint8_t mode);

/* IQ correction */
void  DSP_SetIQCorr(DSP_State_t *dsp, int16_t gain_millis, int16_t phase_mrad);
/* TX (QSE) IQ pre-correction: gain ×0.001, phase mrad; 0/0 = identity */
void  DSP_SetTxIQCorr(DSP_State_t *dsp, int16_t gain_millis, int16_t phase_mrad);

/* Static DC offset (call after loading cal from flash) */
void  DSP_SetDCOffset(DSP_State_t *dsp, int32_t dc_i, int32_t dc_q);

/* Cal measurement: arm accumulator, poll for completion */
void  DSP_CalStart(DSP_State_t *dsp, DSP_CalMode_t mode, uint32_t n_samples);
bool  DSP_CalPoll(DSP_State_t *dsp, DSP_CalMeas_t *out);

/* FFT */
void  FFT_Hann_Window(float *w, uint16_t n);
/* Spectrum decimation */
void  DSP_SetSpecDecim(DSP_State_t *dsp, uint8_t factor);
/* RX display frames: the mean power of every FFT since the same user's last
 * call.  Spectrum and waterfall draw at their own rate, so each has its own. */
typedef enum { DSP_AVG_SPEC = 0, DSP_AVG_WF, DSP_AVG_COUNT } DSP_FftAvg_t;
void DSP_SetDisplayCentre(uint32_t hz);   /* frequency at mid-screen; before each RX block */
/* *centre_hz: the display centre these FFTs were taken at. */
const float *DSP_TakeFftAvg(DSP_FftAvg_t who, uint32_t *centre_hz);
void  FFT_ComputeMag_dB(const Complex_f *buf, float *mag_db,
                         uint16_t half_n, float *peak_db);

/* Demodulators */
float Demod_AM(float i, float q);
float Demod_FM(FM_Demod_t *fm, float i, float q);
float Demod_USB(float i, float q);
float Demod_LSB(float i, float q);

#ifdef __cplusplus
}
#endif
#endif /* __SDR_DSP_H */
