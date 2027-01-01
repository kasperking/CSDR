/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    sdr_dsp.c
  * @brief   SDR DSP Engine
  *
  *  Module:
  *   - NCO   : Numerically Controlled Oscillator (32-bit acc, 1024-entry LUT)
  *   - FIR   : Lowpass filter, Hann-windowed sinc, circular buffer, 64 taps
  *   - IIR   : DC blocker  H(z)=(1-z^-1)/(1-0.995*z^-1)
  *   - AGC   : Peak-hold + hang AGC, 1ms attack, 0.2ms env smoother; SLOW/FAST/AUTO (adaptive); mode presets: SSB 300ms–1s, CW 150ms–400ms, AM 800ms–2s; FM/DIGI bypass
  *   - FFT   : Radix-2 DIT, N=512, Hann window
  *   - DEMOD : AM, FM (atan2 differentiator), USB, LSB, CW (pitch-centred passband, product detector)
  *
  *  RX pipeline per sample:
  *   pre-DC → NCO mix (LO offset) → post-DC → FFT feed → NCO mix (IF shift) → FIR LPF → [S-meter] → Demod → audio LPF → AGC → out
  *
  *  TX pipeline per sample:
  *   USB pull → audio DC → gain → audio FIR LPF → compressor → mod → FFT feed → DAC out
  *
  *  SAI DMA format (STM32H7, DataSize=16 in SlotSize=32):
  *   RX read:  (int16_t)(uint16_t)word          — right-justified, data in bits[15:0]
  *   TX write: (int32_t)(int16_t)sample         — right-justified, data in bits[15:0]
  ******************************************************************************
  */
/* USER CODE END Header */

#include "sdr_dsp.h"
#include "mem_sections.h"
#include "lcd_bus_fmc.h"   /* LCD_SHOT_ENABLE */
/* USER CODE BEGIN Includes */
#include <math.h>
#include <string.h>
#include "runtime_diag.h"
#include "nr_spec.h"
#include "ft8_mode.h"
#include "rtty_decode.h"
/* USER CODE END Includes */

/* Diagnostic: counts AGC state resets after a NaN/Inf reached the envelope
 * tracker (see the recovery block at the top of DSP_Process).  Non-zero
 * after an audio dropout confirms the upstream-NaN root cause. */
volatile uint32_t dbg_agc_nan_resets = 0U;

/* ── FFT backend selection ──────────────────────────────────────────────────
 * Default: CMSIS-DSP arm_cfft_f32 (SDR_USE_CMSIS_FFT defined below).
 * Fallback: comment out SDR_USE_CMSIS_FFT to revert to the custom radix-2
 *           twiddle-LUT FFT if the CMSIS build proves unstable.
 *
 * CMSIS build requirements (link prebuilt library OR add source files):
 *   ARM_MATH_CM7 preprocessor define (STM32CubeIDE: C/C++ Build → Settings
 *     → MCU GCC Compiler → Preprocessor), or defined here below.
 *   Link: Middlewares/ST/ARM/DSP/Lib/arm_cortexM7lfsp_math.lib
 *   OR add: arm_cfft_f32.c, arm_cfft_radix8_f32.c,
 *           arm_const_structs.c, arm_common_tables.c
 *
 * Complex_f{float re; float im;} is bit-identical to CMSIS float32_t
 * interleaved [Re,Im,...] — arm_cfft_f32 operates in-place, no extra copy.
 * Both backends produce the same natural DFT bin ordering; fftshift semantics
 * in FFT_ComputeMag_dB and spectrum/waterfall display are unchanged. */
#define SDR_USE_CMSIS_FFT

#ifdef SDR_USE_CMSIS_FFT
#ifndef ARM_MATH_CM7
#define ARM_MATH_CM7
#endif
#include "arm_math.h"
#include "arm_const_structs.h"
#endif /* SDR_USE_CMSIS_FFT */

/* Runs in every audio block or frame: speed over size (rest of the build: -Os). */
#pragma GCC optimize ("O2")


/* USER CODE BEGIN PD */
#define DSP_TWO_PI      6.28318530717958647692f
#define DSP_INV_32767   (1.0f / 32767.0f)
#define DSP_INV_4G      (1.0f / 4294967296.0f)

/* NCO LUT – 1024-entry full-cycle sin table, 4 KB RAM, built once in DSP_Init */
#define NCO_LUT_BITS    10U
#define NCO_LUT_SIZE    (1U << NCO_LUT_BITS)
#define NCO_LUT_MASK    (NCO_LUT_SIZE - 1U)

/* FM constants.
 * TX: ±5 kHz peak deviation at full-scale audio — NBFM wide (25 kHz spacing),
 *     matches TS-2000 FM wide; fits the default 15 kHz RX passband (Carson:
 *     2×(5000+2800) = 15.6 kHz).
 * RX: makeup gain reference — ±6 kHz deviation demodulates to ±1.0 audio.
 *     AGC is bypassed in FM; without makeup, NBFM (±2.5–5 kHz dev) sits
 *     14–20 dB below the AGC-normalised SSB/AM audio level.
 * TX carrier amplitude 0.7 = the "100%" envelope of FM, CW and TUNE. */
#define FM_TX_DEV_HZ     5000.0f
#define FM_RX_DEV_FS_HZ  6000.0f
#define FM_TX_AMP        0.7f
/* CW and TUNE carrier.  Fixed: RF level is set by drive (step 5b) alone.  The
 * sidetone level is the codec's headphone volume (csdr_apply_sidetone), which
 * does not touch the line outputs that feed the QSE. */
#define CW_TX_AMP        0.7f
/* TX ALC (DSP_ProcessTX step 5c): DAC overload guard on the final IQ pair.
 * REF = peak ceiling (fraction of int16 full scale); REL_K = per-sample
 * release toward unity, 1/(0.2 s × 48 kHz) → τ ≈ 200 ms. */
#define TX_ALC_REF       0.95f
#define TX_ALC_REL_K     1.04e-4f
/* CW keying edge: raised cosine, 5 ms up and down. */
#define CW_EDGE_STEP     (1.0f / (0.005f * 48000.0f))
/* AM/FM transmit: carrier this far above the LO (see TX_CARRIER_IF_HZ). */
#define TX_IF_PHASE_INC  ((uint32_t)((uint64_t)TX_CARRIER_IF_HZ * 4294967296ULL / 48000ULL))
/* After a mode change the filters are empty and the AGC starts at full gain:
 * keep the output silent while they fill, then fade in. */
#define RX_SOFT_MUTE     600U
#define RX_SOFT_RAMP     240U
/* Mean of |d(level)|/level per sample at which AGC AUTO is half way between
 * SLOW and FAST. */
#define AGC_AUTO_K       5e-5f
/* USER CODE END PD */

/* USER CODE BEGIN PV */
static float   s_nco_sin_lut[NCO_LUT_SIZE];
static uint8_t s_nco_lut_init = 0U;

/* Custom twiddle factors — only needed by the fallback radix-2 path.
 * When CMSIS FFT is active these arrays are never read; guard them to
 * recover 2 KB of BSS. */
#ifndef SDR_USE_CMSIS_FFT
static float   s_fft_tw_cos[DSP_FFT_SIZE / 2U];
static float   s_fft_tw_sin[DSP_FFT_SIZE / 2U];
static uint8_t s_fft_tw_init = 0U;
#endif

/* TX only: audio low-pass and Hilbert FIR.  Not in DSP_State_t (DTCM) because
 * TX has the time to spare. */
typedef struct {
  float    coeff[CHF_HALF + 1U];           /*!< as ChanFilter_t */
  float    buf[2U * CHF_TAPS];
  uint16_t idx;
} AudioFilter_t;
static AudioFilter_t s_tx_lpf     CACHED_RAM;
static Hilbert_t     s_tx_hilbert CACHED_RAM;

/* CW filters below 500 Hz.  255 taps at 48 kHz cannot pass less than about
 * 380 Hz, so the passband (centred on 0 Hz here) is taken down to 3 kHz,
 * filtered there and interpolated back.  Images of the linear interpolation
 * end up in the rejected sideband or above the 1.5 kHz audio low-pass. */
#define CWN_DECIM        16U
#define CWN_MAX_TAPS     255U
#define CWN_CHAN_HZ      450.0f             /* channel filter in front of it */
typedef struct {
  float    coeff[CWN_MAX_TAPS / 2U + 1U];  /*!< [k] = tap k samples from the centre */
  float    buf_i[2U * CWN_MAX_TAPS];
  float    buf_q[2U * CWN_MAX_TAPS];
  float    i0, q0, i1, q1;                 /*!< last two outputs */
  uint16_t idx;
  uint16_t half;                           /*!< (taps - 1) / 2 */
  uint8_t  phase;
} CwNarrow_t;
static CwNarrow_t s_cwn CACHED_RAM;
/* USER CODE END PV */

/* USER CODE BEGIN PFP */
static void FFT_Precomp(Complex_f *buf, uint16_t n);
/* USER CODE END PFP */

/* USER CODE BEGIN 0 */
#ifndef SDR_USE_CMSIS_FFT
static void bit_reverse(Complex_f *buf, uint16_t n)
{
  uint16_t i, j = 0U;
  for (i = 1U; i < n; i++)
  {
    uint16_t bit = n >> 1U;
    for (; j & bit; bit >>= 1U) { j ^= bit; }
    j ^= bit;
    if (i < j) { Complex_f tmp = buf[i]; buf[i] = buf[j]; buf[j] = tmp; }
  }
}
#endif
/* FFT with precomputed twiddle table — eliminates per-stage sinf/cosf and
 * per-butterfly incremental twiddle rotation (saves ~4 FP mults per butterfly).
 * Requires s_fft_tw_cos/sin built by DSP_Init before first call.
 *
 * When SDR_USE_CMSIS_FFT is defined this function delegates to arm_cfft_f32
 * instead.  Complex_f{float re; float im;} is bit-identical to CMSIS
 * float32_t interleaved [Re,Im,...] so no copy is needed.  The CMSIS call
 * with bitReverseFlag=1 performs bit-reversal internally, so our own
 * bit_reverse() call is skipped on that path.  Output order and fftshift
 * semantics in FFT_ComputeMag_dB are unchanged. */
static void FFT_Precomp(Complex_f *buf, uint16_t n)
{
#ifdef SDR_USE_CMSIS_FFT
  /* twiddleCoef_N[] stores e^{+j2πk/N} (positive exponent, verified: k=1 Im > 0).
   * arm_cfft_f32 forward (ifftFlag=0) therefore computes X[k]=Σx[n]·e^{+j2πkn/N}
   * (IDFT convention), which places a +f₀ tone at bin N−f₀ → mirrored spectrum.
   * Pre-conjugating the input (negate all Im) makes the butterfly compute the
   * standard DFT X[k]=Σx[n]·e^{−j2πkn/N}.  Power |X[k]|² is unchanged by
   * conjugation, so mag_db[] is unaffected except the mirror is corrected. */
  for (uint16_t i = 0U; i < (uint16_t)n; i++) buf[i].im = -buf[i].im;
  arm_cfft_f32(&arm_cfft_sR_f32_len512, (float32_t *)buf, 0U /*forward*/, 1U /*bitReverse*/);
#else
  bit_reverse(buf, n);
  for (uint16_t len = 2U; len <= n; len <<= 1U) {
    uint16_t step = n / len;          /* twiddle index step into W_N table */
    for (uint16_t i = 0U; i < n; i += len) {
      uint16_t half = len >> 1U;
      for (uint16_t j = 0U; j < half; j++) {
        uint16_t tw   = (uint16_t)(j * step);
        uint16_t even = i + j;
        uint16_t odd  = i + j + half;
        Complex_f u   = buf[even];
        float vr = buf[odd].re * s_fft_tw_cos[tw] - buf[odd].im * s_fft_tw_sin[tw];
        float vi = buf[odd].re * s_fft_tw_sin[tw] + buf[odd].im * s_fft_tw_cos[tw];
        buf[even].re = u.re + vr;  buf[even].im = u.im + vi;
        buf[odd].re  = u.re - vr;  buf[odd].im  = u.im - vi;
      }
    }
  }
#endif /* SDR_USE_CMSIS_FFT */
}
/* USER CODE END 0 */

/* ============================================================
 *  NCO  (LUT-based, no per-sample cosf/sinf)
 * ============================================================ */
void NCO_SetFrequency(NCO_t *nco, int32_t freq_hz, uint32_t sample_rate)
{
  /* USER CODE BEGIN NCO_SetFrequency_0 */
  /* Multiply-before-divide avoids double precision: freq_hz*2^32 stays within
   * int64_t for any freq_hz within Nyquist (max ~24000 * 4294967296 ≈ 1e14).
   * int64_t intermediate gives correct two's-complement for negative frequencies. */
  int64_t inc64 = (int64_t)freq_hz * (int64_t)4294967296LL / (int64_t)sample_rate;
  nco->phase_inc = (uint32_t)inc64;
  nco->phase_acc = 0U;
  nco->cos_val   = 1.0f;
  nco->sin_val   = 0.0f;
  /* USER CODE END NCO_SetFrequency_0 */
}

void NCO_Step(NCO_t *nco)
{
  /* USER CODE BEGIN NCO_Step_0 */
  nco->phase_acc += nco->phase_inc;
  uint32_t idx    = nco->phase_acc >> (32U - NCO_LUT_BITS);
  /* cos(φ) = sin(φ + 90°) → offset LUT index by N/4 */
  nco->cos_val    =  s_nco_sin_lut[(idx + (NCO_LUT_SIZE / 4U)) & NCO_LUT_MASK];
  nco->sin_val    = -s_nco_sin_lut[idx & NCO_LUT_MASK]; /* negative for down-mix */
  /* USER CODE END NCO_Step_0 */
}

/* ============================================================
 *  FIR Lowpass (Hann-windowed sinc)
 * ============================================================ */
void FIR_Init_LPF(FIR_Filter_t *fir, float cutoff_norm, uint16_t taps)
{
  /* USER CODE BEGIN FIR_Init_LPF_0 */
  if (taps > FIR_MAX_TAPS) { taps = FIR_MAX_TAPS; }
  fir->taps = taps;
  fir->idx  = 0U;
  memset(fir->buf, 0, sizeof(fir->buf));

  /* Linear-phase FIR requires an odd tap count (Type I).  With even taps the
   * Hann window zeros both endpoints, leaving one unmatched near-edge tap that
   * breaks perfect symmetry.  Forcing odd ensures n = −M…0…+M with a true
   * centre tap and symmetric coefficient pairs — exact linear phase at the cost
   * of one unused array slot.  Group delay = (taps−1)/2 samples. */
  if ((taps & 1U) == 0U) { taps--; }
  int32_t half = (int32_t)taps / 2;
  float   sum  = 0.0f;
  for (uint16_t i = 0U; i < taps; i++)
  {
    int32_t n = (int32_t)i - half;
    float h = (n == 0) ? (2.0f * cutoff_norm)
                       : (sinf(DSP_TWO_PI * cutoff_norm * (float)n)
                          / (3.14159265f * (float)n));
    float w    = 0.5f - 0.5f * cosf(DSP_TWO_PI * (float)i / (float)(taps - 1U));
    fir->coeff[i] = h * w;
    sum += fir->coeff[i];
  }
  if (fabsf(sum) > 1e-10f) {
    for (uint16_t i = 0U; i < taps; i++) { fir->coeff[i] /= sum; }
  }
  /* USER CODE END FIR_Init_LPF_0 */
}

/* sum c[k] * x[-k], k = 0..n-1.  Four accumulators keep the FPU busy while one
 * multiply-add finishes; a wrap test per tap cost several times the MAC. */
static inline float fir_mac(const float *c, const float *x, uint32_t n)
{
  float a0 = 0.0f, a1 = 0.0f, a2 = 0.0f, a3 = 0.0f;
  for (; n >= 4U; n -= 4U) {
    a0 += c[0] * x[ 0];
    a1 += c[1] * x[-1];
    a2 += c[2] * x[-2];
    a3 += c[3] * x[-3];
    c += 4; x -= 4;
  }
  for (; n > 0U; n--) a0 += *c++ * *x--;
  return (a0 + a1) + (a2 + a3);
}

/* Store one sample without computing an output (decimator, skipped phase) */
static inline void FIR_Push(FIR_Filter_t *fir, float x)
{
  fir->buf[fir->idx] = x;
  fir->idx = (uint16_t)((fir->idx + 1U < fir->taps) ? (fir->idx + 1U) : 0U);
}

float FIR_Process(FIR_Filter_t *fir, float x)
{
  /* USER CODE BEGIN FIR_Process_0 */
  uint32_t w = fir->idx, n = w + 1U;         /* newest .. slot 0, then the rest */
  FIR_Push(fir, x);
  return fir_mac(fir->coeff, &fir->buf[w], n)
       + fir_mac(&fir->coeff[n], &fir->buf[fir->taps - 1U], fir->taps - n);
  /* USER CODE END FIR_Process_0 */
}

/* ============================================================
 *  RX channel filter (Hann-windowed sinc, 255 taps, folded)
 * ============================================================ */
void ChanFilter_Reset(ChanFilter_t *f)
{
  memset(f->buf_i, 0, sizeof(f->buf_i));
  memset(f->buf_q, 0, sizeof(f->buf_q));
  f->idx = 0U;
}

/* Half of a symmetric Hann-windowed sinc low-pass, unity gain at 0 Hz.
 * c[0] = edge ... c[CHF_HALF] = centre. */
static void lpf255_coeffs(float *c, float cutoff_norm)
{
  float sum = 0.0f;
  for (uint32_t k = 0U; k <= CHF_HALF; k++) {
    int32_t n = (int32_t)k - (int32_t)CHF_HALF;          /* -127 .. 0 */
    float   h = (n == 0) ? (2.0f * cutoff_norm)
                         : (sinf(DSP_TWO_PI * cutoff_norm * (float)n)
                            / (3.14159265f * (float)n));
    float   w = 0.5f - 0.5f * cosf(DSP_TWO_PI * (float)k / (float)(CHF_TAPS - 1U));
    c[k] = h * w;
    sum += (n == 0) ? c[k] : 2.0f * c[k];
  }
  if (fabsf(sum) > 1e-10f) {
    for (uint32_t k = 0U; k <= CHF_HALF; k++) c[k] /= sum;
  }
}

void ChanFilter_SetCutoff(ChanFilter_t *f, float cutoff_norm)
{
  lpf255_coeffs(f->coeff, cutoff_norm);
}

static float AudioFilter_Process(AudioFilter_t *f, float x)
{
  uint32_t w = f->idx;
  f->buf[w] = f->buf[w + CHF_TAPS] = x;
  f->idx = (uint16_t)((w + 1U < CHF_TAPS) ? (w + 1U) : 0U);
  const float *c = f->coeff, *a = &f->buf[w + 1U], *b = &f->buf[w + CHF_TAPS];
  float s0 = 0.0f, s1 = 0.0f, s2 = 0.0f;
  for (uint32_t k = CHF_HALF / 3U; k > 0U; k--) {        /* 127 = 42*3 + 1 */
    s0 += c[0] * (a[0] + b[ 0]);
    s1 += c[1] * (a[1] + b[-1]);
    s2 += c[2] * (a[2] + b[-2]);
    c += 3; a += 3; b -= 3;
  }
  s0 += c[0] * (a[0] + b[0]);
  return s0 + s1 + s2 + c[1] * a[1];
}

/* ── Narrow CW filter ─────────────────────────────────────────────────────── */
static void CwNarrow_Reset(void)
{
  memset(s_cwn.buf_i, 0, sizeof(s_cwn.buf_i));
  memset(s_cwn.buf_q, 0, sizeof(s_cwn.buf_q));
  s_cwn.i0 = s_cwn.q0 = s_cwn.i1 = s_cwn.q1 = 0.0f;
  s_cwn.idx   = 0U;
  s_cwn.phase = 0U;
}

/* bw = full width.  The narrower, the longer: 255 taps (45 ms) at 50 Hz,
 * 127 (24 ms) at 100 Hz, 63 (13 ms) at 200 Hz. */
static void CwNarrow_SetBW(float bw_hz, uint32_t sample_rate)
{
  float    fs = (float)sample_rate / (float)CWN_DECIM;
  uint32_t n  = (uint32_t)(4.2f * fs / bw_hz) | 1U;
  if (n > CWN_MAX_TAPS) n = CWN_MAX_TAPS;
  if (n < 31U)          n = 31U;
  uint32_t half = (n - 1U) / 2U;
  float cut = 0.5f * bw_hz / fs, sum = 0.0f;
  for (uint32_t k = 0U; k <= half; k++) {
    float h = (k == 0U) ? (2.0f * cut)
                        : (sinf(DSP_TWO_PI * cut * (float)k) / (3.14159265f * (float)k));
    float w = 0.5f + 0.5f * cosf(3.14159265f * (float)k / (float)half);
    s_cwn.coeff[k] = h * w;
    sum += (k == 0U) ? s_cwn.coeff[k] : 2.0f * s_cwn.coeff[k];
  }
  for (uint32_t k = 0U; k <= half; k++) s_cwn.coeff[k] /= sum;
  s_cwn.half = (uint16_t)half;
}

static inline void CwNarrow_Process(float *i, float *q)
{
  if (s_cwn.phase == 0U) {
    uint32_t w = s_cwn.idx;
    s_cwn.buf_i[w] = s_cwn.buf_i[w + CWN_MAX_TAPS] = *i;
    s_cwn.buf_q[w] = s_cwn.buf_q[w + CWN_MAX_TAPS] = *q;
    s_cwn.idx = (uint16_t)((w + 1U < CWN_MAX_TAPS) ? (w + 1U) : 0U);
    const float *ic = &s_cwn.buf_i[w + CWN_MAX_TAPS - s_cwn.half];
    const float *qc = &s_cwn.buf_q[w + CWN_MAX_TAPS - s_cwn.half];
    float si = s_cwn.coeff[0] * ic[0], sq = s_cwn.coeff[0] * qc[0];
    for (int32_t k = 1; k <= (int32_t)s_cwn.half; k++) {
      si += s_cwn.coeff[k] * (ic[k] + ic[-k]);
      sq += s_cwn.coeff[k] * (qc[k] + qc[-k]);
    }
    s_cwn.i0 = s_cwn.i1;  s_cwn.i1 = si;
    s_cwn.q0 = s_cwn.q1;  s_cwn.q1 = sq;
  }
  float t = (float)s_cwn.phase * (1.0f / (float)CWN_DECIM);
  *i = s_cwn.i0 + t * (s_cwn.i1 - s_cwn.i0);
  *q = s_cwn.q0 + t * (s_cwn.q1 - s_cwn.q0);
  s_cwn.phase = (uint8_t)((s_cwn.phase + 1U) & (CWN_DECIM - 1U));
}

/* Runs at 48 kHz on every RX sample: built at -O3 (the project is -Os) and
 * unrolled, two accumulators per channel so the FMA latency does not stall. */
__attribute__((optimize("O3")))
void ChanFilter_Process(ChanFilter_t *f, float *i, float *q)
{
  uint32_t w = f->idx;
  f->buf_i[w] = f->buf_i[w + CHF_TAPS] = *i;
  f->buf_q[w] = f->buf_q[w + CHF_TAPS] = *q;
  f->idx = (uint16_t)((w + 1U < CHF_TAPS) ? (w + 1U) : 0U);

  /* Window = slots w+1 .. w+CHF_TAPS, oldest first; fold from both ends */
  const float *c  = f->coeff;
  const float *ia = &f->buf_i[w + 1U], *ib = &f->buf_i[w + CHF_TAPS];
  const float *qa = &f->buf_q[w + 1U], *qb = &f->buf_q[w + CHF_TAPS];
  float i0 = 0.0f, i1 = 0.0f, i2 = 0.0f, i3 = 0.0f;
  float q0 = 0.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;

  /* All sums first, then all multiply-adds: an FPU result is ready 3 cycles
   * later, and sum and product of one tap back to back made it wait each time.
   * This filter is over half of the RX DSP load. */
  uint32_t k = CHF_HALF;                                 /* 127 = 31*4 + 3 */
  for (; k >= 4U; k -= 4U) {
    float si0 = ia[0] + ib[ 0], sq0 = qa[0] + qb[ 0];
    float si1 = ia[1] + ib[-1], sq1 = qa[1] + qb[-1];
    float si2 = ia[2] + ib[-2], sq2 = qa[2] + qb[-2];
    float si3 = ia[3] + ib[-3], sq3 = qa[3] + qb[-3];
    float c0 = c[0], c1 = c[1], c2 = c[2], c3 = c[3];
    i0 += c0 * si0;  q0 += c0 * sq0;
    i1 += c1 * si1;  q1 += c1 * sq1;
    i2 += c2 * si2;  q2 += c2 * sq2;
    i3 += c3 * si3;  q3 += c3 * sq3;
    c += 4; ia += 4; qa += 4; ib -= 4; qb -= 4;
  }
  for (; k > 0U; k--) {
    i0 += c[0] * (ia[0] + ib[0]);   q0 += c[0] * (qa[0] + qb[0]);
    c++; ia++; qa++; ib--; qb--;
  }
  *i = (i0 + i1) + (i2 + i3) + c[0] * ia[0];             /* centre tap */
  *q = (q0 + q1) + (q2 + q3) + c[0] * qa[0];
}

/* ============================================================
 *  IIR DC Block  H(z) = (1-z^-1)/(1-0.995*z^-1)
 * ============================================================ */
void IIR_DCBlock_Init(IIR_Biquad_t *f)
{
  /* USER CODE BEGIN IIR_DCBlock_Init_0 */
  f->b0 = 1.0f; f->b1 = -1.0f; f->b2 = 0.0f;
  f->a1 = -0.995f; f->a2 = 0.0f;
  f->x1 = 0.0f; f->x2 = 0.0f;
  f->y1 = 0.0f; f->y2 = 0.0f;
  /* USER CODE END IIR_DCBlock_Init_0 */
}

float IIR_DCBlock_Process(IIR_Biquad_t *f, float x)
{
  /* USER CODE BEGIN IIR_DCBlock_Process_0 */
  float y = f->b0 * x + f->b1 * f->x1
            - f->a1 * f->y1;
  f->x1 = x;
  f->y1 = y;
  return y;
  /* USER CODE END IIR_DCBlock_Process_0 */
}

void IIR_HP1_Init(IIR_Biquad_t *f, float fc_hz, uint32_t sample_rate)
{
  float K     = tanf(3.14159265f * fc_hz / (float)sample_rate);
  float alpha = 1.0f / (1.0f + K);
  f->b0 = alpha;  f->b1 = -alpha;  f->b2 = 0.0f;
  f->a1 = (K - 1.0f) * alpha;  f->a2 = 0.0f;
  f->x1 = f->x2 = f->y1 = f->y2 = 0.0f;
}

float IIR_Biquad_Process(IIR_Biquad_t *f, float x)
{
  float y = f->b0*x + f->b1*f->x1 + f->b2*f->x2
           - f->a1*f->y1 - f->a2*f->y2;
  f->x2 = f->x1; f->x1 = x;
  f->y2 = f->y1; f->y1 = y;
  return y;
}

void Notch_Init(IIR_Biquad_t *f, float fc_hz, uint32_t sample_rate)
{
  /* Zeros on the unit circle at ±ω₀, poles behind them.  Width at −3 dB =
   * (1−r)·fs/π = 150 Hz.  (0.97 until 2027-01: 450 Hz, a notch at 300 Hz took
   * everything up to 535 Hz with it.) */
  float r  = 0.99f;
  float w0 = 2.0f * 3.14159265f * fc_hz / (float)sample_rate;
  float c  = cosf(w0);
  f->b0 = 1.0f;  f->b1 = -2.0f * c;  f->b2 = 1.0f;
  f->a1 = -2.0f * r * c;              f->a2 = r * r;
  f->x1 = f->x2 = f->y1 = f->y2 = 0.0f;
}

/* RBJ audio-EQ-cookbook low/high shelf, shelf slope S=1 (max slope, no
 * passband ripple). gain_db=0 collapses to an exact unity pass-through. */
static void Shelf_Init(IIR_Biquad_t *f, float fc_hz, float gain_db,
                        uint32_t sample_rate, bool high_shelf)
{
  float A      = powf(10.0f, gain_db / 40.0f);
  float w0     = 2.0f * 3.14159265f * fc_hz / (float)sample_rate;
  float cosw0  = cosf(w0);
  float alpha  = sinf(w0) * 0.70710678f;   /* sin(w0)/2 * sqrt(2), S=1 */
  float twoSqrtAalpha = 2.0f * sqrtf(A) * alpha;
  float b0, b1, b2, a0, a1, a2;

  if (high_shelf) {
    b0 =      A * ((A + 1.0f) + (A - 1.0f) * cosw0 + twoSqrtAalpha);
    b1 = -2.0f * A * ((A - 1.0f) + (A + 1.0f) * cosw0);
    b2 =      A * ((A + 1.0f) + (A - 1.0f) * cosw0 - twoSqrtAalpha);
    a0 =           (A + 1.0f) - (A - 1.0f) * cosw0 + twoSqrtAalpha;
    a1 =    2.0f * ((A - 1.0f) - (A + 1.0f) * cosw0);
    a2 =           (A + 1.0f) - (A - 1.0f) * cosw0 - twoSqrtAalpha;
  } else {
    b0 =      A * ((A + 1.0f) - (A - 1.0f) * cosw0 + twoSqrtAalpha);
    b1 =  2.0f * A * ((A - 1.0f) - (A + 1.0f) * cosw0);
    b2 =      A * ((A + 1.0f) - (A - 1.0f) * cosw0 - twoSqrtAalpha);
    a0 =           (A + 1.0f) + (A - 1.0f) * cosw0 + twoSqrtAalpha;
    a1 =   -2.0f * ((A - 1.0f) + (A + 1.0f) * cosw0);
    a2 =           (A + 1.0f) + (A - 1.0f) * cosw0 - twoSqrtAalpha;
  }

  f->b0 = b0 / a0; f->b1 = b1 / a0; f->b2 = b2 / a0;
  f->a1 = a1 / a0; f->a2 = a2 / a0;
  f->x1 = f->x2 = f->y1 = f->y2 = 0.0f;
}

/* Bass corner ~300 Hz (below voice fundamentals), treble corner ~2.5 kHz
 * (presence/consonant range) — typical comms-radio tone-control points. */
#define DSP_BASS_SHELF_HZ    300.0f
#define DSP_TREBLE_SHELF_HZ 2500.0f

void DSP_SetTone(DSP_State_t *dsp, int8_t bass_db, int8_t treble_db)
{
  if (bass_db   < -10) bass_db   = -10;
  if (bass_db   >  10) bass_db   =  10;
  if (treble_db < -10) treble_db = -10;
  if (treble_db >  10) treble_db =  10;
  uint32_t sr = dsp->sample_rate ? dsp->sample_rate : 48000U;
  Shelf_Init(&dsp->bass_shelf,   DSP_BASS_SHELF_HZ,   (float)bass_db,   sr, false);
  Shelf_Init(&dsp->treble_shelf, DSP_TREBLE_SHELF_HZ, (float)treble_db, sr, true);
}

/* ============================================================
 *  AGC
 * ============================================================ */
void AGC_Init(AGC_t *agc, uint32_t sample_rate)
{
  /* USER CODE BEGIN AGC_Init_0 */
  agc->gain       = 1.0f;
  agc->target     = 0.15f;
  agc->max_gain   = 64.0f;
  agc->min_gain   = 0.01f;
  agc->level      = 0.0f;
  agc->env_smooth = 0.0f;
  agc->hang_timer = 0U;
  agc->bypass     = false;
  agc->auto_mode  = false;
  agc->prev_level = 0.0f;
  agc->drate      = 0.0f;
  /* Default to SSB-slow constants; caller overrides via AGC_SetMode() */
  agc->attack     = expf(-1.0f / (0.001f * (float)sample_rate));  /* 1 ms   */
  agc->decay      = expf(-1.0f / (1.000f * (float)sample_rate));  /* 1 s    */
  agc->hang_time  = (uint32_t)(0.200f * (float)sample_rate);      /* 200 ms */
  agc->decay_fast = agc->decay;
  agc->decay_slow = agc->decay;
  agc->hang_fast  = agc->hang_time;
  agc->hang_slow  = agc->hang_time;
  /* USER CODE END AGC_Init_0 */
}

/* ============================================================
 *  Noise Blanker
 *
 *  Configure the HF impulse noise blanker.  Safe to call from the main loop
 *  while DSP_Process() is not running (both share the same CSDR_Loop context).
 *
 *  level 0-100 controls threshold aggressiveness:
 *    0  → ratio=32 amplitude (~30 dB above noise floor), only ADC-saturating spikes
 *    50 → ratio=18           (~25 dB), typical PSU / ignition noise   [default]
 *   100 → ratio=4            (~12 dB), aggressive – may false-trigger on strong SSB
 *
 *  blank_width: 2 samples at low levels, 6 at max (~42-125 µs at 48 kHz).
 *  Blanked samples are ramped between the pre/post-impulse anchors (see
 *  NoiseBlanker_t doc) rather than zeroed, so no FIR smoothing is needed.
 *
 *  On first enable, floor_sq is seeded from agc.level² so the threshold
 *  starts conservatively high and descends to the real noise floor over ~200 ms.
 *  The interpolation delay line is also re-primed (see prime_ctr) so it
 *  never plays out stale ring contents from a previous enable.
 * ============================================================ */
void DSP_NB_Set(DSP_State_t *dsp, bool enabled, uint8_t level)
{
  if (level > 100U) { level = 100U; }

  /* Amplitude ratio: trigger when instantaneous IQ magnitude exceeds
   * ratio × estimated noise floor.  Precomputed as ratio² to avoid sqrtf
   * in the per-sample hot path.  Linear interpolation in R gives a
   * perceptually even response across the level knob. */
  float r = 32.0f - (float)level * 0.28f;  /* 32.0 at 0, 4.0 at 100 */
  if (r < 2.0f) { r = 2.0f; }
  dsp->nb.threshold_ratio_sq = r * r;

  /* Blanking window width in samples (precomputed, not per-sample) */
  uint8_t w = (uint8_t)(2U + (uint32_t)level * 4U / 100U);
  dsp->nb.blank_width = (w > 6U) ? 6U : w;

  if (enabled && !dsp->nb.enabled) {
    /* Seed floor_sq from agc.level (demodulated signal envelope proxy) so the
     * initial threshold is well above the current signal.  This prevents false
     * blanking during the ~200 ms IIR settling period after enable. */
    float a = dsp->agc.level;
    dsp->nb.floor_sq        = (a > 0.0f) ? (a * a) : 1e-6f;
    dsp->nb.blank_ctr       = 0U;
    dsp->nb.awaiting_anchor = false;
    dsp->nb.widx            = 0U;
    dsp->nb.prime_ctr       = NB_RING_LEN;  /* re-fill delay line before use */
  } else if (!enabled) {
    dsp->nb.blank_ctr       = 0U;
    dsp->nb.awaiting_anchor = false;
  }

  dsp->nb.level   = level;
  dsp->nb.enabled = enabled;
}

/* ── NLMS adaptive-filter engine (shared by NR1 and BC) ────────────────────
 *
 *  Adaptive 32-tap predictor: estimates the current sample from samples
 *  Δ..Δ+31 in the past.  With Δ past the noise correlation time, only
 *  long-correlation content (voice pitch, steady carriers) is predictable →
 *  lands in prediction y; band-limited noise stays in error e = in − y.
 *  The decorrelation delay Δ is essential: predicting from x[n] itself would
 *  let the filter converge to the identity (w[0]=1) and stop separating.
 *
 *  NLMS: step scaled by µ / (TAPS·P̂ + ε) where P̂ is an IIR power estimate,
 *  so convergence is level-independent.  Tiny leakage on w prevents weight
 *  drift during long silences.
 *
 *  Returns error e; prediction y via *pred.  NR1 blends in→y by wet;
 *  BC uses e directly (predictable tones subtracted = auto-notch).
 * ─────────────────────────────────────────────────────────────────────────*/
static float lms_run(LMS_t *s, float in, float *pred)
{
  const uint16_t mask = LMS_LINE_LEN - 1U;
  s->x[s->widx] = in;

  /* Reference vector = x[n-Δ], x[n-Δ-1], … (newest-first from Δ back) */
  uint16_t base = (uint16_t)((s->widx + LMS_LINE_LEN - s->delay) & mask);
  float y = 0.0f;
  uint16_t idx = base;
  for (uint32_t i = 0U; i < LMS_TAPS; i++) {
    y += s->w[i] * s->x[idx];
    idx = (uint16_t)((idx + mask) & mask);   /* idx-- mod LINE_LEN */
  }

  float e = in - y;
  s->pow_est += 0.01f * (in * in - s->pow_est);
  float mu_e = e * (s->mu / ((float)LMS_TAPS * s->pow_est + 1e-9f));

  idx = base;
  for (uint32_t i = 0U; i < LMS_TAPS; i++) {
    s->w[i] = s->w[i] * (1.0f - 1e-5f) + mu_e * s->x[idx];
    idx = (uint16_t)((idx + mask) & mask);
  }

  s->widx = (uint16_t)((s->widx + 1U) & mask);
  *pred = y;
  return e;
}

static void lms_reset(LMS_t *s)
{
  memset(s->w, 0, sizeof(s->w));
  memset(s->x, 0, sizeof(s->x));
  s->widx    = 0U;
  s->pow_est = 1e-4f;  /* non-zero so the NLMS denominator is sane at start */
}

/* mode 0=off, 1=NR1 (LMS line enhancer), 2=NR2 (spectral, see nr_spec.c).
 * level 0-100: NR1 dry/wet mix (100 = pure prediction); NR2 suppression
 * depth (100 = −24 dB floor).  Scalar stores only; safe from the main loop. */
void DSP_NR_Set(DSP_State_t *dsp, uint8_t mode, uint8_t level)
{
  if (mode  > 2U)   mode  = 2U;
  if (level > 100U) level = 100U;
  dsp->nr.wet   = (float)level * 0.01f;
  dsp->nr.mu    = 0.05f;
  dsp->nr.delay = 32U;   /* ≈ fs/BW for 1.5-3 kHz noise at 48 kHz */
  NRSpec_SetLevel(level);
  if (mode != dsp->nr_mode) {
    /* Clean start on any mode change so filters reconverge from scratch */
    lms_reset(&dsp->nr);
    if (mode == 2U) NRSpec_Reset();
  }
  dsp->nr.enabled = (mode == 1U);
  dsp->nr_mode    = mode;
}

/* Beat canceller: mode 0=off, 1/2=on (TS-2000 BC1/BC2 — same engine here) */
void DSP_BC_Set(DSP_State_t *dsp, uint8_t mode)
{
  bool en = (mode > 0U);
  dsp->bc.mu    = 0.15f;  /* faster than NR1 — track drifting carriers */
  dsp->bc.delay = 96U;    /* 2 ms: speech decorrelated, steady tones remain */
  if (en && !dsp->bc.enabled)
    lms_reset(&dsp->bc);
  dsp->bc.enabled = en;
}

/* Set mode-specific AGC timing and bypass.  Primary configuration entry point.
 * speed: 0=SLOW, 1=FAST, 2=AUTO (adaptive).
 *
 * SSB (USB/LSB):  1 ms attack, 200 ms hang (slow) / 100 ms (fast), 1 s / 300 ms decay.
 * CW:             1 ms attack,  75 ms hang (slow) /  25 ms (fast), 400 ms / 150 ms decay.
 * AM:             1 ms attack, 500 ms hang (slow) / 300 ms (fast), 2 s / 800 ms decay.
 * AUTO:           blend between fast/slow constants based on |d(level)|/level, τ≈70ms.
 * FM / DIGI:      bypass=true, gain=1.0 — constant amplitude, AGC causes pumping.
 */
void AGC_SetMode(AGC_t *agc, SDR_Mode_t mode, uint8_t speed, uint32_t sample_rate)
{
  float sr = (float)sample_rate;
  agc->attack    = expf(-1.0f / (0.001f * sr));   /* 1 ms always */
  agc->auto_mode = (speed == 2U);

  switch (mode)
  {
    case MODE_FM:
    case MODE_DIGU:
    case MODE_DIGL:
      agc->bypass     = true;
      agc->gain       = 1.0f;
      agc->hang_timer = 0U;
      agc->auto_mode  = false;
      return;

    case MODE_CW:
      agc->decay_fast = expf(-1.0f / (0.150f * sr));
      agc->decay_slow = expf(-1.0f / (0.400f * sr));
      agc->hang_fast  = (uint32_t)(0.025f * sr);
      agc->hang_slow  = (uint32_t)(0.075f * sr);
      break;

    case MODE_AM:
      agc->decay_fast = expf(-1.0f / (0.800f * sr));
      agc->decay_slow = expf(-1.0f / (2.000f * sr));
      agc->hang_fast  = (uint32_t)(0.300f * sr);
      agc->hang_slow  = (uint32_t)(0.500f * sr);
      break;

    case MODE_USB:
    case MODE_LSB:
    default:
      agc->decay_fast = expf(-1.0f / (0.300f * sr));
      agc->decay_slow = expf(-1.0f / (1.000f * sr));
      agc->hang_fast  = (uint32_t)(0.100f * sr);
      agc->hang_slow  = (uint32_t)(0.200f * sr);
      break;
  }
  agc->bypass = false;
  if (agc->auto_mode) {
    /* Start at slow; process loop adapts from here */
    agc->decay     = agc->decay_slow;
    agc->hang_time = agc->hang_slow;
    agc->drate     = 0.0f;
    agc->prev_level = 0.0f;
  } else {
    bool fast      = (speed == 1U);
    agc->decay     = fast ? agc->decay_fast : agc->decay_slow;
    agc->hang_time = fast ? agc->hang_fast  : agc->hang_slow;
  }
}

/* Compatibility wrapper — applies SSB-equivalent timing when mode is not known.
 * Prefer AGC_SetMode() for all new call sites. */
void AGC_SetSpeed(AGC_t *agc, uint8_t speed, uint32_t sample_rate)
{
  AGC_SetMode(agc, MODE_USB, speed, sample_rate);
}

float AGC_Process(AGC_t *agc, float x)
{
  /* USER CODE BEGIN AGC_Process_0 */
  /* FM and DIGI: bypass completely – AGC pumping on constant-amplitude
   * or narrow digital signals causes noise breathing / amplitude wander. */
  if (agc->bypass) { return x; }

  /* Smooth the instantaneous magnitude with a short IIR (τ ≈ 0.2 ms at 48 kHz).
   * α=0.9 → single-sample click only moves env_smooth to 10% of its amplitude,
   * preventing a one-sample transient from triggering a full AGC attack cycle. */
  agc->env_smooth = 0.9f * agc->env_smooth + 0.1f * fabsf(x);
  float env = agc->env_smooth;

  if (env >= agc->level) {
    /* Attack: signal rising – fast approach, reset hang timer */
    agc->level      = agc->attack * agc->level + (1.0f - agc->attack) * env;
    agc->hang_timer = agc->hang_time;
  } else if (agc->hang_timer > 0U) {
    /* Hang: hold level constant – no pumping between syllables */
    agc->hang_timer--;
  } else {
    /* Decay: slow release after hang expires */
    agc->level = agc->decay * agc->level;
  }

  /* AUTO mode: blend decay/hang_time by rate-of-change of level.
   * drate tracks the RELATIVE change with τ≈70ms, so it works the same on weak
   * and strong signals: a static crash → fast release, a steady signal → slow. */
  if (agc->auto_mode) {
    float dlevel = fabsf(agc->level - agc->prev_level) / (agc->level + 1e-6f);
    agc->drate = 0.9997f * agc->drate + 0.0003f * dlevel;   /* τ ≈ 70 ms at 48 kHz */
    float blend = agc->drate / (agc->drate + AGC_AUTO_K);    /* 0=slow … 1=fast     */
    agc->decay = agc->decay_slow + blend * (agc->decay_fast - agc->decay_slow);
    agc->hang_time = agc->hang_fast +
                     (uint32_t)((1.0f - blend) * (float)(agc->hang_slow - agc->hang_fast));
  }
  agc->prev_level = agc->level;

  if (agc->level > 1e-10f) { agc->gain = agc->target / agc->level; }
  if (agc->gain > agc->max_gain) { agc->gain = agc->max_gain; }
  if (agc->gain < agc->min_gain) { agc->gain = agc->min_gain; }
  return x * agc->gain;
  /* USER CODE END AGC_Process_0 */
}

/* ============================================================
 *  FFT Radix-2 DIT
 * ============================================================ */
void FFT_Hann_Window(float *w, uint16_t n)
{
  /* USER CODE BEGIN FFT_Hann_Window_0 */
  for (uint16_t i = 0U; i < n; i++)
    w[i] = 0.5f - 0.5f * cosf(DSP_TWO_PI * (float)i / (float)(n - 1U));
  /* USER CODE END FFT_Hann_Window_0 */
}

void FFT_ComputeMag_dB(const Complex_f *buf, float *mag_db,
                        uint16_t half_n, float *peak_db)
{
  /* USER CODE BEGIN FFT_ComputeMag_0 */
  /* Store raw power (re²+im²) — no sqrt, no log.
   * Compression to log-like display range is done by pwr_compress() in sdr_ui.c
   * at render time (~13 fps × SPEC_W px) rather than here (~94 fps × 512 bins). */
  const uint16_t n = half_n;
  const uint16_t h = n / 2U;
  *peak_db = 0.0f;
  /* fftshift: negative half buf[h..n-1] → mag_db[0..h-1] */
  for (uint16_t i = 0U; i < h; i++)
  {
    float pwr = buf[h+i].re * buf[h+i].re + buf[h+i].im * buf[h+i].im;
    mag_db[i] = pwr;
    if (pwr > *peak_db) { *peak_db = pwr; }
  }
  /* positive half buf[0..h-1] → mag_db[h..n-1] */
  for (uint16_t i = 0U; i < h; i++)
  {
    float pwr = buf[i].re * buf[i].re + buf[i].im * buf[i].im;
    mag_db[h+i] = pwr;
    if (pwr > *peak_db) { *peak_db = pwr; }
  }
  /* USER CODE END FFT_ComputeMag_0 */
}

/* ── Display FFT averaging ──────────────────────────────────────────────────
 * At ±24 kHz there are 94 FFTs a second and 10–13 drawn frames: showing only
 * the latest one hid most of the signal and made the noise jump.  Runs in the
 * main loop, like DSP_Process and both readers.  Not used in TX. */
#define FFT_AVG_MAX  16U    /* nobody reads (menu open): start over, stay recent */
static float    s_fft_avg[DSP_AVG_COUNT][DSP_FFT_SIZE] CACHED_RAM;
static uint16_t s_fft_avg_n [DSP_AVG_COUNT];   /* 0 = holds a finished mean */
static uint32_t s_fft_avg_centre[DSP_AVG_COUNT];
static uint32_t s_fft_centre;

static bool     s_fft_tx;       /* fft_buf is being filled from the modulator */

void DSP_SetDisplayCentre(uint32_t hz) { s_fft_centre = hz; }

/* No FFT across a T/R change: one with samples of both put the last of the over
 * on the RX waterfall. */
static void fft_source(DSP_State_t *dsp, bool tx)
{
  if (s_fft_tx == tx) return;
  s_fft_tx              = tx;
  dsp->fft_fill         = 0U;
  dsp->fft_ready        = false;
  dsp->spec_decim_flush = tx ? 0U : 2U;
  memset(s_fft_avg_n, 0, sizeof(s_fft_avg_n));
}

static void fft_avg_add(const float *pwr)
{
  for (uint32_t k = 0U; k < DSP_AVG_COUNT; k++) {
    float *a = s_fft_avg[k];
    /* A retune starts over too: a mean across it would show both tunings. */
    if (s_fft_avg_n[k] >= FFT_AVG_MAX || s_fft_avg_centre[k] != s_fft_centre) s_fft_avg_n[k] = 0U;
    s_fft_avg_centre[k] = s_fft_centre;
    if (s_fft_avg_n[k] == 0U) memcpy(a, pwr, sizeof(s_fft_avg[0]));
    else for (uint32_t i = 0U; i < DSP_FFT_SIZE; i++) a[i] += pwr[i];
    s_fft_avg_n[k]++;
  }
}

const float *DSP_TakeFftAvg(DSP_FftAvg_t who, uint32_t *centre_hz)
{
  float   *a = s_fft_avg[who];
  uint16_t n = s_fft_avg_n[who];
  if (n > 1U) {
    float g = 1.0f / (float)n;
    for (uint32_t i = 0U; i < DSP_FFT_SIZE; i++) a[i] *= g;
  }
  *centre_hz = s_fft_avg_centre[who];
  s_fft_avg_n[who] = 0U;      /* no new FFT until the next call: same mean again */
  return a;
}

/* ============================================================
 *  Demodulators
 * ============================================================ */
float Demod_AM(float i, float q)
{
  /* USER CODE BEGIN Demod_AM_0 */
  return sqrtf(i * i + q * q);
  /* USER CODE END Demod_AM_0 */
}

float Demod_FM(FM_Demod_t *fm, float i, float q)
{
  /* USER CODE BEGIN Demod_FM_0 */
  float re = i * fm->prev_re + q * fm->prev_im;
  float im = q * fm->prev_re - i * fm->prev_im;
  fm->prev_re = i;
  fm->prev_im = q;
  /* scale (set in DSP_Init) = -fs/(2π·FM_RX_DEV_FS_HZ):
   *   sign  — hardware QSD gives Q=-sin (baseband exp(-jωt)), so atan2 yields
   *           -Δφ; negation restores true frequency polarity (FSK data safe).
   *   magnitude — ±FM_RX_DEV_FS_HZ deviation → ±1.0 audio makeup gain,
   *           since AGC is bypassed in FM. */
  float d = atan2f(im, re) * fm->scale;
  float y = fm->de_emph.b0 * d - fm->de_emph.a1 * fm->de_emph.y1;
  fm->de_emph.y1 = y;
  return y;
  /* USER CODE END Demod_FM_0 */
}

/* Both functions receive hq = Hilbert{-Q} (Q negated before Hilbert call).
 * Hardware QSD outputs Q=-sin for +f; negation restores +sin convention.
 * For a USB signal  (+f): H{-Q}=H{+sin}=−cos=−I → (I−(−I))×0.5 = I  ✓, LSB = 0 ✓
 * For an LSB signal (−f): H{-Q}=H{−sin}=+cos=+I → (I−(+I))×0.5 = 0  ✓, LSB = I ✓ */
float Demod_USB(float i, float hq) { return (i - hq) * 0.5f; }
float Demod_LSB(float i, float hq) { return (i + hq) * 0.5f; }

/* Mute until the filters have filled; the narrow CW filter takes longest. */
static void rx_soft_start(DSP_State_t *dsp)
{
  dsp->rx_soft = (uint16_t)(RX_SOFT_MUTE + RX_SOFT_RAMP
                 + (dsp->cw_narrow ? (uint32_t)s_cwn.half * CWN_DECIM : 0U));
}

/* Empty every RX filter and start the AGC from zero. */
static void rx_flush(DSP_State_t *dsp)
{
  ChanFilter_Reset(&dsp->chan);
  CwNarrow_Reset();

  /* DC blockers: no residue from the previous mode */
  IIR_DCBlock_Init(&dsp->dc_postmix_i);
  IIR_DCBlock_Init(&dsp->dc_postmix_q);
  IIR_DCBlock_Init(&dsp->dc_block_audio);

  dsp->fm.prev_re    = 0.0f;
  dsp->fm.prev_im    = 0.0f;
  dsp->fm.de_emph.y1 = 0.0f;

  memset(dsp->fir_audio.buf, 0, sizeof(dsp->fir_audio.buf));
  dsp->fir_audio.idx = 0U;

  memset(dsp->rx_hilbert.buf, 0, sizeof(dsp->rx_hilbert.buf));
  dsp->rx_hilbert.idx = 0U;
  memset(dsp->rx_i_delay, 0, sizeof(dsp->rx_i_delay));
  dsp->rx_delay_idx   = 0U;

  IIR_Biquad_t *bq[3] = { &dsp->notch, &dsp->bass_shelf, &dsp->treble_shelf };
  for (uint32_t k = 0U; k < 3U; k++)
    bq[k]->x1 = bq[k]->x2 = bq[k]->y1 = bq[k]->y2 = 0.0f;

  dsp->agc.level      = 0.0f;
  dsp->agc.env_smooth = 0.0f;
  dsp->agc.gain       = 1.0f;
  dsp->agc.hang_timer = 0U;
  dsp->agc.prev_level = 0.0f;
  dsp->agc.drate      = 0.0f;

  if (!isfinite(dsp->rx_last)) dsp->rx_last = 0.0f;
  rx_soft_start(dsp);
}

/* New frequency without a jump of the phase, so tuning does not click. */
static void nco_retune(NCO_t *nco, int32_t freq_hz, uint32_t sample_rate)
{
  nco->phase_inc = (uint32_t)((int64_t)freq_hz * (int64_t)4294967296LL / (int64_t)sample_rate);
}

/* A positive NCO frequency moves signals up (see DSP_SetFrequency). */
static void rx_retune(DSP_State_t *dsp)
{
  uint32_t sr = dsp->sample_rate ? dsp->sample_rate : 48000U;
  nco_retune(&dsp->nco_if,   -(dsp->tune_hz + dsp->pb_centre_hz), sr);
  nco_retune(&dsp->nco_post, dsp->pb_centre_hz, sr);
}

/* Channel filter for dsp->mode, bw_hz, lo_cut_hz and pb_shift_hz.
 * CW: bw_hz is the full passband width centred on the tuned signal at dial ±
 * pitch, so the one-sided LPF cutoff is half
 * of it; below 500 Hz the narrow filter behind it sets the width.  AM: bw_hz is
 * the full RF bandwidth centred on the carrier (TS-2000 FW semantics — FW6000 =
 * ±3 kHz sidebands), so the cutoff is likewise half; FM the same.  SSB/DIGI: the sideband is
 * selected in the phasing demod, so without a lower edge the filter stays
 * centred on the carrier and the cutoff equals the audio bandwidth; with one
 * (low cut, IF shift) the filter covers lo..hi of the wanted sideband only. */
static void chan_set_width(DSP_State_t *dsp)
{
  uint32_t sr  = dsp->sample_rate ? dsp->sample_rate : 48000U;
  bool  narrow = (dsp->mode == MODE_CW) && (dsp->bw_hz < 499.5f);
  float cutoff = dsp->bw_hz;
  int32_t centre = dsp->pb_shift_hz;
  switch (dsp->mode)
  {
    case MODE_CW:
      centre += dsp->cw_reverse ? -(int32_t)dsp->cw_pitch_hz : (int32_t)dsp->cw_pitch_hz;
      cutoff *= 0.5f;
      break;
    case MODE_AM:
    case MODE_FM:
      cutoff *= 0.5f;
      break;
    case MODE_USB:
    case MODE_LSB:
    case MODE_DIGU:
    case MODE_DIGL: {
      int32_t side = (dsp->mode == MODE_LSB || dsp->mode == MODE_DIGL) ? -1 : 1;
      int32_t hi = (int32_t)dsp->bw_hz + side * dsp->pb_shift_hz;
      int32_t lo = dsp->lo_cut_hz      + side * dsp->pb_shift_hz;
      if (hi < 100)      hi = 100;
      if (lo > hi - 100) lo = hi - 100;
      if (lo > 0) { centre = side * ((lo + hi) / 2); cutoff = (float)(hi - lo) * 0.5f; }
      else        { centre = 0;                      cutoff = (float)hi; }
      break;
    }
    default:
      break;
  }
  dsp->pb_centre_hz = centre;
  rx_retune(dsp);
  if (narrow) {
    CwNarrow_SetBW(dsp->bw_hz, sr);
    if (!dsp->cw_narrow) CwNarrow_Reset();
    cutoff = CWN_CHAN_HZ;
  }
  dsp->cw_narrow = narrow;
  ChanFilter_SetCutoff(&dsp->chan, cutoff / (float)sr);
}

/* ============================================================
 *  DSP Engine – init / config
 * ============================================================ */
void DSP_Init(DSP_State_t *dsp, uint32_t sample_rate)
{
  /* USER CODE BEGIN DSP_Init_0 */
  memset(dsp, 0, sizeof(DSP_State_t));
  dsp->mode        = MODE_AM;
  dsp->sample_rate = sample_rate;

  /* Build NCO LUT once (shared across all DSP instances via static) */
  if (!s_nco_lut_init) {
    for (uint32_t i = 0U; i < NCO_LUT_SIZE; i++)
      s_nco_sin_lut[i] = sinf(DSP_TWO_PI * (float)i / (float)NCO_LUT_SIZE);
    s_nco_lut_init = 1U;
  }

#ifndef SDR_USE_CMSIS_FFT
  if (!s_fft_tw_init) {
    for (uint16_t k = 0U; k < (DSP_FFT_SIZE / 2U); k++) {
      float ang = -DSP_TWO_PI * (float)k / (float)DSP_FFT_SIZE;
      s_fft_tw_cos[k] = cosf(ang);
      s_fft_tw_sin[k] = sinf(ang);
    }
    s_fft_tw_init = 1U;
  }
#endif

  NCO_SetFrequency(&dsp->nco,    0, sample_rate);
  NCO_SetFrequency(&dsp->nco_if, 0, sample_rate);
  NCO_SetFrequency(&dsp->nco_post, 0, sample_rate);
  dsp->cw_pitch_hz = 700U;

  float bw = 6000.0f / (float)sample_rate;
  ChanFilter_Reset(&dsp->chan);
  ChanFilter_SetCutoff(&dsp->chan, bw);
  FIR_Init_LPF(&dsp->fir_audio, 4000.0f / (float)sample_rate, 63U);
  memset(&s_cwn, 0, sizeof(s_cwn));            /* .cached_ram is not cleared at boot */

  IIR_DCBlock_Init(&dsp->dc_block_audio);
  IIR_DCBlock_Init(&dsp->dc_postmix_i);
  IIR_DCBlock_Init(&dsp->dc_postmix_q);

  /* IQ correction: identity until DSP_SetIQCorr() is called */
  dsp->iq_g_inv = 1.0f;
  dsp->iq_p     = 0.0f;

  /* Static DC offset: 0 until DSP_SetDCOffset() is called */
  dsp->dc_i_static       = 0.0f;
  dsp->dc_q_static       = 0.0f;
  dsp->cal_meas.mode     = DSP_CAL_IDLE;
  dsp->cal_meas.done     = false;

  AGC_Init(&dsp->agc, sample_rate);
  FFT_Hann_Window(dsp->fft_window, DSP_FFT_SIZE);
  memset(s_fft_avg,   0, sizeof(s_fft_avg));   /* .cached_ram is not cleared at boot */
  memset(s_fft_avg_n, 0, sizeof(s_fft_avg_n));

  for (int s = 0; s < 3; s++) {
    FIR_Init_LPF(&dsp->spec_dec_i[s], 0.25f, 31U);
    FIR_Init_LPF(&dsp->spec_dec_q[s], 0.25f, 31U);
    dsp->spec_decim_cnt[s] = 0U;
  }
  dsp->spec_decim       = 1U;
  dsp->spec_decim_flush = 0U;

  {
    float de_fc          = 2122.0f / (float)sample_rate;
    dsp->fm.de_emph.b0   = 1.0f - expf(-DSP_TWO_PI * de_fc);
    dsp->fm.de_emph.a1   = -(1.0f - dsp->fm.de_emph.b0);
    dsp->fm.de_emph.y1   = 0.0f;
    dsp->fm.prev_re      = 0.0f;
    dsp->fm.prev_im      = 0.0f;
    /* Polarity fix + makeup gain — see Demod_FM */
    dsp->fm.scale        = -(float)sample_rate / (DSP_TWO_PI * FM_RX_DEV_FS_HZ);
    /* TX pre-emphasis = exact inverse of the RX de-emphasis one-pole:
     * H⁻¹(z) = (1 - (1-b0)·z⁻¹)/b0 — TX→RX audio round trip is flat. */
    dsp->tx.fm_pre_k     = 1.0f - dsp->fm.de_emph.b0;
    dsp->tx.fm_pre_gain  = 1.0f / dsp->fm.de_emph.b0;
  }

  Hilbert_Init(&dsp->rx_hilbert);
  memset(dsp->rx_i_delay, 0, sizeof(dsp->rx_i_delay));
  dsp->rx_delay_idx = 0U;

  Hilbert_Init(&s_tx_hilbert);
  memset(&s_tx_lpf, 0, sizeof(s_tx_lpf));
  dsp->tx.if_phase_acc = 0U;
  dsp->tx.fm_phase_acc = 0U;
  dsp->tx.fm_pre_x1    = 0.0f;
  /* Full-scale audio (±1.0) → NCO increment for ±FM_TX_DEV_HZ deviation */
  dsp->tx.fm_dev_scale = FM_TX_DEV_HZ * 4294967296.0f / (float)sample_rate;
  dsp->tx.drive_gain   = 0.0f;
  dsp->tx.drive_smooth = 0.0f;
  dsp->tx.alc_gr_min   = 1.0f;
  dsp->tx.alc_gain     = 1.0f;
  dsp->tx.ext_alc_gain = 1.0f;
  dsp->tx.clip_count   = 0U;
  dsp->tx.cw_phase_acc    = 0;
  dsp->tx.cw_bfo_inc      = (uint32_t)((int64_t)700 * (int64_t)4294967296LL / (int64_t)sample_rate);
  dsp->tx.cw_env_pos      = 0.0f;
  dsp->tx.audio_gain   = 1.0f;
  dsp->tx.tx_lp_hz     = 2800.0f;
  dsp->tx.tx_hp_hz     = 200.0f;
  lpf255_coeffs(s_tx_lpf.coeff, 2800.0f / (float)sample_rate);
  IIR_DCBlock_Init(&dsp->tx.dc_block);
  IIR_HP1_Init(&dsp->tx.hp_audio, 200.0f, sample_rate);
  dsp->tx.comp_env    = 0.0f;
  dsp->tx.comp_attack = expf(-1.0f / (0.001f * (float)sample_rate)); /* 1 ms  */
  dsp->tx.comp_decay  = expf(-1.0f / (0.050f * (float)sample_rate)); /* 50 ms */
  DSP_SetTxIQCorr(dsp, 0, 0);   /* identity until per-band cal is loaded */

  CWEnv_Init(&dsp->cw_env, sample_rate);

  dsp->signal_power_db      = -120.0f;
  dsp->squelch_threshold_db = -200.0f;
  dsp->squelch_open         = true;
  dsp->notch_on = false;
  dsp->notch_hz = 1000.0f;
  Notch_Init(&dsp->notch, 1000.0f, sample_rate);
  DSP_SetTone(dsp, 0, 0);   /* flat by default */
  dsp->rx_volume_scale = 1.0f;
  /* USER CODE END DSP_Init_0 */
}

void DSP_SetFrequency(DSP_State_t *dsp, uint32_t lo_offset_hz, uint32_t sample_rate)
{
  /* USER CODE BEGIN DSP_SetFrequency_0 */
  /* LO = VFO + lo_offset_hz, so the wanted signal sits lo_offset_hz BELOW the LO.
   * The QSD gives Q = -sin above the LO, i.e. exp(+j·ω·t) below it, and
   * NCO_Step applies exp(−j·ω·t): NCO at +lo_offset_hz brings it to 0.
   * Same convention as the marker (−offset for a signal ABOVE the LO).  Until
   * 2026-12-29 this was negative: AM received 2 x offset above the dial. */
  NCO_SetFrequency(&dsp->nco, (int32_t)lo_offset_hz, sample_rate);
  /* USER CODE END DSP_SetFrequency_0 */
}

/* sq=0 → disabled; sq=1-100 → threshold -70 to 0 dBFS (S1 to clipping) */
void DSP_SetSquelch(DSP_State_t *dsp, uint8_t sq)
{
  if (sq == 0U) {
    dsp->squelch_threshold_db = -200.0f;
    dsp->squelch_open         = true;
  } else {
    dsp->squelch_threshold_db = -70.0f + (float)(sq - 1U) * (70.0f / 99.0f);
  }
}

/* tune_hz: listening frequency minus the tuned centre (marker, RIT), + = up.
 * lo_cut_hz: lower audio edge in SSB/DIGI.  shift_hz: moves the filter only. */
void DSP_SetTuning(DSP_State_t *dsp, int32_t tune_hz, int32_t lo_cut_hz, int32_t shift_hz)
{
  dsp->tune_hz = tune_hz;
  if (lo_cut_hz != dsp->lo_cut_hz || shift_hz != dsp->pb_shift_hz) {
    dsp->lo_cut_hz   = lo_cut_hz;
    dsp->pb_shift_hz = shift_hz;
    chan_set_width(dsp);
  } else {
    rx_retune(dsp);
  }
}

void DSP_SetMode(DSP_State_t *dsp, SDR_Mode_t mode, uint32_t sample_rate)
{
  /* USER CODE BEGIN DSP_SetMode_0 */
  dsp->mode        = mode;
  dsp->sample_rate = sample_rate;

  /* Reset compressor when entering a voice mode from a digital mode so it
   * re-tracks from zero rather than inheriting the settled tone level. */
  if (mode != MODE_DIGU && mode != MODE_DIGL)
    dsp->tx.comp_env = 0.0f;

  float mode_bw_hz;
  switch (mode)
  {
    case MODE_AM:     mode_bw_hz = 6000.0f;  break;
    case MODE_FM:     mode_bw_hz = 15000.0f; break;
    case MODE_USB:
    case MODE_LSB:
    case MODE_DIGU:
    case MODE_DIGL:   mode_bw_hz = 3000.0f;  break;
    case MODE_CW:     mode_bw_hz = 500.0f;   break;
    default:          mode_bw_hz = 4000.0f;  break;
  }
  /* Never overwrite a caller-set bw_hz — only seed it on first init (bw_hz==0).
   * The caller is responsible for calling DSP_SetBW() with the desired BW after
   * this function; that is the sole place that updates dsp->bw_hz. */
  if (dsp->bw_hz <= 0.0f) dsp->bw_hz = mode_bw_hz;

  chan_set_width(dsp);

  /* Reset TX FM modulator: pre-emphasis state and NCO phase (phase itself is
   * arbitrary, but a defined start keeps loopback tests deterministic) */
  dsp->tx.fm_phase_acc = 0U;
  dsp->tx.fm_pre_x1    = 0.0f;

  /* Per-mode audio LPF cutoff: CW audio now sits at pitch ± bw/2 (up to
   * 900 + 250 = 1150 Hz), so use 1.5 kHz — selectivity is provided by the
   * pitch-centred IF LPF, this only trims wideband noise.  Fixed (not
   * pitch-coupled) so pitch changes never re-init/flush this FIR mid-RX.
   * All other modes use 4 kHz (63 taps: −0.5 dB at 3 kHz). */
  {
    float audio_lp_hz = (mode == MODE_CW) ? 1500.0f : 4000.0f;
    FIR_Init_LPF(&dsp->fir_audio, audio_lp_hz / (float)sample_rate, 63U);
  }

  /* Nothing of the previous mode may leak into this one.  AGC bypass and
   * timing constants are set by AGC_SetMode() after this call. */
  rx_flush(dsp);

  /* Reset CW keying envelope so the decoder starts fresh after a mode change.
   * floor_sq restarts HIGH and settles down (20 ms fall) so keyed stays 0
   * while it converges — silent entry instead of a garbage burst. */
  dsp->cw_env.env_sq   = 0.0f;
  dsp->cw_env.floor_sq = 1.0f;
  dsp->cw_env.keyed    = 0U;
  dsp->cw_env.dbn_ctr  = 0U;
  dsp->cw_env.edge_rd  = dsp->cw_env.edge_wr;  /* drop queued edges */
  /* USER CODE END DSP_SetMode_0 */
}

void DSP_SetBW(DSP_State_t *dsp, float bw_hz)
{
  float min_hz = (dsp->mode == MODE_CW) ? 50.0f : 100.0f;
  if (bw_hz < min_hz)   bw_hz = min_hz;
  if (bw_hz > 24000.0f) bw_hz = 24000.0f;
  dsp->bw_hz = bw_hz;
  chan_set_width(dsp);
  if (dsp->rx_soft > RX_SOFT_RAMP) rx_soft_start(dsp);   /* set together with the mode */
}

void DSP_SetNotch(DSP_State_t *dsp, bool on, float hz)
{
  if (hz < 100.0f)  hz = 100.0f;
  if (hz > 4000.0f) hz = 4000.0f;
  dsp->notch_on = on;
  dsp->notch_hz = hz;
  uint32_t sr = dsp->sample_rate ? dsp->sample_rate : 48000U;
  Notch_Init(&dsp->notch, hz, sr);
}

void DSP_SetTxPassband(DSP_State_t *dsp, float hp_hz, float lp_hz)
{
  if (hp_hz < 100.0f) hp_hz = 100.0f;
  if (hp_hz > 500.0f) hp_hz = 500.0f;
  if (lp_hz < 2000.0f) lp_hz = 2000.0f;
  if (lp_hz > 4000.0f) lp_hz = 4000.0f;
  dsp->tx.tx_hp_hz = hp_hz;
  dsp->tx.tx_lp_hz = lp_hz;
  uint32_t sr = dsp->sample_rate ? dsp->sample_rate : 48000U;
  IIR_HP1_Init(&dsp->tx.hp_audio, hp_hz, sr);
  lpf255_coeffs(s_tx_lpf.coeff, lp_hz / (float)sr);
}

/* ── CW pitch / reverse / sidetone ─────────────────────────────────────────
 * Pitch drives (a) the TX carrier/sidetone NCO and (b) the place of the RX
 * passband (chan_set_width). */

void DSP_SetCWPitch(DSP_State_t *dsp, uint16_t pitch_hz, uint32_t sample_rate)
{
  if (pitch_hz < 300U) pitch_hz = 300U;
  if (pitch_hz > 900U) pitch_hz = 900U;
  uint32_t inc = (uint32_t)((int64_t)pitch_hz * (int64_t)4294967296LL / (int64_t)sample_rate);
  dsp->tx.cw_bfo_inc = inc;
  dsp->cw_pitch_hz   = pitch_hz;
  if (dsp->mode == MODE_CW) chan_set_width(dsp);
}

void DSP_SetCWReverse(DSP_State_t *dsp, bool reverse)
{
  dsp->cw_reverse = reverse;
  if (dsp->mode == MODE_CW) chan_set_width(dsp);
}

/* ── Static DC offset ───────────────────────────────────────────────────────
 * Call after loading cal from flash.  dc_i / dc_q are in ADC count units
 * (same units as the int32_t dc_i_offset stored in Flash_Settings_t). */
void DSP_SetDCOffset(DSP_State_t *dsp, int32_t dc_i, int32_t dc_q)
{
  dsp->dc_i_static = (float)dc_i;
  dsp->dc_q_static = (float)dc_q;
}

/* ── Spectrum decimation ────────────────────────────────────────────────────
 * factor: 1=±24kHz (pass-through), 2=±12kHz, 4=±6kHz, 8=±3kHz.
 * Resets filter delay lines and discards the first 2 FFT frames so the
 * display doesn't show transient artefacts while the FIRs settle. */
void DSP_SetSpecDecim(DSP_State_t *dsp, uint8_t factor)
{
  if (factor != 2U && factor != 4U && factor != 8U) factor = 1U;
  dsp->spec_decim = factor;
  for (int s = 0; s < 3; s++) {
    memset(dsp->spec_dec_i[s].buf, 0, sizeof(dsp->spec_dec_i[s].buf));
    memset(dsp->spec_dec_q[s].buf, 0, sizeof(dsp->spec_dec_q[s].buf));
    dsp->spec_dec_i[s].idx  = 0U;
    dsp->spec_dec_q[s].idx  = 0U;
    dsp->spec_decim_cnt[s]  = 0U;
  }
  dsp->fft_fill         = 0U;
  dsp->spec_decim_flush = 2U;
  memset(s_fft_avg_n, 0, sizeof(s_fft_avg_n));
}

/* ── Cal measurement ────────────────────────────────────────────────────────
 * DSP_CalStart: arm accumulator (DSP fills it from ISR context).
 * DSP_CalPoll : returns true + copies result when measurement is complete.
 *              Clears cal_meas.mode so DSP stops accumulating after poll. */
void DSP_CalStart(DSP_State_t *dsp, DSP_CalMode_t mode, uint32_t n_samples)
{
  dsp->cal_meas.mode     = DSP_CAL_IDLE;  /* disarm first */
  dsp->cal_meas.n_target = n_samples;
  dsp->cal_meas.n_count  = 0U;
  dsp->cal_meas.acc_i    = 0.0f;
  dsp->cal_meas.acc_q    = 0.0f;
  dsp->cal_meas.acc_ii   = 0.0f;
  dsp->cal_meas.acc_qq   = 0.0f;
  dsp->cal_meas.acc_iq   = 0.0f;
  dsp->cal_meas.done     = false;
  __DMB();
  dsp->cal_meas.mode     = mode;  /* arm: DSP begins accumulating next call */
}

bool DSP_CalPoll(DSP_State_t *dsp, DSP_CalMeas_t *out)
{
  if (!dsp->cal_meas.done) return false;
  __DMB();
  if (out) *out = dsp->cal_meas;
  dsp->cal_meas.mode = DSP_CAL_IDLE;
  return true;
}

/* Load IQ calibration values into DSP state.
 * gain_millis: Q amplitude error × 1000  (-50 → Q is 5% weak, +50 → Q is 5% strong)
 * phase_mrad : phase error in milliradians (-50..+50, ≈ ±2.9°)
 * Transparent when both are zero (identity correction). */
void DSP_SetIQCorr(DSP_State_t *dsp, int16_t gain_millis, int16_t phase_mrad)
{
  /* USER CODE BEGIN DSP_SetIQCorr_0 */
  float g      = (float)gain_millis * 0.001f;    /* fractional gain error  */
  float p      = (float)phase_mrad  * 0.001f;    /* phase error, radians   */
  dsp->iq_g_inv = 1.0f / (1.0f + g);             /* Q amplitude correction */
  dsp->iq_p     = p;                              /* Q phase correction     */
  /* USER CODE END DSP_SetIQCorr_0 */
}

/* Load TX (QSE) IQ pre-correction.  The QSE's I/Q paths (DAC channels,
 * OPA4350 bias stages, mux timing) never match exactly, so a pure +f tone
 * also leaks an image at −f (opposite sideband).  Pre-distorting Q with the
 * inverse imbalance cancels it at the mixer output:
 *   Q' = (1 + gain)·Q + phase·I
 * gain_millis: ×0.001 (-100..+100 → ±10 %), phase_mrad: -100..+100 (≈ ±5.7°).
 * Signs are hardware-dependent — the user nulls the image empirically. */
void DSP_SetTxIQCorr(DSP_State_t *dsp, int16_t gain_millis, int16_t phase_mrad)
{
  dsp->tx.iq_q_gain = 1.0f + (float)gain_millis * 0.001f;
  dsp->tx.iq_q_xi   = (float)phase_mrad * 0.001f;
}

void DSP_TakeAdcLevel(DSP_State_t *dsp, DSP_AdcLevel_t *out)
{
  *out = dsp->adc_lvl;
  dsp->adc_lvl = (DSP_AdcLevel_t){ 0 };
}

/* ============================================================
 *  DSP_Process – RX demodulation pipeline
 *
 *  iq_in[]  : int32 interleaved [I0,Q0, I1,Q1, ...]
 *             SAI DMA format: 16-bit sample right-justified in bits[15:0] (RX).
 *             Read: (int16_t)(uint16_t)word
 *
 *  audio_out[]: int32 stereo [L0,R0, L1,R1, ...]
 *             SAI TX non-pack: 16-bit data right-justified in bits[15:0].
 *             Write: (int32_t)(int16_t)sample
 * ============================================================ */
#if LCD_SHOT_ENABLE
volatile int32_t g_lcd_shot_tone_hz  = 0;   /* offset from the LO, Hz */
volatile int32_t g_lcd_shot_tone_amp = 0;   /* ADC counts, 0 = off, < 0 = added to the ADC */
#endif

/* One decimate-by-2 stage; the output is computed only for the kept phase. */
static inline void spec_decimate(DSP_State_t *dsp, uint32_t s,
                                 float *i, float *q, bool *emit)
{
  dsp->spec_decim_cnt[s]++;
  *emit = (dsp->spec_decim_cnt[s] & 1U) == 0U;
  if (*emit) {
    *i = FIR_Process(&dsp->spec_dec_i[s], *i);
    *q = FIR_Process(&dsp->spec_dec_q[s], *q);
  } else {
    FIR_Push(&dsp->spec_dec_i[s], *i);
    FIR_Push(&dsp->spec_dec_q[s], *q);
  }
}

void DSP_Process(DSP_State_t *dsp,
                  const int32_t *iq_in,
                  int32_t       *audio_out,
                  uint32_t       len)
{
  /* USER CODE BEGIN DSP_Process_0 */
  fft_source(dsp, false);
  float power_acc = 0.0f;
  int32_t  adc_peak = 0;                  /* raw level for the RF AGC / OVL tag */
  uint32_t adc_hot = 0U, adc_clip = 0U;

  /* AGC NaN/Inf recovery — once per block, not per sample.  A single bad
   * float from any upstream stage (diverged adaptive filter, IIR overflow)
   * would otherwise latch env_smooth/level at NaN forever
   * (0.9·NaN + anything = NaN) and mute audio until reboot: AGC_SetMode /
   * AGC_SetSpeed never reset these fields, so nothing else recovers them. */
  if (!isfinite(dsp->agc.level) || !isfinite(dsp->agc.env_smooth) ||
      !isfinite(dsp->agc.gain)) {
    rx_flush(dsp);                 /* the bad value may still be in a filter */
    lms_reset(&dsp->nr);
    lms_reset(&dsp->bc);
    NRSpec_Reset();
    dbg_agc_nan_resets++;
  }

  for (uint32_t n = 0U; n < len; n++)
  {
    /* ── 1. Read: SAI RX stores 16-bit data right-justified in bits[15:0].
     *           (STM32H7 SAI: DataSize < SlotSize → RX right-justified, TX left-justified)
     *           Standard IQ convention: Q = +sin(2πft) for a signal at +f (USB side). */
    int16_t adc_i = (int16_t)(uint16_t)iq_in[n * 2U + 0U];
    int16_t adc_q = (int16_t)(uint16_t)iq_in[n * 2U + 1U];
#if LCD_SHOT_ENABLE
    if (g_lcd_shot_tone_amp != 0) {      /* test tone instead of the ADC (SWD) */
      static uint32_t ph = 0U;
      ph += (uint32_t)(int32_t)((int64_t)g_lcd_shot_tone_hz * 4294967296LL / 48000);
      float a = (float)ph * (DSP_TWO_PI * DSP_INV_4G);
      float amp = (float)g_lcd_shot_tone_amp, bi = 0.0f, bq = 0.0f;
      if (amp < 0.0f) { amp = -amp; bi = (float)adc_i; bq = (float)adc_q; }
      bi += amp * cosf(a);
      bq -= amp * sinf(a);                /* QSD: Q = -sin */
      adc_i = (int16_t)fmaxf(-32768.0f, fminf(32767.0f, bi));
      adc_q = (int16_t)fmaxf(-32768.0f, fminf(32767.0f, bq));
    }
#endif

    /* ── 1a. Raw ADC level, before any filter: a strong station anywhere in
     *        ±24 kHz overloads the ADC even when it is outside the passband. */
    {
      int32_t ai = (adc_i < 0) ? -(int32_t)adc_i : (int32_t)adc_i;
      int32_t aq = (adc_q < 0) ? -(int32_t)adc_q : (int32_t)adc_q;
      if (aq > ai) ai = aq;
      if (ai > adc_peak) adc_peak = ai;
      if (ai >= DSP_ADC_HOT_COUNTS) {
        adc_hot++;
        if (ai >= DSP_ADC_CLIP_COUNTS) adc_clip++;
      }
    }

    /* ── 1b. Cal: DC measurement — raw ADC counts before any processing.
     *         Accumulates the static ADC bias so auto_dc_cal can measure it. */
    if (dsp->cal_meas.mode == DSP_CAL_DC && !dsp->cal_meas.done) {
      dsp->cal_meas.acc_i += (float)adc_i;
      dsp->cal_meas.acc_q += (float)adc_q;
      if (++dsp->cal_meas.n_count >= dsp->cal_meas.n_target) {
        float cnt = (float)dsp->cal_meas.n_count;
        dsp->cal_meas.result_dc_i = dsp->cal_meas.acc_i / cnt;
        dsp->cal_meas.result_dc_q = dsp->cal_meas.acc_q / cnt;
        dsp->cal_meas.done = true;
      }
    }

    /* ── 1c. Static DC offset subtraction + normalize to ±1.0 */
    float raw_i = ((float)adc_i - dsp->dc_i_static) * DSP_INV_32767;
    float raw_q = ((float)adc_q - dsp->dc_q_static) * DSP_INV_32767;

    /* ── 2a. Cal: IQ mismatch measurement — pre-correction.
     *          Accumulates I²/Q²/I·Q to compute gain and phase imbalance.
     *          A real signal must be present for a meaningful result. */
    if (dsp->cal_meas.mode == DSP_CAL_IQ && !dsp->cal_meas.done) {
      dsp->cal_meas.acc_ii += raw_i * raw_i;
      dsp->cal_meas.acc_qq += raw_q * raw_q;
      dsp->cal_meas.acc_iq += raw_i * raw_q;
      if (++dsp->cal_meas.n_count >= dsp->cal_meas.n_target) {
        float cnt   = (float)dsp->cal_meas.n_count;
        float rms_i = sqrtf(dsp->cal_meas.acc_ii / cnt);
        float rms_q = sqrtf(dsp->cal_meas.acc_qq / cnt);
        float cross  = dsp->cal_meas.acc_iq / cnt;
        float denom  = rms_i * rms_q + 1e-10f;
        /* Gain error: (Q_rms / I_rms - 1) × 1000 */
        dsp->cal_meas.result_iq_gain  = (rms_q / (rms_i + 1e-10f) - 1.0f) * 1000.0f;
        /* Phase error: asin(E[I·Q] / (I_rms × Q_rms)) × 1000 (milliradians) */
        float pa = cross / denom;
        if (pa >  0.9999f) pa =  0.9999f;
        if (pa < -0.9999f) pa = -0.9999f;
        dsp->cal_meas.result_iq_phase = asinf(pa) * 1000.0f;
        dsp->cal_meas.done = true;
      }
    }

    /* ── 2b. IQ mismatch correction (Gram-Schmidt orthogonalization).
     *        Corrects QSD amplitude and phase imbalance to improve image rejection.
     *        Identity when iq_g_inv=1.0 and iq_p=0.0 (uncalibrated default).
     *        Must stay BEFORE the NCO: the QSD imbalance adds conj(z), and once
     *        the signal is rotated that term turns the opposite way, so a fixed
     *        Q' = a*Q + b*I no longer cancels it (it would add a second image).
     *        That matters in AM, where the NCO runs at AM_LOW_IF_HZ.
     *        Cost: 2 multiplies + 1 subtract per sample. */
    raw_q = (raw_q - dsp->iq_p * raw_i) * dsp->iq_g_inv;

    /* ── 3. NCO down-mix to baseband
     *       [mix_i]   [ cos  sin] [raw_i]
     *       [mix_q] = [-sin  cos] [raw_q]  (nco.sin_val is stored negated) */
    NCO_Step(&dsp->nco);
    float mix_i = raw_i * dsp->nco.cos_val - raw_q * dsp->nco.sin_val;
    float mix_q = raw_i * dsp->nco.sin_val + raw_q * dsp->nco.cos_val;

    /* ── 3b. NO post-mix IQ DC blocker here — keep this chain DC-transparent.
     *        The WM8731 ADC HPF already strips analog DC upstream, and the
     *        AM low-IF path (LO parked +AM_LOW_IF_HZ, see CSDR_RxLoOffset)
     *        lands the AM carrier at exactly 0 Hz *digital* after this mix:
     *        an IQ DC blocker here would eat the carrier and break envelope
     *        demodulation. */
    /* ── 3d. HF Noise Blanker — impulse detection + interpolating (soft) blank.
     *
     *  Placement rationale:
     *    • Full ±Fs/2 = ±24 kHz bandwidth here maximises impulse detectability.
     *    • AGC after the blank avoids hang-time pumping from blanked samples.
     *    • FFT receives the (already-repaired) delayed IQ; a 4/512-sample
     *      blank is ~0.8% duty and produces negligible spectral artefact.
     *
     *  Algorithm:
     *    floor_sq : IIR power estimate (α=0.9999 → τ≈208 ms at 48 kHz).
     *               Frozen during active blanking so spikes do not bias the floor.
     *    Trigger  : I²+Q² > floor_sq × threshold_ratio_sq → start blank window.
     *    Blank    : instead of zeroing, the blanked samples are linearly
     *               ramped between the last good sample before the impulse
     *               (anchor_i/q) and the first good sample after it. Since
     *               the "after" endpoint is not known until blank_width
     *               samples later, IQ is run through a small fixed
     *               NB_RING_LEN-sample delay line — the ramp is written
     *               into the ring before those slots are read back out, so
     *               downstream stages never see a raw zero or the endpoint
     *               guess is wrong. NB disabled = zero added latency.
     *
     *  CPU cost: ~0.15% at 48 kHz / 400 MHz (ring copy + occasional ramp fill).
     *  Disabled by default; enable via DSP_NB_Set() + g_sdr.nb_on flag. */
    if (dsp->nb.enabled) {
      if (dsp->nb.prime_ctr > 0U) {
        /* Delay line not yet full of real samples since enable — bypass
         * (no delay) while filling it so stale/garbage data is never output. */
        dsp->nb.ring_i[dsp->nb.widx] = mix_i;
        dsp->nb.ring_q[dsp->nb.widx] = mix_q;
        dsp->nb.widx = (uint8_t)((dsp->nb.widx + 1U) & (NB_RING_LEN - 1U));
        dsp->nb.prime_ctr--;
      } else {
        float nb_mag_sq = mix_i * mix_i + mix_q * mix_q;

        /* Update background floor only outside blanking window */
        if (dsp->nb.blank_ctr == 0U && !dsp->nb.awaiting_anchor) {
          dsp->nb.floor_sq = 0.9999f * dsp->nb.floor_sq
                           + 0.0001f * nb_mag_sq;
        }

        float nb_thr = dsp->nb.floor_sq * dsp->nb.threshold_ratio_sq;
        dsp->nb.current_threshold_sq = nb_thr;

        if (dsp->nb.awaiting_anchor) {
          /* This sample is the first good one after the impulse — the
           * "after" endpoint is now known, so retroactively fill the
           * blanked ring slots with a linear ramp anchor -> this sample. */
          uint8_t width = dsp->nb.blank_width;
          for (uint8_t k = 0U; k < width; k++) {
            float t   = (float)(k + 1U) / (float)(width + 1U);
            uint8_t pos = (uint8_t)((dsp->nb.blank_start_widx + k) & (NB_RING_LEN - 1U));
            dsp->nb.ring_i[pos] = dsp->nb.anchor_i + t * (mix_i - dsp->nb.anchor_i);
            dsp->nb.ring_q[pos] = dsp->nb.anchor_q + t * (mix_q - dsp->nb.anchor_q);
          }
          dsp->nb.awaiting_anchor = false;
        } else if (dsp->nb.blank_ctr == 0U && nb_mag_sq > nb_thr) {
          /* Trigger: start a new blank window on the rising edge of an impulse */
          dsp->nb.blank_ctr        = dsp->nb.blank_width;
          dsp->nb.blank_start_widx = dsp->nb.widx;
          uint8_t prev = (uint8_t)((dsp->nb.widx + NB_RING_LEN - 1U) & (NB_RING_LEN - 1U));
          dsp->nb.anchor_i = dsp->nb.ring_i[prev];
          dsp->nb.anchor_q = dsp->nb.ring_q[prev];
          dsp->nb.trig_count++;
          if (nb_mag_sq > dsp->nb.peak_mag_sq) {
            dsp->nb.peak_mag_sq = nb_mag_sq;
          }
        }

        /* Buffer this tick's raw sample (bad samples get ramp-repaired by
         * the awaiting_anchor branch above before their slot is ever read). */
        dsp->nb.ring_i[dsp->nb.widx] = mix_i;
        dsp->nb.ring_q[dsp->nb.widx] = mix_q;

        if (dsp->nb.blank_ctr > 0U) {
          dsp->nb.blank_ctr--;
          if (dsp->nb.blank_ctr == 0U) { dsp->nb.awaiting_anchor = true; }
        }

        dsp->nb.widx = (uint8_t)((dsp->nb.widx + 1U) & (NB_RING_LEN - 1U));

        /* Output = oldest ring slot → fixed NB_RING_LEN-sample delay */
        mix_i = dsp->nb.ring_i[dsp->nb.widx];
        mix_q = dsp->nb.ring_q[dsp->nb.widx];
      }
    }

    /* ── 4. FFT feed with optional decimation (spec bandscope).
     *       Tap point: after NB, before audio FIR.  Decimation factor set by
     *       DSP_SetSpecDecim() when the UI zoom level changes.
     *       decim=1 → pass-through (full ±24 kHz), =2/4/8 → ±12/6/3 kHz. */
    {
      float di = mix_i, dq = mix_q;
      bool  emit = true;

      if (dsp->spec_decim >= 2U) {
        spec_decimate(dsp, 0U, &di, &dq, &emit);
      }
      if (emit && dsp->spec_decim >= 4U) {
        spec_decimate(dsp, 1U, &di, &dq, &emit);
      }
      if (emit && dsp->spec_decim >= 8U) {
        spec_decimate(dsp, 2U, &di, &dq, &emit);
      }

      if (emit && dsp->fft_fill < DSP_FFT_SIZE) {
        float w = dsp->fft_window[dsp->fft_fill];
        dsp->fft_buf[dsp->fft_fill].re = di * w;
        dsp->fft_buf[dsp->fft_fill].im = dq * w;
        dsp->fft_fill++;
        if (dsp->fft_fill >= DSP_FFT_SIZE) {
          float peak;
          { uint32_t fft_t0 = DWT->CYCCNT;
            FFT_Precomp(dsp->fft_buf, DSP_FFT_SIZE);
            RuntimeDiag_FftReport((uint32_t)(DWT->CYCCNT - fft_t0)); }
          FFT_ComputeMag_dB(dsp->fft_buf, dsp->fft_mag_db, DSP_FFT_SIZE, &peak);
          if (dsp->spec_decim_flush > 0U) {
            dsp->spec_decim_flush--;
          } else {
            fft_avg_add(dsp->fft_mag_db);
            dsp->fft_ready = true;
            if (dsp->wf_lines < 255U) dsp->wf_lines++;
          }
          dsp->fft_fill = 0U;
        }
      }
    }

    /* ── 4b. Passband centre (marker, RIT, IF shift, low cut, CW pitch) to 0 Hz,
     *         after the FFT so the waterfall always centres on the VFO frequency. */
    NCO_Step(&dsp->nco_if);
    float shift_i = mix_i * dsp->nco_if.cos_val - mix_q * dsp->nco_if.sin_val;
    float shift_q = mix_i * dsp->nco_if.sin_val + mix_q * dsp->nco_if.cos_val;

    /* ── 5. FIR LPF I and Q (band-limit for demod) */
    float filt_i = shift_i, filt_q = shift_q;
    ChanFilter_Process(&dsp->chan, &filt_i, &filt_q);
    if (dsp->cw_narrow) CwNarrow_Process(&filt_i, &filt_q);

    /* ── 5b. S-meter: band-limited IQ power before AGC.
     *        filt_i²+filt_q² is the instantaneous complex baseband power,
     *        band-limited to the selected passband, independent of demod mode.
     *        Measuring post-AGC audio (as previously done) produced a nearly
     *        constant value (~AGC target²) regardless of signal strength. */
    float mag_sq = filt_i * filt_i + filt_q * filt_q;
    power_acc += mag_sq;

    /* ── 5c. CW keying envelope tap – pre-AGC, no BFO ripple, no sqrt.
     *        Asymmetric IIR on mag² + adaptive floor tracker.
     *        Keying uses a hysteresis comparator (ON above 10 dB over the
     *        floor, OFF below 6 dB) plus a 3 ms debounce so envelope ripple
     *        near the threshold cannot spray edges.  The floor rises only
     *        slowly (~6 s) while keyed — it must track the band noise, not
     *        learn the signal and erode the detection margin mid-dah.
     *        Accepted transitions are back-dated by the debounce length and
     *        queued in cw_env's edge ring, so CWDec_Update gets exact
     *        durations regardless of main-loop jitter.
     *        Only updated in CW mode to save cycles in other modes. */
    if (dsp->mode == MODE_CW) {
      float alpha = (mag_sq > dsp->cw_env.env_sq)
                    ? dsp->cw_env.alpha_r : dsp->cw_env.alpha_f;
      dsp->cw_env.env_sq = alpha * dsp->cw_env.env_sq
                           + (1.0f - alpha) * mag_sq;
      float fa = (dsp->cw_env.env_sq < dsp->cw_env.floor_sq)
                 ? dsp->cw_env.alpha_nd
                 : (dsp->cw_env.keyed ? dsp->cw_env.alpha_nk
                                      : dsp->cw_env.alpha_nu);
      dsp->cw_env.floor_sq = fa * dsp->cw_env.floor_sq
                             + (1.0f - fa) * dsp->cw_env.env_sq;
      dsp->cw_env.sample_clock++;
      float thr = dsp->cw_env.keyed ? 4.0f : 10.0f;   /* 6 dB / 10 dB */
      uint8_t raw = (dsp->cw_env.env_sq > dsp->cw_env.floor_sq * thr)
                    ? 1U : 0U;
      if (raw != dsp->cw_env.keyed) {
        if (++dsp->cw_env.dbn_ctr >= dsp->cw_env.dbn_len) {
          uint32_t t = (dsp->cw_env.sample_clock >= dsp->cw_env.dbn_len)
                       ? dsp->cw_env.sample_clock - dsp->cw_env.dbn_len : 0U;
          CWEnv_PushEdge(&dsp->cw_env, raw, t);
          dsp->cw_env.dbn_ctr = 0U;
        }
      } else {
        dsp->cw_env.dbn_ctr = 0U;
      }
    }

    /* ── 5d. Move the filtered passband back to where it was (nco_post), so the
     *        tone of a signal is its distance from the dial whatever the place
     *        of the filter.  AM needs no such thing: the envelope is the same.
     *        CW: residual LO/DC leakage sits at −pitch here — outside the LPF
     *        passband — and lands on 0 Hz audio after this shift, where the
     *        post-demod DC blocker (7b) removes it: it can never appear as
     *        a tone at the pitch frequency (the old envelope+BFO CW demod
     *        failure mode).  Taps 5b/5c above use |·|², which is invariant
     *        under this rotation, so they stay pre-shift. */
    if (dsp->pb_centre_hz != 0 && dsp->mode != MODE_AM) {
      NCO_Step(&dsp->nco_post);
      float cwr_i = filt_i * dsp->nco_post.cos_val - filt_q * dsp->nco_post.sin_val;
      float cwr_q = filt_i * dsp->nco_post.sin_val + filt_q * dsp->nco_post.cos_val;
      filt_i = cwr_i;
      filt_q = cwr_q;
    }

    /* ── 5e. Hilbert FIR on Q + matched I delay for USB/LSB phasing demod.
     *
     *  Demod_USB/LSB expect H{Q} (Hilbert-transformed Q) as second argument,
     *  not raw Q.  The Hilbert FIR has group delay = HILBERT_DELAY samples;
     *  I is delayed through a ring buffer of size (HILBERT_DELAY+1) to
     *  keep I and H{Q} time-aligned.
     *
     *  Only active in USB/LSB/CW modes to save computation.  The Hilbert FIR
     *  and delay buffer are reset in DSP_SetMode.
     *
     *  CW reuses the same phasing product detector as USB/LSB (picked via
     *  cw_reverse below) instead of an envelope detector with a reinserted
     *  BFO tone: any residual DC/LO-leakage in the baseband then behaves
     *  exactly as it does in SSB (stays near 0 Hz, removed by the ordinary
     *  post-demod DC blocker) instead of being frequency-shifted up into an
     *  audible, unblockable tone at the pitch frequency. */
    float filt_i_d = filt_i;   /* aligned I: delayed for USB/LSB/DIGU/DIGL/CW, direct otherwise */
    float filt_q_h = filt_q;   /* hq arg:    H{Q} for SSB/CW modes, raw Q for others             */
    if (dsp->mode == MODE_USB    || dsp->mode == MODE_LSB  ||
        dsp->mode == MODE_DIGU   || dsp->mode == MODE_DIGL ||
        dsp->mode == MODE_CW)
    {
      /* Hardware QSD produces Q = -sin for a signal at +f (USB side), i.e. the
       * complex baseband is exp(-jωt).  FFT_Precomp negates Im to fix the
       * mirrored spectrum display, but the demodulator works on raw filt_q.
       * Negate Q here so the Hilbert sees +sin convention that Demod_USB/LSB
       * expect: H{+sin}=-cos for USB, H{-sin}=+cos for LSB. */
      filt_q_h = Hilbert_Process(&dsp->rx_hilbert, -filt_q, NULL);
      /* Ring-buffer I delay: write current, read oldest */
      dsp->rx_i_delay[dsp->rx_delay_idx] = filt_i;
      uint16_t rd = (uint16_t)((dsp->rx_delay_idx + 1U) % (HILBERT_DELAY + 1U));
      filt_i_d     = dsp->rx_i_delay[rd];
      dsp->rx_delay_idx = rd;
    }

    /* ── 6. Demodulate */
    float audio;
    switch (dsp->mode)
    {
      case MODE_AM:   audio = Demod_AM(filt_i, filt_q);                          break;
      case MODE_FM:   audio = Demod_FM(&dsp->fm, filt_i, filt_q);               break;
      case MODE_USB:
      case MODE_DIGU: audio = Demod_USB(filt_i_d, filt_q_h);                    break;
      case MODE_LSB:
      case MODE_DIGL: audio = Demod_LSB(filt_i_d, filt_q_h);                    break;
      case MODE_CW:   audio = dsp->cw_reverse ? Demod_LSB(filt_i_d, filt_q_h)
                                               : Demod_USB(filt_i_d, filt_q_h); break;
      default:        audio = filt_i;                                             break;
    }

    /* ── 7. Audio LPF */
    audio = FIR_Process(&dsp->fir_audio, audio);

    /* ── 7b. Audio DC block – removes DC bias from AM envelope demodulation.
     *        Without this, AM demod (always-positive envelope) produces a DC
     *        signal that is inaudible through AC-coupled headphone outputs. */
    audio = IIR_DCBlock_Process(&dsp->dc_block_audio, audio);

    /* ── 7b2. FT8 decoder tap — post-demod/LPF/DC-block, pre-notch/NR/AGC so
     *         decode is independent of audio shaping, and pre-squelch (the
     *         squelch gate only zeroes audio_out).  Gate flag is owned by
     *         FT8_Poll; both run in CSDR_Loop context. */
    if (g_ft8_tap_enable)
      FT8_FeedAudio(audio);

    /* ── 7b3. RTTY decoder tap — same tap point and gating pattern as FT8
     *         above (post-demod/LPF/DC-block, pre-notch/NR/AGC/squelch).
     *         Gate flag is owned by CSDR_Loop; both run in main-loop
     *         context.  Cost when enabled ≈ 50 cycles/sample. */
    if (g_rtty_tap_enable)
      RTTY_FeedAudio(audio);

    /* ── 7c. Notch filter – narrow-band rejection before AGC */
    if (dsp->notch_on)
      audio = IIR_Biquad_Process(&dsp->notch, audio);

    /* ── 7c2. Beat canceller – LMS auto-notch, removes steady carriers so the
     *         NR stage below sees voice+noise only */
    if (dsp->bc.enabled) {
      float bc_pred;
      audio = lms_run(&dsp->bc, audio, &bc_pred);
    }

    /* ── 7d. Noise Reduction – NR1 LMS line enhancer / NR2 spectral Wiener */
    if (dsp->nr_mode == 1U) {
      float pred;
      (void)lms_run(&dsp->nr, audio, &pred);
      audio = audio + (pred - audio) * dsp->nr.wet;
    } else if (dsp->nr_mode == 2U) {
      audio = NRSpec_Process(audio);
    }

    /* ── 8. AGC */
    audio = AGC_Process(&dsp->agc, audio);

    /* ── 8b. RX tone control – bass/treble shelf, final tone shaping only.
     *        Placed after AGC so it never feeds back into level detection or
     *        squelch (signal_power_db is measured pre-AGC, step 5b above). */
    audio = IIR_Biquad_Process(&dsp->bass_shelf,   audio);
    audio = IIR_Biquad_Process(&dsp->treble_shelf, audio);

    /* ── 8c. Fade out, silent while the filters fill after a mode change, fade in. */
    if (dsp->rx_soft > 0U) {
      dsp->rx_soft--;
      if (dsp->rx_soft >= RX_SOFT_RAMP)
        audio = dsp->rx_last * 0.98f;       /* let the old audio die out, ~1 ms */
      else
        audio *= 1.0f - (float)dsp->rx_soft * (1.0f / (float)RX_SOFT_RAMP);
    }
    dsp->rx_last = audio;

    /* ── 9. Write: 16-bit sample right-justified in bits[15:0] of 32-bit DMA word.
     *           STM32H7 SAI non-pack: DataSize=16 in bits[15:0], bits[31:16] ignored by SAI. */
    int32_t out_val = (int32_t)(audio * dsp->rx_volume_scale * 32767.0f);
    if (out_val >  32767)  out_val =  32767;
    if (out_val < -32768)  out_val = -32768;
    int32_t dac_word = (int32_t)(int16_t)out_val;
    audio_out[n * 2U + 0U] = dac_word;  /* L */
    audio_out[n * 2U + 1U] = dac_word;  /* R */
  }

  if (len > 0U) {
    float rms_db = 20.0f * log10f(sqrtf(power_acc / (float)len) + 1e-10f);
    dsp->signal_power_db = 0.9f * dsp->signal_power_db + 0.1f * rms_db;
  }

  dsp->adc_lvl.samples += len;
  dsp->adc_lvl.hot     += adc_hot;
  dsp->adc_lvl.clip    += adc_clip;
  if ((uint16_t)adc_peak > dsp->adc_lvl.peak) dsp->adc_lvl.peak = (uint16_t)adc_peak;

  /* Squelch gate — 3 dB hysteresis to prevent chatter */
  if (dsp->squelch_threshold_db > -199.0f) {
    if      (dsp->signal_power_db >= dsp->squelch_threshold_db + 3.0f) dsp->squelch_open = true;
    else if (dsp->signal_power_db <  dsp->squelch_threshold_db - 3.0f) dsp->squelch_open = false;
    if (!dsp->squelch_open)
      memset(audio_out, 0, len * 2U * sizeof(int32_t));
  }

  dsp->sample_count += len;
  /* USER CODE END DSP_Process_0 */
}

/* USER CODE BEGIN 1 */
/* USER CODE END 1 */

/* ============================================================
 *  Hilbert Transform FIR (90° phase shift)
 *
 *  h[k] = 2/(pi*k) * w[k] for odd k, 0 for even k (k = distance from the
 *  centre, older samples positive).  Kaiser window, beta = 4: best compromise
 *  between the low end (TX Low 200 Hz) and the ripple above it.
 * ============================================================ */
static float bessel_i0(float x)
{
  float s = 1.0f, t = 1.0f;
  for (uint32_t k = 1U; k < 20U; k++) {
    float a = x / (2.0f * (float)k);
    t *= a * a;
    s += t;
  }
  return s;
}

void Hilbert_Init(Hilbert_t *h)
{
  const float beta = 4.0f, inv = 1.0f / bessel_i0(beta);
  for (uint32_t m = 0U; m < HILBERT_COEFFS; m++) {
    float k = (float)(2U * m + 1U);
    float r = k / (float)HILBERT_DELAY;
    h->coeff[m] = 2.0f / (3.14159265f * k)
                * bessel_i0(beta * sqrtf(fmaxf(0.0f, 1.0f - r * r))) * inv;
  }
  memset(h->buf, 0, sizeof(h->buf));
  h->idx = 0U;
}

float Hilbert_Process(Hilbert_t *h, float x, float *delayed)
{
  uint32_t w = h->idx;
  h->buf[w] = h->buf[w + HILBERT_TAPS] = x;
  h->idx = (uint16_t)((w + 1U < HILBERT_TAPS) ? (w + 1U) : 0U);

  const float *mid = &h->buf[w + 1U + HILBERT_DELAY];
  if (delayed != NULL) *delayed = mid[0];
  const float *o = mid - 1, *n = mid + 1, *c = h->coeff;  /* older, newer side */
  float s0 = 0.0f, s1 = 0.0f, s2 = 0.0f, s3 = 0.0f;
  for (uint32_t k = HILBERT_COEFFS / 4U; k > 0U; k--) {
    float d0 = o[ 0] - n[0], d1 = o[-2] - n[2];
    float d2 = o[-4] - n[4], d3 = o[-6] - n[6];
    s0 += c[0] * d0;  s1 += c[1] * d1;
    s2 += c[2] * d2;  s3 += c[3] * d3;
    o -= 8; n += 8; c += 4;
  }
  return (s0 + s1) + (s2 + s3);
}

/* ============================================================
 *  DSP_ProcessTX – TX DSP pipeline
 *
 *  Audio source : USB Audio OUT ring (PC → radio).
 *  FIR LPF is applied to the audio signal BEFORE modulation so the
 *  filter is on a real mono signal (not complex IQ); filtering after
 *  SSB modulation would introduce differential phase/amplitude shift
 *  between I and Q branches, degrading carrier suppression.
 *
 *  Output: int32 MSB-aligned interleaved [I0,Q0, I1,Q1, ...]
 * ============================================================ */
#include "usb_audio.h"
extern USB_Audio_Handle_t g_usb_audio;

/* L channel of frame k counted from byte offset base of the PC → radio ring. */
static volatile uint32_t dbg_tx_stretch = 0U, dbg_tx_squeeze = 0U;
static inline int16_t tx_ring_sample(uint32_t base, uint32_t k)
{
  uint32_t p = (base + k * 4U) % USB_AUDIO_RING_SIZE;
  return (int16_t)((uint16_t)g_usb_audio.tx_ring[(p + 1U) % USB_AUDIO_RING_SIZE] << 8
                   | g_usb_audio.tx_ring[p]);
}

/* Key state for the next CW sample.  The first event after a pause is played
 * CW_KEY_DELAY_MS from now and ties the ms clock to the sample clock; the others
 * keep their distance to it.  An event that comes too late moves the tie, so the
 * lengths stay right from there on. */
static bool cw_keyq_next(CWKeyQ_t *q)
{
  uint32_t n = q->smp++;
  if (q->hold) return false;
  while (q->rd != q->wr) {
    uint32_t t = q->t_ms[q->rd];
    if (!q->anchored) {
      q->anchored = true;
      q->a_ms     = t;
      q->a_smp    = n + CW_KEY_DELAY_MS * 48U;
    }
    int32_t due = (int32_t)(q->a_smp + (t - q->a_ms) * 48U - n);
    if (due > 0) return q->key;
    q->a_smp   += (uint32_t)(-due);
    q->key      = q->down[q->rd];
    q->last_smp = n;
    q->rd       = (uint8_t)((q->rd + 1U) & (CW_KEYQ_LEN - 1U));
  }
  if (q->anchored && !q->key && (n - q->last_smp) > CW_KEY_IDLE_MS * 48U)
    q->anchored = false;
  return q->key;
}

void DSP_ProcessTX(DSP_State_t *dsp, int32_t *iq_out, uint32_t len)
{
  /* USER CODE BEGIN DSP_ProcessTX_0 */
  fft_source(dsp, true);

  /* Snapshot tx_count once under a brief critical section.
   * USB_Audio_WriteTX (USB IRQ) increments tx_count concurrently.  We read a
   * stable value here, compute how many complete stereo samples (4 bytes each)
   * we can consume, then do all reads without IRQ protection — tx_rd is
   * exclusively written by this function (main-loop context only).
   * After the loop we subtract the consumed byte count in a single CS so the
   * IRQ's concurrent additions are preserved correctly. */
  __disable_irq();
  uint16_t tx_avail = g_usb_audio.tx_count;
  __enable_irq();

  /* USB source: wait for a cushion before reading (see USB_AUDIO_TX_PRIME_BYTES).
   * Until then this block is silence and the ring keeps filling.  The block that
   * runs dry still plays what is left, then the ring primes again. */
  if (dsp->mic_buf == NULL) {
    if (g_usb_audio.tx_primed) RuntimeDiag_TxRingLevel(tx_avail);
    if (!g_usb_audio.tx_primed) {
      if (tx_avail >= USB_AUDIO_TX_PRIME_BYTES) {
        g_usb_audio.tx_primed    = true;
        g_usb_audio.tx_level_x64 = (uint32_t)tx_avail * 64U;
      } else tx_avail = 0U;
    } else if (tx_avail < len * 4U) {
      g_usb_audio.tx_primed = false;
      if (g_usb_audio.tx_streaming) g_usb_audio.tx_underrun++;
    }
  }

  /* Each USB stereo frame = int16 L + int16 R = 4 bytes.  DSP uses L only. */
  uint16_t samples_avail = tx_avail / 4U;
  if (samples_avail > (uint16_t)len) { samples_avail = (uint16_t)len; }
  /* Clock drift: take one sample less or more than len from the ring and spread
   * the difference over the whole block (linear interpolation, no seam). */
  uint16_t tx_take = samples_avail;
  if (dsp->mic_buf == NULL && tx_avail >= (len + 2U) * 4U) {
    g_usb_audio.tx_level_x64 += tx_avail - g_usb_audio.tx_level_x64 / 64U;
    uint32_t level = g_usb_audio.tx_level_x64 / 64U;
    if (level < USB_AUDIO_TX_LOW_BYTES)       { tx_take--; dbg_tx_stretch++; }
    else if (level > USB_AUDIO_TX_HIGH_BYTES) { tx_take++; dbg_tx_squeeze++; }
  }
  const float    tx_step = (float)tx_take / (float)len;
  const uint32_t tx_base = g_usb_audio.tx_rd;
  uint16_t bytes_consumed = (uint16_t)(tx_take * 4U);

  /* Drive ramp: one-pole toward drive_gain, τ ≈ 2 ms at 48 kHz
   * (k = 1 − e^(−1/96)).  A zero target (PA trip, ext-PA keying gate,
   * Idq cal, no PA) snaps to 0 at once — muting must never be soft. */
  const float drive_tgt = dsp->tx.drive_gain * dsp->tx.ext_alc_gain;
  float drive_s = (drive_tgt <= 0.0f) ? 0.0f : dsp->tx.drive_smooth;
  float gr_min  = dsp->tx.alc_gr_min;
  float alc_g   = dsp->tx.alc_gain;
  uint32_t clips = 0U;

  for (uint32_t n = 0U; n < len; n++)
  {
    drive_s += 0.0104f * (drive_tgt - drive_s);
    float comp_gr = 1.0f;   /* compressor×limiter gain this sample (meter) */

    /* ── 1. Pull mono audio from selected TX source.
     *   MIC mode: SAI RX (WM8731 ADC mic_buf), 16-bit right-justified stereo,
     *             left channel (index 2n) = mic audio.
     *   USB mode: USB TX ring, int16 LE stereo, L channel only. */
    float audio = 0.0f;
    if (dsp->mic_buf != NULL) {
      /* MIC IN path: s_rx_buf[2n] = L channel, 16-bit right-justified in int32 */
      int16_t s = (int16_t)(dsp->mic_buf[n * 2U] & 0xFFFFU);
      audio = (float)s * DSP_INV_32767;
    } else if (n < (uint32_t)samples_avail) {
      if (tx_take == samples_avail) {
        audio = (float)tx_ring_sample(tx_base, n) * DSP_INV_32767;
      } else {
        float    pos = (float)n * tx_step;
        uint32_t k   = (uint32_t)pos;
        float    s0  = (float)tx_ring_sample(tx_base, k);
        float    s1  = (float)tx_ring_sample(tx_base, k + 1U);
        audio = (s0 + (pos - (float)k) * (s1 - s0)) * DSP_INV_32767;
      }
    }

    /* ── 1b. FT8 beacon tone — replaces the mic/USB source while active.
     *        Injected pre-gain so digi drive, tx_power, PA foldback and ALC
     *        all apply exactly as for WSJT-X audio (DIGU linear path). */
    if (g_ft8_tx_tone)
      audio = FT8_TxSample();

    /* ── 2. Audio DC block – remove mic/line DC offset before Hilbert.
     *       DC in audio produces a carrier tone at the TX LO frequency. */
    audio = IIR_DCBlock_Process(&dsp->tx.dc_block, audio);
    audio = IIR_DCBlock_Process(&dsp->tx.hp_audio, audio);  /* TX Low-cut HPF */

    /* ── 3. TX source gain (mic_gain / digi_gain only).
     * RF drive (tx_power × PA foldback × ALC × trim) is NOT applied here —
     * it multiplies the modulator output at step 5b, so compression depth,
     * FM deviation and AM modulation index are all independent of power. */
    audio *= dsp->tx.audio_gain;

    /* ── 4. Audio FIR LPF BEFORE modulation.
     *       Filtering the real audio signal band-limits and ensures
     *       equal spectral amplitude entering both I (delay) and Q (Hilbert)
     *       branches. Do NOT add another filter after the modulator. */
    float audio_lp = AudioFilter_Process(&s_tx_lpf, audio);

    /* ── 4b. TX compressor + soft limiter.
     *
     *   Voice modes (USB/LSB/AM/FM/CW):
     *     Stage 1 – Peak-tracking compressor (4:1 above 0.70 threshold).
     *               Attack 1 ms / release 50 ms.  Transparent below threshold,
     *               gently reduces gain when speech peaks exceed it.
     *     Stage 2 – C1-smooth soft limiter for residual peaks.
     *               Linear to 0.95; above that asymptotically approaches 1.0.
     *               Formula:  y = 1 − 0.0025 / (|x| − 0.90)   for |x| > 0.95
     *
     *   Digital modes (DIGU/DIGL):
     *     Both stages bypassed.  Pure linear pass — no gain riding, no
     *     harmonic generation.  audio_gain (from digi_gain) is the only
     *     amplitude scaling.  Preserves tone purity for WSJT-X/FT8/Tune. */
    if (dsp->mode != MODE_DIGU && dsp->mode != MODE_DIGL) {
      float env = fabsf(audio_lp);
      if (env > dsp->tx.comp_env)
        dsp->tx.comp_env = dsp->tx.comp_attack * dsp->tx.comp_env
                          + (1.0f - dsp->tx.comp_attack) * env;
      else
        dsp->tx.comp_env = dsp->tx.comp_decay  * dsp->tx.comp_env
                          + (1.0f - dsp->tx.comp_decay)  * env;

      /* 4:1 compression above 0.70 */
      float gr = 1.0f;
      if (dsp->tx.comp_env > 0.70f) {
        float excess     = dsp->tx.comp_env - 0.70f;
        float compressed = 0.70f + excess * 0.25f;
        gr = compressed / dsp->tx.comp_env;
        audio_lp *= gr;
      }

      /* Soft limiter for residual peaks: C1-continuous at knee = 0.95 */
      float a = fabsf(audio_lp);
      if (a > 0.95f) {
        float s   = (audio_lp >= 0.0f) ? 1.0f : -1.0f;
        float lim = 1.0f - 0.0025f / (a - 0.90f);
        gr       *= lim / a;
        audio_lp  = s * lim;
      }
      comp_gr = gr;                   /* meter peak hold taken at step 5c */
    }

    /* ── 5. Modulate */
    float tx_i = 0.0f, tx_q = 0.0f;
    /* TUNE: force the CW carrier branch regardless of the displayed operating
     * mode — reuses the same envelope/oscillator; PA_Protect's drive limit
     * still applies via drive at step 5b (see csdr_app.c / pa_protect.c). */
    SDR_Mode_t mod_sel = dsp->tx.tune_active ? MODE_CW : dsp->mode;
    switch (mod_sel) {
      case MODE_USB:
      case MODE_LSB:
      case MODE_DIGU:
      case MODE_DIGL: {
        /* Phasing method: I = audio delayed by the group delay of the Hilbert FIR.
         * DIGU uses USB polarity (Q=+H), DIGL uses LSB polarity (Q=-H). */
        float audio_d;
        float audio_h = Hilbert_Process(&s_tx_hilbert, audio_lp, &audio_d);
        tx_i = audio_d;
        tx_q = (dsp->mode == MODE_USB || dsp->mode == MODE_DIGU) ? +audio_h : -audio_h;
        break;
      }
      case MODE_AM:
        /* Carrier amplitude ← drive (step 5b); audio_lp (mic_gain only,
         * stage 3) sets modulation index independent of drive. */
        tx_i = 0.5f + 0.5f * audio_lp;
        tx_q = 0.0f;
        break;
      case MODE_CW: {
        /* Keyed CW carrier at LO+pitch Hz (USB sideband) with click-free envelope.
         * TUNE holds the key itself; the keyer's events come on the sample clock.
         * PA_Protect foldback/trip and tx_power act via drive at step 5b. */
        bool  key = dsp->tx.tune_active ? dsp->cw_key_out : cw_keyq_next(&dsp->tx.keyq);
        float pos = dsp->tx.cw_env_pos + (key ? CW_EDGE_STEP : -CW_EDGE_STEP);
        if (pos > 1.0f) pos = 1.0f;
        if (pos < 0.0f) pos = 0.0f;
        dsp->tx.cw_env_pos = pos;
        uint32_t ei  = (uint32_t)(pos * (float)(NCO_LUT_SIZE / 2U)) + NCO_LUT_SIZE / 4U;
        float    env = CW_TX_AMP * (0.5f - 0.5f * s_nco_sin_lut[ei & NCO_LUT_MASK]);
        dsp->tx.cw_phase_acc += dsp->tx.cw_bfo_inc;
        uint32_t cw_idx = dsp->tx.cw_phase_acc >> (32U - NCO_LUT_BITS);
        float cw_cos = s_nco_sin_lut[(cw_idx + (NCO_LUT_SIZE / 4U)) & NCO_LUT_MASK];
        float cw_sin = s_nco_sin_lut[cw_idx & NCO_LUT_MASK];
        /* CW-R: conjugate → LSB-side carrier at LO−pitch, so a station tuned
         * to the sidetone pitch on the reverse sideband is answered on its
         * own frequency (mirrors the RX ±pitch convention above).  Sidetone
         * monitor taps the I channel only, so it is unaffected. */
        if (dsp->cw_reverse) cw_sin = -cw_sin;
        tx_i = cw_cos * env;
        tx_q = cw_sin * env;
        break;
      }
      case MODE_FM: {
        /* Constant-envelope FM: NCO phase accumulator, same LUT as the CW branch.
         *
         * Pre-emphasis (inverse of the RX 75 µs de-emphasis, coeffs from
         * DSP_Init) is applied to audio_lp, then hard-clamped to ±1.0 so the
         * high-frequency boost cannot push deviation past FM_TX_DEV_HZ.
         *
         * Gain split — audio_gain would be wrong for both roles here:
         *   deviation ← audio_lp (mic_gain baked in at stage 3: mic gain
         *               controls deviation, as on any FM rig);
         *   carrier   ← drive (step 5b, WITHOUT mic gain) so PA protection
         *               and tx_power act on real RF power. */
        float x = (audio_lp - dsp->tx.fm_pre_k * dsp->tx.fm_pre_x1)
                  * dsp->tx.fm_pre_gain;
        dsp->tx.fm_pre_x1 = audio_lp;
        if (x >  1.0f) x =  1.0f;
        if (x < -1.0f) x = -1.0f;
        dsp->tx.fm_phase_acc += (uint32_t)(int32_t)(x * dsp->tx.fm_dev_scale);
        uint32_t fm_idx = dsp->tx.fm_phase_acc >> (32U - NCO_LUT_BITS);
        const float fm_amp = FM_TX_AMP;
        /* Q=+sin convention (positive audio → +f), consistent with the SSB
         * branch above; FFT feed negates Q for correct display. */
        tx_i = s_nco_sin_lut[(fm_idx + (NCO_LUT_SIZE / 4U)) & NCO_LUT_MASK] * fm_amp;
        tx_q = s_nco_sin_lut[fm_idx & NCO_LUT_MASK] * fm_amp;
        break;
      }
      default:
        tx_i = audio_lp * 0.7f;
        tx_q = 0.0f;
        break;
    }

    /* ── 5b. RF drive — every mode, after modulation (ramped, see above). */
    tx_i *= drive_s;
    tx_q *= drive_s;

    /* ── 5b2. AM and FM: the carrier is at 0 Hz here and the codec is AC-coupled
     *        to the QSE (C21/C22), so as it stands no carrier would leave the
     *        radio.  Turn the pair up by TX_CARRIER_IF_HZ; csdr_apply_tx puts the
     *        LO the same amount lower.  The display keeps the unshifted pair. */
    float out_i = tx_i, out_q = tx_q;
    if (dsp->mode == MODE_AM || dsp->mode == MODE_FM) {
      dsp->tx.if_phase_acc += TX_IF_PHASE_INC;
      uint32_t ix = dsp->tx.if_phase_acc >> (32U - NCO_LUT_BITS);
      float cs = s_nco_sin_lut[(ix + (NCO_LUT_SIZE / 4U)) & NCO_LUT_MASK];
      float sn = s_nco_sin_lut[ix];
      out_i = tx_i * cs - tx_q * sn;
      out_q = tx_i * sn + tx_q * cs;
    }

    /* ── 5c. TX ALC — DAC overload guard on the FINAL IQ pair.
     *        Peak = max(|I|, |Q after IQ pre-correction|) so Hilbert
     *        overshoot and iq_q_gain > 1 are both covered.  Instant attack
     *        (gain set so the peak lands exactly on TX_ALC_REF), release
     *        τ ≈ 200 ms.  Only engages near full scale: low drive, the
     *        0.7 CW/FM carrier, etc. never touch it.  Scaling commutes with
     *        the linear IQ correction, so qc is reused at step 6b. */
    float qc = dsp->tx.iq_q_gain * out_q + dsp->tx.iq_q_xi * out_i;
    {
      float pk = fabsf(out_i);
      float aq = fabsf(qc);
      if (aq > pk) pk = aq;
      pk *= alc_g;
      if (pk > TX_ALC_REF) alc_g *= TX_ALC_REF / pk;
      else                 alc_g += TX_ALC_REL_K * (1.0f - alc_g);
      tx_i  *= alc_g;
      tx_q  *= alc_g;
      out_i *= alc_g;
      qc    *= alc_g;
      float tot = comp_gr * alc_g;          /* meter: compressor × ALC */
      if (tot < gr_min) gr_min = tot;
    }

    /* ── 6. FFT feed for TX spectrum display.
     *       TX generates Q = +sin (correct convention).  FFT_Precomp negates Im
     *       to correct for RX hardware Q = -sin; negate here so the double-
     *       negation restores correct sign and the display is not mirrored. */
    if (dsp->fft_fill < DSP_FFT_SIZE)
    {
      float w = dsp->fft_window[dsp->fft_fill];
      dsp->fft_buf[dsp->fft_fill].re =  tx_i * w;
      dsp->fft_buf[dsp->fft_fill].im = -tx_q * w;
      dsp->fft_fill++;
      if (dsp->fft_fill >= DSP_FFT_SIZE)
      {
        float peak;
        { uint32_t fft_t0 = DWT->CYCCNT;
          FFT_Precomp(dsp->fft_buf, DSP_FFT_SIZE);
          RuntimeDiag_FftReport((uint32_t)(DWT->CYCCNT - fft_t0)); }
        FFT_ComputeMag_dB(dsp->fft_buf, dsp->fft_mag_db, DSP_FFT_SIZE, &peak);
        dsp->fft_ready = true;
        dsp->fft_fill  = 0U;
      }
    }

    /* ── 6b. QSE IQ pre-correction — after the FFT feed so the TX spectrum
     *        shows the ideal signal, not the cal predistortion.
     *        qc = iq_q_gain·Q + iq_q_xi·I, already ALC-scaled at 5c. */

    /* ── 7. Write to SAI TX DMA: 16-bit sample right-justified in bits[15:0].
     *       After 5c this clamp should never fire — count it if it does. */
    int32_t i_val = (int32_t)(out_i * 32767.0f);
    int32_t q_val = (int32_t)(qc * 32767.0f);
    if (i_val >  32767)  { i_val =  32767; clips++; }
    if (i_val < -32768)  { i_val = -32768; clips++; }
    if (q_val >  32767)  { q_val =  32767; clips++; }
    if (q_val < -32768)  { q_val = -32768; clips++; }
    iq_out[n * 2U + 0U] = (int32_t)(int16_t)i_val;
    iq_out[n * 2U + 1U] = (int32_t)(int16_t)q_val;
  }

  dsp->tx.drive_smooth = drive_s;
  dsp->tx.alc_gr_min   = gr_min;
  dsp->tx.alc_gain     = alc_g;
  dsp->tx.clip_count  += clips;

  /* Single atomic decrement: subtract only what was consumed.  Any bytes
   * added by USB_Audio_WriteTX (USB IRQ) after the snapshot are preserved
   * because the IRQ only adds (never subtracts) and we subtract only the
   * snapshotted amount.  Clamp defensively: bytes_consumed <= tx_avail <=
   * tx_count_at_subtract by design, but underflow would be catastrophic
   * (uint16_t wrap makes ring appear full). */
  if (bytes_consumed > 0U) {
    g_usb_audio.tx_rd = (uint16_t)((tx_base + bytes_consumed) % USB_AUDIO_RING_SIZE);
    __disable_irq();
    if (g_usb_audio.tx_count >= bytes_consumed)
      g_usb_audio.tx_count = (uint16_t)(g_usb_audio.tx_count - bytes_consumed);
    else
      g_usb_audio.tx_count = 0U;   /* should not happen; guard against wrap */
    __enable_irq();
  }
  /* USER CODE END DSP_ProcessTX_0 */
}

void DSP_CwKeyPush(DSP_State_t *dsp, uint32_t t_ms, bool down)
{
  CWKeyQ_t *q = &dsp->tx.keyq;
  uint8_t nxt = (uint8_t)((q->wr + 1U) & (CW_KEYQ_LEN - 1U));
  if (nxt == q->rd) { DSP_CwKeyFlush(dsp); return; }   /* never leave the key down */
  q->t_ms[q->wr] = t_ms;
  q->down[q->wr] = down;
  q->wr = nxt;
}

bool DSP_CwKeyBusy(const DSP_State_t *dsp)
{
  const CWKeyQ_t *q = &dsp->tx.keyq;
  return q->wr != q->rd || q->key || dsp->tx.cw_env_pos > 0.0f;
}

void DSP_CwKeyFlush(DSP_State_t *dsp)
{
  CWKeyQ_t *q = &dsp->tx.keyq;
  q->rd       = q->wr;
  q->key      = false;
  q->anchored = false;
}

void DSP_TxResetForKeyDown(DSP_State_t *dsp)
{
  dsp->tx.keyq.anchored = false;
  dsp->tx.drive_smooth = 0.0f;   /* 2 ms soft start from silence */
  dsp->tx.alc_gain     = 1.0f;   /* no stale ALC from the previous over */
  dsp->tx.alc_gr_min   = 1.0f;
  dsp->tx.clip_count   = 0U;
  dsp->tx.cw_env_pos   = 0.0f;
  memset(s_tx_lpf.buf,     0, sizeof(s_tx_lpf.buf));       /* end of the previous over */
  memset(s_tx_hilbert.buf, 0, sizeof(s_tx_hilbert.buf));
}

uint32_t DSP_TxTakeClips(DSP_State_t *dsp)
{
  uint32_t c = dsp->tx.clip_count;
  dsp->tx.clip_count = 0U;
  return c;
}

uint16_t DSP_TxTakeGainReduction_dB10(DSP_State_t *dsp)
{
  float gr = dsp->tx.alc_gr_min;
  dsp->tx.alc_gr_min = 1.0f;
  if (gr >= 0.999f) return 0U;
  if (gr < 0.01f)   gr = 0.01f;            /* cap at 40 dB */
  return (uint16_t)(-200.0f * log10f(gr)); /* −20·log10 × 10 */
}
