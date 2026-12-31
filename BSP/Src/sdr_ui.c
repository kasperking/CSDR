/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    sdr_ui.c
  * @brief   CSDR SDR UI – zone layout, FMC burst pushes (480×320 wide layout)
  *
  *  One layout: 480×320 landscape, 9 zones with sidebars.  Shared by every
  *  supported controller (ST7796S, ILI9488 — see lcd_panel_config.h).
  *  All zone buffers live in DMA_SRAM (RAM_D1).  Spectrum/waterfall use async
  *  DMA2 Stream0 M2M.  Total RAM_D1 footprint: ~253 KB.
  *
  *  Single-zone transfer times (8-bit FMC, 116.7 ns/byte):
  *    Spectrum  (480×72):   ~8.06 ms   (9 × 8-row strips)
  *    WF row   (480×1):     ~112 µs
  ******************************************************************************
  */
/* USER CODE END Header */

#include "sdr_ui.h"
#include "sdr_dsp.h"    /* DSP_FFT_SIZE */
#include "vfo_font.h"   /* VFO frequency digit bitmaps (generated) */
#include "runtime_diag.h"
#include "lcd_dma.h"    /* LCD_Wait / LCD_PushWindowAsync / diagnostics */
#include "selftest.h"   /* g_selftest, SelfTest_AnyFail — top-bar HW warnings */
#include "tx_unlock.h"  /* TxUnlock_IsUnlocked — persistent OOB-TX header tag */
#include "pa_protect.h" /* PA_State_t / PA_Fault_t for TX warning overlay */
#include "rtc_clock.h"  /* RTC_Clock_GetTime / SetTime */
#include "gps_nmea.h"   /* GPS_NMEA_GetStatus — header GPS tag + ANT warnings */
#include "core_cm7.h"   /* DWT->CYCCNT for chunk render timing */
#include "main.h"       /* HAL_GetTick — S-meter peak hold */
#include <string.h>
#include <stdio.h>
#include <math.h>

/* ── Private defines ─────────────────────────────────────────────────────── */
/* VFO frequency digit cells — anti-aliased bold sans, see vfo_font.h */
#define BIG_W      VFO_FONT_W       /* digit cell width  (21) */
#define BIG_H      VFO_FONT_H       /* digit cell height (24) */
#define BIG_DOT_W  VFO_FONT_DOT_W   /* '.' cell width    (7)  */

#define MED_W   12U   /* nominal AA_Med character cell (layout budgets)  */
#define MED_H   16U   /* AA_Med cell height (= AA_Med.height)             */

#define WF_MIN_DB    (-120.0f)
#define WF_RANGE_DB  ( 100.0f)
#define WF_INV_RANGE (255.0f / WF_RANGE_DB)
#define WF_DB_OFFSET  30.0f
#define WF_SMOOTH_ALPHA  0.30f   /* RX: rows are already a mean of all FFTs, so keyed
                                  * signals fade 5 dB per row instead of smearing */
#define WF_SMOOTH_TX     0.72f   /* TX: one FFT per row */

/* ── Chunked LCD push parameters ────────────────────────────────────────────
 * SPEC_CHUNK_ROWS: spectrum pushed in strips with abort capability.
 * Value comes from HW_DMA_CHUNK_ROWS in the active hardware profile.
 * At 8-bit FMC (116.7 ns/byte): 8 rows × 480 px × 2 B = 7,680 B → ~896 µs.
 *
 * WF uses the same SPEC_CHUNK_ROWS value for its full-frame memmove push. */
#define SPEC_CHUNK_ROWS  HW_DMA_CHUNK_ROWS

/* TX compact panel geometry — centred inside the SPEC and WF zones.
 * TX_PANEL_W: bounded width so bins map at ≤4 px/bin (near-native density).
 * TX_PANEL_X: left edge, derived at compile time from SPEC_W. */
#define TX_PANEL_W   128U
#define TX_PANEL_X   ((uint16_t)((SPEC_W - TX_PANEL_W) / 2U))

/* Debugger-visible LCD chunk statistics.
 * Also reported to runtime_diag snapshot via RuntimeDiag_LcdChunkReport(). */
static volatile uint32_t s_lcd_chunk_count       = 0U; /*!< Total strips pushed since boot  */
static volatile uint32_t s_lcd_chunk_abort_count = 0U; /*!< Waterfall renders aborted early */
static volatile uint32_t s_wf_partial_count      = 0U; /*!< Waterfall frames partially done */
static volatile uint32_t s_max_chunk_render_us   = 0U; /*!< Peak µs for a single strip      */

static inline uint32_t ui_cyc_to_us(uint32_t cycles)
{
  uint32_t mhz = SystemCoreClock / 1000000U;
  return (mhz > 0U) ? (cycles / mhz) : 0U;
}

/* ── DMA-accessible zone buffers (RAM_D1, 512 KB) ───────────────────────── *
 *
 *   s_hdr_buf  : 24×480×2 =  23,040 B
 *   s_sbl_buf  : 96×80 ×2 =  15,360 B
 *   s_sbr_buf  : 96×88 ×2 =  16,896 B
 *   s_vfo_buf  : 64×320×2 =  40,960 B
 *   s_mtr_buf  : 32×320×2 =  20,480 B
 *   s_spec_buf : 72×480×2 =  69,120 B
 *   s_wf_buf   : 72×480×2 =  69,120 B
 *   Total UI             : ~253 KB
 */
static uint16_t s_hdr_buf[HDR_H  * LCD_W]
    __attribute__((aligned(32), section(".DMA_SRAM")));
static uint16_t s_sbl_buf[SBL_H  * SBL_W]
    __attribute__((aligned(32), section(".DMA_SRAM")));
static uint16_t s_sbr_buf[SBR_H  * SBR_W]
    __attribute__((aligned(32), section(".DMA_SRAM")));
static uint16_t s_vfo_buf[VFO_H  * VFO_W]
    __attribute__((aligned(32), section(".DMA_SRAM")));
static uint16_t s_mtr_buf[MTR_H  * MTR_W]
    __attribute__((aligned(32), section(".DMA_SRAM")));
static uint16_t s_spec_buf[SPEC_H][SPEC_W]
    __attribute__((aligned(32), section(".DMA_SRAM")));
static uint16_t s_wf_buf[WF_H][WF_W]
    __attribute__((aligned(32), section(".DMA_SRAM")));

/* Spectrum compute arrays — static (avoid large stack frame per call) */
static float    s_spec_yf     [SPEC_W]
    __attribute__((aligned(32), section(".DMA_SRAM")));
static uint16_t s_spec_py     [SPEC_W]
    __attribute__((aligned(32), section(".DMA_SRAM")));
/* Strip buffer: one SPEC_CHUNK_ROWS-tall slice for partial-column FMC pushes.
 * Worst case: SPEC_CHUNK_ROWS × SPEC_W = 8 × SPEC_W pixels. */
static uint16_t s_spec_strip[SPEC_CHUNK_ROWS * SPEC_W]
    __attribute__((aligned(32), section(".DMA_SRAM")));

/* PA warn zone: full INFO-zone buffer (24×480×2 = 23 KB). */
#if INFO_H > 0
static uint16_t s_info_buf[INFO_H][LCD_W]
    __attribute__((aligned(32), section(".DMA_SRAM")));
#endif

/* WF pre-compute: two uint8_t line buffers (double-buffer for DSP/UI split) */
static uint8_t  s_wf_idx[2][WF_W];   /* 2 × WF_W bytes */
static volatile uint8_t s_wf_fill = 0;

/* Adaptive waterfall suppression (set by csdr_app under high audio load) */
static volatile bool s_wf_suppressed = false;

/* TX zone blank flag — cleared on TX→RX so next TX session re-blanks */
static bool s_tx_zone_blanked = false;

/* Full-screen overlay (menu) active: every zone renderer stays off the LCD
 * until SDR_UI_SetOverlayActive(false) restores the screen. */
static bool s_ui_overlay = false;

/* PA warn INFO-zone cache */
static PA_State_t s_pa_warn_drawn  = (PA_State_t)0xFFU;
static PA_Fault_t s_pa_wflt_drawn  = (PA_Fault_t)0xFFU;

/* Clock display is driven by RTC hardware (rtc_clock.h) — no SRAM state needed */

/* CPU-only: IIR smoother + colour LUT */
static float    s_wf_smooth[DSP_FFT_SIZE];
static uint16_t s_wf_lut[256];
static int16_t  s_smeter_voltage_x10 = 0;

/* Spectrum delta-skip: previous column pixel rows */
static uint16_t s_spec_py_prev[SPEC_W];
static bool     s_spec_py_valid = false;

/* Trace averaging on the log scale (1.0 = 80 dB), one step per 75 ms frame.
 * SLOW calms the noise floor (time constant ~0.3 s); a rise above STEP (12 dB)
 * is a signal, not noise, and is followed at FAST so CW and speech still jump. */
#define SPEC_AVG_SLOW    0.22f
#define SPEC_AVG_FAST    0.60f
#define SPEC_AVG_STEP    0.15f
#define SPEC_AVG_GAP_MS  300U    /* not drawn for longer (TX, menu): start over */
static bool     s_spec_avg_valid = false;
static uint32_t s_spec_avg_ms    = 0U;
static uint32_t s_spec_centre_hz = 0U;
static uint32_t s_wf_centre_hz   = 0U;

/* Automatic reference level, RX spectrum and waterfall.  The fixed 80 dB scale
 * tops out at -48 dBFS (the FFT adds 48 dB), so a noisy antenna filled the
 * whole display with the top colour.  When the noise floor (lower quarter of
 * the columns) stands above FLOOR, the scale moves up with it; on a quiet band
 * it stays where it was.  Unit: 1.0 = the 80 dB scale. */
#define SPEC_REF_FLOOR   0.20f
#define SPEC_REF_RATE    0.15f     /* per 75 ms frame: settles in ~0.5 s */
#define SPEC_REF_DEAD    0.025f    /* 2 dB: the scale stands still on a steady band */
#define SPEC_REF_MAX     0.60f     /* 48 dB: full scale of the ADC */
static float    s_spec_ref       = 0.0f;
static float    s_spec_ref_gain  = 1.0f;   /* the same as a power factor */
static int32_t  s_spec_marker_hz = 0;   /* Track-mode demod offset from center, Hz */
static int32_t  s_rtty_tone_hz[2] = {0, 0};  /* RTTY mark/space tuning markers, 0/0 = off */

static uint32_t s_spec_skip_hits    = 0U;
static uint32_t s_spec_draw_hits    = 0U;
/* Spectrum partial-push diagnostics */
static uint32_t s_spec_partial_count   = 0U;
static uint32_t s_max_spec_partial_us  = 0U;
/* VFO glyph-level push diagnostics */
static uint32_t s_vfo_glyph_count  = 0U;
static uint32_t s_vfo_skip_count   = 0U;
static uint32_t s_max_vfo_us       = 0U;
static bool     s_tx_meter_active = false;
static uint16_t s_tx_fill_x = 0xFFFFU;   /* ALC fill end column on screen */
static int32_t  s_tx_alc_pct = -1;
static int32_t  s_tx_swr_x10 = -1;
static bool     s_mtr_static_valid = false;

/* VFO section-split + glyph-level cache */
static struct {
  uint32_t freq_hz;
  uint32_t freq_b_hz;
  int16_t  rit_hz;
  bool     tx_mode;
  uint8_t  active_vfo;
  uint8_t  tx_power;
  uint8_t  pa_watts;
  uint32_t fwd_power_mw;
  bool     fwd_valid;
  bool     valid;
  /* Glyph-level cache for upper-section partial push */
  char     mhz_s[6];
  char     khz_s[4];
  char     hz_s[4];
  uint16_t fx_base;
} s_vfo_cache;

/* Right-sidebar value cache — skip push when nothing changed */
static struct {
  uint32_t bw_hz;
  uint32_t step;
  int16_t  mic_gain;   /* voice gain OR digi_gain, depending on mode */
  uint8_t  att_db;
  int16_t  rit_hz;     /* passband graphic shifts with IF/RIT offset */
  uint8_t  mode;       /* needed to re-render when DG↔voice label flips */
  uint8_t  tx_power;
  uint8_t  pa_watts;
  bool     tx_mode;
  bool     valid;
} s_sbr_cache;

/* Left-sidebar value cache */
static struct {
  uint8_t  mode;
  uint8_t  volume;
  uint8_t  squelch;
  bool     nr_on;
  bool     nb_on;
  bool     hp_inserted;   /* VOL / HP label */
  uint8_t  active_vfo;
  bool     valid;
} s_sbl_cache;

/* ── pwr_compress: fast log2-based amplitude normalise ───────────────────── */
#define PWR_LOG2_FLOOR  (-26.6f)
#define PWR_LOG2_RANGE  ( 26.6f)
static inline float pwr_compress(float pwr)
{
  if (pwr < 1e-9f) return 0.0f;
  uint32_t u; memcpy(&u, &pwr, 4U);
  int32_t e = (int32_t)(u >> 23U) - 127;
  u = (u & 0x007FFFFFU) | 0x3F800000U;
  float m; memcpy(&m, &u, 4U);
  float n = ((float)e + m - 1.0f - PWR_LOG2_FLOOR) * (1.0f / PWR_LOG2_RANGE);
  if (n < 0.0f) return 0.0f;
  if (n > 1.0f) return 1.0f;
  return n;
}

/* ── wf_lut_init: Hermite-spline SDR waterfall palette ──────────────────── *
 *  black → navy → blue → cyan → yellow → orange → red, gamma=1.3.  It ends in
 *  red, not white: a strong carrier stays a colour and does not glare.      */
static void wf_lut_init(void)
{
  static const float sr[11] = { 0,  0,  0,  0,  0,  0,  0, 14, 31, 31, 31};
  static const float sg[11] = { 0,  0,  1,  4, 10, 38, 63, 63, 63, 34,  6};
  static const float sb[11] = { 0,  3, 12, 22, 31, 31, 26,  8,  0,  0,  0};
  float mr[11], mg[11], mb[11];
  mr[0] = sr[1]-sr[0]; mg[0] = sg[1]-sg[0]; mb[0] = sb[1]-sb[0];
  mr[10]= sr[10]-sr[9];mg[10]= sg[10]-sg[9];mb[10]= sb[10]-sb[9];
  for (int i = 1; i < 10; i++) {
    mr[i] = 0.5f*(sr[i+1]-sr[i-1]);
    mg[i] = 0.5f*(sg[i+1]-sg[i-1]);
    mb[i] = 0.5f*(sb[i+1]-sb[i-1]);
  }
  for (int i = 0; i <= 255; i++) {
    float n = (float)i / 255.0f;
    float ng = (n > 0.0f) ? expf(1.3f * logf(n)) : 0.0f;
    float pos = ng * 10.0f;
    int lo = (int)pos;
    if (lo >= 10) {
      s_wf_lut[i] = SWAP16((uint16_t)((31U<<11)|(6U<<5)));
      continue;
    }
    float t = pos-(float)lo, t2=t*t, t3=t2*t;
    float h00=2*t3-3*t2+1, h10=t3-2*t2+t, h01=-2*t3+3*t2, h11=t3-t2;
    int r=(int)(h00*sr[lo]+h10*mr[lo]+h01*sr[lo+1]+h11*mr[lo+1]);
    int g=(int)(h00*sg[lo]+h10*mg[lo]+h01*sg[lo+1]+h11*mg[lo+1]);
    int b=(int)(h00*sb[lo]+h10*mb[lo]+h01*sb[lo+1]+h11*mb[lo+1]);
    if (r<0)r=0; else if (r>31)r=31;
    if (g<0)g=0; else if (g>63)g=63;
    if (b<0)b=0; else if (b>31)b=31;
    s_wf_lut[i]=SWAP16((uint16_t)(((uint16_t)r<<11)|((uint16_t)g<<5)|(uint16_t)b));
  }
}

/* ── VFO frequency digits ──────────────────────────────────────────────────
 * Anti-aliased bold sans digits from vfo_font.h (tools/gen_vfo_font.py):
 * BIG_W×BIG_H cells for '0'..'9', BIG_DOT_W for '.', 4-bit coverage blended
 * fg-over-bg through a 16-entry LUT (rebuilt only when fg/bg change).
 */
static uint16_t s_big_lut[16];
static uint16_t s_big_lut_fg = 0U, s_big_lut_bg = 0U;
static bool     s_big_lut_ok = false;

static void big_lut_build(uint16_t fg, uint16_t bg)
{
  if (s_big_lut_ok && fg == s_big_lut_fg && bg == s_big_lut_bg) return;
  int32_t fr_ = (fg >> 11) & 31, fg_ = (fg >> 5) & 63, fb_ = fg & 31;
  int32_t br_ = (bg >> 11) & 31, bg_ = (bg >> 5) & 63, bb_ = bg & 31;
  for (int32_t a = 0; a < 16; a++) {
    int32_t r = br_ + ((fr_ - br_) * a + 7) / 15;
    int32_t g = bg_ + ((fg_ - bg_) * a + 7) / 15;
    int32_t b = bb_ + ((fb_ - bb_) * a + 7) / 15;
    s_big_lut[a] = SWAP16((uint16_t)((r << 11) | (g << 5) | b));
  }
  s_big_lut_fg = fg; s_big_lut_bg = bg; s_big_lut_ok = true;
}

/* One glyph row: w px of 4-bpp coverage (high nibble = left pixel). */
static inline void big_glyph_row(uint16_t *ln, uint16_t x, const uint8_t *src, uint16_t w)
{
  for (uint16_t i = 0U; i < w; i += 2U) {
    uint8_t v = src[i >> 1];
    ln[x + i] = s_big_lut[v >> 4];
    if (i + 1U < w) ln[x + i + 1U] = s_big_lut[v & 0x0FU];
  }
}

/* Draw row fr (0..BIG_H-1) of a frequency string ("14.200.000"). */
static void ln_bigstr(uint16_t *ln, uint16_t x, uint16_t fr,
                      const char *s, uint16_t fg, uint16_t bg)
{
  if (fr >= BIG_H) return;
  big_lut_build(fg, bg);
  while (*s) {
    if (*s == '.') {
      big_glyph_row(ln, x, s_vfo_font_dot + (uint32_t)fr * VFO_FONT_DOT_STRIDE, BIG_DOT_W);
      x += BIG_DOT_W;
    } else if (*s >= '0' && *s <= '9') {
      const uint8_t *g = s_vfo_font_digits
          + ((uint32_t)(*s - '0') * BIG_H + fr) * VFO_FONT_STRIDE;
      big_glyph_row(ln, x, g, BIG_W);
      x += BIG_W;
    } else {
      for (uint16_t i = 0U; i < BIG_W; i++) ln[x + i] = s_big_lut[0];
      x += BIG_W;
    }
    s++;
  }
}

/* ── 2× scaled medium digit rendering ────────────────────────────────────── */
/* Main UI text: anti-aliased DejaVu Sans Bold 15 px in a 16-row cell
 * (AA_Med, lcd_render).  Only ink is written — callers pre-fill the row. */
static void ln_medchar(uint16_t *ln, uint16_t x, uint16_t frow,
                       char c, uint16_t fg, uint16_t bg)
{
  char s[2] = { c, '\0' };
  (void)LCD_LineText(ln, x, frow, s, &AA_Med, fg, bg);
}

static uint16_t med_str_w(const char *s)
{
  return LCD_TextWidth(s, &AA_Med);
}

static void ln_medstr(uint16_t *ln, uint16_t x, uint16_t frow,
                      const char *s, uint16_t fg, uint16_t bg)
{
  (void)LCD_LineText(ln, x, frow, s, &AA_Med, fg, bg);
}

/* ── buf_fill ────────────────────────────────────────────────────────────── */
static inline void buf_fill(uint16_t *buf, uint32_t n, uint16_t color)
{
  uint16_t c = SWAP16(color);
  for (uint32_t i = 0; i < n; i++) buf[i] = c;
}

/* ── fmt_1dp ─────────────────────────────────────────────────────────────── *
 * Format a scaled integer (value × 10) as "W.F[unit]" with no floats.
 * e.g. fmt_1dp(buf, 8, 132, 'V') → "13.2V"
 *      fmt_1dp(buf, 8,  15,  0 ) → "1.5"
 * buf must be at least 7 bytes.  Returns pointer to buf for convenience. */
static char *fmt_1dp(char *buf, uint8_t bufsz, int32_t val_x10, char unit)
{
  uint8_t n = 0;
  if (val_x10 < 0) {
    if (n < bufsz - 1U) buf[n++] = '-';
    val_x10 = -val_x10;
  }
  int32_t whole = val_x10 / 10;
  int32_t frac  = val_x10 % 10;
  if (whole >= 100) { if (n < bufsz-1U) buf[n++] = (char)('0' + whole / 100); }
  if (whole >=  10) { if (n < bufsz-1U) buf[n++] = (char)('0' + (whole / 10) % 10); }
  if              (n < bufsz-1U) buf[n++] = (char)('0' + whole % 10);
  if              (n < bufsz-1U) buf[n++] = '.';
  if              (n < bufsz-1U) buf[n++] = (char)('0' + frac);
  if (unit && n < bufsz-1U)      buf[n++] = unit;
  buf[n < bufsz ? n : bufsz - 1U] = '\0';
  return buf;
}

/* ════════════════════════════════════════════════════════════════════════════
 *  SDR_UI_Init
 * ════════════════════════════════════════════════════════════════════════════ */
void SDR_UI_Init(void)
{
  memset(s_spec_buf,  0, sizeof(s_spec_buf));
  memset(s_wf_buf,    0, sizeof(s_wf_buf));
  memset(s_wf_smooth, 0, sizeof(s_wf_smooth));
  s_wf_fill = 0;
  s_spec_py_valid      = false;
  s_spec_skip_hits     = 0U;
  s_spec_draw_hits     = 0U;
  s_spec_partial_count = 0U;
  s_max_spec_partial_us= 0U;
  s_vfo_glyph_count    = 0U;
  s_vfo_skip_count     = 0U;
  s_max_vfo_us         = 0U;
  s_mtr_static_valid   = false;
  s_vfo_cache.valid    = false;
  s_sbr_cache.valid    = false;
  s_sbl_cache.valid    = false;
  s_wf_suppressed      = false;
  wf_lut_init();
}

/* ── Partial-redraw cache invalidation ───────────────────────────────────────
 * Call after a full-screen overlay (e.g. SWR scan) has painted over the normal
 * UI zones.  Every partial-redraw cache (VFO glyph, sidebar values, meter
 * statics, spectrum delta-skip) believes the LCD still shows its last
 * push; without invalidation the next DIRTY_ALL refresh skips those zones and
 * the overlay's pixels stay on screen. */
void SDR_UI_InvalidateCaches(void)
{
  s_vfo_cache.valid    = false;
  s_sbl_cache.valid    = false;
  s_sbr_cache.valid    = false;
  s_spec_py_valid      = false;
  s_mtr_static_valid   = false;  /* force full meter redraw on next tick   */
}

void SDR_UI_InvalidateSpectrum(void) { s_spec_py_valid = false; }

/* The display centre moved from *at to `to`: move a running average with it, so
 * a signal keeps its history while the picture scrolls under the knob.  Whole
 * cells only; *at keeps the remainder.  false = nothing in common any more. */
static bool avg_scroll(float *v, uint16_t n, uint32_t *at, uint32_t to, uint32_t span_hz)
{
  int32_t d = (int32_t)(to - *at);
  if (d == 0) return true;
  if (span_hz == 0U || d >= (int32_t)span_hz || d <= -(int32_t)span_hz) { *at = to; return false; }
  int32_t c = (int32_t)(((int64_t)d * n) / (int32_t)span_hz);
  if (c == 0) return true;
  *at += (uint32_t)(int32_t)(((int64_t)c * (int32_t)span_hz) / n);
  uint16_t m = (uint16_t)((c > 0) ? c : -c);
  if (c > 0) {
    float edge = v[n - 1U];
    memmove(&v[0], &v[m], (size_t)(n - m) * sizeof(float));
    for (uint16_t i = (uint16_t)(n - m); i < n; i++) v[i] = edge;
  } else {
    float edge = v[0];
    memmove(&v[m], &v[0], (size_t)(n - m) * sizeof(float));
    for (uint16_t i = 0U; i < m; i++) v[i] = edge;
  }
  return true;
}

static uint32_t spec_half_span_hz(void);

void SDR_UI_SetSpecCentre(uint32_t hz)
{
  if (!avg_scroll(s_spec_yf, SPEC_W, &s_spec_centre_hz, hz, 2U * spec_half_span_hz()))
    s_spec_avg_valid = false;
}

/* ── Waterfall suppression API ───────────────────────────────────────────── */
void SDR_UI_SetWaterfallSuppressed(bool suppressed)
{
  s_wf_suppressed = suppressed;
}

bool SDR_UI_GetWaterfallSuppressed(void)
{
  return s_wf_suppressed;
}

/* Forward declaration — defined later in this file */
static void     draw_footer_rows(uint32_t half_hz);
/* FFT bins on each side of the carrier in the TX panel; 0 = the footer shows
 * the RX ruler.  Set by SDR_UI_DrawTXSpectrum, cleared at the end of TX. */
static uint16_t s_tx_ruler_bins  = 0U;
static float    s_tx_ruler_bin_hz = 0.0f;
static uint32_t spec_push_partial(uint16_t x_lo, uint16_t x_hi);
static uint32_t zone_push_partial(const uint16_t *buf, uint16_t y0, uint16_t h,
                                  uint16_t x_lo, uint16_t x_hi);

static void (*s_yield)(void) = NULL;
void SDR_UI_SetYield(void (*yield)(void)) { s_yield = yield; }
static void ui_yield(void) { if (s_yield != NULL) s_yield(); }

/* ── TX mode UI policy ───────────────────────────────────────────────────────
 * SetTXMode: called from csdr_apply_tx on every TX/RX transition.
 *   RX→TX: blank SPEC and WF zones immediately so the display switches
 *           without waiting for the first FFT frame.
 *   TX→RX: reset zone-blank flag so the next TX session re-blanks; also
 *           invalidate the RX spectrum prev-row cache so the first post-TX
 *           spectrum draw repaints from scratch rather than delta-skipping. */
bool SDR_UI_IsTXZoneBlanked(void) { return s_tx_zone_blanked; }

void SDR_UI_SetTXMode(bool tx_active)
{
  if (s_ui_overlay) {
    /* Remember the wanted zone state; SDR_UI_SetOverlayActive(false) blanks. */
    s_tx_zone_blanked = tx_active;
    s_spec_py_valid   = false;
    if (!tx_active) s_tx_ruler_bins = 0U;
    return;
  }
  if (tx_active) {
    if (!s_tx_zone_blanked) {
      /* Blank SPEC zone — fill and push all strips */
      buf_fill(&s_spec_buf[0][0], (uint32_t)SPEC_H * SPEC_W, UI_SPEC_BG);
      for (uint16_t strip = 0U; strip < SPEC_H; strip += SPEC_CHUNK_ROWS) {
        uint16_t rows = (uint16_t)(SPEC_H - strip);
        if (rows > SPEC_CHUNK_ROWS) rows = SPEC_CHUNK_ROWS;
        LCD_Wait();
        LCD_PushWindowAsync(SPEC_X, (uint16_t)(SPEC_Y + strip),
                            (uint16_t)(SPEC_X + SPEC_W - 1U),
                            (uint16_t)(SPEC_Y + strip + rows - 1U),
                            &s_spec_buf[strip][0], (uint32_t)SPEC_W * rows * 2U);
        ui_yield();
      }
      /* Blank WF zone */
      memset(s_wf_buf, 0, sizeof(s_wf_buf));
      for (uint16_t strip = 0U; strip < WF_H; strip += SPEC_CHUNK_ROWS) {
        uint16_t rows = (uint16_t)(WF_H - strip);
        if (rows > SPEC_CHUNK_ROWS) rows = SPEC_CHUNK_ROWS;
        LCD_Wait();
        LCD_PushWindowAsync(WF_X, (uint16_t)(WF_Y + strip),
                            (uint16_t)(WF_X + WF_W - 1U),
                            (uint16_t)(WF_Y + strip + rows - 1U),
                            &s_wf_buf[strip][0], (uint32_t)WF_W * rows * 2U);
        ui_yield();
      }
      LCD_Wait();
      s_tx_zone_blanked = true;
      /* Invalidate delta-skip cache now: even if do_trip() fires before
       * SetTXMode(false) is called (race via cat_tx_dirty, up to 10 ms),
       * the first post-TX DrawSpectrum will do a full redraw rather than
       * comparing new RX peaks against stale pre-TX peaks and delta-skipping. */
      s_spec_py_valid   = false;
    }
  } else {
    s_tx_zone_blanked = false;
    s_spec_py_valid   = false;
    if (s_tx_ruler_bins != 0U) {
      s_tx_ruler_bins = 0U;
      draw_footer_rows(spec_half_span_hz());
    }
  }
}

/* SDR_UI_DrawTXSpectrum – compact 128 px audio-band spectrum for TX monitor.
 *
 * First call per TX session: lazily blanks the full SPEC and WF zones once,
 * then on every subsequent call redraws only the TX_PANEL_W (128 px) centred
 * strip — FMC traffic proportional to panel width, not full display width.
 *
 * Render path:
 *   – bpp = n_vis / TX_PANEL_W → near-native bin density, no stretching.
 *   – Audio-band window: ±3.5 kHz (USB/LSB/CW), ±6 kHz (AM), ±8 kHz (FM).
 *   – Renders into s_spec_buf columns [TX_PANEL_X .. TX_PANEL_X+TX_PANEL_W-1].
 *   – Pushed via spec_push_partial: ≈ 2.1 ms for 128 × SPEC_H px strip.
 *   – Scrolls the WF down one row at panel columns only: ≈ 1 ms.
 *   – Reuses s_spec_py, s_spec_buf, s_wf_smooth, s_wf_buf (mutually exclusive
 *     with RX DrawSpectrum / WaterfallPush). */
void SDR_UI_DrawTXSpectrum(const float *fft_db, uint16_t bins,
                            uint8_t mode, uint32_t sr)
{
  if (s_ui_overlay) return;   /* full-screen overlay (menu) owns the LCD */
  if (!bins || !sr) return;

  /* ── Audio band window ───────────────────────────────────────────────────── *
   * fft_db is linear power after fftshift: [0]=−Fs/2, [bins/2]=DC,
   * [bins−1]≈+Fs/2.  We show a ±half_hz window centred on DC.               */
  float    hz_per_bin = (float)sr / (float)bins;
  float    half_hz    = (mode == 0U) ? 6000.0f          /* AM   ±6 kHz  */
                      : (mode == 1U) ? 8000.0f           /* FM   ±8 kHz  */
                                     : 3500.0f;          /* SSB/CW ±3.5 kHz */
  uint16_t half_span  = (uint16_t)(half_hz / hz_per_bin + 0.5f);
  if (half_span < 4U) half_span = 4U;

  uint16_t b_center = (uint16_t)(bins >> 1U);
  uint16_t b_lo     = (b_center > half_span) ? (uint16_t)(b_center - half_span) : 0U;
  uint16_t b_hi     = (uint16_t)(b_center + half_span);
  if (b_hi >= bins) b_hi = (uint16_t)(bins - 1U);
  uint16_t n_vis    = (uint16_t)(b_hi - b_lo + 1U);
  const float bpp = (float)n_vis / (float)TX_PANEL_W;

  /* First frame of an over, or another mode width: the ruler follows the panel.
   * Drawn before anything reads fft_db, which the yield may refresh. */
  if (half_span != s_tx_ruler_bins) {
    s_tx_ruler_bins   = half_span;
    s_tx_ruler_bin_hz = hz_per_bin;
    draw_footer_rows(spec_half_span_hz());
    ui_yield();
  }

  /* ── Column peak rows — reuse s_spec_py (mutually exclusive with RX path) ─ */
  const uint16_t NO_SIG   = (uint16_t)(SPEC_H - 1U);
  const uint16_t fill_bot = (uint16_t)(SPEC_H - 2U);
  for (uint16_t x = 0U; x < TX_PANEL_W; x++) {
    float    fbin = (float)b_lo + (float)x * bpp;
    uint16_t bi   = (uint16_t)(fbin + 0.5f);
    if (bi >= bins) bi = (uint16_t)(bins - 1U);
    float    p    = pwr_compress(fft_db[bi]);
    uint16_t h    = (uint16_t)(p * (float)(SPEC_H - 2U) + 0.5f);
    if (h > fill_bot) h = fill_bot;
    s_spec_py[x]  = (h > 0U) ? (uint16_t)(SPEC_H - 1U - h) : NO_SIG;
  }

  /* ── Pixel colors ───────────────────────────────────────────────────────── *
   * Amber-orange trace distinguishes the TX spectrum from the RX icy-blue
   * palette at a glance.                                                     */
  const uint16_t tx_trace_sw = SWAP16(0xFCA0U);/* amber-orange: R=31,G=37,B=0 */
  const uint16_t bg_sw      = SWAP16(UI_SPEC_BG);
  const uint16_t grid_sw    = SWAP16(UI_SPEC_GRID);
  const uint16_t div_sw     = SWAP16(UI_DIVIDER);
  /* DC (0 Hz) reference column — panel-local */
  const uint16_t cx_panel   = (uint16_t)((float)half_span / bpp + 0.5f);

  /* ── Clear panel columns and render into s_spec_buf ────────────────────── */
  for (uint16_t y = 0U; y < (uint16_t)(SPEC_H - 1U); y++) {
    uint16_t *rp = &s_spec_buf[y][TX_PANEL_X];
    for (uint16_t x = 0U; x < TX_PANEL_W; x++) rp[x] = bg_sw;
    if ((y % 6U == 0U)) rp[cx_panel] = grid_sw;
  }

  /* Amber analyzer trace — same 1-px polyline style as the RX spectrum */
  {
    uint16_t y_prev = (s_spec_py[0] > fill_bot) ? fill_bot : s_spec_py[0];
    for (uint16_t x = 0U; x < TX_PANEL_W; x++) {
      uint16_t y_cur = (s_spec_py[x] > fill_bot) ? fill_bot : s_spec_py[x];
      uint16_t y0    = (y_cur < y_prev) ? y_cur : y_prev;
      uint16_t y1    = (y_cur < y_prev) ? y_prev : y_cur;
      for (uint16_t y = y0; y <= y1; y++)
        s_spec_buf[y][TX_PANEL_X + x] = tx_trace_sw;
      y_prev = y_cur;
    }
  }

  /* "TX" label — anchored to panel left edge */
  for (uint16_t fr = 0U; fr < (uint16_t)AA_SmallB.height; fr++) {
    uint16_t r = (uint16_t)(2U + fr);
    if (r < (uint16_t)(SPEC_H - 1U))
      (void)LCD_LineText(s_spec_buf[r], (uint16_t)(TX_PANEL_X + 4U), fr,
                         "TX", &AA_SmallB, UI_TX_BG, UI_SPEC_BG);
  }

  /* Bottom divider — panel columns only */
  uint16_t *div_row = &s_spec_buf[SPEC_H - 1U][TX_PANEL_X];
  for (uint16_t x = 0U; x < TX_PANEL_W; x++) div_row[x] = div_sw;

  /* ── Compact async SPEC push: TX_PANEL_W × SPEC_H px ≈ 2.1 ms ──────────── */
  (void)spec_push_partial(TX_PANEL_X, (uint16_t)(TX_PANEL_X + TX_PANEL_W - 1U));

  /* ── TX waterfall ────────────────────────────────────────────────────────── *
   * Newest row on top, history moves down: same direction as the RX waterfall,
   * which continues on this buffer when the over ends.                       */
  for (uint16_t b = b_lo; b <= b_hi; b++)
    s_wf_smooth[b] = WF_SMOOTH_TX * s_wf_smooth[b]
                   + (1.0f - WF_SMOOTH_TX) * fft_db[b];

  /* s_wf_buf must not be written while any previous WF DMA is still reading it. */
  LCD_Wait();
  for (uint16_t y = (uint16_t)(WF_H - 1U); y > 0U; y--)
    memcpy(&s_wf_buf[y][TX_PANEL_X], &s_wf_buf[y - 1U][TX_PANEL_X],
           TX_PANEL_W * sizeof(uint16_t));
  uint16_t *wf_row = &s_wf_buf[0][TX_PANEL_X];
  for (uint16_t x = 0U; x < TX_PANEL_W; x++) {
    float    fbin = (float)b_lo + (float)x * bpp;
    uint16_t bi   = (uint16_t)(fbin + 0.5f);
    if (bi >= bins) bi = (uint16_t)(bins - 1U);
    int idx = (int)(pwr_compress(s_wf_smooth[bi]) * 255.0f + 0.5f);
    if (idx < 0) idx = 0; else if (idx > 255) idx = 255;
    wf_row[x] = s_wf_lut[(uint8_t)idx];
  }

  /* Ends with LCD_Wait(): csdr_refresh_display may follow in the same loop
   * pass with synchronous pushes, which must not overlap a DMA in flight. */
  (void)zone_push_partial(&s_wf_buf[0][0], WF_Y, WF_H, TX_PANEL_X,
                          (uint16_t)(TX_PANEL_X + TX_PANEL_W - 1U));
}

/* ── Spectrum zoom state ─────────────────────────────────────────────────────
 * zoom=0 → ±24kHz   half=128
 * zoom=1 → ±18kHz   half= 96
 * zoom=2 → ±12kHz   half= 64
 * zoom=3 → ±6kHz    half= 32
 * zoom=4 → ±3kHz    half= 16
 * ─────────────────────────────────────────────────────────────────────────── */
static uint8_t  s_spec_zoom     = 0U;
static uint32_t s_spec_sr       = 48000U;
static uint32_t s_spec_orig_sr  = 48000U;   /* SR at DrawFrame (never changes with zoom) */
static uint16_t s_spec_bins     = 256U;
static uint32_t s_footer_freq_hz = 0U;      /* VFO frequency for absolute ruler labels */
static uint32_t s_footer_step_hz = 0U;      /* Tuning step for grid spacing */

#define FMARK_MAX 16U
typedef struct {
  uint16_t px;
  uint16_t lbl_lx;   /* 0xFFFFU = label suppressed */
  char     lbl[10];
} FootMark_t;
static FootMark_t s_fmarks[FMARK_MAX];
static uint8_t    s_n_fmarks = 0U;

static uint32_t pick_grid_hz(uint32_t step_hz, uint32_t half_hz)
{
  /* Target ≤8 intermediate marks per half-span: min grid = half_hz/4.
   * Round up to next multiple of step_hz so marks land on tuning positions.
   * Never finer than 1 kHz: the labels have kHz resolution, and every smaller
   * tuning step divides 1 kHz anyway. */
  if (step_hz == 0U) return 0U;
  if (step_hz < 1000U) step_hz = 1000U;
  uint32_t min_g = half_hz / 4U;
  if (min_g < step_hz) min_g = step_hz;
  return ((min_g + step_hz - 1U) / step_hz) * step_hz;
}

/* Display-crop table (zoom 0 only, others use full decimated FFT) */
static const uint8_t s_zoom_half[SPEC_ZOOM_COUNT] = { 128U, 128U, 128U, 128U };

/* Per-zoom effective sample rate and half-span override for decimation.
 * zoom 0: decimate×1, full ±24kHz FFT (half_ovr=0, uses s_zoom_half[0]=128).
 * zoom 1/2/3: decimate×2/4/8; show full decimated FFT (half_ovr=128). */
static const uint32_t s_zoom_sr_tbl  [SPEC_ZOOM_COUNT] = {48000U, 24000U, 12000U, 6000U};
static const uint8_t  s_zoom_half_ovr[SPEC_ZOOM_COUNT] = {0U, 128U, 128U, 128U};
static uint8_t s_spec_half_ovr = 0U;  /* 0 = use s_zoom_half table; 128 = full FFT */

static void spec_window(uint16_t bins, uint16_t *b0_out, uint16_t *n_vis_out)
{
  uint16_t center = bins >> 1U;
  uint8_t  zh     = s_spec_half_ovr ? s_spec_half_ovr : s_zoom_half[s_spec_zoom];
  uint16_t half   = (uint16_t)((uint32_t)zh * bins / 256U);
  if (half < 1U) half = 1U;
  *b0_out    = (uint16_t)(center - half);
  *n_vis_out = (uint16_t)(half << 1U);
}

static uint32_t spec_half_span_hz(void)
{
  uint16_t b0, n_vis;
  spec_window(s_spec_bins, &b0, &n_vis);
  (void)b0;
  return (uint32_t)((uint32_t)(n_vis >> 1U) * s_spec_sr / s_spec_bins);
}

/* Format Hz as "MHz.kkk" (e.g. 14225000 → "14.225") using integer only. */
static void fmt_mhz(char *buf, size_t sz, uint32_t hz)
{
  snprintf(buf, sz, "%lu.%03lu",
           (unsigned long)(hz / 1000000U),
           (unsigned long)((hz % 1000000U) / 1000U));
}

/* Edge labels sit at centre ± half span, which is rarely a whole kHz while
 * fine tuning: add the 100 Hz digit then (1 kHz = 80 px at ±3 kHz). */
static void fmt_mhz_edge(char *buf, size_t sz, uint32_t hz)
{
  if (hz % 1000U == 0U) { fmt_mhz(buf, sz, hz); return; }
  hz += 50U;
  snprintf(buf, sz, "%lu.%04lu",
           (unsigned long)(hz / 1000000U),
           (unsigned long)((hz % 1000000U) / 100U));
}

/* ── tx_ruler_marks ──────────────────────────────────────────────────────────
 * Ruler of the TX panel: a tick per kHz and three labels, as offsets from the
 * carrier (the VFO shows its frequency).  Same column mapping as
 * SDR_UI_DrawTXSpectrum.  Returns the carrier column. */
static uint16_t tx_ruler_marks(void)
{
  const float   px_per_bin = (float)TX_PANEL_W / (float)(2U * s_tx_ruler_bins + 1U);
  const int32_t span_khz   = (int32_t)((float)s_tx_ruler_bins * s_tx_ruler_bin_hz * 0.001f);
  const int32_t lbl_khz    = (span_khz >= 7) ? 6 : (span_khz >= 5) ? 5 : 3;
  const float   cx         = (float)TX_PANEL_X + (float)s_tx_ruler_bins * px_per_bin;

  s_n_fmarks = 0U;
  for (int32_t k = -span_khz; k <= span_khz && s_n_fmarks < FMARK_MAX; k++) {
    FootMark_t *m = &s_fmarks[s_n_fmarks++];
    m->px     = (uint16_t)(cx + (float)k * 1000.0f / s_tx_ruler_bin_hz * px_per_bin + 0.5f);
    m->lbl_lx = 0xFFFFU;
    if (k == 0 || k == lbl_khz || k == -lbl_khz) {
      snprintf(m->lbl, sizeof(m->lbl), (k > 0) ? "+%dk" : (k < 0) ? "%dk" : "%d", (int)k);
      m->lbl_lx = (uint16_t)(m->px - LCD_TextWidth(m->lbl, &AA_Small) / 2U);
    }
  }
  return (uint16_t)(cx + 0.5f);
}

/* ── draw_footer_rows ────────────────────────────────────────────────────────
 * Renders FTR_H scanlines into the shared line buffer (480px) and pushes each
 * as a 1-row window.  Footer is 32 rows at 480px = 30,720 bytes total,
 * which at 116.7 ns/byte = ~3.6 ms — well within the audio budget.
 * ─────────────────────────────────────────────────────────────────────────── */
static void draw_footer_rows(uint32_t half_hz)
{
  char lbuf[12] = "";
  char rbuf[12] = "";
  uint16_t rx_x  = 0U;
  uint16_t cx_px = (uint16_t)(LCD_W / 2U);

  if (s_tx_ruler_bins != 0U) {
    cx_px = tx_ruler_marks();
  } else {
  /* ── Left / right edge labels ────────────────────────────────────────────── */
  if (half_hz > 0U) {
    if (s_footer_freq_hz > 0U) {
      uint32_t f_lo = (s_footer_freq_hz > half_hz) ? (s_footer_freq_hz - half_hz) : 0U;
      fmt_mhz_edge(lbuf, sizeof(lbuf), f_lo);
      fmt_mhz_edge(rbuf, sizeof(rbuf), s_footer_freq_hz + half_hz);
    } else {
      uint32_t bk = half_hz / 1000U;
      snprintf(lbuf, sizeof(lbuf), "-%luK", (unsigned long)bk);
      snprintf(rbuf, sizeof(rbuf), "+%luK", (unsigned long)bk);
    }
    rx_x = (uint16_t)(LCD_W - LCD_TextWidth(rbuf, &AA_Small) - 4U);
  }

  /* ── Step-based intermediate grid marks ─────────────────────────────────── */
  s_n_fmarks = 0U;
  if (s_footer_freq_hz > 0U && s_footer_step_hz > 0U && half_hz > 0U) {
    uint32_t grid_hz = pick_grid_hz(s_footer_step_hz, half_hz);
    uint32_t f_left  = (s_footer_freq_hz > half_hz) ? (s_footer_freq_hz - half_hz) : 0U;
    uint32_t f_right = s_footer_freq_hz + half_hz;
    uint32_t span_hz = 2U * half_hz;
    /* edge guard: labels close to the screen edge would overlap the edge labels */
    uint16_t left_guard  = (uint16_t)(LCD_TextWidth(lbuf, &AA_Small) + 8U);
    uint16_t right_guard = (rx_x > 4U) ? (uint16_t)(rx_x - 4U) : 0U;
    /* first grid mark at or above f_left */
    uint32_t f_mark = (grid_hz > 0U) ? ((f_left / grid_hz) * grid_hz) : f_left;
    if (f_mark < f_left) f_mark += grid_hz;
    for (; f_mark <= f_right && s_n_fmarks < FMARK_MAX; f_mark += grid_hz) {
      if (f_mark == s_footer_freq_hz) continue;  /* center drawn separately */
      uint16_t px = (uint16_t)(((uint32_t)(f_mark - f_left) * LCD_W + half_hz) / span_hz);
      if (px < 2U || px >= (uint16_t)(LCD_W - 1U)) continue;
      s_fmarks[s_n_fmarks].px = px;
      fmt_mhz(s_fmarks[s_n_fmarks].lbl, sizeof(s_fmarks[0].lbl), f_mark);
      uint16_t lw = LCD_TextWidth(s_fmarks[s_n_fmarks].lbl, &AA_Small);
      uint16_t lx = (px > lw / 2U) ? (uint16_t)(px - lw / 2U) : 0U;
      if (lx + lw > LCD_W) lx = (uint16_t)(LCD_W - lw);
      /* suppress if would overlap the edge labels */
      s_fmarks[s_n_fmarks].lbl_lx =
        (lx >= left_guard && lx + lw <= right_guard) ? lx : 0xFFFFU;
      s_n_fmarks++;
    }
    /* suppress labels that overlap each other (left-to-right sweep) */
    uint16_t last_rx = 0U;
    for (uint8_t i = 0U; i < s_n_fmarks; i++) {
      if (s_fmarks[i].lbl_lx == 0xFFFFU) continue;
      uint16_t lbl_w = LCD_TextWidth(s_fmarks[i].lbl, &AA_Small);
      if (s_fmarks[i].lbl_lx < last_rx + 4U) {
        s_fmarks[i].lbl_lx = 0xFFFFU;
      } else {
        last_rx = (uint16_t)(s_fmarks[i].lbl_lx + lbl_w);
      }
    }
  }
  }   /* RX ruler */

  /* ── Tick geometry ───────────────────────────────────────────────────────── */
  uint16_t fh       = AA_Small.height;
  uint16_t pad      = (FTR_H - fh) / 2U;
  uint16_t tick_end = (pad >= 2U) ? (uint16_t)(pad - 2U) : 0U;
  uint16_t tmaj0    = (tick_end >= 4U) ? (uint16_t)(tick_end - 4U) : 0U;
  uint16_t tmed0    = (tick_end >= 2U) ? (uint16_t)(tick_end - 2U) : 0U;
  uint16_t tick_maj = SWAP16(UI_STATUS_VAL);
  uint16_t tick_med = SWAP16(UI_SMETER_TICK);

  if (s_ui_overlay) return;   /* marks updated; pushed again on overlay exit */

  for (uint16_t row = 0U; row < FTR_H; row++) {
    uint16_t *ln = LCD_GetLineBuf();
    LCD_LineFill(ln, 0U, LCD_W, UI_BG);

    /* grid ticks: 2-row, dim */
    if (row >= tmed0 && row < tick_end) {
      for (uint8_t i = 0U; i < s_n_fmarks; i++) {
        if (s_fmarks[i].px < LCD_W) ln[s_fmarks[i].px] = tick_med;
      }
    }

    /* center tick: 4-row, bright */
    if (row >= tmaj0 && row < tick_end && cx_px < LCD_W)
      ln[cx_px] = tick_maj;

    if (half_hz > 0U && row >= pad && row < pad + fh) {
      uint16_t frow = row - pad;
      /* edge labels */
      (void)LCD_LineText(ln, 4U,   frow, lbuf, &AA_Small, UI_SMETER_TICK, UI_BG);
      (void)LCD_LineText(ln, rx_x, frow, rbuf, &AA_Small, UI_SMETER_TICK, UI_BG);
      /* grid mark labels */
      for (uint8_t i = 0U; i < s_n_fmarks; i++) {
        if (s_fmarks[i].lbl_lx != 0xFFFFU)
          (void)LCD_LineText(ln, s_fmarks[i].lbl_lx, frow,
                             s_fmarks[i].lbl, &AA_Small, UI_SMETER_TICK, UI_BG);
      }
    }

    LCD_PushWindow(0U, (uint16_t)(FTR_Y + row),
                   (uint16_t)(LCD_W - 1U), (uint16_t)(FTR_Y + row),
                   ln, LCD_W);
  }
}

/* ════════════════════════════════════════════════════════════════════════════
 *  SDR_UI_DrawFrame  – one-time skeleton
 * ════════════════════════════════════════════════════════════════════════════ */
/* yield (may be NULL, e.g. at boot): called every 16 rows, because one full
 * clear takes longer than an audio half (it cost two late blocks on FT8 exit) */
void SDR_UI_DrawFrame(uint32_t sample_rate, uint16_t fft_bins,
                      void (*yield)(void))
{
  s_spec_sr      = sample_rate ? sample_rate : 48000U;
  s_spec_orig_sr = s_spec_sr;
  s_spec_bins    = fft_bins    ? fft_bins    : 256U;

  for (uint16_t y = 0U; y < LCD_H; y += 16U) {
    uint16_t y1 = (uint16_t)(y + 15U);
    if (y1 >= LCD_H) y1 = (uint16_t)(LCD_H - 1U);
    LCD_FillRect(0U, y, (uint16_t)(LCD_W - 1U), y1, UI_BG);
    if (yield != NULL) yield();
  }
  draw_footer_rows(spec_half_span_hz());
}

/* Append " tag" to the header warning string, bounded by its size */
static void hdr_warn_append(char *buf, uint8_t size, uint8_t *pos, const char *tag)
{
  if (*pos > 0U && *pos < (uint8_t)(size - 1U)) buf[(*pos)++] = ' ';
  for (const char *c = tag; *c && *pos < (uint8_t)(size - 1U); c++) {
    buf[(*pos)++] = *c;
  }
}

/* ════════════════════════════════════════════════════════════════════════════
 *  SDR_UI_DrawHeader  (HDR_H=24 rows × LCD_W=480 cols)
 * ════════════════════════════════════════════════════════════════════════════ */
void SDR_UI_DrawHeader(const SDR_UI_State_t *ui)
{
  if (s_ui_overlay) return;   /* full-screen overlay (menu) owns the LCD */
  /* Header text uses AA_Med (anti-aliased Sans Bold 15 px, 16-row cell).
   * The 480-px bar cannot hold every item at once, so:
   *  - AGC/ATT labels are abbreviated ("AGC:A", "ATT:15.5");
   *  - while any warning is active it owns the whole area between ATT and
   *    the voltage — GPS tag and clock are hidden (a warning outranks the
   *    time of day).  A warning too long for AA_Med drops to AA_SmallB so
   *    no tag is lost to truncation. */
  const uint16_t GAP = 6U;              /* text ↔ 1-px divider spacing */

  char vstr[12];
  fmt_1dp(vstr, sizeof(vstr), ui->voltage_x10, 'V');
  uint16_t vcol    = (ui->voltage_x10 < 115 && ui->voltage_x10 > 5)
                     ? UI_STATUS_OFF : UI_STATUS_VAL;
  uint16_t txt_y   = (uint16_t)((HDR_H - AA_Med.height) / 2U);
  uint16_t txt_y8  = (uint16_t)((HDR_H - AA_SmallB.height) / 2U);
  static const char *agc_labels[3] = { "AGC:S", "AGC:F", "AGC:A" };
  const char *agc_str = (ui->agc_speed < 3U) ? agc_labels[ui->agc_speed] : "AGC:S";

  /* ADC clipping: the ATT label becomes a red "OVL" (the attenuation stays
   * readable) — it costs no header width and points at the remedy. */
  char att_hdr[12];
  bool ovl = ui->rx_overload && !ui->tx_mode;
  const char *att_tag = ovl ? "OVL" : "ATT";
  if (ui->att_x2 & 1U)
    snprintf(att_hdr, sizeof(att_hdr), "%s:%u.5", att_tag, ui->att_x2 / 2U);
  else
    snprintf(att_hdr, sizeof(att_hdr), "%s:%u", att_tag, ui->att_x2 / 2U);
  uint16_t att_vc  = ovl ? UI_STATUS_OFF
                         : (ui->rf_agc_on ? UI_STATUS_ON : UI_STATUS_VAL);
  /* FN badge: inverted amber "F" at the very start of the header while the
   * PW-key FN layer is latched; the AGC label shifts right to make room. */
  uint16_t fn_w     = 18U;
  uint16_t agc_x    = ui->fn_active ? (uint16_t)(2U + fn_w + 4U) : 4U;
  uint16_t sep1_x   = (uint16_t)(agc_x + med_str_w(agc_str) + GAP);
  uint16_t att_x    = (uint16_t)(sep1_x + 1U + GAP);
  uint16_t left_end = (uint16_t)(att_x + med_str_w(att_hdr));
  uint16_t volt_x   = (uint16_t)(LCD_W - med_str_w(vstr) - 4U);
  uint16_t sepv_x   = (uint16_t)(volt_x - GAP - 1U);
  /* A right-group item must start here or later so its left divider keeps a
   * GAP clear of the ATT label. */
  int32_t  min_x    = (int32_t)left_end + (int32_t)(2U * GAP + 1U);

  GPSNMEA_Status_t gps;
  GPS_NMEA_GetStatus(&gps);

  /* ── Header warning ──────────────────────────────────────────────────────
   * Self-test failures and, while out-of-band TX is unlocked, a persistent
   * amber "OOB TX" tag (part of the tx_unlock audit trail — the operator can
   * never forget the limiter is lifted). */
  char    warn_str[40] = {0};
  uint8_t pos = 0U;
  if (SelfTest_AnyFail()) {
    warn_str[pos++] = '!';
    for (uint8_t i = 0U; i < SELFTEST_COUNT; i++) {
      if (!g_selftest.items[i].ok) {
        warn_str[pos++] = ' ';
        for (const char *c = g_selftest.items[i].id;
             *c && pos < (uint8_t)(sizeof(warn_str) - 1U); c++) {
          warn_str[pos++] = *c;
        }
      }
    }
  }
  if (TxUnlock_IsUnlocked()) {
    hdr_warn_append(warn_str, (uint8_t)sizeof(warn_str), &pos, "OOB TX");
  }
  /* GPS: stream dropped after it was seen; antenna fault from the module's
   * own detector.  OPEN is only flagged without a fix — a passive antenna
   * also reads OPEN but still tracks, so a fix means it's working. */
  if (gps.seen && gps.state == GPSNMEA_NO_DATA) {
    hdr_warn_append(warn_str, (uint8_t)sizeof(warn_str), &pos, "GPS LOST");
  }
  if (gps.ant == GPSNMEA_ANT_SHORT) {
    hdr_warn_append(warn_str, (uint8_t)sizeof(warn_str), &pos, "ANT SHORT");
  } else if (gps.ant == GPSNMEA_ANT_OPEN && gps.state != GPSNMEA_OK) {
    hdr_warn_append(warn_str, (uint8_t)sizeof(warn_str), &pos, "ANT OPEN");
  }
  warn_str[pos] = '\0';
  bool warn_on = (pos > 0U);

  /* Warning mode: divider right after ATT, warning centred up to the volt
   * divider.  AA_Med if it fits, else AA_SmallB (truncated only past that). */
  uint16_t sepw_x  = (uint16_t)(left_end + GAP);
  uint16_t warn_x  = 0U;
  bool     warn_2x = true;
  if (warn_on) {
    uint16_t a0    = (uint16_t)(sepw_x + 1U + GAP);
    uint16_t a1    = (uint16_t)(sepv_x - GAP);
    uint16_t avail = (a1 > a0) ? (uint16_t)(a1 - a0) : 0U;
    uint16_t len    = (uint16_t)strlen(warn_str);
    uint16_t warn_w = med_str_w(warn_str);
    if (warn_w > avail) {
      warn_2x = false;
      while (len > 0U && LCD_TextWidth(warn_str, &AA_SmallB) > avail)
        warn_str[--len] = '\0';
      warn_w = LCD_TextWidth(warn_str, &AA_SmallB);
    }
    warn_x = (avail > warn_w) ? (uint16_t)(a0 + (avail - warn_w) / 2U) : a0;
  }

  /* ── Normal mode: RTC clock HH:MM:SS, then "GPS nn" to its left ─────────
   * GPS tag hidden until the first NMEA byte since boot (no module fitted =
   * no clutter).  Green = RMC fix, gray = data but no fix, red "--" = stream
   * lost.  Fixed 6-char width so the header layout doesn't jitter. */
  bool     clk_on = false, gps_on = false;
  uint16_t clock_x = 0U, sepc_x = 0U, gps_x = 0U, sepg_x = 0U;
  char     clk_str[9];
  char     gps_str[8] = {0};
  uint16_t gps_col = UI_STATUS_HINT;
  if (!warn_on) {
    int32_t cx = (int32_t)sepv_x - (int32_t)GAP - (int32_t)med_str_w("00:00:00");
    if (cx >= min_x) {
      uint8_t clk_h, clk_m, clk_s;
      RTC_Clock_GetTime(&clk_h, &clk_m, &clk_s);
      /* Range-clamp keeps each field at 2 digits — guards a garbage RTC read
       * and lets the compiler prove the buffer fits (-Wformat-truncation) */
      snprintf(clk_str, sizeof(clk_str), "%02u:%02u:%02u",
               (unsigned)(clk_h % 24U), (unsigned)(clk_m % 60U), (unsigned)(clk_s % 60U));
      clk_on  = true;
      clock_x = (uint16_t)cx;
      sepc_x  = (uint16_t)(clock_x - GAP - 1U);
      if (gps.seen) {
        int32_t gx = (int32_t)sepc_x - (int32_t)GAP - (int32_t)med_str_w("GPS 00");
        if (gx >= min_x) {
          if (gps.state == GPSNMEA_NO_DATA) {
            snprintf(gps_str, sizeof(gps_str), "GPS --");
            gps_col = UI_STATUS_OFF;
          } else {
            snprintf(gps_str, sizeof(gps_str), "GPS %02u", (unsigned)(gps.sats % 100U));
            gps_col = (gps.state == GPSNMEA_OK) ? UI_STATUS_ON : UI_STATUS_HINT;
          }
          gps_on = true;
          gps_x  = (uint16_t)gx;
          sepg_x = (uint16_t)(gps_x - GAP - 1U);
        }
      }
    }
  }

  for (uint16_t row = 0; row < HDR_H; row++) {
    uint16_t *ln = s_hdr_buf + (uint32_t)row * LCD_W;
    if (row == HDR_H - 1U) {
      LCD_LineFill(ln, 0, LCD_W, UI_DIVIDER);
      continue;
    }
    LCD_LineFill(ln, 0, LCD_W, UI_HDR_BG);
    LCD_LineFill(ln, sep1_x, 1U, UI_DIVIDER);
    LCD_LineFill(ln, sepv_x, 1U, UI_DIVIDER);
    if (warn_on) LCD_LineFill(ln, sepw_x, 1U, UI_DIVIDER);
    if (clk_on)  LCD_LineFill(ln, sepc_x, 1U, UI_DIVIDER);
    if (gps_on)  LCD_LineFill(ln, sepg_x, 1U, UI_DIVIDER);
    if (ui->fn_active && row >= 2U && row < HDR_H - 3U) {
      LCD_LineFill(ln, 2U, fn_w, UI_STATUS_WARN);
    }
    if (row >= txt_y && row < txt_y + AA_Med.height) {
      uint16_t fr = row - txt_y;
      if (ui->fn_active) {
        ln_medstr(ln, (uint16_t)(2U + (fn_w - med_str_w("F")) / 2U), fr, "F",
                  UI_HDR_BG, UI_STATUS_WARN);
      }
      ln_medstr(ln, agc_x, fr, agc_str, UI_STATUS_LBL, UI_HDR_BG);
      ln_medstr(ln, att_x, fr, att_hdr, att_vc,        UI_HDR_BG);
      if (clk_on) ln_medstr(ln, clock_x, fr, clk_str, UI_STATUS_VAL, UI_HDR_BG);
      if (gps_on) ln_medstr(ln, gps_x,   fr, gps_str, gps_col,       UI_HDR_BG);
      ln_medstr(ln, volt_x, fr, vstr, vcol, UI_HDR_BG);
      if (warn_on && warn_2x) {
        ln_medstr(ln, warn_x, fr, warn_str, UI_STATUS_WARN, UI_HDR_BG);
      }
    }
    if (warn_on && !warn_2x &&
        row >= txt_y8 && row < txt_y8 + AA_SmallB.height) {
      (void)LCD_LineText(ln, warn_x, (uint16_t)(row - txt_y8), warn_str, &AA_SmallB,
                         UI_STATUS_WARN, UI_HDR_BG);
    }
  }

  LCD_PushWindow(0U, HDR_Y, (uint16_t)(LCD_W - 1U), HDR_Y2 - 1U,
                 s_hdr_buf, (uint32_t)LCD_W * HDR_H);
}

/* ════════════════════════════════════════════════════════════════════════════
 *  SDR_UI_DrawSidebarLeft  (SBL_W=82 = 80-px frame + 2-px gap × SBL_H=96)
 *
 *  4 items × 24 rows each:
 *   0: Mode   1: NR/NB   2: VOL   3: SQL
 *  (VFO A/B đã hiển thị bằng tiền tố A/B trước tần số — không lặp lại ở đây)
 * ════════════════════════════════════════════════════════════════════════════ */
void SDR_UI_DrawSidebarLeft(const SDR_UI_State_t *ui)
{
  if (s_ui_overlay) return;   /* full-screen overlay (menu) owns the LCD */
  /* Cache guard — skip rebuild when nothing changed */
  if (s_sbl_cache.valid
      && s_sbl_cache.mode       == ui->mode
      && s_sbl_cache.volume     == ui->volume
      && s_sbl_cache.squelch    == ui->squelch
      && s_sbl_cache.nr_on      == ui->nr_on
      && s_sbl_cache.nb_on      == ui->nb_on
      && s_sbl_cache.hp_inserted == ui->hp_inserted) return;

  s_sbl_cache.mode       = ui->mode;
  s_sbl_cache.volume     = ui->volume;
  s_sbl_cache.squelch    = ui->squelch;
  s_sbl_cache.nr_on      = ui->nr_on;
  s_sbl_cache.nb_on      = ui->nb_on;
  s_sbl_cache.hp_inserted = ui->hp_inserted;
  s_sbl_cache.valid      = true;

  char vol_str[6]; snprintf(vol_str, sizeof(vol_str), "%u", ui->volume);
  char sql_str[6]; snprintf(sql_str, sizeof(sql_str), "%u", ui->squelch);

  buf_fill(s_sbl_buf, (uint32_t)SBL_H * SBL_W, UI_SBL_BG);

  /* 4 items × 24 rows = 96 rows (SBL_H).
   * All text in MED (12×16): label left x=2, value right-aligned — same row.
   * val_off=4 → MED rows 4..19 within each 24-px slot.
   * Width budget: "VOL"(36)+"100"(36)+4gap+2+2 = 80px exactly. */
  const uint16_t item_h  = 24U;
  const uint16_t val_off =  4U;

  static const char *const sbl_mode_s[7] = {"AM","FM","USB","LSB","CW","DIGU","DIGL"};
  static const uint16_t sbl_mode_col[7] = {
      UI_MODE_AM, UI_MODE_FM,  UI_MODE_USB, UI_MODE_LSB,
      UI_MODE_CW, UI_MODE_DIGU, UI_MODE_DIGL
  };
  const char *mode_str = (ui->mode < 7U) ? sbl_mode_s[ui->mode] : "---";
  uint16_t    mode_col = (ui->mode < 7U) ? sbl_mode_col[ui->mode] : UI_STATUS_LBL;
  /* Mode value centred — "DIGU"(48 px) leaves no room for a MED label */
  uint16_t    mode_x   = (uint16_t)((SBL_FRAME_W - med_str_w(mode_str)) / 2U);
  uint16_t nr_bg = ui->nr_on ? UI_STATUS_ON : UI_STATUS_OFF;
  uint16_t nb_bg = ui->nb_on ? UI_STATUS_ON : UI_STATUS_OFF;
  uint16_t vol_x = (uint16_t)(SBL_FRAME_W - 2U - med_str_w(vol_str));
  uint16_t sql_x = (uint16_t)(SBL_FRAME_W - 2U - med_str_w(sql_str));

  for (uint8_t i = 0; i < 4U; i++) {
    uint16_t y0 = (uint16_t)(i * item_h);

    for (uint16_t row = 0; row < item_h; row++) {
      uint16_t abs_r = y0 + row;
      if (abs_r >= SBL_H) break;
      uint16_t *ln = s_sbl_buf + (uint32_t)abs_r * SBL_W;

      /* Detached rounded badge frame: rows 0/23 = gap between cells,
       * rows 1/22 = top/bottom edge with corner pixels skipped (rounded
       * look), side rails at x=0/W-1 on rows 2..21 — keeps the existing
       * x=2 text margin clear of the frame */
      if (row == 0U || row == (uint16_t)(item_h - 1U)) continue;
      if (row == 1U || row == (uint16_t)(item_h - 2U)) {
        LCD_LineFill(ln, 1U, (uint16_t)(SBL_FRAME_W - 2U), UI_DIVIDER);
        continue;
      }

      switch (i) {
        case 0:  /* Mode — centred MED, per-mode colour */
          if (row >= val_off && row < val_off + MED_H) {
            uint16_t fr = row - val_off;
            ln_medstr(ln, mode_x, fr, mode_str, mode_col, UI_SBL_BG);
          }
          break;

        case 1:  /* NR / NB colour chips — inset from the frame, corners
                    rounded the same way (cap rows narrowed by 1 px) */
          if (row >= 3U && row <= 20U) {
            bool     cap = (row == 3U || row == 20U);
            uint16_t cw  = cap ? 32U : 34U;
            LCD_LineFill(ln, cap ?  3U :  2U, cw, nr_bg);
            LCD_LineFill(ln, cap ? 45U : 44U, cw, nb_bg);
            if (row >= val_off && row < val_off + MED_H) {
              uint16_t fr = row - val_off;
              ln_medstr(ln, (uint16_t)(19U - med_str_w("NR") / 2U), fr, "NR", UI_BG, nr_bg);
              ln_medstr(ln, (uint16_t)(61U - med_str_w("NB") / 2U), fr, "NB", UI_BG, nb_bg);
            }
          }
          break;

        case 2:  /* VOL — "VOL" left, value right, all MED.  Cắm tai nghe:
                    nhãn thành "HP" xanh (âm lượng đang ra tai nghe, loa tắt) */
          if (row >= val_off && row < val_off + MED_H) {
            uint16_t fr = row - val_off;
            if (ui->hp_inserted)
              ln_medstr(ln,  2U,   fr, "HP",  UI_STATUS_ON,  UI_SBL_BG);
            else
              ln_medstr(ln,  2U,   fr, "VOL", UI_STATUS_LBL, UI_SBL_BG);
            ln_medstr(ln, vol_x, fr, vol_str, UI_STATUS_VAL, UI_SBL_BG);
          }
          break;

        case 3:  /* SQL — "SQL" left, value right, all MED */
          if (row >= val_off && row < val_off + MED_H) {
            uint16_t fr = row - val_off;
            ln_medstr(ln,  2U,   fr, "SQL", UI_STATUS_LBL, UI_SBL_BG);
            ln_medstr(ln, sql_x, fr, sql_str, UI_STATUS_VAL, UI_SBL_BG);
          }
          break;

        default: break;
      }

      /* 1-px side rails — drawn after content so full-width MED glyph cells
       * (e.g. a value right-aligned to x=78) can't punch through the frame */
      LCD_LineFill(ln, 0U, 1U, UI_DIVIDER);
      LCD_LineFill(ln, (uint16_t)(SBL_FRAME_W - 1U), 1U, UI_DIVIDER);
    }
  }

  LCD_PushWindow(SBL_X, SBL_Y,
                 (uint16_t)(SBL_X + SBL_W - 1U), SBL_Y2 - 1U,
                 s_sbl_buf, (uint32_t)SBL_W * SBL_H);
}


/* ════════════════════════════════════════════════════════════════════════════
 *  SDR_UI_DrawSidebarRight  (SBR_W=80 × SBR_H=96)
 *
 *  2 paired text rows + Xiegu-style passband graphic below:
 *    Row 0: BW  <val>   |  ST  <val>
 *    Row 1: MIC <val>   |  AT  <val>
 *    Passband zone (rows 61-95): BW label + trapezoid indicator
 *
 *  Column geometry (left 36 px, right 35 px, 6 px gutter):
 *    Left  col: label at x=2,  value right-aligned to x=38
 *    Right col: label at x=44, value right-aligned to x=79
 *
 *  row_h=26: 2×26=52 px + 9 px top pad = 61 px text area.
 *  Thin separator between rows (1 px at top of row 1).
 *  Cache guard: skip buffer rebuild + push when values unchanged.
 * ════════════════════════════════════════════════════════════════════════════ */
void SDR_UI_DrawSidebarRight(const SDR_UI_State_t *ui)
{
  if (s_ui_overlay) return;   /* full-screen overlay (menu) owns the LCD */

  /* Cache guard — avoid rebuild when nothing changed */
  if (s_sbr_cache.valid
      && s_sbr_cache.bw_hz    == ui->bw_hz
      && s_sbr_cache.step     == ui->step
      && s_sbr_cache.mic_gain == ui->mic_gain
      && s_sbr_cache.rit_hz   == ui->rit_hz
      && s_sbr_cache.mode     == ui->mode) return;

  s_sbr_cache.bw_hz    = ui->bw_hz;
  s_sbr_cache.step     = ui->step;
  s_sbr_cache.mic_gain = ui->mic_gain;
  s_sbr_cache.rit_hz   = ui->rit_hz;
  s_sbr_cache.mode     = ui->mode;
  s_sbr_cache.valid    = true;

  /* Format strings */
  char bw_str[10];
  if (ui->bw_hz >= 10000U) {
    snprintf(bw_str, sizeof(bw_str), "%luK", (unsigned long)(ui->bw_hz / 1000U));
  } else if (ui->bw_hz >= 1000U) {
    uint32_t frac = (ui->bw_hz % 1000U) / 100U;
    if (frac)
      snprintf(bw_str, sizeof(bw_str), "%lu.%luK",
               (unsigned long)(ui->bw_hz / 1000U), (unsigned long)frac);
    else
      snprintf(bw_str, sizeof(bw_str), "%luK", (unsigned long)(ui->bw_hz / 1000U));
  } else {
    snprintf(bw_str, sizeof(bw_str), "%lu", (unsigned long)ui->bw_hz);
  }

  char step_str[8];
  uint32_t st = ui->step;
  if      (st >= 100000U) snprintf(step_str, sizeof(step_str), "100K");
  else if (st >=  10000U) snprintf(step_str, sizeof(step_str), "10K");
  else if (st >=   1000U) snprintf(step_str, sizeof(step_str), "1K");
  else if (st >=    100U) snprintf(step_str, sizeof(step_str), "100");
  else if (st >=     10U) snprintf(step_str, sizeof(step_str), "10");
  else                    snprintf(step_str, sizeof(step_str), "1");

  /* Row 1 left: MIC for voice modes, DG for digital modes.
   * csdr_app passes digi_gain (not mic_gain) in ui->mic_gain when in DIGU/DIGL. */
  bool digi_mode = (ui->mode == (uint8_t)5U || ui->mode == (uint8_t)6U); /* DIGU=5, DIGL=6 */
  char mic_str[8]; snprintf(mic_str, sizeof(mic_str), "%d", (int)ui->mic_gain);
  uint16_t    mic_vc  = digi_mode ? UI_STATUS_ON : UI_STATUS_VAL;

  buf_fill(s_sbr_buf, (uint32_t)SBR_H * SBR_W, UI_SBR_BG);

  /* 4 items × 24 rows = 96 rows (SBR_H), mirroring SBL layout.
   * All text in MED (12×16): label left, value right — same row. */
  const uint16_t item_h  = 24U;
  const uint16_t val_off =  4U;

  /* RIT in Hz.  Menu and FN stop at ±999, CAT at ±9999: "+9999" still fits
   * next to the label (28 + 53 of 84 px). */
  char rit_str[8];
  snprintf(rit_str, sizeof(rit_str), (ui->rit_hz != 0) ? "%+d" : "%d", (int)ui->rit_hz);
  uint16_t rit_vc = (ui->rit_hz != 0) ? UI_STATUS_ON : UI_STATUS_LBL;

  /* SBR_W=88 → budget 84px: "STP"(36)+"100K"(48)=84 ✓  "RIT"(36)+"+500"(48)=84 ✓ */
  const char *mic_lbl_med = digi_mode ? "DG" : "MIC";
  struct { const char *lbl; const char *val; uint16_t vc; } items[4] = {
    { "BW",        bw_str,   UI_FREQ_KHZ },
    { "STP",       step_str, UI_FREQ_KHZ },
    { mic_lbl_med, mic_str,  mic_vc      },
    { "RIT",       rit_str,  rit_vc      },
  };

  for (uint8_t i = 0; i < 4U; i++) {
    uint16_t y0    = (uint16_t)(i * item_h);
    uint16_t val_x = (uint16_t)(SBR_W - 2U - med_str_w(items[i].val));

    for (uint16_t row = 0; row < item_h; row++) {
      uint16_t abs_r = y0 + row;
      if (abs_r >= SBR_H) break;
      uint16_t *ln = s_sbr_buf + (uint32_t)abs_r * SBR_W;

      /* Detached rounded badge frame: rows 0/23 = gap between cells,
       * rows 1/22 = top/bottom edge with corner pixels skipped (rounded
       * look), side rails at x=0/W-1 on rows 2..21 — keeps the existing
       * x=2 text margin clear of the frame */
      if (row == 0U || row == (uint16_t)(item_h - 1U)) continue;
      if (row == 1U || row == (uint16_t)(item_h - 2U)) {
        LCD_LineFill(ln, 1U, (uint16_t)(SBR_W - 2U), UI_DIVIDER);
        continue;
      }

      if (row >= val_off && row < val_off + MED_H) {
        uint16_t fr = row - val_off;
        ln_medstr(ln, 2U,    fr, items[i].lbl, UI_STATUS_LBL,  UI_SBR_BG);
        ln_medstr(ln, val_x, fr, items[i].val, items[i].vc,   UI_SBR_BG);
      }

      /* 1-px side rails — drawn after content so MED glyph background
       * columns can't punch through the frame */
      LCD_LineFill(ln, 0U, 1U, UI_DIVIDER);
      LCD_LineFill(ln, (uint16_t)(SBR_W - 1U), 1U, UI_DIVIDER);
    }
  }

  LCD_PushWindow(SBR_X, SBR_Y,
                 (uint16_t)(SBR_X + SBR_W - 1U), SBR_Y2 - 1U,
                 s_sbr_buf, (uint32_t)SBR_W * SBR_H);
}

/* Forward declaration — defined later in this file */
static void vfo_push_x_band(uint16_t x_lo, uint16_t x_hi,
                             uint16_t row0, uint16_t row1);

/* ════════════════════════════════════════════════════════════════════════════
 *  SDR_UI_DrawVFO  (VFO_W × VFO_H)
 *
 *  64 px: frequency digits rows 2..25, gap, divider row 33,
 *         sub-line rows 41..50.  VFO_SPLIT=28.
 * ════════════════════════════════════════════════════════════════════════════ */
void SDR_UI_DrawVFO(const SDR_UI_State_t *ui)
{
  if (s_ui_overlay) return;   /* full-screen overlay (menu) owns the LCD */
  uint32_t mhz  = ui->freq_hz / 1000000UL;
  uint32_t khz  = (ui->freq_hz % 1000000UL) / 1000UL;
  uint32_t hz_r = ui->freq_hz % 1000UL;
  char mhz_s[6], khz_s[4], hz_s[4];
  snprintf(mhz_s, sizeof(mhz_s), "%lu",   (unsigned long)mhz);
  snprintf(khz_s, sizeof(khz_s), "%03lu", (unsigned long)khz);
  snprintf(hz_s,  sizeof(hz_s),  "%03lu", (unsigned long)hz_r);

  char full_freq[20];
  snprintf(full_freq, sizeof(full_freq), "%s.%s.%s", mhz_s, khz_s, hz_s);

  char sub_str[22] = "";
  if (ui->freq_b_hz > 0U) {
    uint32_t bm = ui->freq_b_hz / 1000000UL;
    uint32_t bk = (ui->freq_b_hz % 1000000UL) / 1000UL;
    uint32_t bh = ui->freq_b_hz % 1000UL;
    const char *pfx = (ui->active_vfo == 0U) ? "B:" : "A:";
    snprintf(sub_str, sizeof(sub_str), "%s%lu.%03lu.%03lu",
             pfx, (unsigned long)bm, (unsigned long)bk, (unsigned long)bh);
  } else if (ui->rit_hz != 0) {
    snprintf(sub_str, sizeof(sub_str), "RIT %+d Hz", (int)ui->rit_hz);
  }

  /* RX = green (subtle), TX = red — per UI spec */
  const char *rt_str       = ui->tx_mode ? "TX" : "RX";
  uint16_t    rt_color     = ui->tx_mode ? UI_TX_BG : UI_RX_BG;

  /* PW badge (TX only) */
  char pw_str[16] = "";
  if (ui->tx_mode) {
    /* Measured fwd power (tandem match); the commanded setpoint only while the
     * envelope is still settling after key-down.  A settled reading of 0 must
     * show 0 W: no output (dead PA, open cable) is what the operator has to
     * see.  Without a PA the drive is forced to 0 (csdr_apply_tx), so there is
     * no power figure to show. */
    if (ui->pa_watts == 0U) {
      strcpy(pw_str, "NO PA");
    } else {
      uint32_t mw = (ui->fwd_valid || ui->fwd_power_mw > 0U)
                  ? ui->fwd_power_mw
                  : (uint32_t)ui->pa_watts * ui->tx_power * 10U;
      snprintf(pw_str, sizeof(pw_str), "%dW", (int)((mw + 500U) / 1000U));
    }
  }

  buf_fill(s_vfo_buf, (uint32_t)VFO_H * VFO_W, UI_VFO_BG);

  const uint16_t freq_top = 2U;
  const uint16_t vfoi_y   = 1U;

  /* Gap between primary and secondary VFO.  Secondary uses MED (12x16 px). */
  const uint16_t sub_y  = (uint16_t)(freq_top + BIG_H + 10U);  /* row 36: below divider */
  const uint16_t div_y  = (uint16_t)(freq_top + BIG_H + 7U);   /* row 33, centred in gap */
  /* RX/TX badge: same height as the frequency digits (rows freq_top..+BIG_H-1),
   * right edge on the S-meter readout column (MTR_W-4) so the VFO row and
   * the meter row below share one right margin.  RX = rounded outline,
   * TX = filled red with white text. */
  const uint16_t rt_bad_w = 40U;
  const uint16_t rt_bad_h = BIG_H;                                    /* 24 */
  const uint16_t rt_bx    = (uint16_t)(VFO_W - 4U - rt_bad_w);        /* 266 */
  const uint16_t rt_by    = freq_top;
  const uint16_t rt_tx    = (uint16_t)(rt_bx + (rt_bad_w - med_str_w(rt_str)) / 2U);
  const uint16_t rt_ty    = (uint16_t)((rt_bad_h - MED_H) / 2U);

  /* Frequency: fixed right edge (digits never jump as the MHz part grows)
   * chosen so the widest normal reading "xx.xxx.xxx" sits centred between
   * the A/B indicator and the badge. */
  const uint16_t vfoi_end  = (uint16_t)(2U + MED_W);
  const uint16_t freq_maxw = (uint16_t)(8U * BIG_W + 2U * BIG_DOT_W);  /* 182 */
  const uint16_t vfo_right_edge =
      (uint16_t)(vfoi_end + (rt_bx - vfoi_end + freq_maxw) / 2U);      /* 231 */
  uint16_t total_w = 0U;
  for (const char *p = full_freq; *p; p++)
    total_w += (*p == '.') ? BIG_DOT_W : BIG_W;
  uint16_t fx_base = (total_w < vfo_right_edge)
      ? (uint16_t)(vfo_right_edge - total_w) : 2U;

  /* VFO_SPLIT defined here (before the row loop) so pw_by can reference it.
   * PW badge starts exactly at the split → always lands in the lower section,
   * so lower_chg alone keeps it current without needing an upper-section push. */
  const uint16_t VFO_SPLIT = 28U;

  for (uint16_t row = 0; row < VFO_H; row++) {
    uint16_t *ln = s_vfo_buf + (uint32_t)row * VFO_W;

    /* Frequency digits — anti-aliased bold sans, single colour */
    if (row >= freq_top && (row - freq_top) < BIG_H) {
      ln_bigstr(ln, fx_base, row - freq_top, full_freq, UI_FREQ_FG, UI_VFO_BG);
    }

    /* Active VFO indicator (2× medium, top-left) */
    if (row >= vfoi_y && (row - vfoi_y) < MED_H) {
      const char *vl = (ui->active_vfo == 0U) ? "A" : "B";
      uint16_t    vc = (ui->active_vfo == 0U) ? UI_STATUS_VAL : UI_STATUS_ON;
      ln_medchar(ln, 2U, row - vfoi_y, *vl, vc, UI_VFO_BG);
    }

    /* Sub-line: secondary VFO freq | RIT offset — MED (12×16) for visibility */
    if (ui->freq_b_hz > 0U) {
      if (row >= sub_y && (row - sub_y) < MED_H)
        ln_medstr(ln, 4U, row - sub_y, sub_str, UI_FREQ_SUB, UI_VFO_BG);
    } else if (ui->rit_hz != 0) {
      if (row >= sub_y && (row - sub_y) < MED_H)
        ln_medstr(ln, 4U, row - sub_y, sub_str, UI_FREQ_SUB, UI_VFO_BG);
    }

    /* RX/TX badge — 1-px rounded corners */
    if (row >= rt_by && row < rt_by + rt_bad_h) {
      uint16_t br   = row - rt_by;
      bool     edge = (br == 0U || br == (uint16_t)(rt_bad_h - 1U));
      bool     near = (br == 1U || br == (uint16_t)(rt_bad_h - 2U));
      uint16_t txt_bg = UI_VFO_BG;
      if (ui->tx_mode) {
        uint16_t in = edge ? 2U : (near ? 1U : 0U);
        LCD_LineFill(ln, (uint16_t)(rt_bx + in),
                     (uint16_t)(rt_bad_w - 2U * in), rt_color);
        txt_bg = rt_color;
      } else if (edge) {
        LCD_LineFill(ln, (uint16_t)(rt_bx + 2U), (uint16_t)(rt_bad_w - 4U), rt_color);
      } else {
        uint16_t in = near ? 1U : 0U;
        LCD_LineFill(ln, (uint16_t)(rt_bx + in), 1U, rt_color);
        LCD_LineFill(ln, (uint16_t)(rt_bx + rt_bad_w - 1U - in), 1U, rt_color);
      }
      if (br >= rt_ty && br < rt_ty + MED_H)
        ln_medstr(ln, rt_tx, br - rt_ty, rt_str,
                  ui->tx_mode ? UI_TX_FG : rt_color, txt_bg);
    }

    /* Watts readout — MED font, right-aligned under TX badge, TX mode only.
     * pw_by = VFO_SPLIT so the wattage text lives entirely in the lower section;
     * lower_chg triggers on tx_power/pa_watts changes → no stale upper rows. */
    if (ui->tx_mode && pw_str[0] != '\0') {
      const uint16_t pw_by = VFO_SPLIT;
      if (row >= pw_by && (row - pw_by) < MED_H) {
        uint16_t med_row = row - pw_by;
        uint16_t pw_len  = med_str_w(pw_str);
        uint16_t pw_x    = (uint16_t)(rt_bx + rt_bad_w - pw_len);
        ln_medstr(ln, pw_x, med_row, pw_str, UI_TX_BG, UI_VFO_BG);
      }
    }

    (void)div_y;
  }

  /* RT badge ("TX"/"RX", rows 2..25) sits in the upper section; tx_mode
   * pushes it on every TX key/unkey (mode is drawn in SBL, not here). */
  bool rp_chg = false;
  rp_chg = !s_vfo_cache.valid
          || s_vfo_cache.tx_mode != ui->tx_mode;

  bool upper_chg = !s_vfo_cache.valid
      || s_vfo_cache.freq_hz    != ui->freq_hz
      || s_vfo_cache.active_vfo != ui->active_vfo
      || rp_chg;

  bool lower_chg = !s_vfo_cache.valid
      || s_vfo_cache.freq_b_hz  != ui->freq_b_hz
      || s_vfo_cache.rit_hz     != ui->rit_hz
      || s_vfo_cache.tx_mode    != ui->tx_mode
      || s_vfo_cache.active_vfo != ui->active_vfo
      || s_vfo_cache.tx_power   != ui->tx_power
      || s_vfo_cache.pa_watts   != ui->pa_watts
      || s_vfo_cache.fwd_power_mw != ui->fwd_power_mw
      || s_vfo_cache.fwd_valid  != ui->fwd_valid
      ;

  /* Glyph-level dirty flags — compare against OLD cache values */
  bool mhz_g  = !s_vfo_cache.valid || strcmp(mhz_s, s_vfo_cache.mhz_s) != 0
                                    || fx_base != s_vfo_cache.fx_base;
  bool khz_g  = !s_vfo_cache.valid || strcmp(khz_s, s_vfo_cache.khz_s) != 0
                                    || fx_base != s_vfo_cache.fx_base;
  bool hz_g   = !s_vfo_cache.valid || strcmp(hz_s,  s_vfo_cache.hz_s)  != 0
                                    || fx_base != s_vfo_cache.fx_base;
  bool vfoi_g = !s_vfo_cache.valid || ui->active_vfo != s_vfo_cache.active_vfo;

  /* Update cache */
  s_vfo_cache.freq_hz    = ui->freq_hz;
  s_vfo_cache.freq_b_hz  = ui->freq_b_hz;
  s_vfo_cache.rit_hz     = ui->rit_hz;
  s_vfo_cache.tx_mode    = ui->tx_mode;
  s_vfo_cache.active_vfo = ui->active_vfo;
  s_vfo_cache.tx_power   = ui->tx_power;
  s_vfo_cache.pa_watts   = ui->pa_watts;
  s_vfo_cache.fwd_power_mw = ui->fwd_power_mw;
  s_vfo_cache.fwd_valid  = ui->fwd_valid;
  strncpy(s_vfo_cache.mhz_s, mhz_s, sizeof(s_vfo_cache.mhz_s) - 1U);
  s_vfo_cache.mhz_s[sizeof(s_vfo_cache.mhz_s) - 1U] = '\0';
  strncpy(s_vfo_cache.khz_s, khz_s, sizeof(s_vfo_cache.khz_s) - 1U);
  s_vfo_cache.khz_s[sizeof(s_vfo_cache.khz_s) - 1U] = '\0';
  strncpy(s_vfo_cache.hz_s,  hz_s,  sizeof(s_vfo_cache.hz_s)  - 1U);
  s_vfo_cache.hz_s[sizeof(s_vfo_cache.hz_s) - 1U] = '\0';
  s_vfo_cache.fx_base = fx_base;
  s_vfo_cache.valid   = true;

  /* Push upper section with glyph-level granularity */
  if (upper_chg) {
    if (mhz_g || rp_chg) {
      /* MHz changed, first draw, or right-panel changed → push full upper section */
      LCD_PushWindow(VFO_X, VFO_Y,
                     (uint16_t)(VFO_X + VFO_W - 1U), (uint16_t)(VFO_Y + VFO_SPLIT - 1U),
                     s_vfo_buf, (uint32_t)VFO_W * VFO_SPLIT);
      s_vfo_glyph_count++;
    } else {
      /* MHz unchanged: push only the sub-bands that changed */
      uint32_t cyc0 = DWT->CYCCNT;

      /* kHz/Hz digit band: dot1 through end of Hz digits */
      if (khz_g || hz_g) {
        uint16_t mhz_len = (uint16_t)strlen(mhz_s);
        uint16_t band_x0 = (uint16_t)(fx_base + (uint32_t)mhz_len * BIG_W);
        uint16_t band_x1 = (uint16_t)(band_x0 + 2U * BIG_DOT_W + 6U * BIG_W - 1U);
        if (band_x1 >= VFO_W) band_x1 = VFO_W - 1U;
        vfo_push_x_band(band_x0, band_x1, freq_top, (uint16_t)(freq_top + BIG_H - 1U));
        s_vfo_glyph_count++;
      }

      /* VFO A/B indicator (2× medium glyph, top-left) */
      if (vfoi_g) {
        uint16_t ind_x1 = (uint16_t)(2U + MED_W + 1U);
        uint16_t ind_y1 = (uint16_t)(vfoi_y + MED_H - 1U);
        if (ind_y1 >= VFO_SPLIT) ind_y1 = VFO_SPLIT - 1U;
        vfo_push_x_band(0U, ind_x1, vfoi_y, ind_y1);
        s_vfo_glyph_count++;
      }

      uint32_t us = ui_cyc_to_us(DWT->CYCCNT - cyc0);
      if (us > s_max_vfo_us) s_max_vfo_us = us;
    }
  } else {
    s_vfo_skip_count++;
  }

  /* Push lower section (sub-line / RIT / TX indicator) */
  if (lower_chg) {
    LCD_PushWindow(VFO_X, (uint16_t)(VFO_Y + VFO_SPLIT),
                   (uint16_t)(VFO_X + VFO_W - 1U), VFO_Y2 - 1U,
                   s_vfo_buf + (uint32_t)VFO_SPLIT * VFO_W,
                   (uint32_t)VFO_W * (VFO_H - VFO_SPLIT));
  }

  RuntimeDiag_VfoReport(s_vfo_glyph_count, s_vfo_skip_count, s_max_vfo_us);
}

/* ── RX S-meter / TX meter — shared bar layout (MTR zone, 310×32) ────────── *
 *
 *  Row map:
 *    rows  0– 9   scale labels (AA_SmallB)                │ right readout:
 *    rows 11–12   ticks                                   │  rows  0–15 big value (2×)
 *    rows 14–27   bar: dark track, coloured fill, peak    │  rows 20–27 small line (AA_Small)
 *    rows 28–31   blank
 *
 *  Scale (RX) follows IARU Region 1: S9 = −73 dBm, 6 dB per S-unit, so the
 *  left part S0..S9 spans −127..−73 dBm (SM_SUNIT_W px per unit) and the
 *  right part S9..S9+60 dB spans SM_OVER_W px.  Fill is green up to S9 and
 *  red above it; a white 2-px mark holds the recent peak (1 s, then falls).
 *  The dBm reading lives here too (no longer in the INFO strip).
 *
 *  Partial redraw: every row is composed by one row renderer from cached
 *  state, and only the row band that changed is pushed —
 *    bar band   (SM_BAR_R0..+SM_BAR_H-1, includes the small readout line)
 *    value band (0..AA_Large.height-1, labels + big readout).
 */
#define SM_LBL_R0      0U
#define SM_TICK_R0    11U
#define SM_TICK_H      2U
#define SM_BAR_R0     14U
#define SM_BAR_H      14U
#define SM_SMALL_R0   20U                       /* AA_Small readout line: rows 20-27 */
#define SM_RD_RIGHT   ((uint16_t)(MTR_W - 4U))  /* readout right edge (exclusive)   */
#define SM_RULER_END  ((uint16_t)(SM_START_X + SM_RULER_W))
#define SM_PEAK_HOLD_MS    1000U
#define SM_PEAK_FALL_DB_S  12.0f               /* 2 S-units per second           */

#if (SM_SMALL_R0 + 8U) > (SM_BAR_R0 + SM_BAR_H)
#  error "S-meter: small readout line must stay inside the bar row band"
#endif
#define SM_RD_MAX_W   80U   /* widest readout: "S9+60" in AA_Large = 73 px */
#if (SM_START_X + SM_RULER_W + 8U) > (MTR_W - 4U - SM_RD_MAX_W)
#  error "S-meter: ruler labels collide with the large readout"
#endif

/* RX meter state (what s_mtr_buf currently shows) */
static uint16_t s_sm_fill_x = 0U;          /* fill covers [SM_START_X, s_sm_fill_x) */
static uint16_t s_sm_peak_x = 0U;          /* peak mark at [peak_x-2, peak_x)       */
static char     s_sm_sstr[16];             /* "S7", "S9+20"                         */
static char     s_sm_dstr[12];             /* "-97dBm"                              */
static uint16_t s_sm_scol = UI_S1_6;
static float    s_sm_pk_dbm  = -200.0f;
static uint32_t s_sm_pk_t    = 0U;         /* tick when the peak was (re)captured   */
static uint32_t s_sm_last_t  = 0U;

/* dBm → fill end column (exclusive), clamped to the ruler. */
static uint16_t sm_dbm_to_x(float dbm)
{
  float x;
  if (dbm <= (float)SM_DBM_S9)
    x = (dbm - (float)SM_DBM_S0) * ((float)SM_SUNIT_W / 6.0f);
  else
    x = (float)(9U * SM_SUNIT_W) + (dbm - (float)SM_DBM_S9) * ((float)SM_OVER_W / 60.0f);
  if (x < 0.0f)               x = 0.0f;
  if (x > (float)SM_RULER_W)  x = (float)SM_RULER_W;
  return (uint16_t)(SM_START_X + (uint16_t)(x + 0.5f));
}

/* Scale labels + ticks for one row.  lbl/tick X are ruler columns. */
static void mtr_scale_row(uint16_t *ln, uint16_t row,
                          const char *const *lbl, const uint16_t *lx,
                          const uint16_t *lcol, uint8_t n)
{
  if (row >= SM_LBL_R0 && row < (uint16_t)(SM_LBL_R0 + AA_SmallB.height)) {
    uint16_t fr = (uint16_t)(row - SM_LBL_R0);
    for (uint8_t t = 0U; t < n; t++) {
      uint16_t hw = (uint16_t)(LCD_TextWidth(lbl[t], &AA_SmallB) / 2U);
      uint16_t x  = (lx[t] >= hw) ? (uint16_t)(lx[t] - hw) : 0U;
      if (x + hw * 2U > SM_RULER_END + 8U)          /* last label: keep off readout */
        x = (uint16_t)(SM_RULER_END + 8U - hw * 2U);
      (void)LCD_LineText(ln, x, fr, lbl[t], &AA_SmallB, lcol[t], UI_MTR_BG);
    }
  }
  if (row >= SM_TICK_R0 && row < (uint16_t)(SM_TICK_R0 + SM_TICK_H)) {
    for (uint8_t t = 0U; t < n; t++) {
      uint16_t x = (lx[t] < SM_RULER_END) ? lx[t] : (uint16_t)(SM_RULER_END - 1U);
      ln[x] = SWAP16(lcol[t]);
    }
  }
}

/* Bar row: track, two-colour fill split at split_x, optional peak mark. */
static void mtr_bar_row(uint16_t *ln, uint16_t fill_x, uint16_t split_x,
                        uint16_t lo_col, uint16_t hi_col, uint16_t peak_x)
{
  const uint16_t trk = SWAP16(UI_SMETER_BG);
  const uint16_t lo  = SWAP16(lo_col);
  const uint16_t hi  = SWAP16(hi_col);
  for (uint16_t x = SM_START_X; x < SM_RULER_END; x++)
    ln[x] = (x < fill_x) ? ((x < split_x) ? lo : hi) : trk;
  if (peak_x >= (uint16_t)(fill_x + 3U) && peak_x <= SM_RULER_END) {
    const uint16_t pk = SWAP16(UI_SMETER_PEAK);
    ln[peak_x - 2U] = pk;
    ln[peak_x - 1U] = pk;
  }
}

static void mtr_push_rows(uint16_t r0, uint16_t r1)
{
  if (r1 >= MTR_H) r1 = (uint16_t)(MTR_H - 1U);
  LCD_PushWindow(MTR_X, (uint16_t)(MTR_Y + r0),
                 (uint16_t)(MTR_X + MTR_W - 1U), (uint16_t)(MTR_Y + r1),
                 s_mtr_buf + (uint32_t)r0 * MTR_W,
                 (uint32_t)MTR_W * (r1 - r0 + 1U));
}

/* ════════════════════════════════════════════════════════════════════════════
 *  RX S-meter
 * ════════════════════════════════════════════════════════════════════════════ */
static void rx_meter_render_rows(uint16_t row0, uint16_t row1)
{
  static const char *const lbl[8] = { "1","3","5","7","9","20","40","60" };
  static const uint16_t lx[8] = {
    SM_START_X + 1U * SM_SUNIT_W, SM_START_X + 3U * SM_SUNIT_W,
    SM_START_X + 5U * SM_SUNIT_W, SM_START_X + 7U * SM_SUNIT_W,
    SM_S9_X,
    SM_S9_X + SM_OVER_W / 3U, SM_S9_X + 2U * SM_OVER_W / 3U, SM_S9_X + SM_OVER_W
  };
  static const uint16_t lcol[8] = {
    UI_SMETER_TICK, UI_SMETER_TICK, UI_SMETER_TICK, UI_SMETER_TICK, UI_SMETER_TICK,
    UI_S9P, UI_S9P, UI_S9P
  };
  uint16_t sx = (uint16_t)(SM_RD_RIGHT - LCD_TextWidth(s_sm_sstr, &AA_Large));
  uint16_t dx = (uint16_t)(SM_RD_RIGHT - LCD_TextWidth(s_sm_dstr, &AA_Small));

  if (row1 >= MTR_H) row1 = (uint16_t)(MTR_H - 1U);
  for (uint16_t row = row0; row <= row1; row++) {
    uint16_t *ln = s_mtr_buf + (uint32_t)row * MTR_W;
    LCD_LineFill(ln, 0U, MTR_W, UI_MTR_BG);
    mtr_scale_row(ln, row, lbl, lx, lcol, 8U);
    /* even S-units: dim minor ticks between the labelled odd ones */
    if (row >= SM_TICK_R0 && row < (uint16_t)(SM_TICK_R0 + SM_TICK_H)) {
      for (uint16_t u = 2U; u <= 8U; u += 2U)
        ln[SM_START_X + u * SM_SUNIT_W] = SWAP16(UI_DIVIDER);
    }
    if (row >= SM_BAR_R0 && row < (uint16_t)(SM_BAR_R0 + SM_BAR_H))
      mtr_bar_row(ln, s_sm_fill_x, SM_S9_X, UI_SMETER_ACT, UI_S9P, s_sm_peak_x);
    if (row < AA_Large.height)
      (void)LCD_LineText(ln, sx, row, s_sm_sstr, &AA_Large, s_sm_scol, UI_MTR_BG);
    if (row >= SM_SMALL_R0 && row < (uint16_t)(SM_SMALL_R0 + AA_Small.height))
      (void)LCD_LineText(ln, dx, (uint16_t)(row - SM_SMALL_R0), s_sm_dstr,
                         &AA_Small, UI_SMETER_TICK, UI_MTR_BG);
  }
}

/* Fold a new reading into the meter state.
 * Returns bit0 = bar/peak/dBm band changed, bit1 = big S-value changed. */
#define SM_CHG_BAR  0x01U
#define SM_CHG_VAL  0x02U
static uint8_t rx_meter_update_state(float dbm)
{
  uint32_t now = HAL_GetTick();
  uint8_t  chg = 0U;

  /* Peak hold: capture, hold SM_PEAK_HOLD_MS, then fall at SM_PEAK_FALL_DB_S. */
  if (dbm >= s_sm_pk_dbm) {
    s_sm_pk_dbm = dbm;
    s_sm_pk_t   = now;
  } else if ((now - s_sm_pk_t) > SM_PEAK_HOLD_MS) {
    s_sm_pk_dbm -= (float)(now - s_sm_last_t) * (SM_PEAK_FALL_DB_S / 1000.0f);
    if (s_sm_pk_dbm < dbm) s_sm_pk_dbm = dbm;
  }
  s_sm_last_t = now;

  uint16_t fill_x = sm_dbm_to_x(dbm);
  uint16_t peak_x = sm_dbm_to_x(s_sm_pk_dbm);
  if (fill_x != s_sm_fill_x || peak_x != s_sm_peak_x) {
    s_sm_fill_x = fill_x;
    s_sm_peak_x = peak_x;
    chg |= SM_CHG_BAR;
  }

  int  d = (int)lroundf(dbm);
  char sstr[16];
  if (d < SM_DBM_S9 + 10) {
    int s = (d - SM_DBM_S0) / 6;                   /* d ≥ S0 → floor            */
    if (d < SM_DBM_S0) s = 0;
    if (s > 9)         s = 9;
    snprintf(sstr, sizeof(sstr), "S%d", s);
  } else {
    int over = ((d - SM_DBM_S9) / 10) * 10;
    if (over > 60) over = 60;
    snprintf(sstr, sizeof(sstr), "S9+%d", over);
  }
  uint16_t scol = (d > SM_DBM_S9) ? UI_S9P : UI_S1_6;
  if (strcmp(sstr, s_sm_sstr) != 0 || scol != s_sm_scol) {
    memcpy(s_sm_sstr, sstr, sizeof(s_sm_sstr));
    s_sm_scol = scol;
    chg |= SM_CHG_VAL;
  }

  if (d < -199) d = -199;
  if (d >   99) d =   99;
  char dstr[12];
  snprintf(dstr, sizeof(dstr), "%ddBm", d);
  if (strcmp(dstr, s_sm_dstr) != 0) {
    memcpy(s_sm_dstr, dstr, sizeof(s_sm_dstr));
    chg |= SM_CHG_BAR;
  }
  return chg;
}

static void rx_meter_full(void)
{
  rx_meter_render_rows(0U, (uint16_t)(MTR_H - 1U));
  mtr_push_rows(0U, (uint16_t)(MTR_H - 1U));
  s_mtr_static_valid = true;
}

void SDR_UI_DrawMeter(const SDR_UI_State_t *ui)
{
  if (s_ui_overlay) return;   /* full-screen overlay (menu) owns the LCD */
  (void)rx_meter_update_state(ui->signal_db);
  rx_meter_full();
}

/* ════════════════════════════════════════════════════════════════════════════
 *  SDR_UI_UpdateSMeter  – fast RX meter refresh (10 Hz)
 *
 *  Pushes only the band that changed: bar band (14 rows, also carries the
 *  dBm line) and/or value band (16 rows, labels + 2× S-value).
 * ════════════════════════════════════════════════════════════════════════════ */
void SDR_UI_UpdateSMeter_SetTX(bool tx)
{
  (void)tx;
  s_tx_meter_active = false;
  s_tx_fill_x  = 0xFFFFU;
  s_tx_alc_pct = -1;
  s_tx_swr_x10 = -1;
  s_sm_pk_dbm  = -200.0f;
  s_mtr_static_valid = false;
}
void SDR_UI_UpdateSMeter_SetVoltage(int16_t v_x10) { s_smeter_voltage_x10 = v_x10; }

void SDR_UI_UpdateSMeter(float signal_db)
{
  if (s_ui_overlay) return;   /* full-screen overlay (menu) owns the LCD */
  uint8_t chg = rx_meter_update_state(signal_db);

  if (!s_mtr_static_valid) { rx_meter_full(); return; }

  if (chg & SM_CHG_BAR) {
    uint16_t r1 = (uint16_t)(SM_BAR_R0 + SM_BAR_H - 1U);
    rx_meter_render_rows(SM_BAR_R0, r1);
    mtr_push_rows(SM_BAR_R0, r1);
  }
  if (chg & SM_CHG_VAL) {
    uint16_t r1 = (uint16_t)(AA_Large.height - 1U);
    rx_meter_render_rows(0U, r1);
    mtr_push_rows(0U, r1);
  }
}

/* ════════════════════════════════════════════════════════════════════════════
 *  TX meter — same layout as RX.
 *    bar    : ALC 0..100 %, green to SM_TX_ALC_RED %, red above
 *    big    : SWR value (2×), small "SWR" tag to its left
 *    small  : "ALC nn%"
 * ════════════════════════════════════════════════════════════════════════════ */
#define SM_TX_ALC_RED  75U

static void tx_meter_render_rows(uint16_t row0, uint16_t row1,
                                 uint16_t fill_x, int32_t alc_pct,
                                 int32_t swr_x10)
{
  static const char *const lbl[5] = { "0","25","50","75","100" };
  static const uint16_t lx[5] = {
    SM_START_X, SM_START_X + SM_RULER_W / 4U, SM_START_X + SM_RULER_W / 2U,
    SM_START_X + 3U * SM_RULER_W / 4U, SM_START_X + SM_RULER_W
  };
  static const uint16_t lcol[5] = {
    UI_SMETER_TICK, UI_SMETER_TICK, UI_SMETER_TICK, UI_S9P, UI_S9P
  };
  char swr_val[8];
  fmt_1dp(swr_val, sizeof(swr_val), swr_x10, '\0');
  uint16_t swr_col = (swr_x10 >= 30) ? UI_S9P : (swr_x10 >= 20) ? UI_S7_9 : UI_S1_6;
  char alc_str[16];
  snprintf(alc_str, sizeof(alc_str), "ALC %ld%%", (long)alc_pct);

  uint16_t vx   = (uint16_t)(SM_RD_RIGHT - LCD_TextWidth(swr_val, &AA_Large));
  uint16_t tagx = (uint16_t)(vx - 4U - LCD_TextWidth("SWR", &AA_Small));
  uint16_t tagr = (uint16_t)((AA_Large.height - AA_Small.height) / 2U);
  uint16_t ax   = (uint16_t)(SM_RD_RIGHT - LCD_TextWidth(alc_str, &AA_Small));
  uint16_t split_x = (uint16_t)(SM_START_X + SM_RULER_W * SM_TX_ALC_RED / 100U);

  if (row1 >= MTR_H) row1 = (uint16_t)(MTR_H - 1U);
  for (uint16_t row = row0; row <= row1; row++) {
    uint16_t *ln = s_mtr_buf + (uint32_t)row * MTR_W;
    LCD_LineFill(ln, 0U, MTR_W, UI_MTR_BG);
    mtr_scale_row(ln, row, lbl, lx, lcol, 5U);
    if (row >= SM_BAR_R0 && row < (uint16_t)(SM_BAR_R0 + SM_BAR_H))
      mtr_bar_row(ln, fill_x, split_x, UI_SMETER_ACT, UI_S9P, 0U);
    if (row < AA_Large.height)
      (void)LCD_LineText(ln, vx, row, swr_val, &AA_Large, swr_col, UI_MTR_BG);
    if (row >= tagr && row < (uint16_t)(tagr + AA_Small.height))
      (void)LCD_LineText(ln, tagx, (uint16_t)(row - tagr), "SWR",
                         &AA_Small, UI_SMETER_TICK, UI_MTR_BG);
    if (row >= SM_SMALL_R0 && row < (uint16_t)(SM_SMALL_R0 + AA_Small.height))
      (void)LCD_LineText(ln, ax, (uint16_t)(row - SM_SMALL_R0), alc_str,
                         &AA_Small, UI_SMETER_TICK, UI_MTR_BG);
  }
}

/* ════════════════════════════════════════════════════════════════════════════
 *  SDR_UI_UpdateTXMeters
 *
 *  First TX frame: whole zone.  Afterwards: bar band when ALC moves (it also
 *  carries the "ALC nn%" line), value band when SWR changes.
 * ════════════════════════════════════════════════════════════════════════════ */
void SDR_UI_UpdateTXMeters(int32_t alc_pct, int32_t swr_x10)
{
  if (s_ui_overlay) return;   /* full-screen overlay (menu) owns the LCD */
  if (alc_pct < 0)   alc_pct = 0;
  if (alc_pct > 100) alc_pct = 100;
  if (swr_x10 < 0)   swr_x10 = 0;
  if (swr_x10 > 999) swr_x10 = 999;
  uint16_t fill_x = (uint16_t)(SM_START_X + (uint32_t)alc_pct * SM_RULER_W / 100U);

  if (!s_tx_meter_active) {
    s_tx_meter_active = true;
    tx_meter_render_rows(0U, (uint16_t)(MTR_H - 1U), fill_x, alc_pct, swr_x10);
    mtr_push_rows(0U, (uint16_t)(MTR_H - 1U));
  } else {
    if (fill_x != s_tx_fill_x || alc_pct != s_tx_alc_pct) {
      uint16_t r1 = (uint16_t)(SM_BAR_R0 + SM_BAR_H - 1U);
      tx_meter_render_rows(SM_BAR_R0, r1, fill_x, alc_pct, swr_x10);
      mtr_push_rows(SM_BAR_R0, r1);
    }
    if (swr_x10 != s_tx_swr_x10) {
      uint16_t r1 = (uint16_t)(AA_Large.height - 1U);
      tx_meter_render_rows(0U, r1, fill_x, alc_pct, swr_x10);
      mtr_push_rows(0U, r1);
    }
  }
  s_tx_fill_x  = fill_x;
  s_tx_alc_pct = alc_pct;
  s_tx_swr_x10 = swr_x10;
}

/* ════════════════════════════════════════════════════════════════════════════
 *  SDR_UI_UpdatePAWarn — persistent PA protection warning in the INFO zone.
 *
 *  INFO zone (Y=120..144, 24 px) sits between the S-meter and spectrum.
 *  This zone is NOT touched by any dirty-flag redraw path, so the warning
 *  persists across TX→RX transitions, including PA TRIP.
 *
 *  When PA state is NORMAL the zone is cleared once and then left alone.
 *  When PA state is not NORMAL the zone is redrawn on every call so it
 *  survives SDR_UI_DrawCWText overwriting it.
 * ════════════════════════════════════════════════════════════════════════════ */
void SDR_UI_UpdatePAWarn(PA_State_t state, PA_Fault_t fault)
{
  if (s_ui_overlay) return;   /* full-screen overlay (menu) owns the LCD */
#if INFO_H > 0
  bool active     = (state != PA_STATE_NORMAL);
  bool was_active = (s_pa_warn_drawn != PA_STATE_NORMAL &&
                     s_pa_warn_drawn != (PA_State_t)0xFFU);

  /* No active warning and nothing to clear: nothing to do. */
  if (!active && !was_active) return;

  /* Active warning and no change: still redraw to survive DrawCWText overwrites. */

  s_pa_warn_drawn = state;
  s_pa_wflt_drawn = fault;

  if (!active) {                 /* warning over: back to blank / "[DEC]" */
    SDR_UI_ClearCWText();
    return;
  }

  const char *fault_s = (fault == PA_FAULT_OVERCURRENT) ? "! OVERCURRENT"
                      : (fault == PA_FAULT_OVERTEMP)    ? "! OVERTEMP"
                      : (fault == PA_FAULT_HIGH_SWR)    ? "! HIGH SWR"
                      : (fault == PA_FAULT_INA226)      ? "! INA226 LOST"
                      :                                    "! PA PROTECT";
  const char *state_s = (state == PA_STATE_FOLDBACK)    ? "FOLDBACK"
                      : (state == PA_STATE_LIMIT)        ? "POWER LIMIT"
                      : (state == PA_STATE_TRIP)         ? "TX TRIPPED"
                      : (state == PA_STATE_COOLDOWN)     ? "COOLDOWN"
                      :                                    "";
  uint16_t fg = (state >= PA_STATE_TRIP) ? UI_STATUS_OFF : UI_STATUS_WARN;

  /* Two AA_Small lines inside INFO_H (24 px on ST7796):
   *   line 1 — fault : cell rows 1..10
   *   line 2 — state : cell rows 12..21
   *
   * Only columns [0..SBR_X-1] are written — [SBR_X..LCD_W-1] is left blank
   * (the dBm readout moved into the S-meter zone). */
  const uint16_t WARN_W = (uint16_t)SBR_X;   /* 392 px for ST7796 */
  const uint16_t L1 = 1U;
  const uint16_t L2 = 12U;
  const uint16_t FH = (uint16_t)AA_Small.height;  /* = 10 */

  for (uint16_t r = 0U; r < (uint16_t)INFO_H; r++) {
    uint16_t *ln = s_info_buf[r];
    LCD_LineFill(ln, 0U, WARN_W, UI_MTR_BG);
    if (active) {
      if (r >= L1 && r < L1 + FH)
        (void)LCD_LineText(ln, 8U, r - L1, fault_s, &AA_Small, fg, UI_MTR_BG);
      if (r >= L2 && r < L2 + FH)
        (void)LCD_LineText(ln, 8U, r - L2, state_s, &AA_Small, fg, UI_MTR_BG);
    }
    LCD_PushWindow(0U, (uint16_t)(INFO_Y + r),
                   (uint16_t)(WARN_W - 1U), (uint16_t)(INFO_Y + r),
                   ln, WARN_W);
  }
#else
  (void)state; (void)fault;
#endif
}

/* ── RTC clock wrappers ───────────────────────────────────────────────────── */
void SDR_UI_SetClock(uint8_t h, uint8_t m, uint8_t s)
{
  RTC_Clock_SetTime(h, m, s);
}

void SDR_UI_GetClock(uint8_t *h, uint8_t *m, uint8_t *s)
{
  RTC_Clock_GetTime(h, m, s);
}

/* ── Compat wrappers ─────────────────────────────────────────────────────── */
void SDR_UI_DrawTopBar(const SDR_UI_State_t *ui)
{
  SDR_UI_DrawHeader(ui);
  SDR_UI_DrawVFO(ui);
  SDR_UI_DrawMeter(ui);
}

void SDR_UI_DrawStatusPanel(const SDR_UI_State_t *ui)
{
  SDR_UI_DrawSidebarLeft(ui);
  SDR_UI_DrawSidebarRight(ui);
}

/* ── zone_push_partial ───────────────────────────────────────────────────────
 * Push only columns [x_lo..x_hi] of a full-width (SPEC_W) zone buffer of h
 * rows to the LCD at row y0, chunked by
 * SPEC_CHUNK_ROWS rows.  For each strip, columns are packed into s_spec_strip
 * (a contiguous tile) and sent as a single LCD_PushWindow call, keeping the
 * window-command count the same as a full push while reducing data transfer
 * proportionally to the dirty column fraction.
 * Returns the elapsed µs for the full partial push. */
static uint32_t zone_push_partial(const uint16_t *buf, uint16_t y0, uint16_t h,
                                  uint16_t x_lo, uint16_t x_hi)
{
  uint16_t w    = (uint16_t)(x_hi - x_lo + 1U);
  uint32_t cyc0 = DWT->CYCCNT;
  for (uint16_t strip = 0U; strip < h; strip += SPEC_CHUNK_ROWS) {
    uint16_t rows = (uint16_t)(h - strip);
    if (rows > SPEC_CHUNK_ROWS) rows = SPEC_CHUNK_ROWS;
    /* Wait for previous DMA to finish reading s_spec_strip before overwriting. */
    LCD_Wait();
    for (uint16_t r = 0U; r < rows; r++) {
      memcpy(&s_spec_strip[(uint32_t)r * w],
             &buf[(uint32_t)(strip + r) * SPEC_W + x_lo],
             (uint32_t)w * 2U);
    }
    LCD_PushWindowAsync((uint16_t)(SPEC_X + x_lo), (uint16_t)(y0 + strip),
                        (uint16_t)(SPEC_X + x_hi),
                        (uint16_t)(y0 + strip + rows - 1U),
                        s_spec_strip, (uint32_t)w * rows * 2U);
    RuntimeDiag_MainLoopBeat();
  }
  /* Wait for the final strip DMA before returning so timing is accurate. */
  LCD_Wait();
  return ui_cyc_to_us(DWT->CYCCNT - cyc0);
}

static uint32_t spec_push_partial(uint16_t x_lo, uint16_t x_hi)
{
  return zone_push_partial(&s_spec_buf[0][0], SPEC_Y, SPEC_H, x_lo, x_hi);
}

/* ── vfo_push_x_band ─────────────────────────────────────────────────────────
 * Push a column sub-band of s_vfo_buf to the LCD.  Coordinates are
 * buffer-local (0-based within the VFO zone).  One LCD_PushWindow per row
 * avoids the need for a separate packing buffer while keeping data volume
 * proportional to the number of changed columns. */
static void vfo_push_x_band(uint16_t x_lo, uint16_t x_hi,
                             uint16_t row0, uint16_t row1)
{
  uint16_t w = (uint16_t)(x_hi - x_lo + 1U);
  for (uint16_t row = row0; row <= row1; row++) {
    LCD_PushWindow((uint16_t)(VFO_X + x_lo), (uint16_t)(VFO_Y + row),
                   (uint16_t)(VFO_X + x_hi), (uint16_t)(VFO_Y + row),
                   s_vfo_buf + (uint32_t)row * VFO_W + x_lo, w);
  }
}

/* ════════════════════════════════════════════════════════════════════════════
 *  SDR_UI_DrawSpectrum  – single FMC burst (480×72 = 69,120 px ≈ 8.1 ms)
 *
 *  Grid lines at 75%, 50%, 25% height.  Vertical dots every 40 pixels.
 *  Xiegu-style passband shaded region + bright edge lines + center marker.
 *  Delta-skip: suppresses redraw when spectrum is visually unchanged (< 2px).
 * ════════════════════════════════════════════════════════════════════════════ */
void SDR_UI_DrawSpectrum(const float *fft_db, uint16_t bins,
                          float bw_lo_ratio, float bw_hi_ratio,
                          SDR_UI_State_t *ui)
{
  if (s_ui_overlay) return;   /* full-screen overlay (menu) owns the LCD */
  if (!bins) return;
  uint16_t b0, n_vis;
  spec_window(bins, &b0, &n_vis);
  const float bpp    = (float)n_vis / (float)SPEC_W;
  const float cscale = (float)bins  / (float)n_vis;

  uint32_t now = HAL_GetTick();
  if ((now - s_spec_avg_ms) > SPEC_AVG_GAP_MS) s_spec_avg_valid = false;
  s_spec_avg_ms = now;
  uint16_t hist[64] = {0};

  for (uint16_t x = 0; x < SPEC_W; x++) {
    float    fbin = (float)b0 + (float)x * bpp;
    uint16_t b_lo = (uint16_t)fbin;
    float    t    = fbin - (float)b_lo;
    if (b_lo >= bins) b_lo = (uint16_t)(bins - 1U);
    uint16_t b_hi = (uint16_t)(b_lo + 1U);
    if (b_hi >= bins) b_hi = b_lo;
    float val = (1.0f - t) * fft_db[b_lo] + t * fft_db[b_hi];
    float lvl = pwr_compress(val * s_spec_ref_gain);
    hist[(uint8_t)(lvl * 63.0f)]++;
    if (s_spec_avg_valid) {
      float d = lvl - s_spec_yf[x];
      s_spec_yf[x] += ((d > SPEC_AVG_STEP) ? SPEC_AVG_FAST : SPEC_AVG_SLOW) * d;
    } else {
      s_spec_yf[x] = lvl;
    }
  }
  s_spec_avg_valid = true;

  /* Move the reference level; the running average moves with it. */
  {
    uint16_t cnt = 0U, q = 0U;
    while (q < 63U && (cnt = (uint16_t)(cnt + hist[q])) < SPEC_W / 4U) q++;
    float err = (float)q / 63.0f - SPEC_REF_FLOOR;
    if (err < SPEC_REF_DEAD && err > -SPEC_REF_DEAD) err = 0.0f;
    float ref = s_spec_ref + SPEC_REF_RATE * err;
    if (ref < 0.0f) ref = 0.0f; else if (ref > SPEC_REF_MAX) ref = SPEC_REF_MAX;
    float d = ref - s_spec_ref;
    if (d > 0.002f || d < -0.002f) {
      s_spec_ref      = ref;
      s_spec_ref_gain = exp2f(-ref * PWR_LOG2_RANGE);
      for (uint16_t x = 0; x < SPEC_W; x++) {
        s_spec_yf[x] -= d;
        if (s_spec_yf[x] < 0.0f) s_spec_yf[x] = 0.0f;
      }
    }
  }

  const uint16_t NO_SIG = (uint16_t)(SPEC_H - 1U);
  for (uint16_t x = 0; x < SPEC_W; x++) {
    uint16_t h = (uint16_t)(s_spec_yf[x] * (float)(SPEC_H - 2U) + 0.5f);
    if (h > (uint16_t)(SPEC_H - 2U)) h = (uint16_t)(SPEC_H - 2U);
    s_spec_py[x] = (h > 0U) ? (uint16_t)(SPEC_H - 1U - h) : NO_SIG;
  }

  /* The passband shading and markers are only repainted with the trace, so a
   * new BW / mode / CW pitch needs a full redraw even on a still spectrum. */
  static float s_bw_lo_drawn = 0.0f, s_bw_hi_drawn = 0.0f;
  if (bw_lo_ratio != s_bw_lo_drawn || bw_hi_ratio != s_bw_hi_drawn) {
    s_bw_lo_drawn   = bw_lo_ratio;
    s_bw_hi_drawn   = bw_hi_ratio;
    s_spec_py_valid = false;
  }

  /* One-pass delta scan: find max delta and dirty column bounding box.
   * Full scan (no early-break) lets us track x_lo/x_hi for partial push. */
  uint16_t dirty_x0 = SPEC_W, dirty_x1 = 0U;
  if (s_spec_py_valid) {
    uint16_t max_d = 0U;
    for (uint16_t x = 0U; x < SPEC_W; x++) {
      uint16_t d = (s_spec_py[x] > s_spec_py_prev[x])
                 ? (uint16_t)(s_spec_py[x] - s_spec_py_prev[x])
                 : (uint16_t)(s_spec_py_prev[x] - s_spec_py[x]);
      if (d > max_d) max_d = d;
      if (d >= 2U) {
        if (x < dirty_x0) dirty_x0 = x;
        dirty_x1 = x;
      }
    }
    if (max_d < 2U) {
      s_spec_skip_hits++;
      RuntimeDiag_SpecReport(s_spec_partial_count, s_spec_skip_hits,
                              s_max_spec_partial_us);
      return;
    }
  }
  s_spec_draw_hits++;
  s_spec_py_valid = true;
  const uint16_t moved_x0 = dirty_x0, moved_x1 = dirty_x1;

  /* The trace links neighbouring columns, so a level change at column x also
   * repaints columns x-1 / x+1 — widen the dirty band by one column each side
   * or a partial push leaves a stale trace segment at the band edges. */
  if (dirty_x0 <= dirty_x1) {
    if (dirty_x0 > 0U)                      dirty_x0--;
    if (dirty_x1 < (uint16_t)(SPEC_W - 1U)) dirty_x1++;
  }

  /* Grid lines at 75%, 50%, 25% of height */
  uint16_t g1 = (uint16_t)(SPEC_H - (uint16_t)(0.75f * (float)SPEC_H));
  uint16_t g2 = (uint16_t)(SPEC_H - (uint16_t)(0.50f * (float)SPEC_H));
  uint16_t g3 = (uint16_t)(SPEC_H - (uint16_t)(0.25f * (float)SPEC_H));
  uint16_t cx = SPEC_W / 2U;

  /* zoom_corr scales the ratio (computed against ADC sample rate) to the
   * effective display span — without it the passband region stays fixed-width
   * when zooming in even though the displayed span narrows. */
  float zoom_corr = (s_spec_sr > 0U) ? ((float)s_spec_orig_sr / (float)s_spec_sr) : 1.0f;

  /* Track-mode marker: shift the carrier column off center.  Same Hz→px
   * mapping as the bw ratios below (vs ADC rate, zoom-corrected). */
  if (s_spec_marker_hz != 0 && s_spec_orig_sr > 0U) {
    float mpx_f = (float)s_spec_marker_hz / (float)s_spec_orig_sr
                * (float)SPEC_W * cscale * zoom_corr;
    int32_t mpx = (int32_t)(SPEC_W / 2U)
                + (int32_t)(mpx_f >= 0.0f ? mpx_f + 0.5f : mpx_f - 0.5f);
    if (mpx < 1) mpx = 1;
    if (mpx > (int32_t)(SPEC_W - 2U)) mpx = (int32_t)(SPEC_W - 2U);
    cx = (uint16_t)mpx;
  }

  /* Ratios are signed extents from the carrier column (bw_lo = LEFT extent,
   * bw_hi = RIGHT extent); a negative extent puts that edge on the opposite
   * side of the carrier, so an offset passband (CW: pitch ± bw/2) works. */
  bool bw_lo_ok = (bw_lo_ratio > 0.0001f) || (bw_lo_ratio < -0.0001f);
  bool bw_hi_ok = (bw_hi_ratio > 0.0001f) || (bw_hi_ratio < -0.0001f);
  int32_t pb_l = (int32_t)cx, pb_r = (int32_t)cx;
  {
    float scale = (float)SPEC_W * cscale * zoom_corr;
    float lo_f  = bw_lo_ratio * scale;
    float hi_f  = bw_hi_ratio * scale;
    if (bw_lo_ok)
      pb_l = (int32_t)cx - (int32_t)(lo_f >= 0.0f ? lo_f + 0.5f : lo_f - 0.5f);
    if (bw_hi_ok)
      pb_r = (int32_t)cx + (int32_t)(hi_f >= 0.0f ? hi_f + 0.5f : hi_f - 0.5f);
    if (pb_l < 0) pb_l = 0;
    if (pb_l > (int32_t)(SPEC_W - 1U)) pb_l = (int32_t)(SPEC_W - 1U);
    if (pb_r < 0) pb_r = 0;
    if (pb_r > (int32_t)(SPEC_W - 1U)) pb_r = (int32_t)(SPEC_W - 1U);
  }

  uint16_t spec_sw      = SWAP16(0xFFE0U);   /* analyzer yellow: trace  */
  uint16_t pb_sw        = SWAP16(UI_SPEC_PASS);
  uint16_t cx_sw        = SWAP16(0xFFFFU);   /* bright white centre pixel     */
  uint16_t dot_sw       = SWAP16(UI_SPEC_GRID);
  uint16_t rtty_sw      = SWAP16(0xFC00U);   /* amber-orange: RTTY tone marks */

  /* RTTY tone markers: same Hz→px mapping as the bw ratios / track marker,
   * anchored on the carrier column cx.  -1 = off/off-screen. */
  int32_t rtty_px[2] = { -1, -1 };
  if ((s_rtty_tone_hz[0] != 0 || s_rtty_tone_hz[1] != 0) && s_spec_orig_sr > 0U) {
    float scale = (float)SPEC_W * cscale * zoom_corr / (float)s_spec_orig_sr;
    for (uint8_t i = 0U; i < 2U; i++) {
      if (s_rtty_tone_hz[i] == 0) continue;
      float   px_f = (float)s_rtty_tone_hz[i] * scale;
      int32_t px   = (int32_t)cx
                   + (int32_t)(px_f >= 0.0f ? px_f + 0.5f : px_f - 0.5f);
      if (px >= 0 && px < (int32_t)SPEC_W) rtty_px[i] = px;
    }
  }

  /* Passband shaded region: pb_l..pb_r as computed above.
   * USB: center→right | LSB: left→center | AM/FM: left→right
   * CW: offset span at pitch ± bw/2 (both edges may sit on one side). */
  uint16_t pb_x0 = (uint16_t)pb_l, pb_x1 = (uint16_t)pb_r;
  bool do_shade = (bw_lo_ok || bw_hi_ok) && (pb_r > pb_l);

  for (uint16_t y = 0U; y < (uint16_t)(SPEC_H - 1U); y++) {
    uint16_t *row    = s_spec_buf[y];
    bool      is_grid = (y == g1 || y == g2 || y == g3);
    uint16_t  bg_sw  = is_grid ? SWAP16(UI_SPEC_GRID) : SWAP16(UI_SPEC_BG);

    for (uint16_t x = 0U; x < SPEC_W; x++) row[x] = bg_sw;
    if (!is_grid) {
      for (uint16_t gx = 0U; gx < SPEC_W; gx += 40U) row[gx] = dot_sw;
    }
    /* Passband shaded fill — Xiegu-style; spectrum trace draws on top */
    if (do_shade) {
      for (uint16_t bx = pb_x0; bx <= pb_x1 && bx < SPEC_W; bx++)
        row[bx] = pb_sw;
    }
    /* RTTY tuning markers: dashed (2-on/2-off) amber hairlines behind the
     * trace — visually distinct from the solid white carrier marker. */
    if ((y & 2U) == 0U) {
      if (rtty_px[0] >= 0) row[rtty_px[0]] = rtty_sw;
      if (rtty_px[1] >= 0) row[rtty_px[1]] = rtty_sw;
    }
    /* Center carrier marker: single white pixel. No black flanks — they cause
     * a dark slot across the empty spectrum portion above the noise floor. */
    if (cx < SPEC_W) row[cx] = cx_sw;
  }

  /* Spectrum-analyzer trace — 1-px polyline, no area fill.
   * Each column paints the vertical run between the previous column's level
   * and its own, so steep slopes stay connected instead of breaking into
   * detached dots.  No-signal columns clamp to the baseline row so the trace
   * rests on the noise floor rather than vanishing. */
  const uint16_t fill_bot = (uint16_t)(SPEC_H - 2U);
  {
    uint16_t y_prev = (s_spec_py[0] > fill_bot) ? fill_bot : s_spec_py[0];
    for (uint16_t x = 0U; x < SPEC_W; x++) {
      uint16_t y_cur = (s_spec_py[x] > fill_bot) ? fill_bot : s_spec_py[x];
      uint16_t y0    = (y_cur < y_prev) ? y_cur : y_prev;
      uint16_t y1    = (y_cur < y_prev) ? y_prev : y_cur;
      for (uint16_t y = y0; y <= y1; y++) s_spec_buf[y][x] = spec_sw;
      y_prev = y_cur;
    }
  }

  /* Bottom divider row */
  for (uint16_t x = 0; x < SPEC_W; x++)
    s_spec_buf[SPEC_H - 1U][x] = SWAP16(UI_DIVIDER);

  /* Choose partial or full push.
   * Partial: dirty column band < 75% of display width and cache was valid.
   * Full:    first draw, zoom change, or wide dirty range. */
  bool do_partial = (dirty_x0 <= dirty_x1)
                  && ((uint32_t)(dirty_x1 - dirty_x0 + 1U) < (SPEC_W * 3U / 4U));

  /* Remember only what reaches the LCD.  Columns outside a partial push keep
   * their old reference: recording them as drawn let a slow drift of 1 px per
   * frame add up unseen. */
  if (do_partial) {
    memcpy(&s_spec_py_prev[moved_x0], &s_spec_py[moved_x0],
           (size_t)(moved_x1 - moved_x0 + 1U) * sizeof(s_spec_py[0]));
  } else {
    memcpy(s_spec_py_prev, s_spec_py, sizeof(s_spec_py));
  }

  if (do_partial) {
    uint32_t us = spec_push_partial(dirty_x0, dirty_x1);
    s_spec_partial_count++;
    if (us > s_max_spec_partial_us) s_max_spec_partial_us = us;
  } else {
    /* Full chunked async push — 8-row strips, no abort path for spectrum.
     * LCD_Wait() before each strip ensures the previous DMA has finished
     * (source buffer safe to reuse) and gives audio ISRs a preemption window. */
    for (uint16_t strip = 0U; strip < SPEC_H; strip += SPEC_CHUNK_ROWS) {
      uint16_t rows   = (uint16_t)(SPEC_H - strip);
      if (rows > SPEC_CHUNK_ROWS) rows = SPEC_CHUNK_ROWS;
      uint16_t lcd_y0 = (uint16_t)(SPEC_Y + strip);
      uint16_t lcd_y1 = (uint16_t)(lcd_y0 + rows - 1U);
      LCD_Wait();
      LCD_PushWindowAsync(SPEC_X, lcd_y0,
                          (uint16_t)(SPEC_X + SPEC_W - 1U), lcd_y1,
                          &s_spec_buf[strip][0], (uint32_t)SPEC_W * rows * 2U);
      RuntimeDiag_MainLoopBeat();
    }
    /* Ensure the final strip DMA completes before leaving this function. */
    LCD_Wait();
  }

  RuntimeDiag_SpecReport(s_spec_partial_count, s_spec_skip_hits, s_max_spec_partial_us);
  (void)ui;
}

/* ════════════════════════════════════════════════════════════════════════════
 *  SDR_UI_WaterfallPrecompute  (call from DSP task)
 * ════════════════════════════════════════════════════════════════════════════ */
uint8_t SDR_UI_WaterfallPrecompute(const float *fft_db, uint16_t bins)
{
  RuntimeDiag_UiSectionBegin(RUNTIME_DIAG_UI_WF_PRECOMPUTE);
  uint8_t fill = (uint8_t)(s_wf_fill ^ 1U);
  uint8_t *dst = s_wf_idx[fill];

  uint16_t nb = bins;
  uint16_t b0, nvis;
  spec_window(nb, &b0, &nvis);
  float xs = (float)WF_W / (float)nvis;

  for (uint16_t b = 0; b < nb; b++)
    s_wf_smooth[b] = WF_SMOOTH_ALPHA * s_wf_smooth[b]
                   + (1.0f - WF_SMOOTH_ALPHA) * fft_db[b];

  for (uint16_t x = 0; x < WF_W; x++) {
    float    fbin = (float)x / xs + (float)b0;
    uint16_t b_lo = (uint16_t)fbin;
    float    t    = fbin - (float)b_lo;
    if (b_lo >= nb) b_lo = (uint16_t)(nb - 1U);
    uint16_t b_hi = (uint16_t)(b_lo + 1U);
    if (b_hi >= nb) b_hi = b_lo;
    float pwr = (1.0f - t) * s_wf_smooth[b_lo] + t * s_wf_smooth[b_hi];
    int idx = (int)(pwr_compress(pwr * s_spec_ref_gain) * 255.0f + 0.5f);
    if (idx < 0) idx = 0; else if (idx > 255) idx = 255;
    dst[x] = (uint8_t)idx;
  }

  s_wf_fill = fill;
  RuntimeDiag_UiSectionEnd(RUNTIME_DIAG_UI_WF_PRECOMPUTE);
  return fill;
}

/* ════════════════════════════════════════════════════════════════════════════
 *  SDR_UI_WaterfallPush  (call from UI task)
 *
 *  memmove scroll: shift all rows down by one, write newest at s_wf_buf[0],
 *  then push the full WF zone in SPEC_CHUNK_ROWS strips.  Newest data always
 *  appears at WF_Y (top); history scrolls toward WF_Y2 (bottom).
 *
 *  CPU: memmove (WF_H-1) × WF_W × 2 B ≈ 230 µs on D1 AXI.
 *  DMA: WF_W × WF_H × 2 B = 69,120 B ≈ 8.1 ms over 8-bit FMC.
 *  At 100 ms frame period (10 fps): ~8.3 ms / 100 ms = 8 % FMC time.
 *
 *  Synchronisation invariant:
 *    s_wf_buf must not be modified (memmove or row write) while LCD DMA is
 *    actively reading from it.  Two explicit LCD_Wait() barriers enforce this:
 *      1. Before memmove — guards the entire buffer rewrite.
 *      2. After the final strip push — ensures the function never exits with
 *         an in-flight DMA on s_wf_buf; any subsequent buffer touch is safe.
 *
 *  Skipped when s_wf_suppressed is set by adaptive load control.
 * ════════════════════════════════════════════════════════════════════════════ */
void SDR_UI_WaterfallPush(uint8_t buf_idx)
{
  if (s_ui_overlay) return;   /* full-screen overlay (menu) owns the LCD */
  if (s_wf_suppressed) return;

  RuntimeDiag_UiSectionBegin(RUNTIME_DIAG_UI_WF_SCROLL);

  /* Wait for any in-flight spec DMA before memmove touches s_wf_buf. */
  LCD_Wait();

  memmove(&s_wf_buf[1][0], &s_wf_buf[0][0],
          (WF_H - 1U) * WF_W * sizeof(uint16_t));
  const uint8_t *src = s_wf_idx[buf_idx];
  uint16_t      *row = s_wf_buf[0];
  for (uint16_t x = 0U; x < WF_W; x++) row[x] = s_wf_lut[src[x]];

  /* Synchronous CPU push — no DMA.
   * The ring-buffer code (1 row/frame, async DMA) never produced white screen.
   * The memmove code (9 strips/frame, async DMA) does.  Root-cause hypothesis:
   * DMA2 M2M FIFO (FULL threshold) occasionally generates a spurious extra byte
   * to the FMC data register under SAI DMA bus contention.  At 9 strips × 13fps
   * the FIFO runs ~72× more operations per second than the old ring path; the
   * extra byte shifts the LCD RAMWR counter, eventually desyncing the command
   * stream and producing a fully-white display.  CPU writes are byte-exact. */
  uint32_t cyc0 = DWT->CYCCNT;
  LCD_PushWindow(WF_X, WF_Y,
                 (uint16_t)(WF_X + WF_W - 1U), (uint16_t)(WF_Y + WF_H - 1U),
                 &s_wf_buf[0][0], (uint32_t)WF_W * WF_H);
  uint32_t row_us = ui_cyc_to_us(DWT->CYCCNT - cyc0);

  s_lcd_chunk_count++;
  if (row_us > s_max_chunk_render_us) s_max_chunk_render_us = row_us;

  RuntimeDiag_LcdChunkReport(s_lcd_chunk_count, s_lcd_chunk_abort_count,
                               s_wf_partial_count, s_max_chunk_render_us);

  RuntimeDiag_UiSectionEnd(RUNTIME_DIAG_UI_WF_SCROLL);
}

/* ── Compat: Precompute + Push in one call ───────────────────────────────── */
void SDR_UI_DrawWaterfall(const float *fft_db, uint16_t bins, uint32_t centre_hz)
{
  if (!bins || bins > DSP_FFT_SIZE) return;
  if (!avg_scroll(s_wf_smooth, bins, &s_wf_centre_hz, centre_hz, s_spec_sr))
    memcpy(s_wf_smooth, fft_db, bins * sizeof(float));
  uint8_t idx = SDR_UI_WaterfallPrecompute(fft_db, bins);
  SDR_UI_WaterfallPush(idx);
}

/* ════════════════════════════════════════════════════════════════════════════
 *  Spectrum zoom control
 * ════════════════════════════════════════════════════════════════════════════ */
void SDR_UI_SetSpecZoom(uint8_t zoom)
{
  if (zoom >= SPEC_ZOOM_COUNT) zoom = SPEC_ZOOM_COUNT - 1U;
  s_spec_zoom      = zoom;
  s_spec_sr        = s_zoom_sr_tbl[zoom];
  s_spec_half_ovr  = s_zoom_half_ovr[zoom];
  s_spec_py_valid  = false;   /* force full redraw; old cache mismatches new decimation */
  s_spec_avg_valid = false;
  draw_footer_rows(spec_half_span_hz());
}

uint8_t SDR_UI_GetSpecZoom(void) { return s_spec_zoom; }

void SDR_UI_RedrawFooter(void)
{
  draw_footer_rows(spec_half_span_hz());
}

void SDR_UI_SetFooterFreq(uint32_t freq_hz, uint32_t step_hz)
{
  if (freq_hz == s_footer_freq_hz && step_hz == s_footer_step_hz) return;
  s_footer_freq_hz = freq_hz;
  s_footer_step_hz = step_hz;
  draw_footer_rows(spec_half_span_hz());
}

/* Screen column (spectrum / waterfall, both SPEC_W wide at x=0) → offset
 * in Hz from the display center (= LO center = footer center frequency).
 * Same column↔bin mapping as SDR_UI_DrawSpectrum: column x shows bin
 * b0 + x·n_vis/SPEC_W, and bin k sits (k − bins/2)·sr/bins from center. */
int32_t SDR_UI_SpecColToHz(uint16_t x)
{
  uint16_t b0, n_vis;
  spec_window(s_spec_bins, &b0, &n_vis);
  (void)b0;
  if (x >= SPEC_W) x = (uint16_t)(SPEC_W - 1U);
  int64_t dx2 = 2 * (int64_t)x + 1 - (int64_t)SPEC_W;   /* 2·(x+½−W/2) */
  int64_t num = dx2 * (int64_t)n_vis * (int64_t)s_spec_sr;
  int64_t den = 2 * (int64_t)SPEC_W * (int64_t)s_spec_bins;
  return (int32_t)((num >= 0 ? num + den / 2 : num - den / 2) / den);
}

void SDR_UI_SetSpecMarker(int32_t offset_hz)
{
  if (offset_hz == s_spec_marker_hz) return;
  s_spec_marker_hz = offset_hz;
  /* Force a full spectrum redraw so the marker column moves even when the
   * spectrum content itself is below the delta-skip threshold. */
  s_spec_py_valid = false;
}

void SDR_UI_SetRttyTones(int32_t tone1_hz, int32_t tone2_hz)
{
  if (tone1_hz == s_rtty_tone_hz[0] && tone2_hz == s_rtty_tone_hz[1]) return;
  s_rtty_tone_hz[0] = tone1_hz;
  s_rtty_tone_hz[1] = tone2_hz;
  s_spec_py_valid = false;   /* same full-redraw forcing as SetSpecMarker */
}

/* ── Spectrum skip statistics ─────────────────────────────────────────────── */
void SDR_UI_GetSpecSkipStats(uint32_t *skip_hits, uint32_t *draw_hits)
{
  if (skip_hits) *skip_hits = s_spec_skip_hits;
  if (draw_hits) *draw_hits = s_spec_draw_hits;
}

/* ════════════════════════════════════════════════════════════════════════════
 *  SDR_UI_DrawCWText  –  INFO strip (Y=120..144, 24 px × LCD_W)
 *
 *  Renders decoded CW text in amber (UI_MODE_CW = 0x07FF) centred vertically
 *  in the 24-row INFO zone, using AA_Mono (6-px columns).  Right-fills with spaces
 *  so leftover characters from a previous longer string are erased.
 *
 *  Uses the shared line buffer (LCD_GetLineBuf) to avoid a dedicated 23 KB
 *  static buffer for a 24-row zone.
 * ════════════════════════════════════════════════════════════════════════════ */
#if INFO_H > 0
static bool     s_cw_dec_active = false;
static bool     s_info_msg      = false;   /* a timed status message is shown */
static uint32_t s_info_msg_ms   = 0U;

static void cw_text_draw_rows(const char *text)
{
  if (s_ui_overlay) return;   /* full-screen overlay (menu) owns the LCD */
  uint16_t *ln    = LCD_GetLineBuf();
  uint16_t  txt_y = (uint16_t)((INFO_H - AA_Mono.height) / 2U);
  const uint16_t cwc = 6U;   /* AA_Mono column width (csdr_app counts 6-px columns) */
  /* Decode armed: persistent dim "[DEC] " prefix, decoded text follows in
   * amber.  Not armed (e.g. FT8 status line): text drawn plain, no prefix. */
  const char *prefix = s_cw_dec_active ? SDR_UI_CW_PREFIX : NULL;
  /* Only columns [0..SBR_X-1] are written — [SBR_X..LCD_W-1] is left blank
   * (the dBm readout moved into the S-meter zone). */
  const uint16_t cw_w = (uint16_t)SBR_X;

  for (uint16_t row = 0U; row < INFO_H; row++) {
    LCD_LineFill(ln, 0U, cw_w, UI_BG);
    if ((prefix || text) && row >= txt_y && row < txt_y + AA_Mono.height) {
      uint16_t fr = row - txt_y;
      uint16_t x  = 4U;
      if (prefix) {
        for (const char *p = prefix; *p && x + cwc <= cw_w; p++)
          x = LCD_LineTextN(ln, x, fr, p, 1U, &AA_Mono, UI_STATUS_LBL, UI_BG);
      }
      if (text) {
        for (const char *p = text; *p && x + cwc <= cw_w; p++)
          x = LCD_LineTextN(ln, x, fr, p, 1U, &AA_Mono, UI_MODE_CW, UI_BG);
      }
    }
    LCD_PushWindow(0U, (uint16_t)(INFO_Y + row),
                   (uint16_t)(cw_w - 1U), (uint16_t)(INFO_Y + row),
                   ln, cw_w);
  }
}

void SDR_UI_DrawCWText(const char *text)  { s_info_msg = false; cw_text_draw_rows(text); }
void SDR_UI_ClearCWText(void)             { s_info_msg = false; cw_text_draw_rows(NULL);  }
void SDR_UI_SetCWDecActive(bool on)       { s_cw_dec_active = on; SDR_UI_ClearCWText(); }

void SDR_UI_ShowMessage(const char *text)
{
  cw_text_draw_rows(text);
  s_info_msg    = true;
  s_info_msg_ms = HAL_GetTick();
}

void SDR_UI_InfoTick(void)
{
  if (s_info_msg && !s_ui_overlay && (HAL_GetTick() - s_info_msg_ms) >= SDR_UI_INFO_MSG_MS)
    SDR_UI_ClearCWText();
}

#else
void SDR_UI_DrawCWText(const char *text)  { (void)text; }
void SDR_UI_ClearCWText(void)             {}
void SDR_UI_SetCWDecActive(bool on)       { (void)on; }
void SDR_UI_ShowMessage(const char *text) { (void)text; }
void SDR_UI_InfoTick(void)                {}
#endif

/* ════════════════════════════════════════════════════════════════════════════
 *  SDR_UI_SetOverlayActive — full-screen overlay ownership (menu)
 *
 *  on=true : every zone renderer above returns early, so nothing (CW/RTTY/FT8
 *            text, PA warning, TX meters, footer, TX/RX spectrum…) paints over
 *            the overlay while the main loop keeps running.
 *  on=false: repaint the zones that have no DIRTY_ALL path of their own
 *            (footer, INFO strip, TX blanking) and drop every partial-redraw
 *            cache; the caller then sets display_dirty |= DIRTY_ALL for
 *            HDR/VFO/SBL/SBR/MTR.  SPEC redraws in full on its next frame
 *            (s_spec_py_valid=false), WF is a full-zone push every frame.
 *  No LCD_Clear: a 480×320 CPU fill would stall the audio loop for ~18 ms.
 * ════════════════════════════════════════════════════════════════════════════ */
void SDR_UI_SetOverlayActive(bool on)
{
  if (on == s_ui_overlay) return;
  LCD_Wait();                       /* no zone DMA in flight across the switch */
  s_ui_overlay = on;
  if (on) return;

  SDR_UI_InvalidateCaches();
  s_tx_meter_active = false;        /* TX meter statics repaint on next tick */
  s_tx_fill_x   = 0xFFFFU;
  s_tx_alc_pct  = -1;
  s_tx_swr_x10  = -1;
  draw_footer_rows(spec_half_span_hz());
#if INFO_H > 0
  LCD_FillRect(0U, INFO_Y, (uint16_t)(LCD_W - 1U), (uint16_t)(INFO_Y2 - 1U), UI_BG);
  cw_text_draw_rows(NULL);          /* "[DEC]" prefix when a decoder is armed */
  if (s_pa_warn_drawn != PA_STATE_NORMAL) s_pa_warn_drawn = (PA_State_t)0xFFU;
#endif
  ui_yield();
  if (s_tx_zone_blanked) {          /* TX: SPEC+WF were covered → blank again */
    s_tx_zone_blanked = false;
    SDR_UI_SetTXMode(true);
  }
}

bool SDR_UI_IsOverlayActive(void) { return s_ui_overlay; }
