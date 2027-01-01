/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    sdr_ui.h
  * @brief   CSDR SDR UI – zone layout over FMC LCD (480×320 landscape)
  *
  *  ── 480×320 wide layout (ST7796S / ILI9488) ──────────────────────────────────
  *  ┌─────────────────────────────────────────────────────────────┐  Y=0
  *  │  HEADER  480×24                              13.9V          │
  *  ├──────────────────────────────────┬─────────┬────────────┤  Y=24
  *  │  VFO  310×64                     │ SBL 80  │ SBR 88     │
  *  │  A 14.200.000              RX    │ Mode    │ BW   2.7K  │
  *  │                                  │ NR  NB  │ STP   1K   │
  *  ├──────────────────────────────────┤ VOL 78  │ MIC  25    │
  *  │  METER  310×32                   │ SQL  0  │ RIT   0    │
  *  │  S 1  3  5  7  9  +20 +40        │         │            │
  *  ├──────────────────────────────────┴─────────┴────────────┤  Y=120
  *  │  INFO STRIP  480×24  (function key labels / status text)   │
  *  ├─────────────────────────────────────────────────────────────┤  Y=144
  *  │  SPECTRUM  480×72                                          │
  *  ├─────────────────────────────────────────────────────────────┤  Y=216
  *  │  WATERFALL  480×72                                         │
  *  ├─────────────────────────────────────────────────────────────┤  Y=288
  *  │  FOOTER  480×32   -24k      0      +24k                    │
  *  └─────────────────────────────────────────────────────────────┘  Y=320
  *
  *  Controller is selected by tools/hw_config.py (see lcd_panel_config.h).
  *  Transport: FMC 8080-mode via LCD_PushWindow / LCD_Clear.
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __SDR_UI_H
#define __SDR_UI_H

#ifdef __cplusplus
extern "C" {
#endif

#include "lcd_render.h"    /* SWAP16, AA fonts, LCD_LineFill/Text helpers, LCD_W */
#include "lcd_bus_fmc.h"   /* LCD_PushWindow, LCD_Clear, LCD_FillRect            */
#include "pa_protect.h"    /* PA_State_t, PA_Fault_t for TX warning overlay      */

/* ════════════════════════════════════════════════════════════════════════════
 *  Zone geometry — single 480×320 landscape layout
 * ════════════════════════════════════════════════════════════════════════════ */

/* ── 480×320 layout (9-zone with sidebars) ───────────────────────────────── */
#if (LCD_W != 480U) || (LCD_H != 320U)
#  error "sdr_ui.h: only the 480x320 landscape layout exists — fix orientation in tools/hw_config.py"
#endif

#define HDR_Y    0U
#define HDR_H   24U
#define HDR_Y2  24U

/* VFO + S-meter left (x 0..309), both sidebars grouped on the right:
 * SBL x 310..391 (80-px frame + 2-px blank gap), SBR x 392..479.
 * The gap matches the 2-px gap between vertically stacked badge cells. */
#define SBL_X  310U          /* VFO_X + VFO_W */
#define SBL_W   82U          /* SBL_FRAME_W + SBL_GAP */
#define SBL_FRAME_W 80U      /* framed badge width; layout uses this */
#define SBL_GAP      2U      /* blank columns between SBL and SBR */
#define SBL_Y   24U
#define SBL_H   96U
#define SBL_Y2 120U

#define SBR_W   88U
#define SBR_X  392U          /* LCD_W - SBR_W = 480 - 88 */
#define SBR_Y   24U
#define SBR_H   96U
#define SBR_Y2 120U

#define VFO_X    0U
#define VFO_W  310U
#define VFO_Y   24U
#define VFO_H   64U
#define VFO_Y2  88U

#define MTR_X    0U
#define MTR_W  310U
#define MTR_Y   88U
#define MTR_H   32U
#define MTR_Y2 120U

/* Info strip – spacer between top panel and spectrum */
#define INFO_Y  120U
#define INFO_H   24U
#define INFO_Y2 144U

#define SPEC_X    0U
#define SPEC_W  480U
#define SPEC_Y  144U
#define SPEC_H   72U
#define SPEC_Y2 216U

#define WF_X     0U
#define WF_W   480U
#define WF_Y   216U
#define WF_H    72U
#define WF_Y2  288U

#define FTR_Y  288U
#define FTR_H   32U
#define FTR_Y2 320U

/* No compact STATUS zone on ST7796 */


/* ── Zoom levels: 0=±24k  1=±12k  2=±6k  3=±3k ─────────────────────────── */
#define SPEC_ZOOM_COUNT  4U

/* ── S-meter bar geometry (MTR zone 310×32; layout in sdr_ui.c) ─────────── *
 *  IARU Region 1 scale: S9 = −73 dBm, 6 dB per S-unit.
 *    S0..S9      : SM_SUNIT_W px per unit           (9 × 12 = 108 px)
 *    S9..S9+60 dB: SM_OVER_W px                     (72 px, 1.2 px/dB)
 *  Labels 1-3-5-7-9 and +20/+40/+60 sit on one even 24-px pitch.
 *  Ruler x = SM_START_X .. SM_START_X+SM_RULER_W (4..184); the AA_Large readout
 *  (S-value / SWR) sits right-aligned at x ≤ 308.
 * ─────────────────────────────────────────────────────────────────────────── */
#define SM_START_X    4U
#define SM_SUNIT_W   12U
#define SM_OVER_W    72U
#define SM_RULER_W   (9U * SM_SUNIT_W + SM_OVER_W)   /* 180 px */
#define SM_S9_X      (SM_START_X + 9U * SM_SUNIT_W)  /* 112    */
#define SM_DBM_S0    (-127)                          /* S0 edge */
#define SM_DBM_S9    (-73)

/* ── Legacy aliases (used by menu.c / sdr_scan.c) ──── */
#define ZONE_SPEC_Y   SPEC_Y
#define ZONE_SPEC_H   SPEC_H
#define ZONE_SPEC_Y2  SPEC_Y2
#define ZONE_WF_Y     WF_Y
#define ZONE_WF_H     WF_H
#define ZONE_WF_Y2    WF_Y2

/* ── Dirty-zone bitmask ─────────────────────────────── */
#define DIRTY_HDR   0x01U
#define DIRTY_SBL   0x02U
#define DIRTY_VFO   0x04U
#define DIRTY_SBR   0x08U
#define DIRTY_MTR   0x10U
#define DIRTY_ALL   0x1FU

/* ── Colour palette (RGB565) ────────────────────────── */
#define UI_BG             0x0000U
#define UI_HDR_BG         0x0000U
#define UI_SBL_BG         0x0000U
#define UI_SBR_BG         0x0000U
#define UI_VFO_BG         0x0000U
#define UI_MTR_BG         0x0000U
#define UI_BORDER         0x18C6U
#define UI_DIVIDER        0x4208U   /* zone dividers & minor ticks — dark gray  */

#define UI_FREQ_MHZ       0x07FFU  /* menu edit-mode highlight */
#define UI_FREQ_KHZ       0x3FE0U  /* BW/step sidebar values  */
#define UI_FREQ_FG        0xFFFFU  /* main VFO frequency       */
#define UI_FREQ_SUB       0xA514U  /* inactive-VFO sub-line: same gray as UI_STATUS_LBL */

#define UI_MODE_AM        0xFFFFU
#define UI_MODE_FM        0x07E0U
#define UI_MODE_USB       0xF800U
#define UI_MODE_LSB       0xFFE0U
#define UI_MODE_CW        0x07FFU
#define UI_MODE_DIGU      0xFD20U  /* orange — digital USB (WSJT-X/FT8) */
#define UI_MODE_DIGL      0xFCC0U  /* amber  — digital LSB               */
#define UI_MODE_FG        0xFFFFU

#define UI_S1_6           0x07E0U
#define UI_S7_9           0xFFE0U
#define UI_S9P            0xF800U
#define UI_SMETER_BG      0x18C3U   /* empty bar track — dark gray */
#define UI_SMETER_TICK    0xC618U   /* scale labels, ticks — bright gray  */
#define UI_SMETER_ACT     0x0720U   /* bar fill up to S9 — RF green (≈231/255 G, classic meter) */
#define UI_SMETER_PEAK    0xFFFFU   /* peak-hold mark */

#define UI_STATUS_LBL     0xA514U   /* dimmed label — neutral gray ≈165/255 (was 0x3433
                                       slate blue: blurry on black, tiring to read) */
#define UI_STATUS_VAL     0xFFFFU
#define UI_STATUS_ON      0x07E0U
#define UI_STATUS_OFF     0xF800U
#define UI_STATUS_WARN    0xFD00U   /* amber — hardware missing warning */
#define UI_STATUS_HINT    0x5ACBU   /* neutral gray: R=11 G=22 B=11 → R≈G≈B≈89/255 */

#define UI_TX_BG          0xF800U   /* TX = red                      */
#define UI_TX_FG          0xFFFFU
#define UI_RX_BG          0x07E0U   /* RX = pure green (matches TX visual weight) */
#define UI_RX_FG          0xFFFFU

#define UI_SPEC_BG        0x0843U
#define UI_SPEC_GRID      0x18C6U
#define UI_SPEC_CENTER    0xF81FU
#define UI_SPEC_BW        0x07FFU
#define UI_SPEC_PASS      0x0929U   /* passband shaded region — dim teal fill */

/* ── SDR UI state ───────────────────────────────────── */
typedef struct {
  uint32_t  freq_hz;
  uint32_t  freq_b_hz;     /*!< Inactive VFO frequency for sub-line display */
  uint8_t   mode;
  uint8_t   band_idx;
  float     signal_db;
  uint8_t   volume;
  uint8_t   squelch;
  uint32_t  step;
  uint8_t   agc_speed;   /*!< 0=SLOW 1=FAST 2=AUTO */
  bool      nb_on;
  bool      nr_on;
  int16_t   rit_hz;
  bool      tx_mode;
  bool      si5351_ok;
  uint32_t  bw_hz;
  int16_t   voltage_x10;  /*!< Supply voltage × 10, e.g. 132 = 13.2 V     */
  uint8_t   att_db;
  uint8_t   att_x2;       /*!< PE4302 raw value (0–63, 0.5 dB/step); overrides att_db in display */
  bool      rf_agc_on;    /*!< RF AGC active — colours AT label green */
  bool      rx_overload;  /*!< RX ADC clipping — header ATT turns into a red OVL */
  int16_t   mic_gain;
  uint8_t   tx_power;     /*!< TX output power 0-100% for sidebar display */
  uint8_t   pa_watts;     /*!< PA rating 0/20/45/100 W; 0 = no PA */
  uint32_t  fwd_power_mw; /*!< Measured fwd power envelope (mW), TX only; PW badge source */
  bool      fwd_valid;    /*!< fwd_power_mw has settled since key-down */
  uint16_t  filter_len;
  uint8_t   dsp_level;
  uint8_t   active_vfo;    /*!< 0 = VFO A active, 1 = VFO B active */
  bool      split;         /*!< TX on the other VFO — sub-line shows which one */
  bool      fn_active;     /*!< PW-key FN layer latched — "F" badge at header start */
  bool      hp_inserted;   /*!< Audio chỉ ra jack: cắm tai nghe (HP_DET) hoặc menu Speaker = OFF — nhãn VOL → "HP" xanh */
} SDR_UI_State_t;

/* ── API ─────────────────────────────────────────────────────────────────────
 *  No lcd handle — FMC is memory-mapped and stateless.
 * ────────────────────────────────────────────────────────────────────────── */

void SDR_UI_Init(void);

/* Invalidate all partial-redraw caches (VFO glyph, sidebars, meter statics,
 * spectrum delta-skip, RSSI).  Call after a full-screen overlay (SWR scan)
 * painted over the UI zones so the next DIRTY_ALL refresh repaints them all
 * instead of cache-skipping. */
void SDR_UI_InvalidateCaches(void);
void SDR_UI_InvalidateSpectrum(void);   /* next SPEC frame is a full redraw */
void SDR_UI_SetSpecCentre(uint32_t hz);  /* before DrawSpectrum: the averaged trace scrolls along */

/* Non-blocking full-screen overlay (menu) owns the LCD: true = every zone
 * renderer (spectrum, WF, meters, INFO text, footer, TX panel…) stays off the
 * screen; false = repaint footer/INFO/TX blanking + invalidate caches — the
 * caller must then set display_dirty |= DIRTY_ALL. */
void SDR_UI_SetOverlayActive(bool on);
bool SDR_UI_IsOverlayActive(void);

/* One-time skeleton + footer; call before any zone draws */
void SDR_UI_DrawFrame(uint32_t sample_rate, uint16_t fft_bins,
                      void (*yield)(void));

/* Spectrum zoom (display-only, no DSP change).  Redraws footer immediately. */
void    SDR_UI_SetSpecZoom(uint8_t zoom);
uint8_t SDR_UI_GetSpecZoom(void);

/* Zone draws – each renders its buffer then pushes via FMC in one burst */
void SDR_UI_DrawHeader(const SDR_UI_State_t *ui);
void SDR_UI_DrawSidebarLeft(const SDR_UI_State_t *ui);
void SDR_UI_DrawVFO(const SDR_UI_State_t *ui);
void SDR_UI_DrawSidebarRight(const SDR_UI_State_t *ui);
void SDR_UI_DrawMeter(const SDR_UI_State_t *ui);

/* Spectrum: full redraw, single FMC burst.
 * bw_lo_ratio / bw_hi_ratio: signed passband extents (fraction of ADC rate)
 * left/right of the carrier column; negative = edge on the opposite side
 * (CW passes an offset span at pitch ± bw/2). */
void SDR_UI_DrawSpectrum(const float *fft_db, uint16_t bins,
                         float bw_lo_ratio, float bw_hi_ratio,
                         SDR_UI_State_t *ui);

/* Waterfall: IIR + LUT precompute (call from DSP task) */
uint8_t SDR_UI_WaterfallPrecompute(const float *fft_db, uint16_t bins);

/* Waterfall: 2-split ring push for true scroll (call from UI task) */
void SDR_UI_WaterfallPush(uint8_t buf_idx);

/* Compat: combines Precompute + Push in one call */
void SDR_UI_DrawWaterfall(const float *fft_db, uint16_t bins, uint32_t centre_hz);

/* CW decoder text strip (INFO zone, Y=120..144, 24 px).
 * text: null-terminated string of decoded chars; drawn amber in CW mode.
 * Call SDR_UI_ClearCWText() when leaving CW mode to restore INFO to blank.
 * Call SDR_UI_SetCWDecActive(true) when decode is enabled — a dim persistent
 * "[DEC]" prefix is drawn before the text (and alone while no text yet);
 * false clears it.  Callers should shorten text by SDR_UI_CW_PREFIX_CHARS
 * so the newest characters are not clipped at the right edge. */
#define SDR_UI_CW_PREFIX        "[DEC] "
#define SDR_UI_CW_PREFIX_CHARS  (sizeof(SDR_UI_CW_PREFIX) - 1U)
void SDR_UI_DrawCWText(const char *text);
/* Status message on the same strip: goes away after SDR_UI_INFO_MSG_MS, or as
 * soon as a decoder draws new text.  SDR_UI_InfoTick() runs the timeout.  The
 * open menu covers the strip and shows SDR_UI_GetMessage() in its hint row. */
#define SDR_UI_INFO_MSG_MS      6000U
void SDR_UI_ShowMessage(const char *text);
const char *SDR_UI_GetMessage(void);     /* NULL = none at the moment */
void SDR_UI_InfoTick(void);
void SDR_UI_ClearCWText(void);
void SDR_UI_SetCWDecActive(bool on);

/* Meter fast-update (10 Hz) */
void SDR_UI_UpdateSMeter(float signal_db);
void SDR_UI_UpdateSMeter_SetTX(bool tx);
void SDR_UI_UpdateSMeter_SetVoltage(int16_t v_x10);  /*!< v × 10, e.g. 132 = 13.2 V */
void SDR_UI_UpdateTXMeters(int32_t alc_pct, int32_t swr_x10); /*!< alc 0-100 %, swr × 10 */

/* Redraw footer (frequency scale labels) without changing zoom state. */
void SDR_UI_RedrawFooter(void);

/* Update VFO frequency and tuning step for the frequency ruler.
 * Grid marks are placed at multiples of step_hz; redraws only when changed. */
void SDR_UI_SetFooterFreq(uint32_t freq_hz, uint32_t step_hz);

/* Track-mode spectrum marker: demod offset (Hz) from the spectrum center.
 * 0 = centered (Fix mode). Passband shading + carrier marker follow it. */
void SDR_UI_SetSpecMarker(int32_t offset_hz);

/* Touch tuning: spectrum/waterfall screen column → Hz from display center
 * (center = freq_hz − marker_offset_hz, the footer ruler center).  Follows
 * the current zoom. */
int32_t SDR_UI_SpecColToHz(uint16_t x);

/* RTTY tuning markers: two dashed amber hairlines at the mark/space tone
 * offsets (Hz, signed — negative = below the carrier, LSB convention) so the
 * operator can drop the tone pair onto them.  They follow the carrier column
 * (incl. Track-mode shift) and zoom.  0/0 = off. */
void SDR_UI_SetRttyTones(int32_t tone1_hz, int32_t tone2_hz);

/* Spectrum delta-skip counters */
void SDR_UI_GetSpecSkipStats(uint32_t *skip_hits, uint32_t *draw_hits);

/* Waterfall adaptive-skip control (called by csdr_app) */
void SDR_UI_SetWaterfallSuppressed(bool suppressed);

/* TX mode UI policy.
 *   SetTXMode(true)  — no-op; SPEC+WF blanking deferred to first DrawTXSpectrum call.
 *   SetTXMode(false) — resets blanking flag and invalidates RX spec cache on TX→RX.
 *   DrawTXSpectrum   — compact audio-band mic spectrum in the SPEC zone (~5 fps in TX).
 *                      fft_db : linear power after fftshift (fft_db[bins/2]=DC).
 *                      mode   : UI mode byte (0=AM,1=FM,2=USB,3=LSB,4=CW).
 *                      sr     : audio sample rate (e.g. 48000).
 */
void SDR_UI_SetTXMode(bool tx_active);

/** Audio pump called between the strips of long drawing jobs (NULL = none). */
void SDR_UI_SetYield(void (*yield)(void));
bool SDR_UI_IsTXZoneBlanked(void);
void SDR_UI_DrawTXSpectrum(const float *fft_db, uint16_t bins,
                            uint8_t mode, uint32_t sr);

/* Software UTC clock displayed in the header topbar.
 * Call once after boot (or after NTP/CAT sync) to set HH:MM:SS.
 * Counts forward using HAL_GetTick(); wraps at 24 h. */
void SDR_UI_SetClock(uint8_t h, uint8_t m, uint8_t s);
void SDR_UI_GetClock(uint8_t *h, uint8_t *m, uint8_t *s);  /*!< Read current HH:MM:SS from the running clock */

/* Persistent PA fault warning in the INFO zone (between S-meter and spectrum).
 * Safe to call at any rate; redraws only when state changes (or always when
 * active to survive DrawCWText overwrites).
 * Call from csdr_refresh_display() and from a periodic 500 ms timer. */
void SDR_UI_UpdatePAWarn(PA_State_t state, PA_Fault_t fault);

#ifdef __cplusplus
}
#endif
#endif /* __SDR_UI_H */
