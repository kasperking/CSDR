/* USER CODE BEGIN Header */
/**
  * @file  cal.c
  * @brief Calibration overlay menu – two-level scanline renderer.
  *
  *  Navigation (same keys as main menu):
  *   ENC rotate  – scroll / change value
  *   ENC press   – enter section / begin edit
  *   F1          – value up  (when editing)
  *   F2          – value down (when editing)
  *   F4          – back / exit without save
  *   "Save Settings" item – exit and signal caller to persist
  */
/* USER CODE END Header */

#include "cal.h"
#include "sdr_ui.h"
#include "encoder.h"
#include "input_scan.h"
#include "main.h"
#include "stm32h7xx_hal.h"
#include "bpf_lpf.h"
#include "w25q.h"
#include "csdr_app.h"
#include "pe4302.h"     /* g_att — display path adds back front-end attenuation */
#include "si5351.h"     /* g_si5351 — XTAL correction + CLK2 cal output */
#include "gps_cal.h"    /* TIM3 reciprocal counter (PA7=CLK2, PB4=1PPS) */
#include "usb_cat.h"    /* g_cat.split_on — TX IQ test refuses split */
#include "pa_protect.h"
#include "pa_overcurrent.h"
#include "fsdr_analog.h"
#include "runtime_diag.h"
#include "tx_dc_trim.h"  /* Carrier I/Q — QSE carrier-leak DC trim */
#include "atu.h"         /* g_atu / ATU_SetBypass — coupler cal measures with the network out */
#include "pa_bias.h"     /* PA_BIAS_SRC_* — section "PA Bias" */
#include <string.h>
#include <stdio.h>
#include <stdbool.h>
#include <math.h>

/* ── Key sampling ────────────────────────────────────────────────────────
 * ENC_SW: direct MCU input (PC6) — use main.h macros.
 * F1/F2/F4: PCA9555 expander — use Key_InitPCA with g_pca9555_raw cache. */
/* DSP pointer set by Cal_Run — used by all auto-cal routines */
static DSP_State_t *s_dsp;

/* Key_t instances are declared locally in each blocking loop. */

/* ── Scanline helpers ───────────────────────────────────────────────────── */
#define LN   LCD_GetLineBuf()

/* Full-screen layout, same geometry as the main menu (menu.h): text =
 * anti-aliased Sans Bold 15 px (AA_Med, 16-row cell, proportional).
 * 480×320: 30 + 10×27 + 20. */
#define CAL_X         0U
#define CAL_W        LCD_W
#define CAL_Y         0U
#define CAL_HDR_H    30U              /* title bar                */
#define CAL_HINT_H   20U              /* bottom hint row          */
#define CAL_ITEM_H   27U              /* px per row               */
#define CAL_PAD       8U              /* text inset               */
#define CAL_VISIBLE  ((uint8_t)((LCD_H - CAL_HDR_H - CAL_HINT_H) / CAL_ITEM_H))
#define CAL_FONT     (&AA_Med)
#define CAL_CH_W     12U              /* indent step for non-section items */
#define CAL_CH_H     16U              /* = AA_Med.height           */
/* Toast box (progress / result / live status): 2 text lines, centred */
#define CAL_TOAST_X   8U
#define CAL_TOAST_W  (LCD_W - 2U * CAL_TOAST_X)
#define CAL_TOAST_H  52U
#define CAL_TOAST_Y  ((uint16_t)((LCD_H - CAL_TOAST_H) / 2U))

#define CAL_BG        0x0843U   /* Dark blue-gray     */
#define CAL_SEL_BG    0xF800   /* Teal highlight     */
#define CAL_HDR_BG    0xF800   /* Dark blue-gray     */
#define CAL_SECT_BG   0x0208U
#define CAL_LBL       0x8410U
#define CAL_VAL       0xFFE0U
#define CAL_EDIT_VAL  0x07FFU
#define CAL_ACTION    0xF81FU
#define CAL_BORDER    0x10A2U   /* Dark subtle border */
#define CAL_SAVE_BG   0x0400U
#define CAL_SAVE_FG   0x07E0U

static inline uint16_t sw16(uint16_t c)
{ return (uint16_t)((c >> 8U) | (c << 8U)); }

static void push_ln(uint16_t y)
{
  LCD_PushWindow(0U, y, (uint16_t)(LCD_W - 1U), y, LN, LCD_W);
}

/* Wait ms while keeping RX/USB audio (and the PCA9555 key scan) running —
 * a bare HAL_Delay here froze the DSP, so measurements that read
 * s_dsp->signal_power_db after a wait saw a stale value (audit 2026-12-09). */
static void cal_wait_ms(uint32_t ms)
{
  uint32_t t0 = HAL_GetTick();
  while ((HAL_GetTick() - t0) < ms) CSDR_ProcessAudioPending();
}

/* ── Data model ─────────────────────────────────────────────────────────── */

typedef enum {
  CAL_T_INT,       /* integer with min/max/step                           */
  CAL_T_FLOAT10,   /* integer stored ×10, displayed as "X.YA" (no float) */
  CAL_T_ACTION,    /* immediate action                                    */
  CAL_T_BACK,      /* "Exit" within a section                             */
  CAL_T_ENUM,      /* cycles val in [0,max]; choices[val] displayed       */
} CalItemType_t;

typedef struct {
  const char        *label;
  CalItemType_t      type;
  int32_t            min, max, step;
  int32_t           *val;        /* NULL for actions */
  const char *const *choices;    /* CAL_T_ENUM: label per index; NULL otherwise */
  const char        *act;        /* CAL_T_ACTION: value verb; NULL = "RUN"      */
} CalItem_t;

typedef struct {
  const char   *title;
  const CalItem_t *items;
  uint8_t       count;
} CalSection_t;

/* ── PA watts ↔ index conversion ───────────────────────────────────────── */
static const uint8_t pa_watts_table[] = { 0U, 20U, 45U, 100U };
static uint8_t pa_idx_to_watts(int32_t idx)
{
  if (idx < 0 || idx > 3) return 0U;
  return pa_watts_table[(uint8_t)idx];
}
static int32_t pa_watts_to_idx(uint8_t w)
{
  for (int32_t i = 0; i < 4; i++)
    if (pa_watts_table[i] == w) return i;
  return 0;
}

/* ── Band cal working storage ────────────────────────────────────────────── */
static int32_t v_band_rx_gain;
static int32_t v_band_nf_off;
static int32_t v_band_tx_drive;
static int32_t v_band_swr_scale;
static char    s_band_cal_title[24] = "Band Cal";

/* ── TX IQ (QSE) cal working storage — per band, like Band Cal ──────────── */
static int32_t v_txiq_gain;
static int32_t v_txiq_phase;
static int32_t v_txiq_dci;    /* carrier null, PWM code lệch zero */
static int32_t v_txiq_dcq;
static char    s_txiq_title[24] = "TX IQ (QSE)";

/* ── SWR coupler cal working storage — per band ────────────────────────── */
static int32_t v_swr_leak;    /* Γ×10⁴ = 0.01 % units                     */
static int32_t v_swr_gain;    /* REF/FWD gain ×10³ = 0.1 % units          */
static char    s_swr_title[24] = "SWR Coupler";

/* ── Value storage ─ mirrors Cal_Params_t fields for live editing ───────── */
static int32_t v_xtal_ppb;   /* nguồn chân lý — GPS cal ghi ppb chính xác  */
static int32_t v_xtal_ppm;   /* hiển thị/chỉnh tay, bước 1 ppm             */
static int32_t v_iq_gain;
static int32_t v_iq_phase;
static int32_t v_dc_i;
static int32_t v_dc_q;
static int32_t v_audio_gain;
static int32_t v_mic_gain;
static int32_t v_smeter_off;
static int32_t v_lo_offset;
static int32_t v_pa_idx;
static int32_t v_agc_max;   /* AGC gain ceiling 1..200, 0 = default   */
static int32_t v_oc_idx;    /* OC limit ×10 A: 10..200 = 1.0..20.0 A   */
static int32_t v_pwr_scale; /* tandem-match FWD power cal 50..200 %   */
static int32_t v_bias_src;  /* PA_BIAS_SRC_FIXED / PA_BIAS_SRC_DAC      */
static int32_t v_bias1;     /* DAC level 0..200 (Q302)                  */
static int32_t v_bias2;     /* DAC level 0..200 (Q301)                  */
static int32_t v_idq_ma;    /* Bias Calibration target, mA              */

/* PA Bias tool picked inside a section → Cal_Run saves and returns so the
 * caller can start it (both run non-blocking in CSDR_Loop). */
static uint8_t s_post_action = CAL_POST_NONE;

/* ── Section item tables ────────────────────────────────────────────────── */
static const CalItem_t items_freq[] = {
  { "XTAL PPM",      CAL_T_INT,  -200,   200,     1, &v_xtal_ppm  },
  { "GPS Cal",       CAL_T_ACTION, 0,0,0,            NULL         },
  { "Apply",         CAL_T_ACTION, 0,0,0,            NULL, NULL, "APPLY" },
  { "Exit",          CAL_T_BACK,   0,0,0,            NULL         },
};

static const CalItem_t items_iq[] = {
  { "IQ Gain",       CAL_T_INT,    -50,    50,     1, &v_iq_gain   },
  { "IQ Phase",      CAL_T_INT,    -50,    50,     1, &v_iq_phase  },
  { "Auto IQ Cal",   CAL_T_ACTION, 0,0,0,            NULL         },
  { "Exit",          CAL_T_BACK,   0,0,0,            NULL         },
};

static const CalItem_t items_txiq[] = {
  { "TX IQ Gain",    CAL_T_INT,   -100,   100,     1, &v_txiq_gain  },
  { "TX IQ Phase",   CAL_T_INT,   -100,   100,     1, &v_txiq_phase },
  { "Carrier I",     CAL_T_INT,  -TXDC_TRIM_MAX, TXDC_TRIM_MAX, 10, &v_txiq_dci },
  { "Carrier Q",     CAL_T_INT,  -TXDC_TRIM_MAX, TXDC_TRIM_MAX, 10, &v_txiq_dcq },
  { "Test Carrier",  CAL_T_ACTION, 0,0,0,            NULL, NULL, "TX" },
  { "Save Band",     CAL_T_ACTION, 0,0,0,            NULL, NULL, "SAVE" },
  { "Exit",          CAL_T_BACK,   0,0,0,            NULL         },
};

static const CalItem_t items_dc[] = {
  { "DC I Offset",   CAL_T_INT, -2048,  2048,     1, &v_dc_i      },
  { "DC Q Offset",   CAL_T_INT, -2048,  2048,     1, &v_dc_q      },
  { "Auto DC Cal",   CAL_T_ACTION, 0,0,0,            NULL         },
  { "Exit",          CAL_T_BACK,   0,0,0,            NULL         },
};

static const CalItem_t items_audio[] = {
  { "Audio Gain dB", CAL_T_INT,    -20,    20,     1, &v_audio_gain},
  { "Mic Gain",      CAL_T_INT,      0,   100,     1, &v_mic_gain  },
  { "Exit",          CAL_T_BACK,   0,0,0,            NULL         },
};

static const CalItem_t items_rf[] = {
  { "S-Meter Offs",  CAL_T_INT,    -60,    60,     1, &v_smeter_off},
  { "LO Offset Hz",  CAL_T_INT,      0, 25000,   500, &v_lo_offset },
  { "Auto S-Meter",  CAL_T_ACTION, 0,0,0,            NULL         },
  { "Meas Noise Flr",CAL_T_ACTION, 0,0,0,            NULL, NULL, "MEAS" },
  { "Auto AGC Ref",  CAL_T_ACTION, 0,0,0,            NULL         },
  { "Exit",          CAL_T_BACK,   0,0,0,            NULL         },
};

static const char *const pa_choices[] = { "None", "20W", "45W", "100W" };
static const CalItem_t items_hw[] = {
  { "PA Power",  CAL_T_ENUM,     0,   3, 1, &v_pa_idx,     pa_choices },
  { "OC Limit",  CAL_T_FLOAT10, 10, 200, 1, &v_oc_idx,     NULL       },
  { "PWR Scale %",CAL_T_INT,    50, 200, 1, &v_pwr_scale,  NULL       },
  { "Exit",      CAL_T_BACK,    0,   0, 0, NULL,           NULL       },
};

/* Bias levels/target are edited here and applied on Save; the two tools
 * save + leave Calibration and start in the main loop (s_post_action). */
static const char *const bias_src_choices[] = { "FIXED", "DAC" };
static const CalItem_t items_bias[] = {
  { "Bias Source",        CAL_T_ENUM,   0,    1,  1, &v_bias_src, bias_src_choices },
  { "Bias 1",             CAL_T_INT,    0,  200,  1, &v_bias1,    NULL },
  { "Bias 2",             CAL_T_INT,    0,  200,  1, &v_bias2,    NULL },
  { "Idq Target mA",      CAL_T_INT,   50, 2000, 50, &v_idq_ma,   NULL },
  { "PA Current Monitor", CAL_T_ACTION, 0,    0,  0, NULL,        NULL, "OPEN" },
  { "Bias Calibration",   CAL_T_ACTION, 0,    0,  0, NULL,        NULL, "RUN" },
  { "Exit",               CAL_T_BACK,   0,    0,  0, NULL,        NULL },
};

static const CalItem_t items_band[] = {
  { "RX Gain Trim",  CAL_T_INT,    -20,  20,  1, &v_band_rx_gain,   NULL },
  { "Noise Flr Off", CAL_T_INT,    -20,  20,  1, &v_band_nf_off,    NULL },
  { "TX Drive Trim", CAL_T_INT,    -50,  50,  1, &v_band_tx_drive,  NULL },
  { "SWR Scale %",   CAL_T_INT,     50, 200,  1, &v_band_swr_scale, NULL },
  { "Auto Noise",    CAL_T_ACTION,   0,   0,  0, NULL,              NULL },
  { "Save Band Cal", CAL_T_ACTION,   0,   0,  0, NULL,              NULL, "SAVE" },
  { "Exit",          CAL_T_BACK,     0,   0,  0, NULL,              NULL },
};

static const CalItem_t items_swr[] = {
  { "Leak 0.01%",    CAL_T_INT,      0, SWR_CAL_LEAK_MAX, 5, &v_swr_leak, NULL },
  { "REF Gain 0.1%", CAL_T_INT, SWR_CAL_GAIN_MIN, SWR_CAL_GAIN_MAX, 1, &v_swr_gain, NULL },
  { "Meas Open Ant", CAL_T_ACTION,   0,   0,  0, NULL,              NULL, "TX" },
  { "Meas 50R Load", CAL_T_ACTION,   0,   0,  0, NULL,              NULL, "TX" },
  { "Save Band",     CAL_T_ACTION,   0,   0,  0, NULL,              NULL, "SAVE" },
  { "Exit",          CAL_T_BACK,     0,   0,  0, NULL,              NULL },
};

/* Section index = row in s_top[] (the first SECTION_COUNT rows). */
enum {
  SEC_FREQ = 0, SEC_IQ, SEC_TXIQ, SEC_DC, SEC_AUDIO, SEC_RF,
  SEC_PA_HW, SEC_PA_BIAS, SEC_BAND, SEC_SWR,
  SECTION_COUNT
};

#define CAL_N(a)  ((uint8_t)(sizeof(a) / sizeof((a)[0])))

/* s_sections is non-const so the band entry title can be updated at runtime */
static CalSection_t s_sections[SECTION_COUNT] = {
  [SEC_FREQ]    = { "Frequency Cal",   items_freq,  CAL_N(items_freq)  },
  [SEC_IQ]      = { "IQ Calibration",  items_iq,    CAL_N(items_iq)    },
  [SEC_TXIQ]    = { s_txiq_title,      items_txiq,  CAL_N(items_txiq)  },
  [SEC_DC]      = { "DC Offset",       items_dc,    CAL_N(items_dc)    },
  [SEC_AUDIO]   = { "Audio Cal",       items_audio, CAL_N(items_audio) },
  [SEC_RF]      = { "RF / Display Cal",items_rf,    CAL_N(items_rf)    },
  [SEC_PA_HW]   = { "PA Hardware",     items_hw,    CAL_N(items_hw)    },
  [SEC_PA_BIAS] = { "PA Bias",         items_bias,  CAL_N(items_bias)  },
  [SEC_BAND]    = { s_band_cal_title,  items_band,  CAL_N(items_band)  },
  [SEC_SWR]     = { s_swr_title,       items_swr,   CAL_N(items_swr)   },
};

/* Top-level item types */
#define TOP_SECT   0   /* enter section submenu */
#define TOP_SAVE   1
#define TOP_LOAD   2
#define TOP_RESET  3
#define TOP_EXIT   4

typedef struct { const char *label; int kind; } TopItem_t;
static const TopItem_t s_top[] = {
  { "Frequency Cal",    TOP_SECT  },
  { "IQ Calibration",  TOP_SECT  },
  { "TX IQ (QSE)",      TOP_SECT  },
  { "DC Offset",        TOP_SECT  },
  { "Audio Cal",        TOP_SECT  },
  { "RF / Display Cal", TOP_SECT  },
  { "PA Hardware",      TOP_SECT  },
  { "PA Bias",          TOP_SECT  },
  { "Band Cal",         TOP_SECT  },
  { "SWR Coupler",      TOP_SECT  },
  { "Save Settings",    TOP_SAVE  },
  { "Load Settings",    TOP_LOAD  },
  { "Reset Default",    TOP_RESET },
  { "Exit Calibration", TOP_EXIT  },
};
#define TOP_COUNT  CAL_N(s_top)

/* ── Rendering ──────────────────────────────────────────────────────────── */

/* Text row of a CAL_ITEM_H row (last pixel row = separator) */
#define CAL_TXT_R0  ((uint16_t)((CAL_ITEM_H - 1U - CAL_CH_H) / 2U))

static void render_header(const char *title)
{
  const uint16_t t0 = (uint16_t)((CAL_HDR_H - CAL_CH_H) / 2U);
  uint16_t tw = LCD_TextWidth(title, CAL_FONT);
  uint16_t tx = (tw < CAL_W) ? (uint16_t)(CAL_X + (CAL_W - tw) / 2U) : CAL_X;
  for (uint16_t fr = 0U; fr < CAL_HDR_H; fr++) {
    uint16_t *ln = LN;
    bool bot = (fr == CAL_HDR_H - 1U);
    LCD_LineFill(ln, CAL_X, CAL_W, bot ? CAL_BORDER : CAL_HDR_BG);
    if (!bot && fr >= t0 && fr < t0 + CAL_CH_H)
      (void)LCD_LineText(ln, tx, fr - t0, title, CAL_FONT, 0xFFFFU, CAL_HDR_BG);
    push_ln((uint16_t)(CAL_Y + fr));
  }
}

static void render_blank_rows(uint16_t y, uint16_t rows)
{
  for (uint16_t fr = 0U; fr < rows; fr++) {
    uint16_t *ln = LN;
    LCD_LineFill(ln, 0U, LCD_W, CAL_BG);
    push_ln((uint16_t)(y + fr));
  }
}

static void render_hint(const char *hint, uint8_t pos, uint8_t count)
{
  const uint16_t t0 = (uint16_t)((CAL_HINT_H - CAL_CH_H) / 2U);
  const uint16_t y  = (uint16_t)(LCD_H - CAL_HINT_H);
  char cnt[12];
  snprintf(cnt, sizeof(cnt), "%u/%u", (unsigned)pos, (unsigned)count);
  uint16_t cnt_x = (uint16_t)(CAL_X + CAL_W - CAL_PAD - LCD_TextWidth(cnt, CAL_FONT));
  for (uint16_t fr = 0U; fr < CAL_HINT_H; fr++) {
    uint16_t *ln = LN;
    LCD_LineFill(ln, 0U, LCD_W, UI_BG);
    if (fr >= t0 && fr < t0 + CAL_CH_H) {
      (void)LCD_LineText(ln, (uint16_t)(CAL_X + CAL_PAD), fr - t0, hint, CAL_FONT, CAL_LBL, UI_BG);
      (void)LCD_LineText(ln, cnt_x, fr - t0, cnt, CAL_FONT, CAL_LBL, UI_BG);
    }
    push_ln((uint16_t)(y + fr));
  }
}

static void render_top_item(uint8_t idx, uint8_t cursor, uint16_t abs_y)
{
  const TopItem_t *it = &s_top[idx];
  bool sel = (idx == cursor);
  uint16_t bg = sel ? CAL_SEL_BG : CAL_BG;
  uint16_t fg = 0xFFFFU;
  if (it->kind == TOP_SAVE)  { bg = sel ? CAL_SAVE_BG : CAL_BG; fg = sel ? 0xFFFFU : CAL_ACTION; }
  if (it->kind == TOP_LOAD)  { fg = sel ? 0xFFFFU : CAL_ACTION; }
  if (it->kind == TOP_RESET) { fg = sel ? 0xFFFFU : 0xF800U; }
  if (it->kind == TOP_EXIT)  { fg = sel ? 0xFFFFU : CAL_LBL; }
  if (it->kind == TOP_SECT)  { fg = sel ? 0xFFFFU : CAL_VAL; }

  for (uint16_t fr = 0U; fr < CAL_ITEM_H; fr++) {
    uint16_t *ln = LN;
    bool bot = (fr == CAL_ITEM_H - 1U);   /* 1-px row separator */
    LCD_LineFill(ln, CAL_X, CAL_W, bot ? CAL_BORDER : bg);
    if (!bot && fr >= CAL_TXT_R0 && fr < CAL_TXT_R0 + CAL_CH_H) {
      uint16_t row = fr - CAL_TXT_R0;
      /* Indent non-section items */
      uint16_t lx = (uint16_t)(CAL_X + CAL_PAD + (it->kind == TOP_SECT ? 0U : CAL_CH_W));
      (void)LCD_LineText(ln, lx, row, it->label, CAL_FONT, fg, bg);
      if (it->kind == TOP_SECT) {
        (void)LCD_LineText(ln, (uint16_t)(CAL_X + CAL_W - CAL_PAD - LCD_TextWidth("->", CAL_FONT)), row,
                      "->", CAL_FONT, sel ? 0xFFFFU : CAL_LBL, bg);
      }
    }
    push_ln((uint16_t)(abs_y + fr));
  }
}

static void render_sub_item(const CalItem_t *it, uint8_t idx,
                             uint8_t cursor, bool editing, uint16_t abs_y)
{
  bool sel  = (idx == cursor);
  bool edit = sel && editing && (it->type == CAL_T_INT || it->type == CAL_T_FLOAT10 ||
                                 it->type == CAL_T_ENUM);
  uint16_t bg  = sel ? CAL_SEL_BG : CAL_BG;
  if (it->type == CAL_T_BACK)   { bg = sel ? 0x8000U : CAL_BG; }
  if (it->type == CAL_T_ACTION) { bg = sel ? 0x0010U : CAL_BG; }

  char val_s[16] = "";
  if (it->type == CAL_T_INT && it->val)
    snprintf(val_s, sizeof(val_s), "%ld", (long)*it->val);
  else if (it->type == CAL_T_FLOAT10 && it->val) {
    int32_t v = *it->val;
    snprintf(val_s, sizeof(val_s), "%ld.%ldA", (long)(v / 10), (long)(v % 10));
  } else if (it->type == CAL_T_ENUM && it->val && it->choices)
    snprintf(val_s, sizeof(val_s), "%s", it->choices[*it->val]);
  else if (it->type == CAL_T_ACTION)
    snprintf(val_s, sizeof(val_s), ">> %s", it->act ? it->act : "RUN");
  else if (it->type == CAL_T_BACK)
    snprintf(val_s, sizeof(val_s), "< Back");

  /* Value column right-aligned inside the right padding */
  uint16_t val_w = LCD_TextWidth(val_s, CAL_FONT);
  uint16_t val_x = (val_w + 2U * CAL_PAD < CAL_W)
                 ? (uint16_t)(CAL_X + CAL_W - CAL_PAD - val_w) : (uint16_t)(CAL_X + CAL_PAD);
  /* Selected row: label in white so it stays readable on the red/blue bar */
  uint16_t lc = sel ? 0xFFFFU : CAL_LBL;

  for (uint16_t fr = 0U; fr < CAL_ITEM_H; fr++) {
    uint16_t *ln = LN;
    bool bot = (fr == CAL_ITEM_H - 1U);   /* 1-px row separator */
    LCD_LineFill(ln, CAL_X, CAL_W, bot ? CAL_BORDER : bg);
    if (!bot && fr >= CAL_TXT_R0 && fr < CAL_TXT_R0 + CAL_CH_H) {
      uint16_t row = fr - CAL_TXT_R0;
      if (it->type == CAL_T_INT || it->type == CAL_T_FLOAT10 || it->type == CAL_T_ENUM ||
          it->type == CAL_T_ACTION) {
        /* Action cũng vẽ label + ">> <verb>" bên phải (RUN/APPLY/MEAS/SAVE
         * theo it->act) — nhiều action liền nhau phải phân biệt được. */
        (void)LCD_LineText(ln, (uint16_t)(CAL_X + CAL_PAD), row, it->label, CAL_FONT, lc, bg);
        uint16_t vc = (it->type == CAL_T_ACTION) ? CAL_ACTION
                      : (edit ? CAL_EDIT_VAL : CAL_VAL);
        (void)LCD_LineText(ln, val_x, row, val_s, CAL_FONT, vc, bg);
      } else {
        uint16_t tx = (val_w < CAL_W) ? (uint16_t)(CAL_X + (CAL_W - val_w) / 2U) : CAL_X;
        (void)LCD_LineText(ln, tx, row, val_s, CAL_FONT, 0xFFFFU, bg);
      }
    }
    push_ln((uint16_t)(abs_y + fr));
  }
}

/* ── Partial-redraw state of the list on screen (sect -1 = top level) ── */
static struct {
  bool    valid;
  int8_t  sect;
  uint8_t scroll;
  uint8_t cursor;
  bool    editing;
} s_crc;

/* ── Auto-calibration helpers ───────────────────────────────────────────── */

/* Toast box: CAL_TOAST_H rows, centred, only the box columns are pushed so
 * the list around it stays.  bar_w = 0xFFFF → no progress bar.  Any toast
 * dirties the list (s_crc) so the next list render repaints in full. */
#define CAL_TOAST_L1  6U    /* line 1 top row */
#define CAL_TOAST_L2  28U   /* line 2 / progress bar top row */
static void render_toast(uint16_t bg, const char *l1, uint16_t c1,
                         const char *l2, uint16_t c2, uint16_t bar_w)
{
  s_crc.valid = false;
  const uint16_t x0 = CAL_TOAST_X, x1 = (uint16_t)(CAL_TOAST_X + CAL_TOAST_W - 1U);
  for (uint16_t fr = 0U; fr < CAL_TOAST_H; fr++) {
    uint16_t *ln = LN;
    bool edge = (fr == 0U || fr == CAL_TOAST_H - 1U);
    LCD_LineFill(ln, x0, CAL_TOAST_W, edge ? CAL_BORDER : bg);
    if (!edge) {
      ln[x0] = sw16(CAL_BORDER);
      ln[x1] = sw16(CAL_BORDER);
      if (l1 && fr >= CAL_TOAST_L1 && fr < CAL_TOAST_L1 + CAL_CH_H)
        (void)LCD_LineText(ln, (uint16_t)(x0 + CAL_PAD), fr - CAL_TOAST_L1, l1, CAL_FONT, c1, bg);
      if (bar_w != 0xFFFFU) {
        if (fr >= CAL_TOAST_L2 + 4U && fr < CAL_TOAST_L2 + 14U)   /* green bar */
          LCD_LineFill(ln, (uint16_t)(x0 + CAL_PAD), bar_w, 0x07E0U);
      } else if (l2 && fr >= CAL_TOAST_L2 && fr < CAL_TOAST_L2 + CAL_CH_H) {
        (void)LCD_LineText(ln, (uint16_t)(x0 + CAL_PAD), fr - CAL_TOAST_L2, l2, CAL_FONT, c2, bg);
      }
    }
    uint16_t y = (uint16_t)(CAL_TOAST_Y + fr);
    LCD_PushWindow(x0, y, x1, y, ln + x0, CAL_TOAST_W);
  }
}

/* Progress bar toast: fill bar grows left-to-right over total_ms.
 * Call in a polling loop; re-renders at most every ~50 ms. */
static uint32_t s_last_render_tick = 0U;
static void render_cal_progress(const char *msg,
                                 uint32_t elapsed_ms, uint32_t total_ms)
{
  uint32_t now = HAL_GetTick();
  if (now - s_last_render_tick < 50U) return;
  s_last_render_tick = now;

  uint8_t pct = (uint8_t)(elapsed_ms >= total_ms ? 100U
                           : elapsed_ms * 100U / total_ms);
  uint16_t bar_w = (uint16_t)((uint32_t)pct * (uint32_t)(CAL_TOAST_W - 2U * CAL_PAD) / 100U);
  render_toast(CAL_SEL_BG, msg, 0xFFFFU, NULL, 0U, bar_w);
}

/* Result toast: two text lines + 1.4 s pause. */
static void render_cal_result(const char *line1, const char *line2)
{
  render_toast(CAL_SAVE_BG, line1, CAL_SAVE_FG, line2, 0xFFFFU, 0xFFFFU);
  cal_wait_ms(1400U);
}

/* ── XTAL / GPS frequency cal ───────────────────────────────────────────── */

/* ppb → "+X.XXX ppm" (printf float tắt — tách nguyên/phân integer) */
static void fmt_ppm(char *buf, size_t sz, int32_t ppb)
{
  uint32_t a = (uint32_t)(ppb < 0 ? -ppb : ppb);
  snprintf(buf, sz, "%c%lu.%03lu ppm",
           (ppb < 0) ? '-' : '+',
           (unsigned long)(a / 1000U), (unsigned long)(a % 1000U));
}

/* v_xtal_ppb là nguồn chân lý; item "XTAL PPM" hiển thị bản làm tròn.
 * Nếu user chỉnh tay item ppm (khác bản làm tròn) thì giá trị tay thắng. */
static void xtal_reconcile(void)
{
  int32_t shown = (v_xtal_ppb + ((v_xtal_ppb >= 0) ? 500 : -500)) / 1000;
  if (v_xtal_ppm != shown) { v_xtal_ppb = v_xtal_ppm * 1000; }
}

static void xtal_sync_ppm_display(void)
{
  v_xtal_ppm = (v_xtal_ppb + ((v_xtal_ppb >= 0) ? 500 : -500)) / 1000;
}

/* Nạp correction vào SI5351 và retune LO tại chỗ */
static void xtal_apply_live(void)
{
  if (!g_sdr.si5351_ok) { return; }
  SI5351_SetCorrection(&g_si5351, v_xtal_ppb);
  SI5351_SetQSDFrequency(&g_si5351, g_sdr.freq_hz + CSDR_RxLoOffset());
}

static void apply_xtal(void)
{
  xtal_reconcile();
  if (!g_sdr.si5351_ok) {
    render_cal_result("XTAL Apply:", "SI5351 not ready");
    return;
  }
  xtal_apply_live();
  char buf[40];
  fmt_ppm(buf, sizeof(buf), v_xtal_ppb);
  render_cal_result("XTAL corr applied:", buf);
}

/* Status box 2 dòng, không delay — vẽ lại tối đa 10 Hz từ vòng đo */
static void render_gps_status(const char *line1, const char *line2)
{
  render_toast(CAL_SEL_BG, line1, 0xFFFFU, line2, 0xFFE0U, 0xFFFFU);
}

/* GPS 1PPS cal: CLK2 = XTAL passthrough → PA7, 1PPS → PB4.
 * ENC (khi đủ ≥5 s) = nhận kết quả + áp ngay; F4 = hủy. */
static void gps_cal_run(void)
{
  if (!g_sdr.si5351_ok) {
    render_cal_result("GPS Cal:", "SI5351 not ready");
    return;
  }
  if (SI5351_SetCalOutput(&g_si5351, true) != HAL_OK) {
    render_cal_result("GPS Cal:", "CLK2 enable failed");
    return;
  }
  GPSCal_Start(g_si5351.xtal_hz);

  Key_t k_enc = {0}, k_f4 = {0};
  Key_Init   (&k_enc, ENC_SW_GPIO_Port, ENC_SW_Pin);
  Key_InitPCA(&k_f4,  &g_pca9555_raw,  PCA_BIT_F4);
  Key_Sync(&k_enc); Key_Sync(&k_f4);

  GPSCal_Result_t r = {0};
  bool accepted = false;
  uint32_t last_draw = 0U;

  for (;;) {
    CSDR_ProcessAudioPending();
    Key_Poll(&k_enc); Key_Poll(&k_f4);
    GPSCal_Read(&r);

    uint32_t now = HAL_GetTick();
    if (now - last_draw >= 100U) {
      last_draw = now;
      char l1[44], l2[44];
      switch (r.state) {
        case GPSCAL_NO_CLK:
          snprintf(l1, sizeof(l1), "GPS Cal: NO CLK2 on PA7");
          snprintf(l2, sizeof(l2), "Check wire      F4=cancel");
          break;
        case GPSCAL_NO_PPS:
          snprintf(l1, sizeof(l1), "GPS Cal: waiting 1PPS PB4");
          snprintf(l2, sizeof(l2), "Check GPS fix   F4=cancel");
          break;
        case GPSCAL_SETTLING:
          snprintf(l1, sizeof(l1), "GPS Cal: PPS OK, settling");
          snprintf(l2, sizeof(l2), "                F4=cancel");
          break;
        default: {
          char p[20];
          fmt_ppm(p, sizeof(p), r.ppb);
          snprintf(l1, sizeof(l1), "GPS Cal: %lus  %s",
                   (unsigned long)r.secs, p);
          snprintf(l2, sizeof(l2), (r.secs >= 5U)
                   ? "ENC=accept      F4=cancel"
                   : "Wait 5s min     F4=cancel");
          break;
        }
      }
      render_gps_status(l1, l2);
    }

    if (Key_Press(&k_enc) && r.state == GPSCAL_MEASURING && r.secs >= 5U) {
      accepted = true;
      break;
    }
    if (Key_Press(&k_f4)) { break; }
  }

  GPSCal_Stop();
  SI5351_SetCalOutput(&g_si5351, false);

  if (accepted) {
    v_xtal_ppb = r.ppb;
    xtal_sync_ppm_display();
    xtal_apply_live();
    char buf[40];
    fmt_ppm(buf, sizeof(buf), v_xtal_ppb);
    render_cal_result("GPS Cal applied:", buf);
  }
}

/* ── RX DC Offset auto-cal ──────────────────────────────────────────────── */
static void auto_dc_cal(void)
{
  if (!s_dsp) return;
  s_last_render_tick = 0U;

  /* 8192 samples ≈ 170 ms at 48 kHz — enough for a stable mean */
  DSP_CalStart(s_dsp, DSP_CAL_DC, 8192U);
  uint32_t t0 = HAL_GetTick();
  DSP_CalMeas_t res;
  bool timed_out = false;
  while (!DSP_CalPoll(s_dsp, &res)) {
    CSDR_ProcessAudioPending();
    uint32_t e = HAL_GetTick() - t0;
    render_cal_progress("DC Cal: measuring...", e, 200U);
    if (e > 3000U) { timed_out = true; break; }
  }

  if (timed_out) {
    render_cal_result("DC Cal: TIMEOUT", "Check SAI/DMA");
    return;
  }

  int32_t di = (int32_t)res.result_dc_i;
  int32_t dq = (int32_t)res.result_dc_q;
  if (di < -2048) di = -2048;
  if (di >  2048) di =  2048;
  if (dq < -2048) dq = -2048;
  if (dq >  2048) dq =  2048;

  v_dc_i = di;
  v_dc_q = dq;
  DSP_SetDCOffset(s_dsp, di, dq);

  char buf[40];
  snprintf(buf, sizeof(buf), "I=%+ld  Q=%+ld  ADC counts", (long)di, (long)dq);
  render_cal_result("DC Cal done:", buf);
}

/* ── RX IQ Balance auto-cal ─────────────────────────────────────────────── */
static void auto_iq_cal(void)
{
  if (!s_dsp) return;
  s_last_render_tick = 0U;

  /* Prompt: user must have a real signal present */
  render_cal_progress("IQ Cal: tune to signal", 0U, 1U);
  cal_wait_ms(600U);

  /* 16384 samples ≈ 341 ms — enough to average out noise */
  DSP_CalStart(s_dsp, DSP_CAL_IQ, 16384U);
  uint32_t t0 = HAL_GetTick();
  DSP_CalMeas_t res;
  bool timed_out = false;
  while (!DSP_CalPoll(s_dsp, &res)) {
    CSDR_ProcessAudioPending();
    uint32_t e = HAL_GetTick() - t0;
    render_cal_progress("IQ Cal: measuring...", e, 380U);
    if (e > 3000U) { timed_out = true; break; }
  }

  if (timed_out) {
    render_cal_result("IQ Cal: TIMEOUT", "Check SAI/DMA");
    return;
  }

  /* Reject if no signal present (rms_i < -40 dBFS ≈ 0.01) */
  float cnt   = (float)res.n_count;
  float rms_i = (cnt > 0.0f) ? sqrtf(res.acc_ii / cnt) : 0.0f;
  if (rms_i < 0.01f) {
    render_cal_result("IQ Cal: no signal!", "Need signal > -40dBFS");
    return;
  }

  /* Clamp to ±50 milli / ±50 mrad working range */
  int32_t g = (int32_t)res.result_iq_gain;
  int32_t p = (int32_t)res.result_iq_phase;
  if (g < -50) g = -50;
  if (g >  50) g =  50;
  if (p < -50) p = -50;
  if (p >  50) p =  50;

  v_iq_gain  = g;
  v_iq_phase = p;
  DSP_SetIQCorr(s_dsp, (int16_t)v_iq_gain, (int16_t)v_iq_phase);

  char buf[40];
  snprintf(buf, sizeof(buf), "Gain=%+ld  Phase=%+ld mrad", (long)g, (long)p);
  render_cal_result("IQ Cal done:", buf);
}

/* ── Noise Floor measurement (display only) ─────────────────────────────── */
static void auto_noise_floor(void)
{
  if (!s_dsp) return;
  s_last_render_tick = 0U;

  /* Sample signal_power_db for 2 s (IIR α=0.1 per sample → well settled) */
  uint32_t t0 = HAL_GetTick();
  while (HAL_GetTick() - t0 < 2000U) {
    CSDR_ProcessAudioPending();   /* DSP must run: signal_power_db is read below */
    render_cal_progress("Noise: sampling (no sig)", HAL_GetTick() - t0, 2000U);
  }

  int16_t floor_i = (int16_t)s_dsp->signal_power_db;
  char buf[40];
  snprintf(buf, sizeof(buf), "Floor: %d dBFS", (int)floor_i);
  render_cal_result("Noise Floor:", buf);
}

/* ── S-meter Zero auto-cal ──────────────────────────────────────────────── */
static void auto_smeter_zero(void)
{
  if (!s_dsp) return;
  s_last_render_tick = 0U;

  /* Measure noise floor — disconnect antenna or use terminated input */
  uint32_t t0 = HAL_GetTick();
  while (HAL_GetTick() - t0 < 2000U) {
    CSDR_ProcessAudioPending();   /* DSP must run: signal_power_db is read below */
    render_cal_progress("S-Meter: remove antenna", HAL_GetTick() - t0, 2000U);
  }

  float floor_db = s_dsp->signal_power_db;

  /* Want noise to read S0 (bars=0).  Display formula (antenna-referenced):
   *   bars = (signal_db + att + smeter_offset_db + band trims + 73) / 3
   * For bars=0 at floor_db: offset = -(floor_db + att + band trims + 73).
   * The att term must match the display path or the offset absorbs
   * whatever attenuation happens to be engaged during calibration. */
  float att_db = (float)g_att.current_atten_x2 * 0.5f;
  float trim_db = (float)(g_band_cal[g_sdr.band_idx].rx_gain_trim
                          + g_band_cal[g_sdr.band_idx].noise_floor_off);
  int16_t offset = (int16_t)(-(floor_db + att_db + trim_db + 73.0f));
  if (offset < -60) offset = -60;
  if (offset >  60) offset =  60;

  v_smeter_off = (int32_t)offset;

  char buf[40];
  snprintf(buf, sizeof(buf), "Flr=%d dBFS  Off=%+d dB",
           (int)(int16_t)floor_db, (int)offset);
  render_cal_result("S-Meter zeroed:", buf);
}

/* ── AGC Reference auto-cal ─────────────────────────────────────────────── */
static void auto_agc_ref(void)
{
  if (!s_dsp) return;
  s_last_render_tick = 0U;

  /* Measure noise floor (same 2 s settle) */
  uint32_t t0 = HAL_GetTick();
  while (HAL_GetTick() - t0 < 2000U) {
    CSDR_ProcessAudioPending();   /* DSP must run: signal_power_db is read below */
    render_cal_progress("AGC: sampling floor...", HAL_GetTick() - t0, 2000U);
  }

  float noise_db  = s_dsp->signal_power_db;
  float noise_rms = powf(10.0f, noise_db / 20.0f);

  /* Set max_gain so that noise × max_gain = AGC_target × 0.25 (−12 dB below
   * target).  This prevents AGC from pumping bare noise to near-full volume
   * while preserving sensitivity for signals above the noise floor. */
  float new_max = s_dsp->agc.target * 0.25f / (noise_rms + 1e-10f);
  if (new_max <  1.0f)   new_max =  1.0f;
  if (new_max > 200.0f)  new_max = 200.0f;
  v_agc_max = (int32_t)(new_max + 0.5f);       /* kept by Save Settings */
  s_dsp->agc.max_gain = (float)v_agc_max;

  char buf[40];
  snprintf(buf, sizeof(buf), "MaxGain=%d  Flr=%d dBFS",
           (int)new_max, (int)(int16_t)noise_db);
  render_cal_result("AGC Ref set:", buf);
}

/* ── Band-level noise floor auto-cal ────────────────────────────────────── */
static void auto_band_noise_floor(void)
{
  if (!s_dsp) return;
  s_last_render_tick = 0U;

  uint32_t t0 = HAL_GetTick();
  while (HAL_GetTick() - t0 < 2000U) {
    CSDR_ProcessAudioPending();   /* DSP must run: signal_power_db is read below */
    render_cal_progress("BandNF: no signal...", HAL_GetTick() - t0, 2000U);
  }

  float floor_db = s_dsp->signal_power_db;
  /* Solve for noise_floor_off so that S-meter reads S0 at the noise floor:
   *   signal_power_db + att + smeter_offset + rx_gain_trim + noise_floor_off = -73
   *   noise_floor_off = -(floor_db + att + smeter_offset + rx_gain_trim + 73)  */
  int16_t off = (int16_t)(-(floor_db
                           + (float)g_att.current_atten_x2 * 0.5f
                           + (float)v_smeter_off
                           + (float)v_band_rx_gain
                           + 73.0f));
  if (off < -20) off = -20;
  if (off >  20) off =  20;
  v_band_nf_off = (int32_t)off;

  char buf[40];
  snprintf(buf, sizeof(buf), "Flr=%d dBFS  Off=%+d",
           (int)(int16_t)floor_db, (int)off);
  render_cal_result("Band NF zeroed:", buf);
}

/* ── Save per-band cal to flash ─────────────────────────────────────────── */
static void save_band_cal(void)
{
  uint8_t bi = g_sdr.band_idx;
  if (bi >= BAND_COUNT) return;
  g_band_cal[bi].rx_gain_trim    = (int16_t)v_band_rx_gain;
  g_band_cal[bi].noise_floor_off = (int16_t)v_band_nf_off;
  g_band_cal[bi].tx_drive_trim   = (int16_t)v_band_tx_drive;
  g_band_cal[bi].swr_scale       = (int16_t)v_band_swr_scale;
  Flash_SaveBandCal(&g_flash, g_band_cal);
  render_cal_result("Band Cal saved:", BPF_BandName(bi));
}

/* ── Encoder delta helper ────────────────────────────────────────────────── */
/* Whole detents from the shared 1 ms reader (encoder.c): 16-bit counter wrap,
 * encoder profile and contact bounce are handled there, and every detent of a
 * fast turn counts. */
static int32_t enc_read_delta(void) { return Encoder_GetSteps(&g_encoder); }

/* Discard detents turned outside these loops or while the knob is pressed. */
static void enc_flush(void) { (void)Encoder_GetSteps(&g_encoder); }

/* ── TX IQ (QSE) cal ────────────────────────────────────────────────────────
 * No RX loopback exists (QSD is gated off during TX), so the image is nulled
 * by ear/eye on an external receiver.  Test Carrier keys the low-power TUNE
 * carrier (single tone at LO±pitch, TUNE_POWER_PCT drive, SWR trip ignored,
 * OC/thermal armed) and lets the user trim gain/phase LIVE while it is on:
 *   ENC rotate / F1 / F2 = adjust selected,  ENC press = Gain -> Phase ->
 *   Carrier I -> Carrier Q,  F4 = stop.  Image sits 2×pitch from the tone,
 *   opposite side of the LO; carrier leak sits AT the LO.
 * Carrier I/Q drive the TIM1 PWM DC trim into the OPA4350 IN+ (tx_dc_trim.h)
 * — codec DC cannot reach the QSE through C21/C22.  Null the carrier first,
 * then the image.  ENC moves carrier ×10 code/detent, F1/F2 ×1 (fine). */
#define TXIQ_TEST_MAX_MS   90000U   /* safety auto-unkey */

static void txiq_test_run(void)
{
  if (!s_dsp) return;
  if (g_sdr.pa_watts == 0U) {
    render_cal_result("TX IQ Test:", "PA Power = None (no RF)");
    return;
  }
  if (g_cat.split_on) {
    render_cal_result("TX IQ Test:", "Turn Split off first");
    return;
  }
  if (g_sdr.tx_mode || !PA_Protect_IsTxAllowed()) {
    render_cal_result("TX IQ Test:", "TX not allowed now");
    return;
  }

  CSDR_RequestTuneCarrier(true);
  if (!g_sdr.tx_mode) {
    /* csdr_apply_tx refused (INA226 fault / out of band) — clear tune flags */
    CSDR_RequestTuneCarrier(false);
    render_cal_result("TX IQ Test:", "TX refused (see status)");
    return;
  }
  /* csdr_apply_tx loaded the saved set; override with the working values */
  DSP_SetTxIQCorr(s_dsp, (int16_t)v_txiq_gain, (int16_t)v_txiq_phase);
  TxDcTrim_Set((int16_t)v_txiq_dci, (int16_t)v_txiq_dcq);

  Key_t k_enc = {0}, k_f1 = {0}, k_f2 = {0}, k_f4 = {0};
  Key_Init   (&k_enc, ENC_SW_GPIO_Port, ENC_SW_Pin);
  Key_InitPCA(&k_f1,  &g_pca9555_raw,  PCA_BIT_F1);
  Key_InitPCA(&k_f2,  &g_pca9555_raw,  PCA_BIT_F2);
  Key_InitPCA(&k_f4,  &g_pca9555_raw,  PCA_BIT_F4);
  Key_Sync(&k_enc); Key_Sync(&k_f1); Key_Sync(&k_f2); Key_Sync(&k_f4);
  enc_flush();

  uint8_t     sel   = 0U;          /* 0 gain, 1 phase, 2 carrier I, 3 carrier Q */
  bool        dirty = true;
  const char *why   = NULL;
  uint32_t    t0    = HAL_GetTick();
  uint32_t    last_draw = 0U, t_pa = 0U, t_analog = 0U, t_fan = 0U;
  char        img_dir = g_sdr.cw_reverse ? '+' : '-';
  unsigned    img_hz  = 2U * (unsigned)g_sdr.cw_pitch_hz;

  for (;;) {
    /* Same keep-alive set as ft8_app while it owns the loop with TX keyed */
    CSDR_ProcessAudioPending();
    CSDR_PollTxSequencing();
    PA_OC_HandleFaultInLoop();
    uint32_t now = HAL_GetTick();
    RuntimeDiag_WatchdogKick();
    if ((now - t_pa)     >=   20U) { t_pa     = now; PA_Protect_Update(); }
    if ((now - t_analog) >=  100U) { t_analog = now; Analog_Update(); }
    if ((now - t_fan)    >= 1000U) { t_fan    = now; Fan_Update(g_analog.temp_c); }

    Input_Scan();
    Key_Poll(&k_enc); Key_Poll(&k_f1); Key_Poll(&k_f2); Key_Poll(&k_f4);
    if (k_enc.state != KS_IDLE) { enc_flush(); }

    int32_t d = enc_read_delta();
    if (sel >= 2U) d *= 10;          /* carrier: coarse on ENC, fine on F1/F2 */
    if (Key_PressOrRepeat(&k_f1)) { d += 1; }
    if (Key_PressOrRepeat(&k_f2)) { d -= 1; }
    if (d != 0) {
      if (sel < 2U) {
        int32_t *v = (sel == 0U) ? &v_txiq_gain : &v_txiq_phase;
        *v += d;
        if (*v < -100) *v = -100;
        if (*v >  100) *v =  100;
        DSP_SetTxIQCorr(s_dsp, (int16_t)v_txiq_gain, (int16_t)v_txiq_phase);
      } else {
        int32_t *v = (sel == 2U) ? &v_txiq_dci : &v_txiq_dcq;
        *v += d;
        if (*v < -TXDC_TRIM_MAX) *v = -TXDC_TRIM_MAX;
        if (*v >  TXDC_TRIM_MAX) *v =  TXDC_TRIM_MAX;
        TxDcTrim_Set((int16_t)v_txiq_dci, (int16_t)v_txiq_dcq);
      }
      dirty = true;
    }
    if (Key_Press(&k_enc)) { sel = (uint8_t)((sel + 1U) & 3U); dirty = true; }
    if (Key_Press(&k_f4))  { break; }

    if (!g_sdr.tx_mode || !PA_Protect_IsTxAllowed()) { why = "TX dropped (protection)"; break; }
    if ((now - t0) >= TXIQ_TEST_MAX_MS)              { why = "90 s limit - run again"; break; }

    if (dirty || (now - last_draw) >= 500U) {
      dirty     = false;
      last_draw = now;
      char l1[44], l2[44];
      snprintf(l1, sizeof(l1), "%cG%+4ld %cP%+4ld %cCI%+5ld %cCQ%+5ld",
               (sel == 0U) ? '>' : ' ', (long)v_txiq_gain,
               (sel == 1U) ? '>' : ' ', (long)v_txiq_phase,
               (sel == 2U) ? '>' : ' ', (long)v_txiq_dci,
               (sel == 3U) ? '>' : ' ', (long)v_txiq_dcq);
      snprintf(l2, sizeof(l2), "Img %c%uHz  %2lus  F4=stop",
               img_dir, img_hz,
               (unsigned long)((TXIQ_TEST_MAX_MS - (now - t0)) / 1000U));
      render_gps_status(l1, l2);
    }
  }

  CSDR_RequestTuneCarrier(false);
  /* Let the TX→RX release drain (TX_RF_DRAIN_MS) finish — csdr_finish_rx_hw
   * only runs from CSDR_PollTxSequencing while this overlay owns the loop. */
  for (uint32_t t = HAL_GetTick(); (HAL_GetTick() - t) < 40U; ) {
    CSDR_ProcessAudioPending();
    CSDR_PollTxSequencing();
  }
  if (why) { render_cal_result("TX IQ Test stopped:", why); }
}

static void save_txiq_band(void)
{
  uint8_t bi = g_sdr.band_idx;
  if (bi >= BAND_COUNT) return;
  g_tx_iq_cal[bi].gain_millis = (int16_t)v_txiq_gain;
  g_tx_iq_cal[bi].phase_mrad  = (int16_t)v_txiq_phase;
  g_tx_iq_cal[bi].dc_i        = (int16_t)v_txiq_dci;
  g_tx_iq_cal[bi].dc_q        = (int16_t)v_txiq_dcq;
  Flash_SaveTxIqCal(&g_flash, g_tx_iq_cal);
  render_cal_result("TX IQ Cal saved:", BPF_BandName(bi));
}

/* ── SWR coupler cal ───────────────────────────────────────────────────────
 * Tandem-match correction per band (fsdr_analog.c):  Γ = g·(Vr/Vf) − leak.
 *   Meas Open Ant : antenna connector open, |Γ| must read 1 → g = 1/Γraw.
 *                   An existing leak is rescaled by g_new/g_old so the two
 *                   steps can be run in either order (open first is cleaner).
 *   Meas 50R Load : 50 Ω dummy load AT the connector, Γ must read 0
 *                   → leak = g·Γraw (= finite directivity of the coupler).
 * Both key the TUNE carrier (TUNE_POWER_PCT, PA_Protect SWR trip ignored,
 * OC/thermal armed) for SWRCAL_TX_MS with the ATU network bypassed, then
 * restore the ATU.  Results go to the working values; "Save Band" persists. */
#define SWRCAL_TX_MS      2000U   /* total key-down per measurement        */
#define SWRCAL_SETTLE_MS   600U   /* ignore samples before this (relays, ALC) */

/* Wait for ENC (go) / F4 (cancel) on a 2-line prompt.  true = go. */
static bool swr_cal_prompt(const char *l1, const char *l2)
{
  Key_t k_enc = {0}, k_f4 = {0};
  Key_Init   (&k_enc, ENC_SW_GPIO_Port, ENC_SW_Pin);
  Key_InitPCA(&k_f4,  &g_pca9555_raw,  PCA_BIT_F4);
  Key_Sync(&k_enc); Key_Sync(&k_f4);
  render_gps_status(l1, l2);
  for (;;) {
    CSDR_ProcessAudioPending();   /* audio/USB alive; also Input_Scan and watchdog */
    Key_Poll(&k_enc); Key_Poll(&k_f4);
    if (Key_Press(&k_enc)) return true;
    if (Key_Press(&k_f4))  return false;
  }
}

/* Key the carrier and return the averaged uncorrected Γ (Vr/Vf).
 * Returns false (with *why set) when it could not measure. */
static bool swr_cal_measure(float *gamma_raw, uint32_t *fwd_mw, const char **why)
{
  *why = NULL;
  if (g_sdr.pa_watts == 0U)                    { *why = "PA Power = None (no RF)"; return false; }
  if (g_cat.split_on)                          { *why = "Turn Split off first";    return false; }
  if (g_sdr.tx_mode || !PA_Protect_IsTxAllowed()) { *why = "TX not allowed now";   return false; }
  if (ATU_IsTuning())                          { *why = "ATU is tuning";           return false; }

  /* The coupler sits before the ATU: take the network out so the open /
   * dummy load at the connector is what the coupler actually sees. */
  bool atu_restore = g_atu.enabled && !g_atu.bypass;
  if (atu_restore) {
    ATU_SetBypass(true);
    cal_wait_ms(30U);   /* relay settle before RF */
  }

  CSDR_RequestTuneCarrier(true);
  if (!g_sdr.tx_mode) {
    CSDR_RequestTuneCarrier(false);
    *why = "TX refused (see status)";
  } else {
    uint32_t t0 = HAL_GetTick(), t_pa = 0U, t_an = 0U, t_smp = 0U;
    uint64_t sum_f = 0U, sum_r = 0U;
    uint32_t n = 0U;
    for (;;) {
      CSDR_ProcessAudioPending();
      CSDR_PollTxSequencing();
      PA_OC_HandleFaultInLoop();
      uint32_t now = HAL_GetTick();
      RuntimeDiag_WatchdogKick();
      if ((now - t_pa) >=  20U) { t_pa = now; PA_Protect_Update(); }
      if ((now - t_an) >= 100U) { t_an = now; Analog_Update(); }
      uint32_t el = now - t0;
      if (el >= SWRCAL_SETTLE_MS && (now - t_smp) >= 5U) {
        t_smp  = now;
        sum_f += Analog_ReadSWR_For_Raw();
        sum_r += Analog_ReadSWR_Ref_Raw();
        n++;
      }
      render_cal_progress("Measuring coupler...", el, SWRCAL_TX_MS);
      if (!g_sdr.tx_mode || !PA_Protect_IsTxAllowed()) { *why = "TX dropped (protection)"; break; }
      if (el >= SWRCAL_TX_MS) break;
    }
    *fwd_mw = g_analog.fwd_power_mw;
    CSDR_RequestTuneCarrier(false);
    /* Let the TX→RX release drain finish (see txiq_test_run). */
    for (uint32_t t = HAL_GetTick(); (HAL_GetTick() - t) < 40U; ) {
      CSDR_ProcessAudioPending();
      CSDR_PollTxSequencing();
    }
    if (!*why) {
      if (n == 0U) {
        *why = "No samples";
      } else {
        float g = Analog_SwrGammaRaw((uint16_t)(sum_f / n), (uint16_t)(sum_r / n));
        if (g < 0.0f) *why = "No FWD signal - check PA";
        else          *gamma_raw = g;
      }
    }
  }

  /* Back to the stored match; deferred to ATU_Poll if relays are still hot. */
  if (atu_restore) ATU_SetBypass(false);
  return (*why == NULL);
}

/* "x.yz" from a ×100 integer, no float printf. */
static void fmt_x100(char *buf, size_t sz, uint16_t v)
{
  snprintf(buf, sz, "%u.%02u", (unsigned)(v / 100U), (unsigned)(v % 100U));
}

static void swr_cal_open(void)
{
  if (!swr_cal_prompt("Antenna connector OPEN", "ENC=TX ~2s  F4=cancel")) return;
  float gr; uint32_t mw; const char *why;
  if (!swr_cal_measure(&gr, &mw, &why)) { render_cal_result("Coupler cal failed:", why); return; }

  char l1[44], a[16];
  if (gr < 0.3f) {
    fmt_x100(a, sizeof(a), (uint16_t)(gr * 100.0f + 0.5f));   /* gr < 0.3 here */
    snprintf(l1, sizeof(l1), "REF too low: G=%s", a);
    render_cal_result(l1, "Load not open? D501/R503?");
    return;
  }
  int32_t g_new = (int32_t)(1000.0f / gr + 0.5f);
  if (g_new < SWR_CAL_GAIN_MIN || g_new > SWR_CAL_GAIN_MAX) {
    snprintf(l1, sizeof(l1), "REF gain %ld.%ld%% out of range",
             (long)(g_new / 10), (long)(g_new % 10));
    render_cal_result(l1, "Check REF detector parts");
    return;
  }
  if (v_swr_gain > 0) {   /* keep leak (= g·Γ50) consistent with the new gain */
    int32_t l = (int32_t)((float)v_swr_leak * (float)g_new / (float)v_swr_gain + 0.5f);
    v_swr_leak = (l > SWR_CAL_LEAK_MAX) ? SWR_CAL_LEAK_MAX : l;
  }
  v_swr_gain = g_new;
  snprintf(l1, sizeof(l1), "REF gain %ld.%ld%%  @%lu.%luW",
           (long)(g_new / 10), (long)(g_new % 10),
           (unsigned long)(mw / 1000U), (unsigned long)((mw % 1000U) / 100U));
  render_cal_result(l1, "Save Band to keep");
}

static void swr_cal_load(void)
{
  if (!swr_cal_prompt("50R dummy load AT connector", "ENC=TX ~2s  F4=cancel")) return;
  float gr; uint32_t mw; const char *why;
  if (!swr_cal_measure(&gr, &mw, &why)) { render_cal_result("Coupler cal failed:", why); return; }

  char l1[44], l2[44];
  float g    = (v_swr_gain >= SWR_CAL_GAIN_MIN && v_swr_gain <= SWR_CAL_GAIN_MAX)
               ? (float)v_swr_gain * 0.001f : 1.0f;
  float leak = g * gr;
  int32_t l  = (int32_t)(leak * 10000.0f + 0.5f);
  if (l > SWR_CAL_LEAK_MAX) {
    snprintf(l1, sizeof(l1), "Leak %ld.%02ld%% too high",
             (long)(l / 100), (long)(l % 100));
    render_cal_result(l1, "Load/coupler phase/wiring?");
    return;
  }
  v_swr_leak = l;
  if (l == 0) {
    snprintf(l1, sizeof(l1), "Leak 0 (REF < det floor)");
  } else {
    int32_t dir10 = (int32_t)(-200.0f * log10f(leak) + 0.5f);   /* dB ×10 */
    snprintf(l1, sizeof(l1), "Leak %ld.%02ld%%  Dir %ld.%lddB",
             (long)(l / 100), (long)(l % 100),
             (long)(dir10 / 10), (long)(dir10 % 10));
  }
  snprintf(l2, sizeof(l2), "@%lu.%luW  Save Band to keep",
           (unsigned long)(mw / 1000U), (unsigned long)((mw % 1000U) / 100U));
  render_cal_result(l1, l2);
}

static void save_swr_band(void)
{
  uint8_t bi = g_sdr.band_idx;
  if (bi >= BAND_COUNT) return;
  g_swr_cal[bi].leak_x1e4     = (int16_t)v_swr_leak;
  g_swr_cal[bi].ref_gain_x1e3 = (int16_t)v_swr_gain;
  Flash_SaveSwrCal(&g_flash, g_swr_cal);
  render_cal_result("SWR Coupler saved:", BPF_BandName(bi));
}

/* ── Sub-level loop ─────────────────────────────────────────────────────── */
/* Draw one list row: top level (sect < 0) or a section item */
static void render_row(int8_t sect, uint8_t idx, uint8_t cursor, bool editing, uint16_t y)
{
  if (sect < 0) render_top_item(idx, cursor, y);
  else          render_sub_item(&s_sections[(uint8_t)sect].items[idx], idx, cursor, editing, y);
}

/* Full-screen list: header + CAL_VISIBLE rows + hint.  A plain cursor move or
 * value change on the same page repaints only the affected rows + hint;
 * page/section/edit changes (and any toast, via s_crc.valid) repaint all. */
static void render_list(int8_t sect, const char *title, uint8_t count,
                        uint8_t cursor, bool editing, uint8_t scroll, const char *hint)
{
  bool full = !s_crc.valid || s_crc.sect != sect || s_crc.scroll != scroll
           || s_crc.editing != editing;
  const uint16_t items_y = (uint16_t)(CAL_Y + CAL_HDR_H);
  if (full) {
    render_header(title);
    /* A full page takes ~10 ms, an audio block has 5.33 ms: pump per row. */
    CSDR_ProcessAudioPending();
    for (uint8_t r = 0U; r < CAL_VISIBLE; r++) {
      uint8_t  idx = (uint8_t)(scroll + r);
      uint16_t y   = (uint16_t)(items_y + (uint16_t)r * CAL_ITEM_H);
      if (idx < count) render_row(sect, idx, cursor, editing, y);
      else             render_blank_rows(y, CAL_ITEM_H);
      CSDR_ProcessAudioPending();
    }
    uint16_t end_y = (uint16_t)(items_y + (uint16_t)CAL_VISIBLE * CAL_ITEM_H);
    uint16_t hint_y = (uint16_t)(LCD_H - CAL_HINT_H);
    if (end_y < hint_y) render_blank_rows(end_y, (uint16_t)(hint_y - end_y));
  } else {
    uint8_t rows[2] = { s_crc.cursor, cursor };
    for (uint8_t k = (s_crc.cursor != cursor) ? 0U : 1U; k < 2U; k++) {
      uint8_t idx = rows[k];
      if (idx >= scroll && idx < count && idx < (uint8_t)(scroll + CAL_VISIBLE))
        render_row(sect, idx, cursor, editing,
                   (uint16_t)(items_y + (uint16_t)(idx - scroll) * CAL_ITEM_H));
    }
  }
  render_hint(hint, (uint8_t)(cursor + 1U), count);
  s_crc.valid   = true;
  s_crc.sect    = sect;
  s_crc.scroll  = scroll;
  s_crc.cursor  = cursor;
  s_crc.editing = editing;
}

static void render_sublevel(uint8_t sect_idx, uint8_t cursor,
                             bool editing, uint8_t scroll)
{
  const CalSection_t *sec = &s_sections[sect_idx];
  render_list((int8_t)sect_idx, sec->title, sec->count, cursor, editing, scroll,
              editing ? "ENC/F1/F2=CHANGE F4=DONE" : "ENC=MOVE BTN=SEL F4=BACK");
}

/* RX IQ / DC edits are heard at once; Exit without Save puts the stored values
 * back (csdr_run_calibration). */
static void live_apply(uint8_t sect_idx)
{
  if (!s_dsp) return;
  if (sect_idx == SEC_IQ) DSP_SetIQCorr(s_dsp, (int16_t)v_iq_gain, (int16_t)v_iq_phase);
  if (sect_idx == SEC_DC) DSP_SetDCOffset(s_dsp, v_dc_i, v_dc_q);
}

static void run_section(uint8_t sect_idx)
{
  const CalSection_t *sec = &s_sections[sect_idx];
  uint8_t cursor  = 0U;
  uint8_t scroll  = 0U;
  bool    editing = false;

  Key_t k_enc = {0}, k_f1 = {0}, k_f2 = {0}, k_f4 = {0};
  Key_Init   (&k_enc, ENC_SW_GPIO_Port,  ENC_SW_Pin);
  Key_InitPCA(&k_f1,  &g_pca9555_raw,   PCA_BIT_F1);
  Key_InitPCA(&k_f2,  &g_pca9555_raw,   PCA_BIT_F2);
  Key_InitPCA(&k_f4,  &g_pca9555_raw,   PCA_BIT_F4);
  /* The ENC press that opened this section is likely still held — swallow it
   * so it does not re-fire here and silently toggle edit mode on item 0. */
  Key_Sync(&k_enc); Key_Sync(&k_f1); Key_Sync(&k_f2); Key_Sync(&k_f4);
  enc_flush();

  render_sublevel(sect_idx, cursor, editing, scroll);

  for (;;) {
    /* RX + USB audio keep running while the Cal menu is open (audit
     * 2026-12-09); the pump also runs Input_Scan for the PCA9555 keys (F-08). */
    CSDR_ProcessAudioPending();
    Key_Poll(&k_enc); Key_Poll(&k_f1); Key_Poll(&k_f2); Key_Poll(&k_f4);

    /* While the ENC shaft button is physically down (press or release in
     * progress) the shaft jiggles the counter — discard those counts. */
    if (k_enc.state != KS_IDLE) { enc_flush(); }

    /* Encoder rotation */
    int32_t d = enc_read_delta();
    if (d != 0) {
      if (editing && (sec->items[cursor].type == CAL_T_INT ||
                      sec->items[cursor].type == CAL_T_FLOAT10)) {
        int32_t *v = sec->items[cursor].val;
        const CalItem_t *it = &sec->items[cursor];
        *v += d * it->step;
        if (*v < it->min) *v = it->min;
        if (*v > it->max) *v = it->max;
        live_apply(sect_idx);
      } else if (editing && sec->items[cursor].type == CAL_T_ENUM) {
        int32_t *v = sec->items[cursor].val;
        const CalItem_t *it = &sec->items[cursor];
        *v += d;
        if (*v < it->min) *v = it->max;   /* wrap around */
        if (*v > it->max) *v = it->min;
      } else {
        for (; d > 0 && cursor < sec->count - 1U; d--) { cursor++; }
        for (; d < 0 && cursor > 0U;              d++) { cursor--; }
        if (cursor < scroll)                   { scroll = cursor; }
        if (cursor >= scroll + CAL_VISIBLE)    { scroll = (uint8_t)(cursor - CAL_VISIBLE + 1U); }
      }
      render_sublevel(sect_idx, cursor, editing, scroll);
    }

    /* ENC press: toggle edit / confirm action / back */
    if (Key_Press(&k_enc)) {
      const CalItem_t *it = &sec->items[cursor];
      if (it->type == CAL_T_INT || it->type == CAL_T_FLOAT10 || it->type == CAL_T_ENUM) {
        editing = !editing;
      } else if (it->type == CAL_T_BACK) {
        return;
      } else if (it->type == CAL_T_ACTION) {
        if (sect_idx == SEC_FREQ  && cursor == 1U) gps_cal_run();
        if (sect_idx == SEC_FREQ  && cursor == 2U) apply_xtal();
        if (sect_idx == SEC_IQ    && cursor == 2U) auto_iq_cal();
        if (sect_idx == SEC_TXIQ  && cursor == 4U) txiq_test_run();
        if (sect_idx == SEC_TXIQ  && cursor == 5U) save_txiq_band();
        if (sect_idx == SEC_DC    && cursor == 2U) auto_dc_cal();
        if (sect_idx == SEC_RF    && cursor == 2U) auto_smeter_zero();
        if (sect_idx == SEC_RF    && cursor == 3U) auto_noise_floor();
        if (sect_idx == SEC_RF    && cursor == 4U) auto_agc_ref();
        if (sect_idx == SEC_BAND  && cursor == 4U) auto_band_noise_floor();
        if (sect_idx == SEC_BAND  && cursor == 5U) save_band_cal();
        if (sect_idx == SEC_SWR   && cursor == 2U) swr_cal_open();
        if (sect_idx == SEC_SWR   && cursor == 3U) swr_cal_load();
        if (sect_idx == SEC_SWR   && cursor == 4U) save_swr_band();
        if (sect_idx == SEC_PA_BIAS && cursor == 4U) {
          s_post_action = CAL_POST_IDQ_MONITOR;
          return;                       /* cal_run_inner saves + exits */
        }
        if (sect_idx == SEC_PA_BIAS && cursor == 5U) {
          if (v_bias_src == (int32_t)PA_BIAS_SRC_DAC) {
            s_post_action = CAL_POST_BIAS_CAL;
            return;
          }
          render_cal_result("Bias Calibration:", "Set Bias Source = DAC");
        }
        /* Actions block for seconds (measure + toast): drop any key press
         * or knob turn made during that time. */
        Key_Sync(&k_enc); Key_Sync(&k_f1); Key_Sync(&k_f2); Key_Sync(&k_f4);
        enc_flush();
      }
      render_sublevel(sect_idx, cursor, editing, scroll);
    }

    /* F1 = value up (hold-repeat while editing) */
    if (Key_PressOrRepeat(&k_f1)) {
      if (editing && (sec->items[cursor].type == CAL_T_INT ||
                      sec->items[cursor].type == CAL_T_FLOAT10)) {
        int32_t *v = sec->items[cursor].val;
        const CalItem_t *it = &sec->items[cursor];
        *v += it->step; if (*v > it->max) *v = it->max;
        live_apply(sect_idx);
        render_sublevel(sect_idx, cursor, editing, scroll);
      } else if (editing && sec->items[cursor].type == CAL_T_ENUM) {
        int32_t *v = sec->items[cursor].val;
        const CalItem_t *it = &sec->items[cursor];
        *v += it->step; if (*v > it->max) *v = it->min;
        render_sublevel(sect_idx, cursor, editing, scroll);
      }
    }

    /* F2 = value down (hold-repeat while editing) */
    if (Key_PressOrRepeat(&k_f2)) {
      if (editing && (sec->items[cursor].type == CAL_T_INT ||
                      sec->items[cursor].type == CAL_T_FLOAT10)) {
        int32_t *v = sec->items[cursor].val;
        const CalItem_t *it = &sec->items[cursor];
        *v -= it->step; if (*v < it->min) *v = it->min;
        live_apply(sect_idx);
        render_sublevel(sect_idx, cursor, editing, scroll);
      } else if (editing && sec->items[cursor].type == CAL_T_ENUM) {
        int32_t *v = sec->items[cursor].val;
        const CalItem_t *it = &sec->items[cursor];
        *v -= it->step; if (*v < it->min) *v = it->max;
        render_sublevel(sect_idx, cursor, editing, scroll);
      }
    }

    /* F4 = exit edit mode / back */
    if (Key_Press(&k_f4)) {
      if (editing) { editing = false; render_sublevel(sect_idx, cursor, editing, scroll); }
      else         { return; }
    }
  }
}

/* ── Top-level loop ─────────────────────────────────────────────────────── */
static void render_toplevel(uint8_t cursor, uint8_t scroll)
{
  render_list(-1, "CALIBRATION", (uint8_t)TOP_COUNT, cursor, false, scroll,
              "ENC=MOVE BTN=SEL F4=EXIT");
}

/* ── Cal_Run ────────────────────────────────────────────────────────────── */
/* Params → working storage (entry, Load Settings, Reset Default) */
static void load_working(const Cal_Params_t *p)
{
  v_xtal_ppb   = p->xtal_ppb;
  xtal_sync_ppm_display();
  v_iq_gain    = (int32_t)p->iq_gain;
  v_iq_phase   = (int32_t)p->iq_phase;
  v_dc_i       = p->dc_i_offset;
  v_dc_q       = p->dc_q_offset;
  v_audio_gain = (int32_t)p->audio_gain_db;
  v_mic_gain   = (int32_t)p->mic_gain;
  v_smeter_off = (int32_t)p->smeter_offset_db;
  v_lo_offset  = (int32_t)p->lo_offset_hz;
  v_agc_max    = (p->agc_max_gain <= 200U) ? (int32_t)p->agc_max_gain : 0;
  v_pa_idx     = pa_watts_to_idx(p->pa_watts);
  v_oc_idx     = (p->pa_oc_limit_idx >= 10U && p->pa_oc_limit_idx <= 200U)
                 ? (int32_t)p->pa_oc_limit_idx : (int32_t)PA_OC_LIMIT_DEFAULT_IDX;
  v_pwr_scale  = (p->pwr_scale >= 50U && p->pwr_scale <= 200U)
                 ? (int32_t)p->pwr_scale : 100;
  v_bias_src   = (p->pa_bias_src == (uint8_t)PA_BIAS_SRC_DAC)
                 ? (int32_t)PA_BIAS_SRC_DAC : (int32_t)PA_BIAS_SRC_FIXED;
  v_bias1      = (p->pa_bias1 <= 200U) ? (int32_t)p->pa_bias1 : 0;
  v_bias2      = (p->pa_bias2 <= 200U) ? (int32_t)p->pa_bias2 : 0;
  v_idq_ma     = (p->pa_idq_ma >= 50U && p->pa_idq_ma <= 2000U)
                 ? (int32_t)p->pa_idq_ma : 500;
}

/* Working storage → params (Save Settings, PA Bias tools) */
static void commit_working(Cal_Params_t *p)
{
  xtal_reconcile();
  p->xtal_ppb        = v_xtal_ppb;
  p->iq_gain         = (int16_t)v_iq_gain;
  p->iq_phase        = (int16_t)v_iq_phase;
  p->dc_i_offset     = v_dc_i;
  p->dc_q_offset     = v_dc_q;
  p->audio_gain_db   = (int16_t)v_audio_gain;
  p->mic_gain        = (int16_t)v_mic_gain;
  p->smeter_offset_db= (int16_t)v_smeter_off;
  p->lo_offset_hz    = (uint32_t)v_lo_offset;
  p->agc_max_gain    = (uint8_t)v_agc_max;
  p->pa_watts        = pa_idx_to_watts(v_pa_idx);
  p->pa_oc_limit_idx = (uint8_t)v_oc_idx;
  p->pwr_scale       = (uint8_t)v_pwr_scale;
  p->pa_bias_src     = (uint8_t)v_bias_src;
  p->pa_bias1        = (uint8_t)v_bias1;
  p->pa_bias2        = (uint8_t)v_bias2;
  p->pa_idq_ma       = (uint16_t)v_idq_ma;
}

/* Reset wipes the calibration of every band at once and for good: ask.  F1
 * confirms, so a double click on the knob cannot. */
static bool reset_confirm(void)
{
  Key_t k_enc = {0}, k_f1 = {0}, k_f4 = {0};
  Key_Init   (&k_enc, ENC_SW_GPIO_Port, ENC_SW_Pin);
  Key_InitPCA(&k_f1,  &g_pca9555_raw,  PCA_BIT_F1);
  Key_InitPCA(&k_f4,  &g_pca9555_raw,  PCA_BIT_F4);
  Key_Sync(&k_enc); Key_Sync(&k_f1); Key_Sync(&k_f4);
  render_gps_status("ERASE CALIBRATION OF ALL BANDS?", "F1=ERASE   F4=CANCEL");
  for (;;) {
    CSDR_ProcessAudioPending();
    Key_Poll(&k_enc); Key_Poll(&k_f1); Key_Poll(&k_f4);
    if (Key_Press(&k_f1))                       return true;
    if (Key_Press(&k_f4) || Key_Press(&k_enc))  return false;
  }
}

static bool cal_run_inner(Cal_Params_t *params, DSP_State_t *dsp)
{
  s_dsp = dsp;   /* expose to all auto-cal routines */

  load_working(params);
  params->post_action = CAL_POST_NONE;
  s_post_action       = CAL_POST_NONE;

  uint8_t cursor = 0U;
  uint8_t scroll = 0U;
  Key_t k_enc = {0}, k_f4 = {0};
  Key_Init   (&k_enc, ENC_SW_GPIO_Port, ENC_SW_Pin);
  Key_InitPCA(&k_f4,  &g_pca9555_raw,  PCA_BIT_F4);
  /* The key press that opened the Cal menu may still be held — swallow it,
   * and drop TIM4 counts accumulated while the main app was tuning. */
  Key_Sync(&k_enc); Key_Sync(&k_f4);
  enc_flush();

  render_toplevel(cursor, scroll);

  for (;;) {
    CSDR_ProcessAudioPending();   /* audio/USB alive + PCA9555 keys (F-08) */
    Key_Poll(&k_enc); Key_Poll(&k_f4);

    if (k_enc.state != KS_IDLE) { enc_flush(); }

    int32_t d = enc_read_delta();
    if (d != 0) {
      for (; d > 0 && cursor < TOP_COUNT - 1U; d--) cursor++;
      for (; d < 0 && cursor > 0U;             d++) cursor--;
      if (cursor < scroll)                  scroll = cursor;
      if (cursor >= scroll + CAL_VISIBLE)   scroll = (uint8_t)(cursor - CAL_VISIBLE + 1U);
      render_toplevel(cursor, scroll);
    }

    if (Key_Press(&k_enc)) {
      const TopItem_t *it = &s_top[cursor];

      if (it->kind == TOP_SECT) {
        if (cursor == SEC_TXIQ) {
          /* TX IQ is per band too: load the current band's pair */
          uint8_t bi = g_sdr.band_idx;
          v_txiq_gain  = (int32_t)g_tx_iq_cal[bi].gain_millis;
          v_txiq_phase = (int32_t)g_tx_iq_cal[bi].phase_mrad;
          v_txiq_dci   = (int32_t)g_tx_iq_cal[bi].dc_i;
          v_txiq_dcq   = (int32_t)g_tx_iq_cal[bi].dc_q;
          snprintf(s_txiq_title, sizeof(s_txiq_title),
                   "TX IQ [%s]", BPF_BandName(bi));
        }
        if (cursor == SEC_BAND) {
          /* Load current band's cal into working vars and update section title */
          uint8_t bi = g_sdr.band_idx;
          v_band_rx_gain   = (int32_t)g_band_cal[bi].rx_gain_trim;
          v_band_nf_off    = (int32_t)g_band_cal[bi].noise_floor_off;
          v_band_tx_drive  = (int32_t)g_band_cal[bi].tx_drive_trim;
          v_band_swr_scale = (int32_t)g_band_cal[bi].swr_scale;
          snprintf(s_band_cal_title, sizeof(s_band_cal_title),
                   "Band Cal [%s]", BPF_BandName(bi));
          s_sections[SEC_BAND].title = s_band_cal_title;
        }
        if (cursor == SEC_SWR) {
          /* SWR coupler cal is per band: load the current band's pair */
          uint8_t bi = g_sdr.band_idx;
          int16_t l  = g_swr_cal[bi].leak_x1e4;
          int16_t g  = g_swr_cal[bi].ref_gain_x1e3;
          v_swr_leak = (l >= 0 && l <= SWR_CAL_LEAK_MAX) ? (int32_t)l : 0;
          v_swr_gain = (g >= SWR_CAL_GAIN_MIN && g <= SWR_CAL_GAIN_MAX) ? (int32_t)g : 1000;
          snprintf(s_swr_title, sizeof(s_swr_title),
                   "SWR Coupler [%s]", BPF_BandName(bi));
        }
        run_section((uint8_t)cursor);
        /* Test Carrier leaves the working carrier trim on the pins — drop
         * it back to the saved band value (no-op if it was saved). */
        if (cursor == SEC_TXIQ) TxDcTrim_FollowBand(g_sdr.band_idx);
        /* PA Current Monitor / Bias Calibration: keep what was edited
         * (they use the new Bias Source/levels/target) and hand off. */
        if (s_post_action != CAL_POST_NONE) {
          commit_working(params);
          params->post_action = s_post_action;
          return true;
        }
        /* F4/BACK that closed the section is likely still held — swallow it
         * so it does not re-fire here and exit the whole Cal menu. */
        Key_Sync(&k_enc); Key_Sync(&k_f4);
        enc_flush();
        render_toplevel(cursor, scroll);

      } else if (it->kind == TOP_SAVE) {
        commit_working(params);
        return true;

      } else if (it->kind == TOP_LOAD) {
        /* Restore caller-supplied values (reload from flash is caller's job) */
        load_working(params);
        live_apply(SEC_IQ);
        live_apply(SEC_DC);
        s_dsp->agc.max_gain = AGC_MAX_GAIN(v_agc_max);
        render_toplevel(cursor, scroll);

      } else if (it->kind == TOP_RESET && !reset_confirm()) {
        Key_Sync(&k_enc); Key_Sync(&k_f4);
        enc_flush();
        render_toplevel(cursor, scroll);

      } else if (it->kind == TOP_RESET) {
        Cal_Params_t def = CAL_PARAMS_DEFAULT;
        /* Bias Source is the PA board build (trimmer vs MCP4822), not a
         * calibration value — keep it; levels go to 0 (lowest Idq). */
        def.pa_bias_src = params->pa_bias_src;
        *params = def;
        /* Sync working vars so UI reflects reset values on any re-entry */
        load_working(&def);
        /* Reset all per-band cal to defaults and save immediately */
        for (uint8_t bi = 0U; bi < BAND_COUNT; bi++) {
          g_band_cal[bi].rx_gain_trim    = 0;
          g_band_cal[bi].noise_floor_off = 0;
          g_band_cal[bi].tx_drive_trim   = 0;
          g_band_cal[bi].swr_scale       = 100;
          g_tx_iq_cal[bi].gain_millis    = 0;
          g_tx_iq_cal[bi].phase_mrad     = 0;
          g_tx_iq_cal[bi].dc_i           = 0;
          g_tx_iq_cal[bi].dc_q           = 0;
        }
        SwrCal_Defaults(g_swr_cal);
        Flash_SaveBandCal(&g_flash, g_band_cal);
        Flash_SaveTxIqCal(&g_flash, g_tx_iq_cal);
        Flash_SaveSwrCal(&g_flash, g_swr_cal);
        TxDcTrim_FollowBand(g_sdr.band_idx);
        render_cal_result("Reset to defaults", "Cal saved to flash");
        return true;

      } else { /* TOP_EXIT */
        return false;
      }
    }

    if (Key_Press(&k_f4)) {
      return false;
    }
  }
}

/* Full-screen: park every main-UI zone renderer (TX keyed by Test Carrier /
 * coupler cal would otherwise blank SPEC/WF and push TX meters over the Cal
 * screen) and repaint footer/INFO/caches on exit — caller sets DIRTY_ALL. */
bool Cal_Run(Cal_Params_t *params, DSP_State_t *dsp)
{
  s_crc.valid = false;
  SDR_UI_SetOverlayActive(true);
  bool saved = cal_run_inner(params, dsp);
  SDR_UI_SetOverlayActive(false);
  return saved;
}
