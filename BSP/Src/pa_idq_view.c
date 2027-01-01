/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    pa_idq_view.c
  * @brief   PA Current Monitor — đo Idq sống để chỉnh biến trở bias (xem .h)
  *
  *  Main-loop only.  Mỗi nhịp Tick: tối đa 1 lần đọc INA226 (nhịp 25 ms) và
  *  vẽ lại tối đa 1 vùng màn hình đã đổi (nhịp 30 ms, vùng lớn nhất 60 dòng
  *  ≈ 1–2 ms) — không có vòng chờ, audio/USB không bị chặn.
  ******************************************************************************
  */
/* USER CODE END Header */

#include "pa_idq_view.h"
#include "pa_bias.h"          /* PA_Bias_SetEnable/SetFinalsMute, g_pa_bias  */
#include "pa_overcurrent.h"   /* PA_OC_ReadCurrent, g_pa_oc                  */
#include "pa_protect.h"       /* PA_Protect_IsTxAllowed                      */
#include "fsdr_analog.h"      /* g_analog.temp_c / voltage_mv                */
#include "csdr_app.h"         /* g_sdr, CSDR_RequestTX                       */
#include "sdr_ui.h"           /* SDR_UI_SetOverlayActive, DIRTY_ALL, colors  */
#include "menu.h"             /* MENU_* colors / header + hint geometry      */
#include "lcd_render.h"
#include "lcd_bus_fmc.h"
#include <stdio.h>
#include <string.h>

#if (LCD_W < 480) || (LCD_H < 320)
#error "pa_idq_view layout needs a 480x320 panel"
#endif

/* ── Timing ──────────────────────────────────────────────────────────────── */
#define V_SETTLE_MS      250U   /* relay T/R + keying gate trước khi đo nền   */
#define V_REZERO_MS      120U   /* kẹp bias lại khi đo nền lần nữa            */
#define V_SAMPLE_MS       25U   /* nhịp đọc INA226                            */
#define V_BASE_N           8U   /* số mẫu dòng nền                            */
#define V_AVG_N            8U   /* trung bình trượt hiển thị (200 ms)         */
#define V_RENDER_MS       30U   /* nhịp vẽ một vùng                           */
#define V_HOLDOFF_MS     150U   /* sau nhả kẹp / đổi chế độ: DAC ramp + quá độ */

/* ── Layout (480×320) ─────────────────────────────────────────────────────── */
#define Y_MODE    36U
#define H_MODE    22U
#define Y_BIG     62U
#define H_BIG     60U
#define Y_BAR    126U
#define H_BAR     40U           /* 24 px thanh + nhãn thang AA_Small 10 px   */
#define BAR_H     24U
#define BAR_X0    24U
#define BAR_X1   (LCD_W - 24U)
#define Y_DET    170U
#define H_DROW    22U
#define N_DROW     4U
#define Y_STAT   (Y_DET + N_DROW * H_DROW + 4U)    /* 262 */
#define H_STAT    24U
#define Y_HINT   (LCD_H - MENU_HINT_H)

/* ── Colors ──────────────────────────────────────────────────────────────── */
#define C_GOOD   0x07E0U
#define C_WARN   0xFD00U
#define C_BAD    0xF800U
#define C_INFO   0x07FFU
#define C_FRAME  0x4208U
#define C_TRACK  0x1082U

enum { V_CLOSED = 0, V_SETTLE, V_BASE, V_LIVE, V_STOPPED };
enum { M_DRIVER = 0, M_ALL };
/* Field the encoder edits (F1 cycles; Bias Source = DAC only) */
enum { S_MODE = 0, S_BIAS1, S_BIAS2, S_COUNT };
#define V_BIAS_STEP_MAX    5    /* levels per Tick from one knob burst       */

/* Vùng vẽ lại — thứ tự round-robin */
enum { R_HDR = 0, R_MODE, R_BIG, R_BAR, R_D0, R_D1, R_D2, R_D3, R_STAT, R_HINT,
       R_COUNT };

static struct {
  uint8_t  state;
  uint8_t  mode;
  bool     keyed;           /* màn hình đang giữ TX                         */
  uint32_t t_state;         /* mốc vào state hiện tại                       */
  uint32_t t_tx;            /* mốc bắt đầu phát lượt này                    */
  uint32_t t_sample;
  uint32_t t_render;
  uint32_t settle_ms;
  float    base_a;          /* dòng nền (bias kẹp)                          */
  bool     base_ok;
  float    acc;
  uint8_t  n_acc;
  float    ring[V_AVG_N];
  uint8_t  ring_n, ring_i;
  float    i_avg;           /* dòng tổng trung bình (A)                     */
  const char *reason;       /* lý do dừng (STOPPED)                         */
  uint8_t  rr;              /* con trỏ round-robin vùng vẽ                  */
  uint8_t  sel;             /* S_MODE / S_BIAS1 / S_BIAS2                   */
  uint8_t  lvl[2];          /* Bias 1/2 đang chỉnh (sống qua Configure)     */
  bool     dirty;           /* lvl khác g_sdr.pa_bias1/2 (chưa F2=SAVE)     */
  /* Cache nội dung đã vẽ — vùng nào khác mới vẽ lại */
  char     c_txt[R_COUNT][44];
  uint16_t c_col[R_COUNT];
  bool     c_valid[R_COUNT];
  int16_t  c_bar_px, c_mark_px;
  uint16_t c_bar_col;
} s_v;

/* ═══════════════════════════════════════════════════════════════════════════
 *  Rendering helpers
 * ═══════════════════════════════════════════════════════════════════════════ */

/* Cỡ chữ theo "scale" cũ: 1 = AA_Small (nhãn thang), 2 = AA_Med (chữ
 * thường), còn lại = AA_Huge (số Idq lớn, chỉ có " -0..9mA"). */
static inline const AAFont_t *v_font(uint8_t sc)
{
  return (sc == 1U) ? &AA_Small : (sc == 2U) ? &AA_Med : &AA_Huge;
}

/* Một dòng quét (frow 0..cao-1) của chuỗi; chỉ vẽ pixel có mực — caller đã
 * tô nền bg cho cả dòng. */
static void v_str(uint16_t *ln, uint16_t x, uint16_t frow, const char *s,
                  uint8_t sc, uint16_t fg, uint16_t bg)
{
  (void)LCD_LineText(ln, x, frow, s, v_font(sc), fg, bg);
}

static inline void v_push(uint16_t y, uint16_t *ln)
{
  LCD_PushWindow(0U, y, (uint16_t)(LCD_W - 1U), y, ln, LCD_W);
}

static inline uint16_t v_center_x(const char *s, uint8_t sc)
{
  uint16_t w = LCD_TextWidth(s, v_font(sc));
  return (w < LCD_W) ? (uint16_t)((LCD_W - w) / 2U) : 0U;
}

/* Số lớn: chữ proportional nên căn PHẢI tại mép cố định (khối "00000 mA"
 * căn giữa) — số nhảy 1→4 chữ số không làm cả dòng xê dịch. */
static inline uint16_t v_big_x(const char *s)
{
  uint16_t ref = LCD_TextWidth("00000 mA", &AA_Huge);
  uint16_t r   = (uint16_t)((LCD_W + ref) / 2U);
  uint16_t w   = LCD_TextWidth(s, &AA_Huge);
  return (w < r) ? (uint16_t)(r - w) : 0U;
}

/* Dải chữ: nền bg cao h, chuỗi s (scale sc) cách mép trên ty, ở x (0xFFFF =
 * căn giữa). */
static void v_text_band(uint16_t y0, uint16_t h, uint16_t ty, uint16_t x,
                        const char *s, uint8_t sc, uint16_t fg, uint16_t bg)
{
  if (x == 0xFFFFU) x = v_center_x(s, sc);
  for (uint16_t fr = 0U; fr < h; fr++) {
    uint16_t *ln = LCD_GetLineBuf();
    LCD_LineFill(ln, 0U, LCD_W, bg);
    if (fr >= ty) v_str(ln, x, (uint16_t)(fr - ty), s, sc, fg, bg);
    v_push((uint16_t)(y0 + fr), ln);
  }
}

static void v_blank(uint16_t y0, uint16_t y1)
{
  for (uint16_t y = y0; y < y1; y++) {
    uint16_t *ln = LCD_GetLineBuf();
    LCD_LineFill(ln, 0U, LCD_W, UI_BG);
    v_push(y, ln);
  }
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  Content
 * ═══════════════════════════════════════════════════════════════════════════ */

static bool v_dac(void) { return g_pa_bias.src == PA_BIAS_SRC_DAC; }

static int32_t v_idq_ma(void)
{
  if (!s_v.base_ok || s_v.ring_n == 0U) return 0;
  int32_t ma = (int32_t)((s_v.i_avg - s_v.base_a) * 1000.0f + 0.5f);
  return (ma < 0) ? 0 : ma;
}

static uint16_t v_fs_ma(void)
{
  if (s_v.mode == M_DRIVER) return PA_IDQV_DRIVER_FS_MA;
  uint32_t fs = ((2U * (uint32_t)g_sdr.pa_idq_ma + 99U) / 100U) * 100U;
  if (fs < 500U) fs = 500U;
  return (uint16_t)fs;
}

static uint16_t v_idq_color(int32_t ma)
{
  if (s_v.mode != M_DRIVER) return C_GOOD;
  if (ma <= (int32_t)(PA_IDQV_DRIVER_REF_MA * 3U / 2U))   return C_GOOD;
  if (ma <= (int32_t)(PA_IDQV_DRIVER_MAX_MA * 3U / 4U))   return C_WARN;
  return C_BAD;
}

static bool v_live(void) { return s_v.state == V_LIVE; }

/* Nội dung + màu của vùng text r.  false = vùng không phải text. */
static bool v_content(uint8_t r, char *buf, size_t n, uint16_t *col)
{
  *col = MENU_VAL_COLOR;
  switch (r) {
  case R_HDR:
    snprintf(buf, n, "PA CURRENT MONITOR%s", s_v.keyed ? "  [TX]" : "");
    *col = 0xFFFFU;
    return true;
  case R_MODE: {
    /* "> " = encoder đang đổi chế độ (DAC; FIXED chỉ có ALL) */
    const char *mk = (v_dac() && s_v.sel == S_MODE) ? "> " : "";
    if (s_v.mode == M_DRIVER)  snprintf(buf, n, "%sMODE: DRIVER ONLY (RV300)", mk);
    else if (v_dac())          snprintf(buf, n, "%sMODE: ALL STAGES (BIAS 1/2)", mk);
    else                       snprintf(buf, n, "MODE: ALL STAGES (FIXED)");
    *col = C_INFO;
    return true; }
  case R_BIG:
    if (v_live()) {
      int32_t ma = v_idq_ma();
      snprintf(buf, n, "%5ld mA", (long)ma);
      *col = v_idq_color(ma);
    } else {
      snprintf(buf, n, "  --- mA");
      *col = MENU_LBL_COLOR;
    }
    return true;
  case R_D0: {
    char tot[8], bas[8];
    if (s_v.ring_n) snprintf(tot, sizeof tot, "%4ld",
                             (long)(s_v.i_avg * 1000.0f + 0.5f));
    else            snprintf(tot, sizeof tot, "----");
    if (s_v.base_ok) snprintf(bas, sizeof bas, "%4ld",
                              (long)(s_v.base_a * 1000.0f + 0.5f));
    else             snprintf(bas, sizeof bas, "----");
    snprintf(buf, n, "TOTAL %s mA    BASE %s mA", tot, bas);
    return true; }
  case R_D1: {
    int32_t t  = g_analog.temp_c;
    int32_t ta = (t < 0) ? -t : t;
    uint32_t mv = g_analog.voltage_mv;
    snprintf(buf, n, "TEMP %s%ld.%ld C    SUPPLY %lu.%lu V",
             (t < 0) ? "-" : "", (long)(ta / 10), (long)(ta % 10),
             (unsigned long)(mv / 1000U), (unsigned long)((mv % 1000U) / 100U));
    return true; }
  case R_D2:
    if (!v_dac())
      snprintf(buf, n, "FINALS: TRIMMER RV200/RV201");
    else if (s_v.mode == M_DRIVER)
      snprintf(buf, n, "FINALS: OFF (DAC = 0)");
    else {
      /* [ ] = trường encoder đang chỉnh; UNSAVED = chưa F2 */
      char b1[8], b2[8];
      snprintf(b1, sizeof b1, (s_v.sel == S_BIAS1) ? "[%u]" : "%u", (unsigned)s_v.lvl[0]);
      snprintf(b2, sizeof b2, (s_v.sel == S_BIAS2) ? "[%u]" : "%u", (unsigned)s_v.lvl[1]);
      snprintf(buf, n, "FINALS: BIAS 1 %.5s  BIAS 2 %.5s%s", b1, b2,
               s_v.dirty ? "  UNSAVED" : "");
      if (s_v.sel != S_MODE) *col = C_WARN;
    }
    return true;
  case R_D3: {
    uint32_t lim_da = (uint32_t)(g_pa_oc.limit_a * 10.0f + 0.5f);
    if (s_v.keyed) {
      uint32_t el   = HAL_GetTick() - s_v.t_tx;
      uint32_t left = (el < PA_IDQV_TX_MAX_MS) ? (PA_IDQV_TX_MAX_MS - el) / 1000U : 0U;
      snprintf(buf, n, "TX LEFT %3lu s    OC LIMIT %lu.%lu A",
               (unsigned long)left, (unsigned long)(lim_da / 10U),
               (unsigned long)(lim_da % 10U));
    } else {
      snprintf(buf, n, "TX OFF            OC LIMIT %lu.%lu A",
               (unsigned long)(lim_da / 10U), (unsigned long)(lim_da % 10U));
    }
    return true; }
  case R_STAT:
    switch (s_v.state) {
    case V_SETTLE:  snprintf(buf, n, "KEYING TX (NO RF)...");  *col = C_WARN; break;
    case V_BASE:    snprintf(buf, n, "MEASURING BASELINE..."); *col = C_WARN; break;
    case V_LIVE:
      if (s_v.mode == M_DRIVER) snprintf(buf, n, "TURN RV300 SLOWLY - REF %u mA",
                                         (unsigned)PA_IDQV_DRIVER_REF_MA);
      else if (v_dac() && s_v.sel != S_MODE)
                                snprintf(buf, n, "TURN ENCODER SLOWLY - BIAS %u",
                                         (unsigned)s_v.sel);
      else if (v_dac())         snprintf(buf, n, "TOTAL Idq: DRIVER + FINALS");
      else                      snprintf(buf, n, "TURN RV200 / RV201 SLOWLY");
      *col = C_GOOD;
      break;
    default:
      snprintf(buf, n, "STOPPED: %s", s_v.reason ? s_v.reason : "TX OFF");
      *col = C_BAD;
      break;
    }
    return true;
  case R_HINT:
    if (s_v.state == V_STOPPED)  snprintf(buf, n, s_v.dirty ? "BTN=TX AGAIN  F2=SAVE  F4=EXIT"
                                                            : "BTN=TX AGAIN    F4=EXIT");
    else if (v_dac())            snprintf(buf, n, "ENC=ADJ  F1=SEL  F2=SAVE  BTN=ZERO  F4=EXIT");
    else                         snprintf(buf, n, "BTN=RE-ZERO    F4=EXIT");
    *col = MENU_LBL_COLOR;
    return true;
  default:
    return false;
  }
}

static void v_draw_text(uint8_t r, const char *s, uint16_t col)
{
  switch (r) {
  case R_HDR: {
    /* Thanh tiêu đề giống menu: nền đỏ, dòng cuối viền */
    const uint16_t ty = (uint16_t)((MENU_HDR_H - 16U) / 2U);
    uint16_t x = v_center_x(s, 2U);
    for (uint16_t fr = 0U; fr < MENU_HDR_H; fr++) {
      uint16_t *ln = LCD_GetLineBuf();
      bool bot = (fr == MENU_HDR_H - 1U);
      LCD_LineFill(ln, 0U, LCD_W, bot ? MENU_BORDER_COLOR : MENU_HEADER_BG);
      if (!bot && fr >= ty) v_str(ln, x, (uint16_t)(fr - ty), s, 2U, col, MENU_HEADER_BG);
      v_push(fr, ln);
    }
    break; }
  case R_MODE: v_text_band(Y_MODE, H_MODE, 3U, MENU_PAD, s, 2U, col, UI_BG); break;
  case R_BIG:  v_text_band(Y_BIG,  H_BIG,  2U, v_big_x(s), s, 7U, col, UI_BG); break;
  case R_D0: case R_D1: case R_D2: case R_D3:
    v_text_band((uint16_t)(Y_DET + (r - R_D0) * H_DROW), H_DROW, 3U, MENU_PAD,
                s, 2U, col, UI_BG);
    break;
  case R_STAT: v_text_band(Y_STAT, H_STAT, 4U, MENU_PAD, s, 2U, col, UI_BG); break;
  case R_HINT: v_text_band(Y_HINT, MENU_HINT_H, 2U, MENU_PAD, s, 2U, col, UI_BG); break;
  default: break;
  }
}

/* Thanh Idq + nhãn thang.  true nếu đã vẽ. */
static bool v_bar(bool force)
{
  const uint16_t w  = (uint16_t)(BAR_X1 - BAR_X0 - 2U);   /* trong khung */
  const uint16_t fs = v_fs_ma();
  int32_t ma = v_live() ? v_idq_ma() : 0;
  int32_t px = (int32_t)(((int64_t)ma * w) / fs);
  if (px > (int32_t)w) px = (int32_t)w;
  int16_t mark = (s_v.mode == M_DRIVER)
               ? (int16_t)((PA_IDQV_DRIVER_REF_MA * (uint32_t)w) / fs) : -1;
  uint16_t col = v_idq_color(ma);
  if (!force && s_v.c_valid[R_BAR] && px == s_v.c_bar_px &&
      mark == s_v.c_mark_px && col == s_v.c_bar_col) return false;

  char lbl_fs[12], lbl_ref[8];
  snprintf(lbl_fs, sizeof lbl_fs, "%u mA", (unsigned)fs);
  snprintf(lbl_ref, sizeof lbl_ref, "%u", (unsigned)PA_IDQV_DRIVER_REF_MA);
  const uint16_t fs_x  = (uint16_t)(BAR_X1 - LCD_TextWidth(lbl_fs, &AA_Small));
  const uint16_t pfill = SWAP16(col), ptrack = SWAP16(C_TRACK);
  const uint16_t pmark = SWAP16(0xFFE0U);

  for (uint16_t fr = 0U; fr < H_BAR; fr++) {
    uint16_t *ln = LCD_GetLineBuf();
    LCD_LineFill(ln, 0U, LCD_W, UI_BG);
    if (fr < BAR_H) {
      bool edge = (fr == 0U || fr == BAR_H - 1U);
      LCD_LineFill(ln, BAR_X0, (uint16_t)(BAR_X1 - BAR_X0), C_FRAME);
      if (!edge) {
        uint16_t x0 = (uint16_t)(BAR_X0 + 1U);
        for (uint16_t i = 0U; i < w; i++)
          ln[x0 + i] = ((int32_t)i < px) ? pfill : ptrack;
        if (mark >= 0 && mark < (int16_t)w) {
          ln[x0 + mark] = pmark;
          if (mark + 1 < (int16_t)w) ln[x0 + mark + 1] = pmark;
        }
      }
    } else if (fr >= BAR_H + 3U && fr < BAR_H + 3U + AA_Small.height) {
      uint16_t frow = (uint16_t)(fr - BAR_H - 3U);
      v_str(ln, BAR_X0, frow, "0", 1U, MENU_LBL_COLOR, UI_BG);
      v_str(ln, fs_x, frow, lbl_fs, 1U, MENU_LBL_COLOR, UI_BG);
      if (mark >= 0) {
        uint16_t mx = (uint16_t)(BAR_X0 + 1U + (uint16_t)mark);
        uint16_t lw = LCD_TextWidth(lbl_ref, &AA_Small);
        mx = (mx > lw / 2U) ? (uint16_t)(mx - lw / 2U) : 0U;
        v_str(ln, mx, frow, lbl_ref, 1U, 0xFFE0U, UI_BG);
      }
    }
    v_push((uint16_t)(Y_BAR + fr), ln);
  }
  s_v.c_valid[R_BAR] = true;
  s_v.c_bar_px  = (int16_t)px;
  s_v.c_mark_px = mark;
  s_v.c_bar_col = col;
  return true;
}

/* Vẽ vùng r nếu nội dung đổi (hoặc force).  true nếu đã vẽ. */
static bool v_render_region(uint8_t r, bool force)
{
  if (r == R_BAR) return v_bar(force);
  char buf[44];
  uint16_t col;
  if (!v_content(r, buf, sizeof buf, &col)) return false;
  if (!force && s_v.c_valid[r] && col == s_v.c_col[r] &&
      strcmp(buf, s_v.c_txt[r]) == 0) return false;
  v_draw_text(r, buf, col);
  memcpy(s_v.c_txt[r], buf, sizeof buf);
  s_v.c_col[r]   = col;
  s_v.c_valid[r] = true;
  return true;
}

static void v_render_all(void)
{
  for (uint8_t r = 0U; r < R_COUNT; r++) {
    v_render_region(r, true);
    /* khoảng trống giữa các vùng */
    if (r == R_HDR)  v_blank(MENU_HDR_H, Y_MODE);
    if (r == R_MODE) v_blank((uint16_t)(Y_MODE + H_MODE), Y_BIG);
    if (r == R_BIG)  v_blank((uint16_t)(Y_BIG + H_BIG), Y_BAR);
    if (r == R_BAR)  v_blank((uint16_t)(Y_BAR + H_BAR), Y_DET);
    if (r == R_D3)   v_blank((uint16_t)(Y_DET + N_DROW * H_DROW), Y_STAT);
    if (r == R_STAT) v_blank((uint16_t)(Y_STAT + H_STAT), Y_HINT);
    CSDR_ProcessAudioPending();   /* full page > one audio block */
  }
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  State machine
 * ═══════════════════════════════════════════════════════════════════════════ */

static void v_reset_avg(void)
{
  s_v.ring_n = 0U;
  s_v.ring_i = 0U;
  s_v.i_avg  = 0.0f;
}

static void v_apply_mute(void)
{
  PA_Bias_SetFinalsMute(s_v.keyed && s_v.mode == M_DRIVER && v_dac());
}

/* Ngừng phát, giữ màn hình mở với lý do. */
static void v_stop(const char *reason)
{
  if (s_v.keyed) {
    s_v.keyed = false;
    if (g_sdr.tx_mode) CSDR_RequestTX(false);   /* finish_rx_hw: EN LOW, DAC 0 */
  }
  v_apply_mute();
  s_v.reason  = reason;
  s_v.state   = V_STOPPED;
  s_v.base_ok = false;
  v_reset_avg();
}

/* Kẹp bias (EN LOW) và đo lại dòng nền sau settle_ms. */
static void v_begin_zero(uint32_t settle_ms)
{
  PA_Bias_SetEnable(false);
  s_v.base_ok   = false;
  s_v.acc       = 0.0f;
  s_v.n_acc     = 0U;
  s_v.settle_ms = settle_ms;
  s_v.state     = V_SETTLE;
  s_v.t_state   = HAL_GetTick();
  v_reset_avg();
}

static void v_start_tx(void)
{
  s_v.reason = NULL;
  if (g_sdr.pa_watts == 0U)         { v_stop("NO PA (SET PA WATTS)"); return; }
  if (!g_pa_oc.ina_ok)              { v_stop("INA226 OFFLINE");       return; }
  if (g_pa_oc.fault_pending || g_pa_oc.fault_latched)
                                    { v_stop("OC FAULT PENDING");     return; }
  if (!PA_Protect_IsTxAllowed())    { v_stop("PA PROTECTION: WAIT");  return; }
  if (PA_BiasCal_Active())          { v_stop("BIAS CAL RUNNING");     return; }
  if (g_sdr.tx_mode)                { v_stop("ALREADY TRANSMITTING"); return; }

  s_v.keyed = true;            /* TRƯỚC RequestTX: drive = 0 từ frame đầu */
  v_apply_mute();
  CSDR_RequestTX(true);
  if (!g_sdr.tx_mode) {        /* veto: ngoài băng / INA / NTC */
    s_v.keyed = false;
    v_stop("TX BLOCKED (BAND/INA/NTC)");
    return;
  }
  s_v.t_tx = HAL_GetTick();
  v_begin_zero(V_SETTLE_MS);
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  Public API
 * ═══════════════════════════════════════════════════════════════════════════ */

bool PA_IdqView_IsOpen(void)  { return s_v.state != V_CLOSED; }
bool PA_IdqView_HoldsTx(void) { return s_v.state != V_CLOSED && s_v.keyed; }

void PA_IdqView_Open(void)
{
  if (s_v.state != V_CLOSED) return;
  memset(&s_v, 0, sizeof(s_v));
  s_v.mode  = v_dac() ? M_DRIVER : M_ALL;
  s_v.sel   = S_MODE;
  s_v.lvl[0] = g_pa_bias.level[0];
  s_v.lvl[1] = g_pa_bias.level[1];
  s_v.state = V_STOPPED;              /* v_start_tx chuyển tiếp nếu đủ điều kiện */
  SDR_UI_SetOverlayActive(true);      /* mọi zone UI khác ngừng vẽ */
  v_start_tx();
  v_render_all();
  s_v.t_render = HAL_GetTick();
}

void PA_IdqView_Close(void)
{
  if (s_v.state == V_CLOSED) return;
  v_stop(NULL);                       /* nhả TX TRƯỚC khi trả màn hình */
  PA_Bias_SetFinalsMute(false);
  if (s_v.dirty)                      /* chưa F2=SAVE → trả mức đã lưu */
    PA_Bias_Configure(g_pa_bias.src, g_sdr.pa_bias1, g_sdr.pa_bias2);
  s_v.state = V_CLOSED;
  SDR_UI_SetOverlayActive(false);
  g_sdr.display_dirty |= DIRTY_ALL;
}

static void v_set_mode(uint8_t m)
{
  if (m == s_v.mode) return;
  s_v.mode    = m;
  s_v.t_state = HAL_GetTick();        /* holdoff: DAC tầng cuối đang ramp */
  v_apply_mute();
  v_reset_avg();                      /* Idq cũ không còn đúng chế độ mới */
}

void PA_IdqView_OnEncoder(int32_t delta)
{
  if (s_v.state == V_CLOSED || delta == 0 || !v_dac()) return;
  if (s_v.sel == S_MODE) {
    v_set_mode((delta > 0) ? M_ALL : M_DRIVER);   /* phải = ALL, trái = DRIVER */
    return;
  }
  /* Bias 1/2: 1 mức/nấc (≈ 26 mV gate), áp sống — Tick ramp DAC tới đích.
   * Không reset trung bình: số Idq trượt theo trong ~200 ms.  Ngưỡng 80 %
   * OC trong Tick vẫn ngắt phát nếu vặn quá tay. */
  if (delta >  V_BIAS_STEP_MAX) delta =  V_BIAS_STEP_MAX;
  if (delta < -V_BIAS_STEP_MAX) delta = -V_BIAS_STEP_MAX;
  uint8_t k = (uint8_t)(s_v.sel - S_BIAS1);
  int32_t v = (int32_t)s_v.lvl[k] + delta;
  if (v < 0) v = 0;
  if (v > (int32_t)PA_BIAS_LEVEL_MAX) v = (int32_t)PA_BIAS_LEVEL_MAX;
  if ((uint8_t)v == s_v.lvl[k]) return;
  s_v.lvl[k] = (uint8_t)v;
  PA_Bias_Configure(g_pa_bias.src, s_v.lvl[0], s_v.lvl[1]);
  s_v.dirty = (s_v.lvl[0] != g_sdr.pa_bias1) || (s_v.lvl[1] != g_sdr.pa_bias2);
}

void PA_IdqView_OnSelect(void)
{
  if (s_v.state == V_CLOSED || !v_dac()) return;
  s_v.sel = (uint8_t)((s_v.sel + 1U) % S_COUNT);
  /* Chỉnh sò cuối chỉ có nghĩa khi finals đang chạy */
  if (s_v.sel != S_MODE) v_set_mode(M_ALL);
}

void PA_IdqView_OnSave(void)
{
  if (s_v.state == V_CLOSED || !s_v.dirty) return;
  g_sdr.pa_bias1 = s_v.lvl[0];
  g_sdr.pa_bias2 = s_v.lvl[1];
  CSDR_SaveSettings();
  s_v.dirty = false;
}

void PA_IdqView_OnButton(void)
{
  if (s_v.state == V_CLOSED) return;
  if (s_v.state == V_STOPPED) v_start_tx();
  else if (s_v.state == V_LIVE) v_begin_zero(V_REZERO_MS);
}

void PA_IdqView_Tick(void)
{
  if (s_v.state == V_CLOSED) return;
  uint32_t now = HAL_GetTick();

  /* ── An toàn — mọi state đang phát ── */
  if (s_v.keyed) {
    if (!g_sdr.tx_mode)
      v_stop("TX DROPPED");
    else if (g_pa_oc.fault_pending || g_pa_oc.fault_latched)
      v_stop("OVERCURRENT TRIP");
    else if (!g_pa_oc.ina_ok)
      v_stop("INA226 LOST");
    else if (!PA_Protect_IsTxAllowed())
      v_stop("PA PROTECTION TRIP");
    else if ((now - s_v.t_tx) >= PA_IDQV_TX_MAX_MS)
      v_stop("TIME LIMIT");
  }

  /* ── Đo ── */
  if (s_v.keyed && (now - s_v.t_sample) >= V_SAMPLE_MS) {
    switch (s_v.state) {
    case V_SETTLE:
      if ((now - s_v.t_state) >= s_v.settle_ms) {
        s_v.state    = V_BASE;
        s_v.t_sample = now - V_SAMPLE_MS;   /* mẫu đầu ngay nhịp sau */
      }
      break;
    case V_BASE: {
      s_v.t_sample = now;
      float i = PA_OC_ReadCurrent();
      s_v.acc += i;
      if (++s_v.n_acc >= V_BASE_N) {
        s_v.base_a  = s_v.acc / (float)V_BASE_N;
        s_v.base_ok = true;
        if (s_v.base_a >= g_pa_oc.limit_a * 0.8f) {
          v_stop("BASELINE TOO HIGH");
          break;
        }
        PA_Bias_SetEnable(true);            /* nhả kẹp bias */
        s_v.state   = V_LIVE;
        s_v.t_state = now;
        v_reset_avg();
      }
      break; }
    case V_LIVE: {
      s_v.t_sample = now;
      float i = PA_OC_ReadCurrent();
      if (i >= g_pa_oc.limit_a * 0.8f) { v_stop("CURRENT > 80% OC LIMIT"); break; }
      /* Ngay sau nhả kẹp / đổi chế độ dòng còn quá độ (DAC ramp ~32 ms):
       * chỉ giữ ngưỡng OC, chưa lấy mẫu hiển thị / chặn Idq driver. */
      if ((now - s_v.t_state) < V_HOLDOFF_MS) break;
      if (s_v.mode == M_DRIVER && v_dac() &&
          (i - s_v.base_a) * 1000.0f >= (float)PA_IDQV_DRIVER_MAX_MA) {
        v_stop("DRIVER Idq TOO HIGH");
        break;
      }
      s_v.ring[s_v.ring_i] = i;
      s_v.ring_i = (uint8_t)((s_v.ring_i + 1U) % V_AVG_N);
      if (s_v.ring_n < V_AVG_N) s_v.ring_n++;
      float sum = 0.0f;
      for (uint8_t k = 0U; k < s_v.ring_n; k++) sum += s_v.ring[k];
      s_v.i_avg = sum / (float)s_v.ring_n;
      break; }
    default:
      break;
    }
  }

  /* ── Vẽ: tối đa một vùng đã đổi mỗi V_RENDER_MS ── */
  if ((now - s_v.t_render) < V_RENDER_MS) return;
  s_v.t_render = now;
  for (uint8_t k = 0U; k < R_COUNT; k++) {
    uint8_t r = s_v.rr;
    s_v.rr = (uint8_t)((s_v.rr + 1U) % R_COUNT);
    if (v_render_region(r, false)) break;
  }
}
