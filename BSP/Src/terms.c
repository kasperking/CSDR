/* USER CODE BEGIN Header */
/**
  * @file  terms.c
  * @brief Full-screen "Terms of Use / Disclaimer" text viewer.
  *        See terms.h for the scope / navigation summary.
  */
/* USER CODE END Header */

#include "terms.h"
#include "sdr_ui.h"        /* fonts, LCD helpers, ZONE_SPEC_Y, UI_BG, caches */
#include "lcd_render.h"
#include "lcd_bus_fmc.h"
#include "encoder.h"       /* Key_t API */
#include "input_scan.h"    /* g_pca9555_raw, PCA_BIT_* */
#include "csdr_app.h"      /* CSDR_ProcessAudioPending */
#include "main.h"          /* ENC_SW_GPIO_Port / ENC_SW_Pin */
#include "stm32h7xx_hal.h"
#include <string.h>
#include <stdio.h>

extern TIM_HandleTypeDef htim4;   /* encoder timer (TIM4_CH1/CH2 = PD12/PD13) */

#define LN  LCD_GetLineBuf()
/* Full screen, anti-aliased Sans Bold 15 px text (AA_Med, 16-row cell).
 * 480×320: header 30 + 13 lines × 20 + footer 20 (+10 px filler). */
#define TM_FONT       (&AA_Med)
#define TM_X           8U
#define TM_HDR_H      30U
#define TM_LINE_H     20U   /* 16 px glyph + 4 px leading */
#define TM_FOOTER_H   20U

#define TM_BG         0x0843U   /* dark blue-gray background      */
#define TM_BORDER     0x10A2U
#define TM_HDR_BG     0xF800U
#define TM_FG         0xFFFFU
#define TM_HINT       0x5ACBU

/* Source text as whole paragraphs — wrapped at runtime to whatever width the
 * active panel actually has (see wrap_build()). A "" entry is a blank
 * separator line. Fixes the bug where hand-wrapped short lines only filled
 * the left half of a wide 480px ST7796 panel. */
static const char *const s_paragraphs[] = {
  "This device transmits RF energy. Operate it only if you hold a valid "
  "amateur radio license covering the band, mode, and power in use.",
  "",
  "This is open-source, experimental firmware provided AS IS, WITHOUT "
  "WARRANTY OF ANY KIND, express or implied, including any warranty of "
  "merchantability or fitness for a particular purpose.",
  "",
  "The developer(s) accept NO LIABILITY for equipment damage, interference, "
  "regulatory violations, RF exposure, or any other loss from using this "
  "device. You assume all risk.",
  "",
  "Modifying this device, or its firmware, in a way that results in "
  "unauthorized or illegal transmission is a violation of applicable "
  "law. Any such use is entirely your responsibility and is permanently "
  "logged with a timestamp.",
  "",
  "You are solely responsible for every transmission this device makes, "
  "and for complying with the radio regulations of your country at all "
  "times.",
  "",
  "Using this device means you accept these terms in full.",
};
#define TERMS_PARA_COUNT ((uint8_t)(sizeof(s_paragraphs) / sizeof(s_paragraphs[0])))

/* Wrapped-line buffer, rebuilt once per screen open for the active panel's
 * actual pixel width (proportional font: wrap by measured width).  80 chars
 * per line is far more than 464 px of AA_Med holds (~55); 64 lines leaves
 * ample headroom for this content. */
#define TM_MAX_COLS   80U
#define TM_MAX_LINES  64U
static char    s_wrapped[TM_MAX_LINES][TM_MAX_COLS];
static uint8_t s_line_count;

static void wrap_build(uint16_t max_w)
{
  s_line_count = 0U;
  for (uint8_t p = 0U; p < TERMS_PARA_COUNT && s_line_count < TM_MAX_LINES; p++) {
    const char *s = s_paragraphs[p];
    if (s[0] == '\0') {
      s_wrapped[s_line_count][0] = '\0';
      s_line_count++;
      continue;
    }
    while (*s != '\0' && s_line_count < TM_MAX_LINES) {
      uint16_t n = LCD_TextFit(s, TM_FONT, max_w);
      if (n > TM_MAX_COLS - 1U) n = (uint16_t)(TM_MAX_COLS - 1U);
      const char *end  = s + n;
      const char *next = end;
      uint16_t take = n;
      if (*end == ' ') {
        next = end + 1;                              /* break right at a space */
      } else if (*end != '\0') {
        const char *ls = NULL;                       /* last space in the fit  */
        for (const char *q = s + 1; q < end; q++) if (*q == ' ') ls = q;
        if (ls != NULL) { take = (uint16_t)(ls - s); next = ls + 1; }
        /* else: hard break, no space in the line */
      }
      /* Guard against a stalled cursor (e.g. a stray leading space in a
       * future edit) — this loop must always make forward progress, it
       * runs before the per-iteration CSDR_ProcessAudioPending() pump. */
      if (take == 0U) { take = 1U; next = s + 1; }
      memcpy(s_wrapped[s_line_count], s, take);
      s_wrapped[s_line_count][take] = '\0';
      s_line_count++;
      s = next;
    }
  }
}

static void push_ln(uint16_t y)
{ LCD_PushWindow(0U, y, (uint16_t)(LCD_W - 1U), y, LN, LCD_W); }

/* ── Encoder detent reader (same idiom as tx_unlock.c / cal.c) ─────────────── */
static uint32_t s_enc_last = 0U;
static int32_t enc_read_delta(void)
{
  uint32_t cnt = __HAL_TIM_GET_COUNTER(&htim4);
  int32_t  d   = (int32_t)(cnt - s_enc_last);
  if (d >  2) { s_enc_last = cnt; return  1; }
  if (d < -2) { s_enc_last = cnt; return -1; }
  return 0;
}
static void enc_flush(void) { s_enc_last = __HAL_TIM_GET_COUNTER(&htim4); }

static void row_header(uint16_t *y)
{
  static const char title[] = "TERMS OF USE / DISCLAIMER";
  for (uint16_t fr = 0U; fr < TM_HDR_H; fr++) {
    uint16_t *ln = LN;
    const uint16_t t0 = (uint16_t)((TM_HDR_H - AA_Med.height) / 2U);
    LCD_LineFill(ln, 0U, LCD_W, (fr == TM_HDR_H - 1U) ? TM_BORDER : TM_HDR_BG);
    if (fr >= t0 && fr < t0 + AA_Med.height) {
      uint16_t tw = LCD_TextWidth(title, TM_FONT);
      uint16_t tx = (tw < LCD_W) ? (uint16_t)((LCD_W - tw) / 2U) : 0U;
      (void)LCD_LineText(ln, tx, fr - t0, title, TM_FONT, TM_FG, TM_HDR_BG);
    }
    push_ln((*y)++);
  }
}

static void row_text(uint16_t y, uint16_t h, const char *s, uint16_t fg)
{
  const uint16_t t0 = (h > AA_Med.height) ? (uint16_t)((h - AA_Med.height) / 2U) : 0U;
  for (uint16_t fr = 0U; fr < h; fr++) {
    uint16_t *ln = LN;
    LCD_LineFill(ln, 0U, LCD_W, TM_BG);
    if (s != NULL && s[0] != '\0' && fr >= t0 && fr < t0 + AA_Med.height)
      (void)LCD_LineText(ln, TM_X, fr - t0, s, TM_FONT, fg, TM_BG);
    push_ln((uint16_t)(y + fr));
    if ((fr & 15U) == 15U) CSDR_ProcessAudioPending();   /* a full page takes ~10 ms */
  }
}

static void render_screen(uint8_t scroll, uint8_t visible)
{
  uint16_t y = 0U;
  row_header(&y);

  for (uint8_t i = 0U; i < visible; i++) {
    uint8_t idx = (uint8_t)(scroll + i);
    row_text(y, TM_LINE_H, (idx < s_line_count) ? s_wrapped[idx] : "", TM_FG);
    y = (uint16_t)(y + TM_LINE_H);
  }
  /* Blank filler between the last text line and the footer */
  uint16_t foot_y = (uint16_t)(LCD_H - TM_FOOTER_H);
  if (y < foot_y) { row_text(y, (uint16_t)(foot_y - y), NULL, TM_FG); y = foot_y; }

  char foot[40];
  bool more_up   = (scroll > 0U);
  bool more_down = (uint8_t)(scroll + visible) < s_line_count;
  snprintf(foot, sizeof foot, "%s ENC/F1/F2=SCROLL  F4=EXIT %s",
           more_up ? "^" : " ", more_down ? "v" : " ");
  row_text(y, TM_FOOTER_H, foot, TM_HINT); y += TM_FOOTER_H;
  (void)y;
}

void Terms_ShowDisclaimer(void)
{
  /* Wrap the source paragraphs to the panel's actual usable width — fixes
   * hand-wrapped text only filling the left half of a wide 480px panel. */
  wrap_build((uint16_t)(LCD_W - 2U * TM_X));

  /* Visible content rows = whatever fits between the header and the footer
   * line, on whichever panel is active (LCD_H is 320 on every supported
   * panel today, but this stays correct if that ever changes). */
  uint16_t avail = (uint16_t)(LCD_H - TM_HDR_H - TM_FOOTER_H);
  uint8_t  visible = (uint8_t)(avail / TM_LINE_H);
  if (visible == 0U) visible = 1U;
  if (visible > s_line_count) visible = s_line_count;

  uint8_t scroll_max = (s_line_count > visible)
                      ? (uint8_t)(s_line_count - visible) : 0U;
  uint8_t scroll = 0U;

  Key_t k_enc = {0}, k_f1 = {0}, k_f2 = {0}, k_f4 = {0};
  Key_Init   (&k_enc, ENC_SW_GPIO_Port, ENC_SW_Pin);
  Key_InitPCA(&k_f1,  &g_pca9555_raw,  PCA_BIT_F1);
  Key_InitPCA(&k_f2,  &g_pca9555_raw,  PCA_BIT_F2);
  Key_InitPCA(&k_f4,  &g_pca9555_raw,  PCA_BIT_F4);
  /* The key press that opened this screen is likely still held — swallow it. */
  Key_Sync(&k_enc); Key_Sync(&k_f1); Key_Sync(&k_f2); Key_Sync(&k_f4);
  enc_flush();

  /* Full screen: park the main-UI zone renderers until exit. */
  SDR_UI_SetOverlayActive(true);
  render_screen(scroll, visible);

  for (;;) {
    CSDR_ProcessAudioPending();               /* keep audio/USB pipeline alive */
    Key_Poll(&k_enc); Key_Poll(&k_f1); Key_Poll(&k_f2); Key_Poll(&k_f4);
    if (k_enc.state != KS_IDLE) enc_flush();

    bool changed = false;
    int32_t d = enc_read_delta();
    if (d > 0 && scroll < scroll_max) { scroll++; changed = true; }
    if (d < 0 && scroll > 0U)         { scroll--; changed = true; }
    if (Key_PressOrRepeat(&k_f2) && scroll < scroll_max) { scroll++; changed = true; }
    if (Key_PressOrRepeat(&k_f1) && scroll > 0U)         { scroll--; changed = true; }
    if (changed) render_screen(scroll, visible);

    if (Key_Press(&k_enc) || Key_Press(&k_f4)) break;
  }

  /* Full-screen overlay exit: caches dropped, footer + INFO repainted
   * (caller sets DIRTY_ALL for the rest). */
  SDR_UI_SetOverlayActive(false);   /* also clears the INFO/CW strip */
}
