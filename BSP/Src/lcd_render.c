/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    lcd_render.c
  * @brief   LCD rendering primitives – line fill/rect, anti-aliased text.
  *
  *  Pure rendering layer.  No SPI/DMA transport.
  *  Transport: FMC 8080-mode via lcd_bus_fmc.h.
  *  UI lives in sdr_ui.h / sdr_ui.c.
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "lcd_render.h"
#include "mem_sections.h"
#include "lcd_bus_fmc.h"     /* LCD_FillRect — LCD_DrawTextDirect */
#include "runtime_diag.h"

/* Working line: LCD_W × 2 B */
static uint16_t s_line[LCD_W] CACHED_RAM;

/* USER CODE BEGIN 0 */

/* ── LCD_LineFill / Rect ── */
void LCD_LineFill(uint16_t *ln, uint16_t x0, uint16_t w, uint16_t color)
{ uint16_t sw=SWAP16(color);
  uint16_t x1=(uint16_t)(x0+w); if(x1>LCD_W)x1=LCD_W;
  for(uint16_t x=x0;x<x1;x++) ln[x]=sw; }

void LCD_LineRect(uint16_t *ln, uint16_t x0, uint16_t w,
                  uint16_t row, uint16_t total_h,
                  uint16_t border, uint16_t fill, uint16_t border_color)
{ uint16_t x1=(uint16_t)(x0+w); if(x1>LCD_W)x1=LCD_W;
  bool top=(row==0), bot=(row==total_h-1U);
  uint16_t sb=SWAP16(border_color), sf=SWAP16(fill);
  for(uint16_t x=x0;x<x1;x++){
    bool edge=(x==x0)||(x==x1-1U)||top||bot;
    ln[x]= edge ? sb : sf; } }

/* ── Anti-aliased fonts ────────────────────────────────────────────────────
 * Glyph data: aa_font_data.h (generated, included only here).  Coverage is
 * 4 bit; a 16-entry SWAP16 LUT blends fg over bg and is rebuilt only when
 * the colour pair changes (labels and values alternate, so keep two). */
#include "aa_font_data.h"

/* Runs in every audio block or frame: speed over size (rest of the build: -Os). */
#pragma GCC optimize ("O2")

typedef struct { uint16_t fg, bg; bool ok; uint16_t lut[16]; } AALut_t;
static AALut_t s_aa_lut[2];
static uint8_t s_aa_lut_next = 0U;

static const uint16_t *aa_lut(uint16_t fg, uint16_t bg)
{
  for (uint8_t i = 0U; i < 2U; i++)
    if (s_aa_lut[i].ok && s_aa_lut[i].fg == fg && s_aa_lut[i].bg == bg)
      return s_aa_lut[i].lut;
  AALut_t *L = &s_aa_lut[s_aa_lut_next];
  s_aa_lut_next ^= 1U;
  int32_t fr = (fg >> 11) & 31, fgc = (fg >> 5) & 63, fb = fg & 31;
  int32_t br = (bg >> 11) & 31, bgc = (bg >> 5) & 63, bb = bg & 31;
  for (int32_t a = 0; a < 16; a++) {
    int32_t r = br  + ((fr  - br)  * a + 7) / 15;
    int32_t g = bgc + ((fgc - bgc) * a + 7) / 15;
    int32_t b = bb  + ((fb  - bb)  * a + 7) / 15;
    L->lut[a] = SWAP16((uint16_t)((r << 11) | (g << 5) | b));
  }
  L->fg = fg; L->bg = bg; L->ok = true;
  return L->lut;
}

static inline const AAGlyph_t *aa_glyph(const AAFont_t *f, char c)
{
  uint8_t u = (uint8_t)c;
  if (u < f->first || u > f->last) u = (uint8_t)' ';
  return &f->glyphs[u - f->first];
}

uint16_t LCD_LineTextN(uint16_t *ln, uint16_t x, uint16_t row, const char *s,
                       uint16_t n, const AAFont_t *f, uint16_t fg, uint16_t bg)
{
  if (row >= f->height) {                 /* nothing to draw: just advance */
    for (; *s && n; s++, n--) x = (uint16_t)(x + aa_glyph(f, *s)->adv);
    return x;
  }
  RuntimeDiag_UiSectionBegin(RUNTIME_DIAG_UI_TEXT);
  const uint16_t *lut = aa_lut(fg, bg);
  for (; *s && n; s++, n--) {
    const AAGlyph_t *g = aa_glyph(f, *s);
    int16_t gy = (int16_t)row - (int16_t)g->yo;
    if (gy >= 0 && gy < (int16_t)g->h) {
      const uint8_t *src = f->bmp + g->off + (uint32_t)gy * ((g->w + 1U) >> 1);
      int16_t px = (int16_t)x + g->xo;
      for (uint8_t i = 0U; i < g->w; i++, px++) {
        uint8_t v = src[i >> 1];
        uint8_t a = (i & 1U) ? (uint8_t)(v & 0x0FU) : (uint8_t)(v >> 4);
        if (a != 0U && px >= 0 && px < (int16_t)LCD_W) ln[px] = lut[a];
      }
    }
    x = (uint16_t)(x + g->adv);
  }
  RuntimeDiag_UiSectionEnd(RUNTIME_DIAG_UI_TEXT);
  return x;
}

uint16_t LCD_LineText(uint16_t *ln, uint16_t x, uint16_t row, const char *s,
                      const AAFont_t *f, uint16_t fg, uint16_t bg)
{
  return LCD_LineTextN(ln, x, row, s, 0xFFFFU, f, fg, bg);
}

uint16_t LCD_TextWidth(const char *s, const AAFont_t *f)
{
  uint16_t w = 0U;
  for (; *s; s++) w = (uint16_t)(w + aa_glyph(f, *s)->adv);
  return w;
}

uint16_t LCD_TextFit(const char *s, const AAFont_t *f, uint16_t max_w)
{
  uint16_t n = 0U, w = 0U;
  for (; *s; s++, n++) {
    w = (uint16_t)(w + aa_glyph(f, *s)->adv);
    if (w > max_w) break;
  }
  return n;
}

void LCD_TextCovRow(uint8_t *cov, int16_t x, int16_t row, const char *s,
                    const AAFont_t *f, uint8_t track)
{
  if (row < 0 || row >= (int16_t)f->height) return;
  for (; *s; s++) {
    const AAGlyph_t *g = aa_glyph(f, *s);
    int16_t gy = (int16_t)(row - g->yo);
    if (gy >= 0 && gy < (int16_t)g->h) {
      const uint8_t *src = f->bmp + g->off + (uint32_t)gy * ((g->w + 1U) >> 1);
      int16_t px = (int16_t)(x + g->xo);
      for (uint8_t i = 0U; i < g->w; i++, px++) {
        uint8_t v = src[i >> 1];
        uint8_t a = (i & 1U) ? (uint8_t)(v & 0x0FU) : (uint8_t)(v >> 4);
        if (px >= 0 && px < (int16_t)LCD_W && a > cov[px]) cov[px] = a;
      }
    }
    x = (int16_t)(x + g->adv + track);
  }
}

void LCD_DrawTextDirect(uint16_t x, uint16_t y, const char *s,
                        const AAFont_t *f, uint16_t fg, uint16_t bg)
{
  /* Plain RGB565 blend table (FillRect takes raw colours, not SWAP16). */
  uint16_t lut[16];
  int32_t fr = (fg >> 11) & 31, fgc = (fg >> 5) & 63, fb = fg & 31;
  int32_t br = (bg >> 11) & 31, bgc = (bg >> 5) & 63, bb = bg & 31;
  for (int32_t a = 0; a < 16; a++)
    lut[a] = (uint16_t)(((br + ((fr - br) * a + 7) / 15) << 11) |
                        ((bgc + ((fgc - bgc) * a + 7) / 15) << 5) |
                         (bb + ((fb - bb) * a + 7) / 15));
  for (; *s; s++) {
    const AAGlyph_t *g = aa_glyph(f, *s);
    for (uint8_t gy = 0U; gy < g->h; gy++) {
      int16_t py = (int16_t)(y + g->yo + gy);
      if (py < 0 || py >= (int16_t)LCD_H) continue;
      const uint8_t *src = f->bmp + g->off + (uint32_t)gy * ((g->w + 1U) >> 1);
      int16_t px0 = (int16_t)(x + g->xo);
      uint8_t i = 0U;
      while (i < g->w) {                 /* one FillRect per run of equal coverage */
        uint8_t v = src[i >> 1];
        uint8_t a = (i & 1U) ? (uint8_t)(v & 0x0FU) : (uint8_t)(v >> 4);
        uint8_t j = (uint8_t)(i + 1U);
        while (j < g->w) {
          uint8_t v2 = src[j >> 1];
          uint8_t a2 = (j & 1U) ? (uint8_t)(v2 & 0x0FU) : (uint8_t)(v2 >> 4);
          if (a2 != a) break;
          j++;
        }
        int16_t xa = (int16_t)(px0 + i), xb = (int16_t)(px0 + j - 1);
        if (xa < 0) xa = 0;
        if (xb >= (int16_t)LCD_W) xb = (int16_t)(LCD_W - 1U);
        if (a != 0U && xa <= xb)
          LCD_FillRect((uint16_t)xa, (uint16_t)py, (uint16_t)xb, (uint16_t)py, lut[a]);
        i = j;
      }
    }
    x = (uint16_t)(x + g->adv);
  }
}

/* USER CODE END 0 */

/* ── Line buffer ── */
uint16_t *LCD_GetLineBuf(void)               { return s_line; }

/* USER CODE BEGIN 1 */
/* USER CODE END 1 */
