/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    lcd_render.h
  * @brief   LCD rendering primitives – AA text, line buffer, SWAP16
  *
  *  Pure rendering layer.  No transport.  No UI layout.
  *  Transport: FMC 8080-mode via lcd_bus_fmc.h.
  *  UI lives in sdr_ui.h / sdr_ui.c.
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __LCD_RENDER_H
#define __LCD_RENDER_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/* ── Screen geometry ────────────────────────────────── *
 * LCD_W and LCD_H come from lcd_panel_config.h so that  *
 * all resolution-dependent code stays in one place.     */
#include "lcd_panel_config.h"

/* ── Pixel byte-swap ────────────────────────────────── */
/* Base swap: the UI stores pixels byte-swapped so that SWAP16-convention
 * DMA/FMC write order is correct (low byte sent first = original MSB). */
#define SWAP16_RAW(x)  ((uint16_t)((((x) & 0x00FFU) << 8U) | (((x) >> 8U) & 0x00FFU)))

#define SWAP16(x)  SWAP16_RAW(x)

/* ── Line-buffer render helpers ─────────────────────── */
void LCD_LineFill(uint16_t *ln, uint16_t x0, uint16_t w, uint16_t color);
void LCD_LineRect(uint16_t *ln, uint16_t x0, uint16_t w,
                  uint16_t row, uint16_t total_h, uint16_t border,
                  uint16_t fill, uint16_t border_color);

/* ── Anti-aliased fonts (tools/gen_aa_fonts.py → aa_font_data.h) ─────────── *
 * Proportional TrueType-derived glyphs, 4-bit coverage, one ink box each.
 * A font has a cell of `height` rows with the baseline at row `baseline`;
 * LCD_LineText draws scan line `row` (0..height-1) of that cell.  Only ink
 * pixels are written (blended fg-over-bg), so the caller fills the row with
 * `bg` first — every zone renderer already does.  Ink outside the cell rows
 * is clipped.                                                              */
typedef struct {
  uint16_t off;     /* byte offset into the font bitmap                    */
  uint8_t  w, h;    /* ink box size (px)                                   */
  int8_t   xo;      /* ink left edge relative to the pen x                 */
  int8_t   yo;      /* ink top row relative to the cell top (may be < 0)   */
  uint8_t  adv;     /* pen advance (px)                                    */
} AAGlyph_t;

typedef struct {
  const uint8_t   *bmp;
  const AAGlyph_t *glyphs;
  uint8_t first, last;   /* ASCII range covered                            */
  uint8_t height;        /* cell rows                                      */
  uint8_t baseline;      /* baseline row within the cell                   */
} AAFont_t;

extern const AAFont_t AA_Small;   /* Sans 10 px,      cell 10 — small labels   */
extern const AAFont_t AA_SmallB;  /* Sans Bold 10 px, cell 10 — scale labels   */
extern const AAFont_t AA_Mono;    /* Sans Mono 10 px, 6-px columns — CW text   */
extern const AAFont_t AA_Med;     /* Sans Bold 15 px, cell 16 — main UI text   */
extern const AAFont_t AA_MonoMed;  /* Mono Bold 16 px, 10-px columns — FT8 list */
extern const AAFont_t AA_Large;   /* Sans Bold 20 px, cell 16 — meter readout  */
extern const AAFont_t AA_Huge;    /* Sans Bold 56 px, cell 56 — only " -0..9mACDFRSU" */

/* Draw row `row` of string s with its pen starting at x; returns the pen x
 * after the last glyph.  Pixels at x ≥ LCD_W are skipped. */
uint16_t LCD_LineText(uint16_t *ln, uint16_t x, uint16_t row, const char *s,
                      const AAFont_t *f, uint16_t fg, uint16_t bg);
/* Same, at most n characters. */
uint16_t LCD_LineTextN(uint16_t *ln, uint16_t x, uint16_t row, const char *s,
                       uint16_t n, const AAFont_t *f, uint16_t fg, uint16_t bg);
/* Pen advance of s (sum of glyph advances). */
uint16_t LCD_TextWidth(const char *s, const AAFont_t *f);
/* Number of leading characters of s whose total advance fits in max_w px
 * (label clipping, word wrap). */
uint16_t LCD_TextFit(const char *s, const AAFont_t *f, uint16_t max_w);

/* Coverage of scan line `row` of s (pen at x, `track` extra px between
 * glyphs) max-merged into cov[0..LCD_W) as 0..15 — for callers that blend
 * over a non-flat background themselves (boot splash). */
void LCD_TextCovRow(uint8_t *cov, int16_t x, int16_t row, const char *s,
                    const AAFont_t *f, uint8_t track);
/* Draw s with the cell top at y straight to the panel with LCD_FillRect
 * (one call per run of equal coverage), blended over a flat bg.  No line
 * buffer / DMA_SRAM — usable in the early DFU path. */
void LCD_DrawTextDirect(uint16_t x, uint16_t y, const char *s,
                        const AAFont_t *f, uint16_t fg, uint16_t bg);

/* ── Line buffer (LCD_W px, DMA_SRAM) ───────────────── */
uint16_t *LCD_GetLineBuf(void);

#ifdef __cplusplus
}
#endif
#endif /* __LCD_RENDER_H */
