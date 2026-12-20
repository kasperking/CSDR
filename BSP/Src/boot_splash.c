/* USER CODE BEGIN Header */
/**
  * @file    boot_splash.c
  * @brief   Boot splash: SPI-flash logo or built-in procedural screen, plus a
  *          progress bar that follows the real CSDR_Init stages.
  *
  *  Rendering is row-by-row into the shared LCD line buffer (SWAP16 pixels)
  *  and pushed with blocking LCD_PushWindow — boot only, nothing runs yet on
  *  the audio/USB side.  The built-in screen is a pure function of (y, state),
  *  so a progress update just re-renders the ~20 rows it touches.
  */
/* USER CODE END Header */

#include "boot_splash.h"
#include "main.h"
#include "lcd_render.h"
#include "lcd_bus_fmc.h"
#include "lcd_dma.h"
#include "build_info.h"
#include <string.h>
#include <math.h>

/* ── Colour helper (raw RGB565) ─────────────────────────────────────────── */
#define RGB(r, g, b)  ((uint16_t)((((uint16_t)(r) & 0xF8U) << 8U) | \
                                  (((uint16_t)(g) & 0xFCU) << 3U) | \
                                  ((uint16_t)(b) >> 3U)))

/* ── Layout (480×320; x positions derive from LCD_W) ────────────────────── */
#define SP_TOP      30U                 /* spectrum: rows SP_TOP..SP_BASE-1   */
#define SP_BASE     120U
#define SP_H        (SP_BASE - SP_TOP)
#define WF_TOP      (SP_BASE + 1U)      /* mini waterfall, fades downward     */
#define WF_ROWS     30U
#define TITLE_Y     153U                /* "CSDR", AA_Huge cell (caps ~162..203) */
#define TITLE_CAP0  9U                  /* cap top row inside the AA_Huge cell  */
#define TITLE_CAP_H 42U                 /* gradient span = cap height           */
#define SHADOW_D    3U                  /* drop shadow offset (px, right/down)  */
#define SUB_Y       218U                /* subtitle, AA_Med (16 rows)          */
#define SUB_TRACK   3U                  /* subtitle letter spacing (px)        */
#define LINE_Y      244U                /* accent rule                        */
#define LABEL_Y     256U                /* stage label, AA_Small (10 rows)    */
#define BAR_Y       270U                /* progress bar, BAR_H rows           */
#define BAR_H       10U
#define BAR_W       300U
#define BAR_X0      ((LCD_W - BAR_W) / 2U)
#define FOOT_Y      304U                /* version / callsign, AA_Small       */
#define LOGO_BAR_H  3U                  /* flash-logo mode: bottom-edge bar   */

#define LABEL_MAX   24U
#define CALL_MAX    11U

/* ── Text object: string placed at (x,y) with a font and extra tracking ─── */
typedef struct {
  const char     *s;
  const AAFont_t *f;
  uint16_t        x, y;
  uint8_t         n, track;
} SplashText_t;

/* ── State ──────────────────────────────────────────────────────────────── */
static bool     s_logo;                     /* true: flash image on screen  */
static uint32_t s_t0;
static uint8_t  s_pct;
static char     s_label[LABEL_MAX + 1U];
static char     s_call[4U + CALL_MAX + 1U]; /* "DE " + call                 */
static uint8_t  s_spec_h[LCD_W];            /* synthetic spectrum heights   */
static SplashText_t s_title, s_sub, s_ver, s_callt;
static uint8_t  s_cov[LCD_W], s_cov2[LCD_W]; /* per-row glyph coverage 0..15 */

/* ── Small helpers ──────────────────────────────────────────────────────── */
static uint32_t hash32(uint32_t a)
{
  a ^= a >> 16; a *= 0x7FEB352DU; a ^= a >> 15; a *= 0x846CA68BU; a ^= a >> 16;
  return a;
}

static uint16_t lerp565(uint8_t r0, uint8_t g0, uint8_t b0,
                        uint8_t r1, uint8_t g1, uint8_t b1, uint16_t t, uint16_t n)
{
  if (n == 0U) return RGB(r1, g1, b1);
  if (t > n) t = n;
  return RGB(r0 + ((int32_t)r1 - r0) * (int32_t)t / (int32_t)n,
             g0 + ((int32_t)g1 - g0) * (int32_t)t / (int32_t)n,
             b0 + ((int32_t)b1 - b0) * (int32_t)t / (int32_t)n);
}

/* SDR waterfall palette 0..255: black → navy → blue → cyan → yellow → white */
static uint16_t palette(uint8_t v)
{
  static const uint8_t k[6][3] = {
    {   0,   0,   8 }, {   0,  10,  90 }, {   0,  90, 230 },
    {   0, 220, 255 }, { 255, 230,   0 }, { 255, 255, 255 } };
  uint8_t seg = (uint8_t)(v / 52U);          /* 5 segments of ~52 */
  if (seg > 4U) seg = 4U;
  uint16_t t = (uint16_t)(v - seg * 52U);
  return lerp565(k[seg][0], k[seg][1], k[seg][2],
                 k[seg + 1U][0], k[seg + 1U][1], k[seg + 1U][2], t, 52U);
}

/* a/15 of fg over bg (raw RGB565) */
static uint16_t blend565(uint16_t bg, uint16_t fg, uint8_t a)
{
  if (a == 0U)  return bg;
  if (a >= 15U) return fg;
  int32_t r = (bg >> 11) & 31, g = (bg >> 5) & 63, b = bg & 31;
  r += (((int32_t)(fg >> 11) & 31) - r) * a / 15;
  g += (((int32_t)(fg >> 5) & 63) - g) * a / 15;
  b += (((int32_t)fg & 31) - b) * a / 15;
  return (uint16_t)((r << 11) | (g << 5) | b);
}

static uint16_t text_w(const SplashText_t *t)
{
  uint16_t w = LCD_TextWidth(t->s, t->f);
  if (t->n > 1U) w = (uint16_t)(w + (uint16_t)(t->n - 1U) * t->track);
  return w;
}

/* x < 0 → centred */
static void text_init(SplashText_t *t, const char *s, const AAFont_t *f,
                      uint8_t track, int32_t x, uint16_t y)
{
  t->s = s; t->f = f; t->track = track; t->y = y;
  t->n = (uint8_t)strlen(s);
  if (x < 0) {
    uint16_t w = text_w(t);
    x = (w < LCD_W) ? (int32_t)((LCD_W - w) / 2U) : 0;
  }
  t->x = (uint16_t)x;
}

/* Merge t's coverage for screen row y into cov, shifted by (dx, dy) */
static void text_cov(const SplashText_t *t, uint16_t y, int16_t dx, int16_t dy,
                     uint8_t *cov)
{
  if (t->n == 0U) return;
  LCD_TextCovRow(cov, (int16_t)(t->x + dx), (int16_t)((int16_t)y - dy - (int16_t)t->y),
                 t->s, t->f, t->track);
}

static bool text_rows(const SplashText_t *t, uint16_t y, uint16_t extra)
{
  return t->n != 0U && y >= t->y && y < t->y + t->f->height + extra;
}

/* Synthetic band: noise floor + a handful of stations (deterministic) */
static void spec_build(void)
{
  static const struct { int16_t c; uint8_t w; uint8_t a; } pk[] = {
    {  58, 2, 34 }, { 104, 5, 58 }, { 150, 2, 26 }, { 212, 9, 80 },
    { 268, 3, 44 }, { 318, 2, 30 }, { 362, 6, 62 }, { 420, 2, 38 },
    { 446, 4, 22 } };
  int32_t n = 0;
  for (uint16_t x = 0U; x < LCD_W; x++) {
    n = (n * 3 + (int32_t)(hash32(x * 2654435761U + 7U) % 9U)) / 4;  /* smoothed noise */
    float v = 6.0f + (float)n;
    for (uint8_t i = 0U; i < sizeof(pk) / sizeof(pk[0]); i++) {
      float d = (float)x - (float)pk[i].c;
      float w = (float)pk[i].w;
      v += (float)pk[i].a * expf(-(d * d) / (2.0f * w * w));
    }
    if (v > (float)(SP_H - 4U)) v = (float)(SP_H - 4U);
    s_spec_h[x] = (uint8_t)v;
  }
}

/* ── Built-in screen: one full row into ln (SWAP16 pixels) ──────────────── */
static uint16_t bg_color(uint16_t y)
{
  const uint16_t fade = (uint16_t)(LCD_H * 3U / 5U);    /* navy → black */
  return (y < fade) ? lerp565(4, 14, 34, 0, 0, 0, y, fade) : 0x0000U;
}

static void render_row(uint16_t y, uint16_t *ln)
{
  const uint16_t bg = bg_color(y);
  const uint16_t fill_px = (uint16_t)((uint32_t)(BAR_W - 2U) * s_pct / 100U);
  SplashText_t lbl, pct;
  char pct_s[5];

  /* Per-row text objects for the dynamic parts */
  text_init(&lbl, s_label, &AA_Small, 0U, -1, LABEL_Y);
  pct_s[0] = (char)(s_pct >= 100U ? '1' : ' ');
  pct_s[1] = (char)(s_pct >= 10U ? '0' + (s_pct / 10U) % 10U : ' ');
  pct_s[2] = (char)('0' + s_pct % 10U);
  pct_s[3] = '%'; pct_s[4] = '\0';
  text_init(&pct, pct_s, &AA_Small, 0U, (int32_t)(BAR_X0 + BAR_W + 8U), BAR_Y);

  /* Glyph coverage for whichever text crosses this row */
  memset(s_cov, 0, sizeof(s_cov));
  const bool title_row = text_rows(&s_title, y, SHADOW_D);
  if (title_row) {
    memset(s_cov2, 0, sizeof(s_cov2));
    text_cov(&s_title, y, 0, 0, s_cov);
    text_cov(&s_title, y, (int16_t)SHADOW_D, (int16_t)SHADOW_D, s_cov2);   /* shadow */
  } else if (text_rows(&s_sub, y, 0U)) {
    text_cov(&s_sub, y, 0, 0, s_cov);
  } else if (text_rows(&lbl, y, 0U)) {
    text_cov(&lbl, y, 0, 0, s_cov);
  } else if (text_rows(&s_ver, y, 0U)) {
    text_cov(&s_ver, y, 0, 0, s_cov);
    memset(s_cov2, 0, sizeof(s_cov2));
    text_cov(&s_callt, y, 0, 0, s_cov2);
  }
  if (y >= BAR_Y && y < BAR_Y + BAR_H) text_cov(&pct, y, 0, 0, s_cov);

  for (uint16_t x = 0U; x < LCD_W; x++) {
    uint16_t px = bg;

    if (y >= SP_TOP && y < SP_BASE) {
      /* ── Spectrum: grid, filled trace, glow ── */
      uint16_t lvl = (uint16_t)(SP_BASE - 1U - y);       /* 0 at baseline */
      uint16_t h   = s_spec_h[x];
      if ((x % 48U) == 24U || (lvl % 22U) == 0U) px = RGB(14, 30, 54);
      if (lvl < h) {
        px = (lvl + 2U >= h) ? RGB(190, 250, 255)        /* trace line */
           : palette((uint8_t)(40U + lvl * 150U / SP_H)) /* fill */;
        if (lvl + 2U < h) {                               /* dim the fill */
          px = (uint16_t)((px >> 1) & 0x7BEFU);
        }
      } else if (lvl < h + 3U) {
        px = RGB(10, 60, 90);                             /* glow */
      }
    } else if (y == SP_BASE) {
      px = RGB(30, 70, 110);                              /* baseline */
    } else if (y >= WF_TOP && y < WF_TOP + WF_ROWS) {
      /* ── Mini waterfall, fading out ── */
      uint16_t k = (uint16_t)(y - WF_TOP);
      int32_t v = (int32_t)s_spec_h[x] * 3 - 30
                + (int32_t)(hash32((uint32_t)x * 977U + k * 131U) % 40U);
      v = v * (int32_t)(WF_ROWS - k) / (int32_t)WF_ROWS;
      if (v < 0) v = 0;
      if (v > 255) v = 255;
      if (v > 12) px = palette((uint8_t)v);
    } else if (title_row) {
      /* ── Title with drop shadow and vertical gradient ── */
      px = blend565(px, RGB(0, 36, 84), s_cov2[x]);
      if (s_cov[x] != 0U) {
        int32_t t = (int32_t)y - (int32_t)(TITLE_Y + TITLE_CAP0);
        if (t < 0) t = 0;
        px = blend565(px, lerp565(255, 255, 255, 110, 215, 255, (uint16_t)t, TITLE_CAP_H),
                      s_cov[x]);
      }
    } else if (text_rows(&s_sub, y, 0U)) {
      px = blend565(px, RGB(140, 175, 205), s_cov[x]);
    } else if (y == LINE_Y) {
      /* ── Accent rule, brightest at centre ── */
      int32_t d = (int32_t)x - (int32_t)(LCD_W / 2U);
      if (d < 0) d = -d;
      if (d < 160) px = lerp565(0, 170, 230, 4, 14, 34, (uint16_t)d, 160U);
    } else if (text_rows(&lbl, y, 0U)) {
      px = blend565(px, RGB(150, 160, 175), s_cov[x]);
    } else if (y >= BAR_Y && y < BAR_Y + BAR_H) {
      /* ── Progress bar ── */
      if (x >= BAR_X0 && x < BAR_X0 + BAR_W) {
        uint16_t bx = (uint16_t)(x - BAR_X0), by = (uint16_t)(y - BAR_Y);
        if (bx == 0U || bx == BAR_W - 1U || by == 0U || by == BAR_H - 1U) {
          px = RGB(40, 85, 125);                          /* frame */
        } else if (bx - 1U < fill_px) {
          px = (by == 1U) ? RGB(150, 235, 255)            /* gloss */
             : lerp565(0, 110, 255, 0, 230, 255, bx, BAR_W);
        } else {
          px = RGB(6, 14, 26);                            /* track */
        }
      } else {
        px = blend565(px, RGB(150, 160, 175), s_cov[x]);  /* percentage */
      }
    } else if (text_rows(&s_ver, y, 0U)) {
      px = blend565(px, RGB(90, 100, 118), s_cov[x]);
      px = blend565(px, RGB(0, 200, 255), s_cov2[x]);
    }

    ln[x] = SWAP16(px);
  }
}

static void push_rows(uint16_t y0, uint16_t y1)
{
  uint16_t *ln = LCD_GetLineBuf();
  for (uint16_t y = y0; y <= y1 && y < LCD_H; y++) {
    render_row(y, ln);
    LCD_PushWindow(0U, y, (uint16_t)(LCD_W - 1U), y, ln, LCD_W);
  }
}

/* Flash-logo mode: thin cyan bar along the bottom edge, over the image */
static void push_logo_bar(void)
{
  uint16_t *ln = LCD_GetLineBuf();
  uint16_t fill = (uint16_t)((uint32_t)LCD_W * s_pct / 100U);
  for (uint16_t x = 0U; x < LCD_W; x++)
    ln[x] = SWAP16((x < fill) ? RGB(0, 200, 255) : RGB(8, 16, 28));
  for (uint16_t y = (uint16_t)(LCD_H - LOGO_BAR_H); y < LCD_H; y++)
    LCD_PushWindow(0U, y, (uint16_t)(LCD_W - 1U), y, ln, LCD_W);
}

/* Try the user's logo from SPI flash; false = sector blank or read error */
static bool draw_flash_logo(W25Q_Handle_t *flash)
{
  static uint16_t s_raw[LCD_W];
  if (Flash_ReadLogoScanline(flash, 0U, LCD_W, s_raw) != HAL_OK || s_raw[0] == 0xFFFFU)
    return false;
  uint16_t *ln = LCD_GetLineBuf();
  for (uint16_t y = 0U; y < LCD_H; y++) {
    if (y > 0U && Flash_ReadLogoScanline(flash, y, LCD_W, s_raw) != HAL_OK) break;
    for (uint16_t x = 0U; x < LCD_W; x++) ln[x] = SWAP16(s_raw[x]);
    LCD_PushWindow(0U, y, (uint16_t)(LCD_W - 1U), y, ln, LCD_W);
  }
  return true;
}

/* ── Public API ─────────────────────────────────────────────────────────── */
void BootSplash_Begin(W25Q_Handle_t *flash, bool flash_ok, const char *callsign)
{
  LCD_Wait();
  s_t0  = HAL_GetTick();
  s_pct = 0U;
  s_label[0] = '\0';

  s_logo = flash_ok && draw_flash_logo(flash);
  if (s_logo) { push_logo_bar(); return; }

  s_call[0] = '\0';
  if (callsign != NULL && callsign[0] != '\0') {
    strcpy(s_call, "DE ");
    strncat(s_call, callsign, CALL_MAX);
  }
  spec_build();
  text_init(&s_title, "CSDR", &AA_Huge, 0U, -1, TITLE_Y);
  text_init(&s_sub, "HF SDR TRANSCEIVER", &AA_Med, SUB_TRACK, -1, SUB_Y);
  text_init(&s_ver, "FW " FW_VERSION_STR "  " FW_BUILD_DATE, &AA_Small, 0U, 10, FOOT_Y);
  text_init(&s_callt, s_call, &AA_Small, 0U,
            (int32_t)LCD_W - 10 - (int32_t)LCD_TextWidth(s_call, &AA_Small), FOOT_Y);
  push_rows(0U, (uint16_t)(LCD_H - 1U));
}

void BootSplash_Step(uint8_t pct, const char *label)
{
  if (pct > 100U) pct = 100U;
  if (pct < s_pct) pct = s_pct;                 /* never runs backwards */
  s_pct = pct;
  if (label != NULL) {
    strncpy(s_label, label, LABEL_MAX);
    s_label[LABEL_MAX] = '\0';
  }
  if (s_logo) { push_logo_bar(); return; }
  push_rows(LABEL_Y, (uint16_t)(BAR_Y + BAR_H - 1U));   /* label + bar rows */
}

void BootSplash_Finish(void)
{
  BootSplash_Step(100U, "READY");
  uint32_t el = HAL_GetTick() - s_t0;
  if (el < BOOT_SPLASH_MIN_MS) HAL_Delay(BOOT_SPLASH_MIN_MS - el);
}
