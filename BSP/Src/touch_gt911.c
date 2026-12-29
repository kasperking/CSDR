/* USER CODE BEGIN Header */
/**
  * @file  touch_gt911.c
  * @brief GT911 capacitive touch: non-blocking reset state machine + 20 ms poll.
  *
  *  Reset / address select (GT911 datasheet, same as Linux goodix.c):
  *    RST low, INT low ............. >= 10 ms   (we use 20 ms)
  *    RST high (INT still low) ..... address latched = 0x5D, wait >= 5 ms
  *    INT held low ................. 50 ms      ("INT sync")
  *    INT -> input (GT911 drives it from here on), wait 50 ms, probe
  *    (~106 ms after RST rises; the vendor demo waits 100 ms).
  *  The vendor demo selects 0x14 (INT high at RST rise); we select 0x5D and
  *  probe() falls back to 0x14, so either strap works.
  *
  *  Audio/USB rule: every step is gated by HAL_GetTick(), no HAL_Delay.  One
  *  RUN poll = one 1-byte status read (idle) or status + 8-byte point read
  *  (16 bytes with two fingers, for pinch) + status clear (touched), each with a 5 ms HAL timeout.  After 3 consecutive
  *  I2C failures the driver backs off 1 s before a new reset sequence; a
  *  controller that never answers is re-probed every 10 s.
  *
  *  TX: no I2C while transmitting (RF noise on the shared bus, and a glitched
  *  read must not become a tap).  A held finger gets a synthetic UP when TX
  *  starts; after TX the driver waits 150 ms and ignores the contact until it
  *  is lifted, so a finger that was resting on the glass never fires a tap.
  */
/* USER CODE END Header */

#include "i2c_guard.h"
#include "touch_gt911.h"

#if HAS_TOUCH_GT911

#include "main.h"
#include "input_scan.h"
#include "lcd_panel_config.h"
#include "core_cm7.h"
#include <string.h>
#include <math.h>

extern I2C_HandleTypeDef hi2c2;

/* ── GT911 registers ─────────────────────────────────────────────────────── */
#define GT_REG_CFG_VER     0x8047U
#define GT_REG_PRODUCT_ID  0x8140U   /* 4 ASCII + fw(2) + xres(2) + yres(2) + vendor */
#define GT_REG_STATUS      0x814EU   /* bit7 buffer ready, bits3:0 points */
#define GT_REG_POINT1      0x814FU   /* id, xL, xH, yL, yH, sizeL, sizeH, rsvd */

#define GT_ADDR_A          0x5DU     /* INT low at RST rising edge  */
#define GT_ADDR_B          0x14U     /* INT high at RST rising edge */
#define GT_I2C_TIMEOUT_MS  5U

/* ── Timing ──────────────────────────────────────────────────────────────── */
#define T_RST_LOW_MS        20U
#define T_RST_HIGH_MS        6U
#define T_INT_SYNC_MS       50U
#define T_BOOT_MS           50U      /* vendor demo waits 100 ms after RST↑ */
#define T_BACKOFF_MS      1000U
#define T_ABSENT_MS      10000U
#define T_RELEASE_MS       200U      /* no report this long -> synthetic UP */
#define T_TX_HOLDOFF_MS    150U
#define FAIL_REINIT          3U

#define PIN_INT  (1U << PCA_BIT_TP_INT)
#define PIN_RST  (1U << PCA_BIT_TP_RST)

typedef enum {
  TS_OFF = 0,        /* waiting to start a reset sequence (backoff/absent) */
  TS_RST_LOW,
  TS_RST_HIGH,
  TS_INT_SYNC,
  TS_BOOT,
  TS_RUN
} TouchState_t;

TouchDiag_t g_touch_diag;

static TouchState_t s_state = TS_OFF;
static uint32_t s_t0;              /* entry tick of the current state */
static uint32_t s_wait_ms;         /* TS_OFF: delay before next attempt */
static uint16_t s_addr8;           /* HAL 8-bit address */
static uint32_t s_last_poll;
static uint8_t  s_fail_streak;
static uint32_t s_pca_inits;       /* Input_PcaInitCount() at our last reset */

static uint16_t s_res_x, s_res_y;  /* sensor coordinate range (raw) */

static bool     s_pressed;
static uint16_t s_x, s_y;
static uint32_t s_last_report;     /* tick of last report with a contact */

static bool     s_pinch;           /* two-finger gesture in progress */
static uint16_t s_pinch_x, s_pinch_y, s_pinch_d;

static bool     s_tx_prev;
static uint32_t s_tx_end;
static bool     s_need_release;    /* ignore contact until lifted */

/* ── Event FIFO ──────────────────────────────────────────────────────────── */
#define EVQ_LEN 8U
static TouchEvent_t s_evq[EVQ_LEN];
static uint8_t s_ev_head, s_ev_count;

static void ev_push_d(TouchEvType_t type, uint16_t x, uint16_t y, uint16_t d,
                      uint32_t now)
{
  if ((type == TOUCH_EV_MOVE || type == TOUCH_EV_PINCH) && s_ev_count > 0U) {
    /* Coalesce: a queued MOVE/PINCH at the tail is just overwritten. */
    uint8_t tail = (uint8_t)((s_ev_head + s_ev_count - 1U) % EVQ_LEN);
    if (s_evq[tail].type == type) {
      s_evq[tail].x = x; s_evq[tail].y = y; s_evq[tail].dist = d;
      s_evq[tail].tick = now;
      return;
    }
  }
  if (s_ev_count >= EVQ_LEN) {       /* full: drop oldest */
    s_ev_head = (uint8_t)((s_ev_head + 1U) % EVQ_LEN);
    s_ev_count--;
  }
  uint8_t idx = (uint8_t)((s_ev_head + s_ev_count) % EVQ_LEN);
  s_evq[idx].type = type; s_evq[idx].x = x; s_evq[idx].y = y;
  s_evq[idx].dist = d;    s_evq[idx].tick = now;
  s_ev_count++;
}

static void ev_push(TouchEvType_t type, uint16_t x, uint16_t y, uint32_t now)
{
  ev_push_d(type, x, y, 0U, now);
}

/* ── Helpers ─────────────────────────────────────────────────────────────── */
static void enter(TouchState_t st, uint32_t now)
{
  s_state = st;
  s_t0 = now;
  g_touch_diag.state = (uint8_t)st;
}

static void go_off(uint32_t now, uint32_t wait_ms)
{
  s_wait_ms = wait_ms;
  enter(TS_OFF, now);
}

static void end_pinch(uint32_t now)
{
  if (s_pinch) {
    s_pinch = false;
    ev_push_d(TOUCH_EV_PINCH_END, s_pinch_x, s_pinch_y, s_pinch_d, now);
  }
}

/* End whatever contact is in progress (single finger or pinch). */
static void release_contact(uint32_t now)
{
  end_pinch(now);
  if (s_pressed) {
    s_pressed = false;
    ev_push(TOUCH_EV_UP, s_x, s_y, now);
  }
}

static HAL_StatusTypeDef gt_read(uint16_t addr8, uint16_t reg, uint8_t *buf, uint16_t len)
{
  if (!I2C_BusFree(&hi2c2)) return HAL_BUSY;
  return HAL_I2C_Mem_Read(&hi2c2, addr8, reg, I2C_MEMADD_SIZE_16BIT, buf, len,
                          GT_I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef gt_write8(uint16_t reg, uint8_t val)
{
  if (!I2C_BusFree(&hi2c2)) return HAL_BUSY;
  return HAL_I2C_Mem_Write(&hi2c2, s_addr8, reg, I2C_MEMADD_SIZE_16BIT, &val, 1U,
                           GT_I2C_TIMEOUT_MS);
}

/* Raw sensor point -> screen pixel.
 *
 * The CTP raw frame is the panel's upright PORTRAIT frame (short side = x):
 * the vendor demo (EYA gt911.c, HP35006-DCT) maps portrait as x = raw_x,
 * y = raw_y and landscape as x = W − raw_y, y = raw_x.  Our MADCTL 0xE8
 * landscape is that same +90° rotation: 0xE8 differs from the ST7796 upright
 * portrait 0x48 (MX) by MV·MY, i.e. a rotation — NOT a reflection.  (The
 * 12-20 first cut derived the mapping from the MADCTL bits directly; that
 * ignores the panel's built-in MX and produced a mirror image.)
 *   1. transpose if the CTP config reports landscape (res_x > res_y);
 *   2. scale raw → portrait pixels (LCD_H × LCD_W);
 *   3. rotate: x = LCD_W−1 − py, y = px;
 *   4. field corrections TOUCH_EXTRA_* (INV_X + INV_Y together = 180°). */
#if (HW_LCD_MADCTL & 0xE0U) != 0xE0U   /* MY|MX|MV; BGR bit irrelevant */
#  warning "touch_gt911: mapping assumes MADCTL 0xE8/0xE0 - check map_point()"
#endif
static void map_point(uint16_t rx, uint16_t ry, uint16_t *sx, uint16_t *sy)
{
  uint32_t px = rx, py = ry;
  uint32_t rmx = s_res_x ? s_res_x : 1U;
  uint32_t rmy = s_res_y ? s_res_y : 1U;
  if (rmx > rmy) {                     /* CTP reports landscape: transpose */
    uint32_t t = px; px = py; py = t;
    t = rmx; rmx = rmy; rmy = t;
  }

  px = (px * LCD_H) / rmx;  if (px >= LCD_H) px = LCD_H - 1U;   /* short side */
  py = (py * LCD_W) / rmy;  if (py >= LCD_W) py = LCD_W - 1U;   /* long side  */

  uint32_t x = LCD_W - 1U - py;
  uint32_t y = px;

#if TOUCH_EXTRA_SWAP
  { uint32_t t = x; x = (y * LCD_W) / LCD_H; y = (t * LCD_H) / LCD_W; }
#endif
  if (x >= LCD_W) x = LCD_W - 1U;
  if (y >= LCD_H) y = LCD_H - 1U;
#if TOUCH_EXTRA_INV_X
  x = LCD_W - 1U - x;
#endif
#if TOUCH_EXTRA_INV_Y
  y = LCD_H - 1U - y;
#endif
  *sx = (uint16_t)x;
  *sy = (uint16_t)y;
}

/* Probe one address: product ID block + config version. */
static bool probe(uint8_t addr7)
{
  uint8_t id[11];
  uint16_t a8 = (uint16_t)(addr7 << 1);
  if (gt_read(a8, GT_REG_PRODUCT_ID, id, sizeof id) != HAL_OK)
    return false;
  s_addr8 = a8;
  g_touch_diag.addr7 = addr7;
  memcpy(g_touch_diag.product, id, 4); g_touch_diag.product[4] = '\0';
  g_touch_diag.fw_ver = (uint16_t)(id[4] | (id[5] << 8));
  s_res_x = (uint16_t)(id[6] | (id[7] << 8));
  s_res_y = (uint16_t)(id[8] | (id[9] << 8));
  uint8_t cfg[5];
  if (gt_read(a8, GT_REG_CFG_VER, cfg, sizeof cfg) == HAL_OK) {
    g_touch_diag.cfg_ver = cfg[0];
    /* Resolution block empty on some COF firmware: fall back to config. */
    if (s_res_x == 0U || s_res_y == 0U) {
      s_res_x = (uint16_t)(cfg[1] | (cfg[2] << 8));
      s_res_y = (uint16_t)(cfg[3] | (cfg[4] << 8));
    }
  }
  if (s_res_x == 0U || s_res_y == 0U) {      /* last resort: panel native */
    s_res_x = (uint16_t)LCD_H; s_res_y = (uint16_t)LCD_W;
  }
  g_touch_diag.res_x = s_res_x;
  g_touch_diag.res_y = s_res_y;
  return true;
}

/* Returns false on I2C error. */
static bool poll_once(uint32_t now)
{
  uint8_t st;
  g_touch_diag.polls++;
  if (gt_read(s_addr8, GT_REG_STATUS, &st, 1U) != HAL_OK)
    return false;

  if ((st & 0x80U) == 0U) {
    /* No new frame.  GT911 reports continuously while touched, so a long
     * silence means the release frame was lost. */
    if ((now - s_last_report) > T_RELEASE_MS) {
      s_need_release = false;
      release_contact(now);
    }
    return true;
  }

  g_touch_diag.frames++;
  uint8_t n = st & 0x0FU;
  bool ok = true;
  if (n > 5U) n = 0U;                    /* garbage: treat as lifted */
  if (n > g_touch_diag.max_pts) g_touch_diag.max_pts = n;

  if (n >= 2U) {
    /* Two (or more) fingers: points 1 and 2 are contiguous 8-byte records. */
    uint8_t p[16];
    if (gt_read(s_addr8, GT_REG_POINT1, p, sizeof p) == HAL_OK) {
      s_last_report = now;
      if (!s_need_release) {
        uint16_t x1, y1, x2, y2;
        map_point((uint16_t)(p[1] | (p[2] << 8)),  (uint16_t)(p[3] | (p[4] << 8)),
                  &x1, &y1);
        map_point((uint16_t)(p[9] | (p[10] << 8)), (uint16_t)(p[11] | (p[12] << 8)),
                  &x2, &y2);
        float dx = (float)x2 - (float)x1, dy = (float)y2 - (float)y1;
        uint16_t d  = (uint16_t)(sqrtf(dx * dx + dy * dy) + 0.5f);
        uint16_t mx = (uint16_t)((x1 + x2) / 2U);
        uint16_t my = (uint16_t)((y1 + y2) / 2U);
        if (!s_pinch) {
          s_pressed = false;             /* superseded: no UP (see header) */
          s_pinch = true;
          g_touch_diag.pinches++;
          ev_push_d(TOUCH_EV_PINCH_START, mx, my, d, now);
        } else if (d != s_pinch_d || mx != s_pinch_x || my != s_pinch_y) {
          ev_push_d(TOUCH_EV_PINCH, mx, my, d, now);
        }
        s_pinch_x = mx; s_pinch_y = my; s_pinch_d = d;
      }
    } else {
      ok = false;
    }
  } else if (n == 1U) {
    if (s_pinch) {
      /* One finger lifted out of a pinch: end it and ignore the remaining
       * finger until it lifts too (no stray tap/drag). */
      end_pinch(now);
      s_need_release = true;
      s_last_report = now;
    } else {
      uint8_t p[8];
      if (gt_read(s_addr8, GT_REG_POINT1, p, sizeof p) == HAL_OK) {
        uint16_t rx = (uint16_t)(p[1] | (p[2] << 8));
        uint16_t ry = (uint16_t)(p[3] | (p[4] << 8));
        g_touch_diag.raw_x = rx; g_touch_diag.raw_y = ry;
        s_last_report = now;
        if (!s_need_release) {
          uint16_t sx, sy;
          map_point(rx, ry, &sx, &sy);
          if (!s_pressed) {
            s_pressed = true;
            ev_push(TOUCH_EV_DOWN, sx, sy, now);
          } else if (sx != s_x || sy != s_y) {
            ev_push(TOUCH_EV_MOVE, sx, sy, now);
          }
          s_x = sx; s_y = sy;
          g_touch_diag.last_x = sx; g_touch_diag.last_y = sy;
        }
      } else {
        ok = false;
      }
    }
  } else {
    /* n == 0: every finger lifted. */
    s_need_release = false;
    release_contact(now);
  }
  /* Ack the frame even after a failed point read, or GT911 stops updating. */
  if (gt_write8(GT_REG_STATUS, 0U) != HAL_OK)
    ok = false;
  return ok;
}

/* ── API ─────────────────────────────────────────────────────────────────── */
void Touch_Init(void)
{
  memset(&g_touch_diag, 0, sizeof g_touch_diag);
  s_ev_head = s_ev_count = 0U;
  s_pressed = false;
  s_pinch = false;
  s_need_release = false;
  s_tx_prev = false;
  go_off(HAL_GetTick(), 0U);         /* start the reset sequence on first Task */
}

void Touch_Task(uint32_t now, bool tx_active)
{
  /* ── TX lock ── */
  if (tx_active) {
    if (!s_tx_prev) {
      release_contact(now);
      s_tx_prev = true;
    }
    g_touch_diag.tx_skips++;
    return;
  }
  if (s_tx_prev) {
    s_tx_prev = false;
    s_tx_end = now;
    s_need_release = true;           /* finger on glass during TX ≠ new tap */
    s_last_report = now;             /* release timeout counts from TX end */
  }
  if ((now - s_tx_end) < T_TX_HOLDOFF_MS)
    return;

  switch (s_state) {
  case TS_OFF:
    if ((now - s_t0) < s_wait_ms)
      return;
    if (!Input_PcaOk()) {            /* RST/INT live on the expander */
      go_off(now, T_BACKOFF_MS);
      return;
    }
    g_touch_diag.inits++;
    g_touch_diag.addr7 = 0U;
    release_contact(now);
    /* RST low + INT low (output) -> select 0x5D on the rising RST edge. */
    if (Input_Pca_SetP0Pins(PIN_RST | PIN_INT, PIN_RST | PIN_INT, 0U) != HAL_OK) {
      go_off(now, T_BACKOFF_MS);
      return;
    }
    s_pca_inits = Input_PcaInitCount();
    enter(TS_RST_LOW, now);
    return;

  case TS_RST_LOW:
    if ((now - s_t0) < T_RST_LOW_MS) return;
    if (Input_Pca_SetP0Pins(PIN_RST, PIN_RST, PIN_RST) != HAL_OK) {
      go_off(now, T_BACKOFF_MS);
      return;
    }
    enter(TS_RST_HIGH, now);
    return;

  case TS_RST_HIGH:
    /* INT stays low: T_RST_HIGH + T_INT_SYNC (Linux: 6 ms + 50 ms). */
    if ((now - s_t0) < T_RST_HIGH_MS) return;
    enter(TS_INT_SYNC, now);
    return;

  case TS_INT_SYNC:
    if ((now - s_t0) < T_INT_SYNC_MS) return;
    if (Input_Pca_SetP0Pins(PIN_INT, 0U, 0U) != HAL_OK) {   /* INT -> input */
      go_off(now, T_BACKOFF_MS);
      return;
    }
    enter(TS_BOOT, now);
    return;

  case TS_BOOT:
    if ((now - s_t0) < T_BOOT_MS) return;
    if (probe(GT_ADDR_A) || probe(GT_ADDR_B)) {
      (void)gt_write8(GT_REG_STATUS, 0U);
      s_fail_streak = 0U;
      s_last_poll = now;
      enter(TS_RUN, now);
    } else {
      g_touch_diag.i2c_err++;
      /* Not fitted / dead: park it in reset (RST input -> R17 low). */
      (void)Input_Pca_SetP0Pins(PIN_RST | PIN_INT, 0U, 0U);
      go_off(now, T_ABSENT_MS);
    }
    return;

  case TS_RUN:
  default:
    break;
  }

  /* ── RUN ── */
  if (!Input_PcaOk() || Input_PcaInitCount() != s_pca_inits) {
    /* Expander faulted or was re-initialised: RST may have glitched.
     * Re-run the full sequence once the expander is back. */
    release_contact(now);
    go_off(now, T_BACKOFF_MS);
    return;
  }
  if ((now - s_last_poll) < TOUCH_POLL_MS)
    return;
  s_last_poll = now;

  uint32_t c0 = DWT->CYCCNT;
  bool ok = poll_once(now);
  uint32_t us = (DWT->CYCCNT - c0) / (SystemCoreClock / 1000000U);
  if (us > g_touch_diag.max_poll_us) g_touch_diag.max_poll_us = us;

  if (ok) {
    s_fail_streak = 0U;
  } else {
    g_touch_diag.i2c_err++;
    if (++s_fail_streak >= FAIL_REINIT) {
      release_contact(now);
      go_off(now, T_BACKOFF_MS);
    }
  }
}

bool Touch_GetEvent(TouchEvent_t *ev)
{
  if (s_ev_count == 0U) return false;
  *ev = s_evq[s_ev_head];
  s_ev_head = (uint8_t)((s_ev_head + 1U) % EVQ_LEN);
  s_ev_count--;
  return true;
}

bool Touch_IsPresent(void) { return s_state == TS_RUN; }

bool Touch_IsPressed(uint16_t *x, uint16_t *y)
{
  if (x) *x = s_x;
  if (y) *y = s_y;
  return s_pressed;
}

#else  /* !HAS_TOUCH_GT911 */

TouchDiag_t g_touch_diag;
void Touch_Init(void) {}
void Touch_Task(uint32_t now, bool tx_active) { (void)now; (void)tx_active; }
bool Touch_GetEvent(TouchEvent_t *ev) { (void)ev; return false; }
bool Touch_IsPresent(void) { return false; }
bool Touch_IsPressed(uint16_t *x, uint16_t *y) { (void)x; (void)y; return false; }

#endif /* HAS_TOUCH_GT911 */
