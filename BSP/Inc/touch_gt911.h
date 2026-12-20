/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    touch_gt911.h
  * @brief   GT911 capacitive touch (HP35006-DCT CTP) on I2C2.
  *
  *  Hardware (UI_PCB 2026-12-19):
  *    SDA/SCL  = I2C2 (shared with PCA9555 0x20, INA226 0x40)
  *    TP_RST   = PCA9555 P0.4  (R17 10k pull-down: input = held in reset)
  *    TP_INT   = PCA9555 P0.3  (driven only during reset for address select)
  *
  *  Driver model: polled, non-blocking.  Touch_Task() runs from the main loop;
  *  the reset sequence is a tick-driven state machine (no HAL_Delay), and in
  *  RUN state register 0x814E is polled every TOUCH_POLL_MS.  I2C is skipped
  *  entirely while transmitting (RF next to the I2C bus) and the touch is
  *  locked out until the finger is lifted after TX ends.
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef TOUCH_GT911_H
#define TOUCH_GT911_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/* Fitted or not comes from the hardware profile (tools/hw_config.py →
 * "Touch Panel" → HW_HAS_TOUCH in hw_config_active.h).  0 = CTP not fitted
 * (HP35006-D): the driver is compiled out and every call is a no-op — no
 * I2C probes, no touch UI.  Missing from an old profile header → 0. */
#include "hw_config_active.h"
#ifndef HAS_TOUCH_GT911
#  if defined(HW_HAS_TOUCH)
#    define HAS_TOUCH_GT911  HW_HAS_TOUCH
#  else
#    define HAS_TOUCH_GT911  0
#  endif
#endif

/* Orientation corrections applied AFTER the default mapping (vendor demo
 * landscape: x = W − raw_y, y = raw_x).  Leave 0; if taps land rotated by
 * 180° set INV_X and INV_Y together. */
#ifndef TOUCH_EXTRA_SWAP
#  define TOUCH_EXTRA_SWAP   0   /* swap x/y (then rescale) */
#endif
#ifndef TOUCH_EXTRA_INV_X
#  define TOUCH_EXTRA_INV_X  0
#endif
#ifndef TOUCH_EXTRA_INV_Y
#  define TOUCH_EXTRA_INV_Y  0
#endif

#define TOUCH_POLL_MS        20U    /* 0x814E poll period in RUN state */

typedef enum {
  TOUCH_EV_NONE = 0,
  TOUCH_EV_DOWN,
  TOUCH_EV_MOVE,
  TOUCH_EV_UP,
  /* Two-finger gesture.  x/y = midpoint, dist = finger spacing (screen px).
   * PINCH_START supersedes any single-finger contact in progress: there is
   * no UP for it, the consumer must drop a pending tap/drag.  After
   * PINCH_END the driver waits for every finger to lift before the next
   * DOWN, so the finger left on the glass never turns into a tap/drag. */
  TOUCH_EV_PINCH_START,
  TOUCH_EV_PINCH,
  TOUCH_EV_PINCH_END
} TouchEvType_t;

typedef struct {
  TouchEvType_t type;
  uint16_t      x;      /* screen pixels, 0..LCD_W-1 */
  uint16_t      y;      /* screen pixels, 0..LCD_H-1 */
  uint16_t      dist;   /* PINCH*: finger spacing in px, else 0 */
  uint32_t      tick;   /* HAL_GetTick() when detected */
} TouchEvent_t;

/* Debugger-visible diagnostics (diag page is full). */
typedef struct {
  uint8_t  state;        /* internal TouchState_t */
  uint8_t  addr7;        /* 0x5D / 0x14, 0 = not found */
  char     product[5];   /* "911" */
  uint16_t fw_ver;
  uint16_t res_x, res_y; /* 0x8146/0x8148 sensor resolution */
  uint8_t  cfg_ver;      /* 0x8047 */
  uint32_t inits;        /* reset sequences started */
  uint32_t polls;
  uint32_t frames;       /* reports with bit7 set */
  uint32_t i2c_err;
  uint32_t tx_skips;     /* polls skipped while transmitting */
  uint16_t raw_x, raw_y; /* last raw point */
  uint16_t last_x, last_y;
  uint32_t max_poll_us;  /* worst-case poll duration (DWT) */
  uint8_t  max_pts;      /* most simultaneous points reported (CTP config) */
  uint32_t pinches;      /* PINCH_START count */
} TouchDiag_t;

extern TouchDiag_t g_touch_diag;

/* Arm the reset sequence (non-blocking).  Call after Input_Init(). */
void Touch_Init(void);

/* Main-loop task.  tx_active = true while the radio transmits. */
void Touch_Task(uint32_t now, bool tx_active);

/* Pop one event; returns false when the queue is empty. */
bool Touch_GetEvent(TouchEvent_t *ev);

/* Controller found and running. */
bool Touch_IsPresent(void);

/* Current contact state; x/y may be NULL. */
bool Touch_IsPressed(uint16_t *x, uint16_t *y);

#ifdef __cplusplus
}
#endif
#endif /* TOUCH_GT911_H */
