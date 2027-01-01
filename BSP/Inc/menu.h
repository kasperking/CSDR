/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    menu.h
  * @brief   SDR Menu System – hierarchical 2-level (group → settings)
  *
  *  Navigation:
  *   MENU_KEY     → Mở/đóng menu (toggle)
  *   F1           → Lên (UP)
  *   F2           → Xuống (DOWN)
  *   ENC rotate   → Di chuyển lên/xuống (browse) hoặc thay đổi giá trị (edit mode)
  *   ENC press    → Vào group / bắt đầu edit / xác nhận
  *   F4           → Back (group → root) / đóng menu
  *
  *  Cấu trúc menu (2 cấp):
  *
  *  Root  (thứ tự hiển thị = bảng s_view_order[] trong menu.c, KHÔNG theo slot)
  *   ├─ [Tuning] → Band / Mode / Step / Span / Marker
  *   ├─ [RX]     → BW / RX Shift / RIT / AGC / ATT / RF AGC / Squelch
  *   │             / NR / NR Level / NB / NB Level / Notch / Notch Hz / Beat Cxl
  *   ├─ [Audio]  → Volume / Bass / Treble
  *   ├─ [TX]     → RF Power / Mic In / Mic Gain / Digi Drive / TX Low / TX High
  *   │             / VOX / VOX Gain / VOX Delay
  *   ├─ [CW]     → CW Decode / Speed / Keyer / Paddle Rev / BK-IN / BK Delay
  *   │             / Pitch / Sidetone / Filter / CW Rev
  *   ├─ [RTTY]   → Decode / Baud / Shift
  *   ├─ FT8       (root action — full-screen app; FT8 decode runs only inside it)
  *   ├─ SWR Scan  (root action)
  *   └─ [System] → Callsign & Grid / Clock / Backlight / Speaker / USB / USB Stream
  *                 / Cooling Fan / External PA / ATU / Calibration / About / Factory Reset
  *                    ├─ [Clock]       → Set Time / Year / Month / Day / Time Zone
  *                    ├─ [External PA] → Enable / Key Delay / Drive Max / ALC Input
  *                    │                  / ALC Input Range
  *                    ├─ [ATU]         → Antenna Tuner / Auto Tune / Bypass / Tune Now
  *                    │                  / Clear ATU Memory
  *                    ├─ Calibration   (action → cal.c full-screen; PA bias, Idq target,
  *                    │                 PA Current Monitor, Bias Calibration live in its
  *                    │                 "PA Bias" section)
  *                    └─ [About]       → Version / Build Date / MCU Temp / Terms & Disclaimer
  *
  *  Renderer: TOÀN MÀN HÌNH (0,0..LCD_W×LCD_H); khi mở gọi
  *  SDR_UI_SetOverlayActive(true) để mọi zone UI khác ngừng vẽ đè.
  *  Scanline-based: mỗi item = MENU_ITEM_H px cao; chỉ vẽ lại dòng đổi khi
  *  cuộn con trỏ trong cùng trang (vẽ full khi đổi trang/group/edit).
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __MENU_H
#define __MENU_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx_hal.h"
#include "sdr_ui.h"
#include <stdint.h>
#include <stdbool.h>

/* Exported defines ----------------------------------------------------------*/

#define MENU_ITEM_COUNT      84U   /* slots 0..83, ALL must be assigned in Menu_Init (a hole = ghost item, hard fault) */
/* Full-screen layout, text = AA_Med (anti-aliased bold, 16-px cell, menu.c mtxt):
 * header + MENU_VISIBLE_ROWS items + hint row = LCD_H
 * (480×320: 30 + 10×27 + 20 = 320). */
#define MENU_X                0U   /* Left edge             */
#define MENU_W            LCD_W    /* Full panel width      */
#define MENU_Y                0U   /* Top of screen         */
#define MENU_HDR_H           30U   /* Title bar height (px) */
#define MENU_HINT_H          20U   /* Bottom hint row (px)  */
#define MENU_ITEM_H          27U   /* Height per item (px)  */
#define MENU_PAD              8U   /* Text inset from the left/right edge */
#define MENU_VISIBLE_ROWS  ((uint8_t)((LCD_H - MENU_HDR_H - MENU_HINT_H) / MENU_ITEM_H))
#define MENU_HEADER_BG      0xF800U
#define MENU_GROUP_COLOR    0x07FFU   /* (unused — groups render like items, all text white) */
#define MENU_BG_COLOR       0x0843U   /* Dark blue-gray       */
#define MENU_FG_COLOR       0xFFFFU   /* White text           */
#define MENU_SEL_COLOR      0xF800U   /* Red highlight        */
#define MENU_SEL_FG         0xFFFFU   /* White on selected    */
#define MENU_LBL_COLOR      0xA514U   /* Soft gray-cyan       */
#define MENU_VAL_COLOR      0xFFFFU   /* White value          */
#define MENU_BORDER_COLOR   0x10A2U   /* Dark subtle border   */

/* Well-known item indices — keep in sync with Menu_Init slot assignments */
#define MENU_IDX_BW          6U   /* RX → BW          */
#define MENU_IDX_SETTIME    61U   /* System → Clock → Set Time (live) */
#define MENU_IDX_RFPOWER    28U   /* TX → RF Power   */
#define MENU_IDX_MICGAIN    23U   /* TX → Mic Gain   */
#define MENU_IDX_DIGIDRIVE  24U   /* TX → Digi Drive */
#define MENU_IDX_TXLOW      32U   /* TX → TX Low     */
#define MENU_IDX_TXHIGH     33U   /* TX → TX High    */
#define MENU_IDX_CW_GROUP    4U   /* CW root group   */
#define MENU_IDX_MCUTEMP    77U   /* System → About → MCU Temp (live) */
#define MENU_IDX_CWDEC      35U   /* CW → CW Decode  */

/* Exported types ------------------------------------------------------------*/

typedef enum {
  MENU_TYPE_BOOL,       /* ON/OFF */
  MENU_TYPE_INT,        /* Integer range */
  MENU_TYPE_ENUM,       /* Fixed string options */
  MENU_TYPE_ACTION,     /* Immediate action (no value editing) */
  MENU_TYPE_GROUP,      /* Sub-menu group header */
  MENU_TYPE_INFO,       /* Read-only info string (enum_strs[0]) */
  MENU_TYPE_TIME,       /* HH:MM:SS; value_ptr stores total seconds; encoder cycles fields */
} MenuItemType_t;

typedef struct {
  const char  *label;          /*!< Item label string            */
  MenuItemType_t type;
  int32_t      min;            /*!< Min value (INT type)         */
  int32_t      max;            /*!< Max value (INT type)         */
  int32_t      step;           /*!< Step size (INT type)         */
  int32_t      *value_ptr;     /*!< Pointer to current value     */
  const char  **enum_strs;     /*!< String options (ENUM type)   */
  uint8_t      enum_count;     /*!< Number of enum options       */
  void        (*on_change)(void);  /*!< Callback khi thay đổi   */
  const char  *suffix;             /*!< Unit appended to INT value */
  int8_t       parent;             /*!< -1 = root; ≥0 = group index */
} MenuItem_t;

typedef struct {
  bool         open;           /*!< Menu đang hiển thị          */
  uint8_t      cursor;         /*!< Index vào view[] hiện tại   */
  uint8_t      scroll;         /*!< Scroll offset               */
  bool         editing;        /*!< Đang chỉnh sửa giá trị      */
  int8_t       current_group;  /*!< -1 = root; ≥0 = group index */
  int8_t       prev_group;     /*!< Parent of current_group for Back nav */
  uint8_t      time_field;     /*!< Active field for TIME edit: 0=HH 1=MM 2=SS */
  uint8_t      view[MENU_ITEM_COUNT]; /*!< Filtered item indices */
  uint8_t      view_count;     /*!< Number of items in view[]   */
  uint8_t      item_count;     /*!< Always MENU_ITEM_COUNT       */
  MenuItem_t   items[MENU_ITEM_COUNT];
} Menu_Handle_t;

/* Exported variables --------------------------------------------------------*/
extern Menu_Handle_t g_menu;

/* ── Inline helpers ──────────────────────────────────────── */
static inline MenuItem_t *Menu_CurrentItem(Menu_Handle_t *m)
{
  if (m->cursor < m->view_count)
    return &m->items[m->view[m->cursor]];
  return NULL;
}

/* Exported functions prototypes ---------------------------------------------*/

void Menu_Init(Menu_Handle_t *m);
void Menu_Toggle(Menu_Handle_t *m);
void Menu_Up(Menu_Handle_t *m);
void Menu_Down(Menu_Handle_t *m);
void Menu_Select(Menu_Handle_t *m);
void Menu_Confirm(Menu_Handle_t *m);
void Menu_Back(Menu_Handle_t *m);
void Menu_EncoderEdit(Menu_Handle_t *m, int32_t delta);
void Menu_Render(Menu_Handle_t *m);
/** Repaint live read-only rows (About → MCU Temp) when their text changed.
 *  Cheap when nothing changed; call from the display tick while open. */
void Menu_LiveRefresh(Menu_Handle_t *m);

/* Access from the PC, main loop only (usb_flash_proto.c, FP_CMD_MENU_*).
 * Load: live radio state -> item values, before Value or Info.
 * Info: type, parent, rank on screen, string count (u8 each), min, max, step
 *       (i32 LE), then label, suffix and the strings, NUL-terminated; 0 = none.
 * Set:  false = menu open, item without a value, or value out of range.  The
 *       radio may also refuse it silently: read the value back. */
void     Menu_RemoteLoad(Menu_Handle_t *m);
int32_t  Menu_RemoteValue(const Menu_Handle_t *m, uint8_t slot);
uint16_t Menu_RemoteInfo(const Menu_Handle_t *m, uint8_t slot, uint8_t *out, uint16_t max);
bool     Menu_RemoteSet(Menu_Handle_t *m, uint8_t slot, int32_t v);

static inline bool Menu_IsOpen(const Menu_Handle_t *m) { return m->open; }

/** External-amp ALC input range (0=−4 V 1=−8 V 2=−12 V) — sync helpers kept
 *  outside Menu_LoadFromSDR/SaveToSDR. */
void    Menu_SetExtAlcRange(uint8_t range);
uint8_t Menu_GetExtAlcRange(void);

/** RF AGC switch — same kind of sync helper. */
void    Menu_SetRfAgc(bool on);
bool    Menu_GetRfAgc(void);

/* ── Apply callback type ─────────────────────────────── */
typedef void (*MenuApplyFn)(void);

/* Called before and after every edit to load the live radio state again
 * (Menu_LoadFromSDR plus the values that are set one by one). */
void Menu_SetReloadCb(MenuApplyFn fn);

/**
  * @brief  Load SDR state vào menu trước khi mở.
  */
void Menu_LoadFromSDR(Menu_Handle_t *m,
                       uint8_t agc_speed, bool nb, uint8_t nr_mode, int16_t rit,
                       uint8_t vol, uint8_t mic_gain, uint8_t digi_gain,
                       uint8_t sq, uint32_t step, uint32_t bw_hz,
                       uint8_t att, uint8_t band, uint8_t mode,
                       uint8_t usb_mode, uint8_t zoom,
                       bool ext_alc, uint8_t rf_power_pct, uint8_t pa_watts,
                       bool ext_pa, uint8_t ext_pa_delay_ms, uint8_t ext_pa_max_drive,
                       uint16_t tx_audio_low_hz, uint16_t tx_audio_high_hz,
                       int16_t rx_shift_hz,
                       bool notch_on, int16_t notch_hz,
                       bool vox_on, uint8_t vox_gain, uint16_t vox_delay,
                       bool cw_decode_on, bool rtty_decode_on,
                       uint8_t rtty_baud_idx, uint8_t rtty_shift_idx,
                       uint16_t cw_pitch_hz, uint8_t cw_wpm,
                       uint8_t keyer_mode, bool paddle_reverse,
                       uint8_t sidetone_vol, uint8_t cw_bkin,
                       uint16_t cw_bk_delay_ms, bool cw_reverse,
                       uint16_t cw_filter_hz,
                       bool usb_iq_stream,
                       uint8_t tx_src,
                       uint8_t nb_level,
                       uint8_t nr_level,
                       uint8_t bc_mode,
                       uint8_t marker_track,
                       int8_t bass_db, int8_t treble_db,
                       MenuApplyFn apply_cb);

/**
  * @brief  Đọc giá trị từ menu ra SDR state sau khi đóng.
  */
void Menu_SaveToSDR(Menu_Handle_t *m,
                     uint8_t *agc_speed, bool *nb, uint8_t *nr_mode, int16_t *rit,
                     uint8_t *vol, uint8_t *mic_gain, uint8_t *digi_gain,
                     uint8_t *sq, uint32_t *step, uint32_t *bw_hz,
                     uint8_t *att, uint8_t *band, uint8_t *mode,
                     uint8_t *usb_mode, uint8_t *zoom,
                     bool *ext_alc, uint8_t *rf_power,
                     bool *ext_pa, uint8_t *ext_pa_delay_ms, uint8_t *ext_pa_max_drive,
                     uint16_t *tx_audio_low_hz, uint16_t *tx_audio_high_hz,
                     int16_t *rx_shift_hz,
                     bool *notch_on, int16_t *notch_hz,
                     bool *vox_on, uint8_t *vox_gain, uint16_t *vox_delay,
                     bool *cw_decode_on, bool *rtty_decode_on,
                     uint8_t *rtty_baud_idx, uint8_t *rtty_shift_idx,
                     uint16_t *cw_pitch_hz, uint8_t *cw_wpm,
                     uint8_t *keyer_mode, bool *paddle_reverse,
                     uint8_t *sidetone_vol, uint8_t *cw_bkin,
                     uint16_t *cw_bk_delay_ms, bool *cw_reverse,
                     uint16_t *cw_filter_hz,
                     bool *usb_iq_stream,
                     uint8_t *tx_src,
                     uint8_t *nb_level,
                     uint8_t *nr_level,
                     uint8_t *bc_mode,
                     uint8_t *marker_track,
                     int8_t *bass_db, int8_t *treble_db);

#ifdef __cplusplus
}
#endif
#endif /* __MENU_H */
