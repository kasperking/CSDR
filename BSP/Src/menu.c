/* USER CODE BEGIN Header */
/**
  * @file menu.c
  * @brief SDR Menu System – 2-level hierarchical scanline renderer
  */
/* USER CODE END Header */

#include "menu.h"
#include "sdr_ui.h"
#include "gps_nmea.h"
#include "rtc_clock.h"
#include "atu.h"
#include "fsdr_analog.h"
#include "build_info.h"
#include "csdr_app.h"   /* CSDR_ProcessAudioPending */
#include <string.h>
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>

/* ── Private: SWAP16 ── */
static inline uint16_t sw16(uint16_t c)
{ return (uint16_t)((c >> 8U) | (c << 8U)); }

#define LN  LCD_GetLineBuf()
#define MENU_EDIT_COLOR  UI_FREQ_MHZ

/* ── Menu text: anti-aliased Sans Bold 15 px (AA_Med), 16-row cell.
 * Proportional — every width comes from LCD_TextWidth(). ── */
#define MFONT  (&AA_Med)
#define MCH_H  16U   /* = AA_Med.height */
static inline uint16_t mtxt(uint16_t *ln, uint16_t x, uint16_t row, const char *s,
                            uint16_t fg, uint16_t bg)
{ return LCD_LineText(ln, x, row, s, MFONT, fg, bg); }

/* USER CODE BEGIN PV */
Menu_Handle_t g_menu;

/* RX group */
static int32_t _agc_val, _nb_val, _nr_val, _rit_val;
static int32_t _att_val, _sq_val, _zoom_val, _bw_val;
static int32_t _rxshift_val, _notch_val, _notchhz_val;
static int32_t _nblvl_val, _nrlvl_val, _bc_val;
static int32_t _cwdec_val;

/* RTTY group */
static int32_t _rttydec_val, _rttybaud_val, _rttyshift_val;

/* CW group */
static int32_t _cw_pitch_val, _cw_wpm_val, _keyer_val, _paddlerev_val;
static int32_t _sidetone_val, _bkin_val, _bkdelay_val, _cwrev_val, _cwfilter_val;

/* Audio group */
static int32_t _vol_val, _mic_val, _digi_val;
static int32_t _bass_val, _treble_val;

/* Tuning group */
static int32_t _step_val, _band_val, _mode_val, _marker_val;

/* TX group */
static int32_t _rfpwr_val, _tx_low_val, _tx_high_val;
static int32_t _vox_val, _voxgain_val, _voxdelay_val;

/* External PA group (PA bias/Idq live in Calibration → PA Bias, cal.c) */
static int32_t _alc_val, _extpa_val, _extpadly_val, _extpadrv_val;
static int32_t _rfagc_val;      /* RX -> RF AGC, synced via Menu_Set/GetRfAgc */
static int32_t _alcrange_val;   /* synced via Menu_Set/GetExtAlcRange, not LoadFromSDR */

/* ATU group — values mirror g_atu, refreshed on menu open (see Menu_Toggle)
 * and pushed back by the apply_atu_* callbacks, so the tuner settings stay
 * out of the already very wide Menu_LoadFromSDR parameter list. */
static int32_t _atuon_val, _atuauto_val, _atubyp_val;

/* System group */
static int32_t _fan_val;   /* mirrors Fan_IsEnabled(), refreshed on menu open like the ATU block */
static int32_t _spk_val;   /* mirrors CSDR_IsSpeakerAuto(), same scheme */
static int32_t _bl_val, _usb_val, _iq_stream_val, _tx_src_val;
static int32_t _clk_val;   /* seconds 0-86399, decomposed to HH:MM:SS for display */
static int32_t s_clk_ofs;  /* what the edit adds to the running clock, seconds   */
static int32_t _year_val, _month_val, _day_val;    /* of the running clock */
static int32_t _utcofs_val; /* Time Zone: RTC = UTC + offset (giờ, -12..+14) */

/* Misc */
static uint8_t s_pa_watts = 0U;

static const char *agc_strs[]   = { "SLOW", "FAST", "AUTO" };
static const char *onoff_strs[] = { "OFF",  "ON"   };
static const char *offauto_strs[] = { "OFF", "AUTO" };   /* Cooling Fan, Speaker */
static const char *nr_strs[]    = { "OFF", "NR1", "NR2" };
static const char *bc_strs[]    = { "OFF", "BC1", "BC2" };
static const char *keyer_strs[] = { "STRAIGHT", "IAMBIC-A", "IAMBIC-B" };
static const char *bkin_strs[]  = { "OFF", "SEMI", "FULL" };
static const char *step_strs[] = { "1Hz","10Hz","100Hz","1KHz","10KHz","100KHz" };
static const char *band_strs[] = { "160m","80m","60m","40m","30m",
                                    "20m","17m","15m","12m","10m" };
static const char *mode_strs[] = { "AM","FM","USB","LSB","CW","DIGU","DIGL" };
static const char *usb_strs[]       = { "Off","On" };
static const char *iq_stream_strs[] = { "IQ","Demod" };
static const char *tx_src_strs[]    = { "USB","MIC" };
static const char *zoom_strs[] = { "+/-24k","+/-12k","+/-6k","+/-3k" };
static const char *marker_strs[] = { "FIX", "TRACK" };
/* Keep in sync with k_ext_alc_range_mv[] (pa_protect.c) */
static const char *alc_range_strs[] = { "-4V", "-8V", "-12V" };
/* Keep in sync with g_rtty_baud_x100 / g_rtty_shift_hz (rtty_decode.c) */
static const char *rtty_baud_strs[]  = { "45.45", "50", "75" };
static const char *rtty_shift_strs[] = { "170", "425", "850" };

static MenuApplyFn s_apply_cb = NULL;
static MenuApplyFn s_reload_cb = NULL;
/* RF Power is edited in whole watts: an untouched value must give back the
 * exact percentage it came from (97 % of 20 W is not 19 W = 95 %). */
static int32_t s_rfpwr_ref = -1;
static uint8_t s_rfpct_ref = 100U;

/* The clock keeps running while it is edited: the row shows clock + offset and
 * the result is written once, when the edit ends — and only if it changed. */
static void clock_load(void)
{
  uint8_t h, mi, s;
  SDR_UI_GetClock(&h, &mi, &s);
  int32_t t = (int32_t)h * 3600 + (int32_t)mi * 60 + (int32_t)s + s_clk_ofs;
  _clk_val = ((t % 86400) + 86400) % 86400;
}

static void clock_commit(void)
{
  if (s_clk_ofs == 0) return;
  clock_load();
  uint32_t s = (uint32_t)_clk_val;
  SDR_UI_SetClock((uint8_t)(s / 3600U), (uint8_t)((s % 3600U) / 60U), (uint8_t)(s % 60U));
  s_clk_ofs = 0;
}

/* Ends the edit of the current item, whichever key did it. */
static void edit_done(Menu_Handle_t *m)
{
  MenuItem_t *it = Menu_CurrentItem(m);
  if (m->editing && it && it->type == MENU_TYPE_TIME) clock_commit();
  m->editing    = false;
  m->time_field = 0U;
}

static void apply_backlight(void)
{
  CSDR_SetBacklight((uint8_t)_bl_val);
}

static void date_load(void)
{
  int32_t day;
  (void)RTC_Clock_Read(&day);
  RTC_Clock_DateFromDay(day, &_year_val, &_month_val, &_day_val);
}

/* Any of the three: 31 in a shorter month becomes its last day */
static void apply_date(void)
{
  int32_t y = _year_val + _month_val / 12, m = _month_val % 12 + 1;      /* next month */
  int32_t len = RTC_Clock_DayFromDate(y, m, 1) - RTC_Clock_DayFromDate(_year_val, _month_val, 1);
  if (_day_val > len) _day_val = len;
  RTC_Clock_SetDate(RTC_Clock_DayFromDate(_year_val, _month_val, _day_val));
  date_load();
}

static void apply_utcofs(void)
{
  GPS_NMEA_SetUtcOffset(_utcofs_val);  /* câu RMC kế tiếp re-sync RTC */
}

/* Cooling fan: OFF for a fanless build.  PA thermal protection does not
 * depend on it. */
static void apply_fan(void)
{
  Fan_SetEnabled(_fan_val != 0);
}

/* Speaker: OFF for a line-in on the PHONE jack, which HP_DET cannot see. */
static void apply_spk(void)
{
  CSDR_SetSpeakerAuto(_spk_val != 0);
}

/* ATU: push straight into the tuner module.  ATU_SetEnabled/SetBypass move
 * relays: the first refuses while transmitting or mid-tune, the second waits
 * for RX, so these are safe to fire from the menu at any moment. */
static void apply_atu_on(void)
{
  ATU_SetEnabled(_atuon_val != 0);
  if (g_atu.enabled != (_atuon_val != 0)) SDR_UI_ShowMessage("TX: STOP TX FIRST");
  _atuon_val  = g_atu.enabled ? 1 : 0;
  _atubyp_val = g_atu.bypass ? 1 : 0;   /* disabling forces bypass */
}

static void apply_atu_auto(void)
{
  ATU_SetAuto(_atuauto_val != 0);
}

static void apply_atu_bypass(void)
{
  ATU_SetBypass(_atubyp_val != 0);
  _atubyp_val = g_atu.bypass ? 1 : 0;   /* refused in TX — show the truth */
}

/* About info strings */
static const char *about_ver_strs[]  = { FW_VERSION_STR };
static const char *about_date_strs[] = { FW_BUILD_DATE };
static char        s_mcut_txt[8]     = "--";
static const char *about_mcut_strs[] = { s_mcut_txt };
/* USER CODE END PV */

/* USER CODE BEGIN 0 */

/* ── Display order ─────────────────────────────────────────────────────
 * View order is decoupled from slot index: slots stay stable (MENU_IDX_*,
 * label dispatch in csdr_app.c), this table alone decides on-screen order.
 * Each group's items are listed in the order they should appear.  A slot
 * missing here is still shown (appended after the listed ones) so a new
 * item can never silently vanish — but add it here at its logical place. */
static const uint8_t s_view_order[] = {
  /* Root */
  2, 0, 1, 3, 4, 53, 66, 65, 5,           /* Tuning RX Audio TX CW RTTY FT8 SWR System */
  /* Tuning */
  26, 27, 25, 10, 56,                     /* Band Mode Step Span Marker */
  /* RX: filter/offset → gain → noise DSP (toggle + its level adjacent) */
  6, 63, 19, 7, 8, 78, 9,                 /* BW RXShift RIT AGC ATT RFAGC Squelch */
  11, 12, 13, 14, 15, 16, 17,             /* NR NRLvl NB NBLvl Notch NotchHz BeatCxl */
  /* Audio (RX listening) */
  20, 21, 22,                             /* Volume Bass Treble */
  /* TX: power → audio source/gain → TX passband → VOX */
  28, 54, 23, 24, 32, 33, 29, 30, 31,     /* RFPwr MicIn MicGain DigiDrive TXLow TXHigh VOX VOXGain VOXDelay */
  /* CW: decode → keying → break-in → receive/monitor */
  35, 37, 38, 43, 40, 41, 36, 39, 44, 42, /* Decode Speed Keyer PaddleRev BKIN BKDelay Pitch Sidetone Filter CWRev */
  /* RTTY */
  18, 60, 64,                             /* Decode Baud Shift */
  /* System: everyday → hardware → calibration → info → destructive last */
  83, 55, 45, 79, 46, 47, 76, 48, 49, 50, 67, 51, /* Callsign Clock Backlight Speaker USB USBStream Fan ExtPA ATU Calibration About FactoryReset */
  /* System → External PA */
  34, 57, 58, 59, 75,                     /* Enable KeyDelay DriveMax ALCInput ALCRange */
  /* System → ATU */
  52, 70, 71, 72, 73,
  /* System → Clock */
  61, 80, 81, 82, 62,                     /* SetTime Year Month Day TimeZone */
  /* System → About */
  68, 69, 77, 74,                         /* Version BuildDate MCUTemp Terms */
};

/* ── Rebuild view[] for current_group ── */
static void Menu_BuildView(Menu_Handle_t *m)
{
  bool listed[MENU_ITEM_COUNT] = { false };
  m->view_count = 0U;
  for (uint8_t k = 0U; k < (uint8_t)sizeof(s_view_order); k++) {
    uint8_t i = s_view_order[k];
    if (i >= m->item_count || listed[i]) continue;
    listed[i] = true;
    if (m->items[i].label == NULL) continue;  /* unassigned slot (memset hole) */
    if ((int8_t)m->items[i].parent == m->current_group)
      m->view[m->view_count++] = i;
  }
  for (uint8_t i = 0U; i < m->item_count; i++) {   /* safety: unlisted slots */
    if (listed[i] || m->items[i].label == NULL) continue;
    if ((int8_t)m->items[i].parent == m->current_group)
      m->view[m->view_count++] = i;
  }
  if (m->cursor >= m->view_count)
    m->cursor = (m->view_count > 0U) ? (uint8_t)(m->view_count - 1U) : 0U;
  m->scroll = 0U;
}

/* ── Push one scanline via FMC ── */
static void push_ln(uint16_t y)
{
  LCD_PushWindow(0U, y, (uint16_t)(LCD_W - 1U), y, LN, LCD_W);
}

/* ── Render one row from view[vi] ── */
static void render_item(Menu_Handle_t *m, uint8_t vi, uint16_t abs_y)
{
  uint8_t item_idx = m->view[vi];
  MenuItem_t *it   = &m->items[item_idx];
  bool sel         = (vi == m->cursor);
  bool is_group    = (it->type == MENU_TYPE_GROUP);

  /* Groups share the normal dark background and white text like every other
   * row; only the trailing " >" marks them. */
  uint16_t bg = sel ? MENU_SEL_COLOR : MENU_BG_COLOR;

  char val[24];
  if (is_group) {
    snprintf(val, sizeof(val), " >");
  } else if (it->type == MENU_TYPE_ACTION) {
    snprintf(val, sizeof(val), ">> RUN");
  } else if (it->type == MENU_TYPE_INFO) {
    snprintf(val, sizeof(val), "%s", (it->enum_strs && it->enum_strs[0]) ? it->enum_strs[0] : "");
  } else if (it->type == MENU_TYPE_INT) {
    snprintf(val, sizeof(val), "%ld%s",
             (long)*it->value_ptr, it->suffix ? it->suffix : "");
  } else if (it->type == MENU_TYPE_TIME) {
    uint32_t ts = (uint32_t)*it->value_ptr;
    snprintf(val, sizeof(val), "%02u:%02u:%02u",
             (unsigned)((ts / 3600U) % 24U),
             (unsigned)((ts % 3600U) / 60U),
             (unsigned)(ts % 60U));
  } else {
    int32_t vi2 = *it->value_ptr;
    if (vi2 < 0) vi2 = 0;
    if (vi2 >= (int32_t)it->enum_count) vi2 = (int32_t)it->enum_count - 1;
    snprintf(val, sizeof(val), "%s", it->enum_strs[vi2]);
  }

  /* Right-align value with MENU_PAD margin inside the right edge */
  uint16_t val_w = LCD_TextWidth(val, MFONT);
  uint16_t val_x = (uint16_t)(MENU_X + MENU_W - MENU_PAD - val_w);
  if (val_x < (uint16_t)(MENU_X + MENU_PAD)) val_x = (uint16_t)(MENU_X + MENU_PAD);

  /* Clip label so it does not overlap the value column (keep 8px gap) */
  char lbl_buf[32];
  {
    uint16_t lbl_end = (val_x > 8U) ? (uint16_t)(val_x - 8U) : 0U;
    uint16_t max_ch  = (lbl_end > (uint16_t)(MENU_X + MENU_PAD))
                     ? LCD_TextFit(it->label, MFONT,
                                   (uint16_t)(lbl_end - (uint16_t)(MENU_X + MENU_PAD)))
                     : 0U;
    if (max_ch > sizeof(lbl_buf) - 1U) max_ch = sizeof(lbl_buf) - 1U;
    size_t n = strlen(it->label);
    if (n > max_ch && max_ch >= 1U) n = max_ch;
    memcpy(lbl_buf, it->label, n);
    lbl_buf[n] = '\0';
  }

  uint16_t lbl_clr = MENU_FG_COLOR;
  const uint16_t txt_r0 = (uint16_t)((MENU_ITEM_H - 1U - MCH_H) / 2U);

  for (uint16_t fr = 0U; fr < (uint16_t)MENU_ITEM_H; fr++) {
    uint16_t *ln = LN;
    bool bot = (fr == (uint16_t)MENU_ITEM_H - 1U);   /* 1-px row separator */

    LCD_LineFill(ln, MENU_X, MENU_W, bot ? MENU_BORDER_COLOR : bg);

    if (!bot && fr >= txt_r0 && fr < txt_r0 + MCH_H) {
      uint16_t row = fr - txt_r0;
      (void)mtxt(ln, (uint16_t)(MENU_X + MENU_PAD), row, lbl_buf, lbl_clr, bg);
      if (it->type == MENU_TYPE_TIME && sel && m->editing) {
        /* Draw HH:MM:SS with active field in edit colour, others dimmed.
         * Same text as val, drawn piecewise with the running pen x. */
        uint32_t ts = (uint32_t)*it->value_ptr;
        uint16_t tx = val_x;
        char seg[3];
        for (uint8_t f = 0U; f < 3U; f++) {
          uint32_t fv = (f == 0U) ? (ts / 3600U) % 24U
                      : (f == 1U) ? (ts % 3600U) / 60U
                      :              ts % 60U;
          snprintf(seg, sizeof(seg), "%02u", (unsigned)fv);
          uint16_t col = (f == m->time_field) ? MENU_EDIT_COLOR : MENU_LBL_COLOR;
          tx = mtxt(ln, tx, row, seg, col, bg);
          if (f < 2U) tx = mtxt(ln, tx, row, ":", MENU_LBL_COLOR, bg);
        }
      } else {
        uint16_t vcol = (sel && m->editing) ? MENU_EDIT_COLOR : MENU_VAL_COLOR;
        (void)mtxt(ln, val_x, row, val, vcol, bg);
      }
    }

    push_ln((uint16_t)(abs_y + fr));
  }
}

/* ── Render blank rows (clear stale content) ── */
static void render_blank_rows(uint16_t abs_y, uint16_t rows)
{
  for (uint16_t fr = 0U; fr < rows; fr++) {
    uint16_t *ln = LN;
    LCD_LineFill(ln, 0U, LCD_W, MENU_BG_COLOR);
    push_ln((uint16_t)(abs_y + fr));
  }
}

/* ── Partial-redraw state: what is currently on the LCD ── */
static struct {
  bool    valid;
  int8_t  group;
  uint8_t scroll;
  uint8_t cursor;
  uint8_t view_count;
  bool    editing;
} s_rc;

/* Screen y of view row vi, or 0xFFFF when it is not on the current page */
static uint16_t row_y(const Menu_Handle_t *m, uint8_t vi)
{
  if (vi < m->scroll || vi >= m->view_count ||
      vi >= (uint8_t)(m->scroll + MENU_VISIBLE_ROWS)) return 0xFFFFU;
  return (uint16_t)(MENU_Y + MENU_HDR_H + (uint16_t)(vi - m->scroll) * MENU_ITEM_H);
}

/* Open/close: the menu owns the whole LCD while open, so every other UI zone
 * renderer is parked (SDR_UI_SetOverlayActive) and repainted on close. */
static void menu_set_open(Menu_Handle_t *m, bool open)
{
  m->open    = open;
  s_rc.valid = false;
  SDR_UI_SetOverlayActive(open);
}

/* USER CODE END 0 */

/* ════ Menu_Init ════ */
void Menu_Init(Menu_Handle_t *m)
{
  /* USER CODE BEGIN Menu_Init_0 */
  memset(m, 0, sizeof(*m));
  m->item_count    = MENU_ITEM_COUNT;
  m->current_group = -1;
  m->prev_group    = -1;

  /* ── Root groups (parent = -1) — appear in index order in root view ── */
  m->items[0] = (MenuItem_t){ "RX",    MENU_TYPE_GROUP,0,0,0,NULL,NULL,0U,NULL,NULL,-1 };
  m->items[1] = (MenuItem_t){ "Audio", MENU_TYPE_GROUP,0,0,0,NULL,NULL,0U,NULL,NULL,-1 };
  m->items[2] = (MenuItem_t){ "Tuning",MENU_TYPE_GROUP,0,0,0,NULL,NULL,0U,NULL,NULL,-1 };
  m->items[3] = (MenuItem_t){ "TX",    MENU_TYPE_GROUP,0,0,0,NULL,NULL,0U,NULL,NULL,-1 };
  m->items[4] = (MenuItem_t){ "CW",    MENU_TYPE_GROUP,0,0,0,NULL,NULL,0U,NULL,NULL,-1 };
  m->items[5] = (MenuItem_t){ "System",MENU_TYPE_GROUP,0,0,0,NULL,NULL,0U,NULL,NULL,-1 };

  /* ── RX group (parent = 0) ──────────────────────────────── */
  m->items[6]  = (MenuItem_t){ "BW",      MENU_TYPE_INT,  100,24000,100, &_bw_val,     NULL,      0U, NULL,"Hz",0 };
  m->items[7]  = (MenuItem_t){ "AGC",     MENU_TYPE_ENUM, 0,0,0,         &_agc_val,    agc_strs,  3U, NULL,NULL,0 };
  m->items[8]  = (MenuItem_t){ "ATT(dB)", MENU_TYPE_INT,  0, 31, 1,      &_att_val,    NULL,      0U, NULL,"dB",0 };
  m->items[78] = (MenuItem_t){ "RF AGC",  MENU_TYPE_ENUM, 0,0,0,         &_rfagc_val,  onoff_strs,2U, NULL,NULL,0 };
  m->items[9]  = (MenuItem_t){ "Squelch", MENU_TYPE_INT,  0,100, 1,      &_sq_val,     NULL,      0U, NULL,NULL,0 };
  m->items[10] = (MenuItem_t){ "Span",    MENU_TYPE_ENUM, 0,0,0,         &_zoom_val,   zoom_strs, 4U, NULL,NULL,2 };
  m->items[11] = (MenuItem_t){ "NR",      MENU_TYPE_ENUM, 0,0,0,         &_nr_val,     nr_strs,   3U, NULL,NULL,0 };
  m->items[12] = (MenuItem_t){ "NR Level",MENU_TYPE_INT,  0,100,5,       &_nrlvl_val,  NULL,      0U, NULL,NULL,0 };
  m->items[13] = (MenuItem_t){ "NB",      MENU_TYPE_ENUM, 0,0,0,         &_nb_val,     onoff_strs,2U, NULL,NULL,0 };
  m->items[14] = (MenuItem_t){ "NB Level",MENU_TYPE_INT,  0,100,5,       &_nblvl_val,  NULL,      0U, NULL,NULL,0 };
  m->items[15] = (MenuItem_t){ "Notch",   MENU_TYPE_ENUM, 0,0,0,         &_notch_val,  onoff_strs,2U, NULL,NULL,0 };
  m->items[16] = (MenuItem_t){ "Notch Hz",MENU_TYPE_INT,  100,4000,50,   &_notchhz_val,NULL,      0U, NULL,"Hz",0 };
  m->items[17] = (MenuItem_t){ "Beat Cxl",MENU_TYPE_ENUM, 0,0,0,         &_bc_val,     bc_strs,   3U, NULL,NULL,0 };
  /* Every slot 0..MENU_ITEM_COUNT-1 MUST be assigned: a hole is zero-filled
   * by the memset above (label=NULL, parent=0) and would surface as a ghost
   * item in the RX group whose render dereferences NULL → hard fault. */
  m->items[19] = (MenuItem_t){ "RIT(Hz)", MENU_TYPE_INT,  -9999,9999,1,  &_rit_val,    NULL,      0U, NULL,NULL,0 };
  m->items[63] = (MenuItem_t){ "RX Shift",MENU_TYPE_INT,  -2000,2000,50, &_rxshift_val,NULL,      0U, NULL,"Hz",0 };

  /* ── RTTY group (slot 53 root, children parent = 53) ─────────────── */
  m->items[53] = (MenuItem_t){ "RTTY",     MENU_TYPE_GROUP,0,0,0, NULL,NULL,0U,NULL,NULL,-1 };
  m->items[18] = (MenuItem_t){ "Decode",   MENU_TYPE_ENUM, 0,0,0, &_rttydec_val,  onoff_strs,     2U, NULL,NULL,53 };
  m->items[60] = (MenuItem_t){ "Baud",     MENU_TYPE_ENUM, 0,0,0, &_rttybaud_val, rtty_baud_strs, 3U, NULL,NULL,53 };
  m->items[64] = (MenuItem_t){ "Shift(Hz)",MENU_TYPE_ENUM, 0,0,0, &_rttyshift_val,rtty_shift_strs,3U, NULL,NULL,53 };

  /* ── Audio group (parent = 1) ───────────────────────────── */
  m->items[20] = (MenuItem_t){ "Volume",    MENU_TYPE_INT, 0,100,5, &_vol_val, NULL,0U,NULL,NULL,1 };
  m->items[21] = (MenuItem_t){ "Bass",      MENU_TYPE_INT, -10,10,1,&_bass_val,  NULL,0U,NULL,"dB",1 };
  m->items[22] = (MenuItem_t){ "Treble",    MENU_TYPE_INT, -10,10,1,&_treble_val,NULL,0U,NULL,"dB",1 };
  m->items[23] = (MenuItem_t){ "Mic Gain",  MENU_TYPE_INT, 0,100,1, &_mic_val, NULL,0U,NULL,NULL,3 };
  m->items[24] = (MenuItem_t){ "Digi Drive",MENU_TYPE_INT, 0,100,1, &_digi_val,NULL,0U,NULL,NULL,3 };
  m->items[54] = (MenuItem_t){ "Mic In",    MENU_TYPE_ENUM,0,0,0,    &_tx_src_val, tx_src_strs, 2U, NULL,NULL,3 };

  /* ── Tuning group (parent = 2) ──────────────────────────── */
  m->items[25] = (MenuItem_t){ "Step",MENU_TYPE_ENUM,0,0,0,&_step_val,step_strs,6U, NULL,NULL,2 };
  m->items[26] = (MenuItem_t){ "Band",MENU_TYPE_ENUM,0,0,0,&_band_val,band_strs,10U,NULL,NULL,2 };
  m->items[27] = (MenuItem_t){ "Mode",MENU_TYPE_ENUM,0,0,0,&_mode_val,mode_strs,7U, NULL,NULL,2 };
  m->items[56] = (MenuItem_t){ "Marker",MENU_TYPE_ENUM,0,0,0,&_marker_val,marker_strs,2U,NULL,NULL,2 };

  /* ── TX group (parent = 3) ──────────────────────────────── */
  m->items[28] = (MenuItem_t){ "RF Power", MENU_TYPE_INT,  5,100,5,    &_rfpwr_val,   NULL,      0U,NULL,"%", 3 };
  m->items[29] = (MenuItem_t){ "VOX",      MENU_TYPE_ENUM, 0,0,0,      &_vox_val,     onoff_strs,2U,NULL,NULL,3 };
  m->items[30] = (MenuItem_t){ "VOX Gain", MENU_TYPE_INT,  0,100,5,    &_voxgain_val, NULL,      0U,NULL,NULL,3 };
  m->items[31] = (MenuItem_t){ "VOX Delay",MENU_TYPE_INT,100,2000,100, &_voxdelay_val,NULL,      0U,NULL,"ms",3 };
  m->items[32] = (MenuItem_t){ "TX Low",   MENU_TYPE_INT, 100,500,50,  &_tx_low_val,  NULL,      0U,NULL,"Hz",3 };
  m->items[33] = (MenuItem_t){ "TX High",  MENU_TYPE_INT,2200,3500,100,&_tx_high_val, NULL,      0U,NULL,"Hz",3 };
  /* ── CW group (parent = 4) ──────────────────────────────── */
  m->items[35] = (MenuItem_t){ "CW Decode",MENU_TYPE_ENUM, 0,0,0,    &_cwdec_val,    onoff_strs,2U, NULL,NULL,4 };
  m->items[36] = (MenuItem_t){ "Pitch",    MENU_TYPE_INT,  300,900,50,&_cw_pitch_val, NULL,      0U, NULL,"Hz",4 };
  m->items[37] = (MenuItem_t){ "Speed",    MENU_TYPE_INT,  5,  40, 1, &_cw_wpm_val,  NULL,      0U, NULL,"WPM",4 };
  m->items[38] = (MenuItem_t){ "Keyer",    MENU_TYPE_ENUM, 0,0,0,    &_keyer_val,    keyer_strs,3U, NULL,NULL,4 };
  m->items[39] = (MenuItem_t){ "Sidetone", MENU_TYPE_INT,  0,100,5,  &_sidetone_val, NULL,      0U, NULL,"%", 4 };
  m->items[40] = (MenuItem_t){ "BK-IN",    MENU_TYPE_ENUM, 0,0,0,    &_bkin_val,     bkin_strs, 3U, NULL,NULL,4 };
  m->items[41] = (MenuItem_t){ "BK Delay", MENU_TYPE_INT,  50,2000,50,&_bkdelay_val, NULL,      0U, NULL,"ms",4 };
  m->items[42] = (MenuItem_t){ "CW Rev",   MENU_TYPE_ENUM, 0,0,0,    &_cwrev_val,    onoff_strs,2U, NULL,NULL,4 };
  m->items[43] = (MenuItem_t){ "Paddle Rev",MENU_TYPE_ENUM,0,0,0,    &_paddlerev_val,onoff_strs,2U, NULL,NULL,4 };
  m->items[44] = (MenuItem_t){ "Filter",   MENU_TYPE_INT,  50,500,50,&_cwfilter_val, NULL,      0U, NULL,"Hz",4 };

  /* ── System group (parent = 5) — high-impact / calibration-type settings
   *    live here (PA sub-group).  On-screen order: s_view_order[]. ─── */
  m->items[45] = (MenuItem_t){ "Backlight",   MENU_TYPE_INT,  10,100,10,&_bl_val,        NULL,          0U,apply_backlight,"%",5 };
  m->items[46] = (MenuItem_t){ "USB",         MENU_TYPE_ENUM,  0,0,0,   &_usb_val,       usb_strs,      2U,NULL,NULL,5 };
  m->items[47] = (MenuItem_t){ "USB Stream",  MENU_TYPE_ENUM,  0,0,0,   &_iq_stream_val, iq_stream_strs,2U,NULL,NULL,5 };
  m->items[76] = (MenuItem_t){ "Cooling Fan", MENU_TYPE_ENUM,  0,0,0,   &_fan_val,       offauto_strs,  2U,apply_fan,NULL,5 };
  m->items[79] = (MenuItem_t){ "Speaker",     MENU_TYPE_ENUM,  0,0,0,   &_spk_val,       offauto_strs,  2U,apply_spk,NULL,5 };
  m->items[48] = (MenuItem_t){ "External PA", MENU_TYPE_GROUP, 0,0,0,   NULL,NULL,           0U,NULL,NULL,5 };
  m->items[49] = (MenuItem_t){ "ATU",          MENU_TYPE_GROUP, 0,0,0,   NULL,NULL,           0U,NULL,NULL,5 };
  m->items[50] = (MenuItem_t){ "Calibration", MENU_TYPE_ACTION,0,0,0,   NULL,NULL,           0U,NULL,NULL,5 };
  m->items[51] = (MenuItem_t){ "Factory Reset",MENU_TYPE_ACTION,0,0,0,   NULL,NULL,           0U,NULL,NULL,5 };
  m->items[55] = (MenuItem_t){ "Clock",        MENU_TYPE_GROUP, 0,0,0,   NULL,NULL,           0U,NULL,NULL,5 };
  m->items[67] = (MenuItem_t){ "About",        MENU_TYPE_GROUP, 0,0,0,   NULL,NULL,           0U,NULL,NULL,5 };

  /* ── External PA sub-group (parent = 48, System → External PA) ──
   * Only the external-amplifier interface lives here.  Internal PA bias
   * (Bias Source / Bias 1-2 / Idq Target / PA Current Monitor / Bias
   * Calibration) is calibration → Calibration → PA Bias (cal.c).
   * On-screen order is s_view_order[]. */
  m->items[34] = (MenuItem_t){ "Enable",      MENU_TYPE_ENUM, 0,0,0,     &_extpa_val,   onoff_strs,2U,NULL,NULL,48 };
  m->items[57] = (MenuItem_t){ "Key Delay",   MENU_TYPE_INT,  0,50,5,    &_extpadly_val,NULL,      0U,NULL,"ms",48 };
  m->items[58] = (MenuItem_t){ "Drive Max",   MENU_TYPE_INT,  5,100,5,   &_extpadrv_val,NULL,      0U,NULL,"%", 48 };
  m->items[59] = (MenuItem_t){ "ALC Input",   MENU_TYPE_ENUM, 0,0,0,     &_alc_val,     onoff_strs,2U,NULL,NULL,48 };
  /* Amp ALC full-scale voltage (front-end R108 fixed at 51k → ADC FS −12.9 V);
   * pa_protect rescales threshold/max-cut to the selected range. */
  m->items[75] = (MenuItem_t){ "ALC Input Range",MENU_TYPE_ENUM,0,0,0,   &_alcrange_val,alc_range_strs,3U,NULL,NULL,48 };

  /* ── ATU sub-group (parent = 49, System → ATU) ──────────────
   * Slot 52 was freed by moving the About children up, so "Antenna Tuner"
   * heads the group (s_view_order[]).  The two ACTION items are dispatched by label
   * in csdr_handle_keys, like SWR Scan / FT8 / Terms & Disclaimer. */
  m->items[52] = (MenuItem_t){ "Antenna Tuner",   MENU_TYPE_ENUM, 0,0,0, &_atuon_val,  onoff_strs,2U,apply_atu_on,    NULL,49 };
  m->items[70] = (MenuItem_t){ "Auto Tune",       MENU_TYPE_ENUM, 0,0,0, &_atuauto_val,onoff_strs,2U,apply_atu_auto,  NULL,49 };
  m->items[71] = (MenuItem_t){ "Bypass",          MENU_TYPE_ENUM, 0,0,0, &_atubyp_val, onoff_strs,2U,apply_atu_bypass,NULL,49 };
  m->items[72] = (MenuItem_t){ "Tune Now",        MENU_TYPE_ACTION,0,0,0,NULL,NULL,           0U,NULL,NULL,49 };
  m->items[73] = (MenuItem_t){ "Clear ATU Memory",MENU_TYPE_ACTION,0,0,0,NULL,NULL,           0U,NULL,NULL,49 };

  /* ── Clock sub-group (parent = 55) ──────────────────────── */
  m->items[61] = (MenuItem_t){ "Set Time",  MENU_TYPE_TIME, 0,86399,1,&_clk_val,   NULL,0U,NULL,        NULL,55 };
  m->items[62] = (MenuItem_t){ "Time Zone", MENU_TYPE_INT,  -12,14,1, &_utcofs_val,NULL,0U,apply_utcofs,"h", 55 };
  m->items[80] = (MenuItem_t){ "Year",      MENU_TYPE_INT,  2026,2099,1,&_year_val, NULL,0U,apply_date,  NULL,55 };
  m->items[81] = (MenuItem_t){ "Month",     MENU_TYPE_INT,  1,12,1,   &_month_val, NULL,0U,apply_date,  NULL,55 };
  m->items[82] = (MenuItem_t){ "Day",       MENU_TYPE_INT,  1,31,1,   &_day_val,   NULL,0U,apply_date,  NULL,55 };

  /* Full-screen page, dispatched by label in csdr_handle_keys */
  m->items[83] = (MenuItem_t){ "Callsign & Grid",MENU_TYPE_ACTION,0,0,0,NULL,NULL,0U,NULL,NULL,5 };

  /* ── About sub-group (parent = 67) ──────────────────────── */
  m->items[68] = (MenuItem_t){ "Version",    MENU_TYPE_INFO,  0,0,0, NULL,about_ver_strs, 1U,NULL,NULL,67 };
  m->items[69] = (MenuItem_t){ "Build Date", MENU_TYPE_INFO,  0,0,0, NULL,about_date_strs,1U,NULL,NULL,67 };
  m->items[MENU_IDX_MCUTEMP] = (MenuItem_t){ "MCU Temp", MENU_TYPE_INFO, 0,0,0, NULL,about_mcut_strs,1U,NULL,NULL,67 };
  /* Dispatched by label in csdr_handle_keys, like SWR Scan / FT8 / Tune Now —
   * opens the full-screen Terms_ShowDisclaimer() viewer (see terms.c). */
  m->items[74] = (MenuItem_t){ "Terms & Disclaimer",MENU_TYPE_ACTION,0,0,0,NULL,NULL,0U,NULL,NULL,67 };

  /* ── Root actions (parent = -1) — position set by s_view_order[] ── */
  m->items[65] = (MenuItem_t){ "SWR Scan",  MENU_TYPE_ACTION,0,0,0, NULL,NULL,0U,NULL,NULL,-1 };
  m->items[66] = (MenuItem_t){ "FT8",       MENU_TYPE_ACTION,0,0,0, NULL,NULL,0U,NULL,NULL,-1 };

  Menu_BuildView(m);
  /* USER CODE END Menu_Init_0 */
}

/* ATU state is owned by atu.c, not by the settings blob — read it back so the
 * group always shows the live relay/enable state. */
static void menu_load_atu(void)
{
  _atuon_val   = g_atu.enabled   ? 1 : 0;
  _atuauto_val = g_atu.auto_tune ? 1 : 0;
  _atubyp_val  = g_atu.bypass    ? 1 : 0;
}

void Menu_SetReloadCb(MenuApplyFn fn) { s_reload_cb = fn; }

/* The apply callback writes ALL items back.  Bring them up to date before an
 * edit (CAT may have changed any of them since the menu opened) and after it
 * (the radio may have refused the edit, e.g. a mode change during TX). */
static void menu_refresh_values(void)
{
  if (s_reload_cb) s_reload_cb();
  menu_load_atu();
}

static void menu_apply(void)
{
  if (s_apply_cb) s_apply_cb();
  menu_refresh_values();
}

/* Values that do not come through the reload callback. */
static void menu_load_direct(void)
{
  s_clk_ofs   = 0;
  clock_load();
  date_load();
  _bl_val     = (int32_t)CSDR_GetBacklight();
  _utcofs_val = GPS_NMEA_GetUtcOffset();
  menu_load_atu();
  _fan_val    = Fan_IsEnabled() ? 1 : 0;
  _spk_val    = CSDR_IsSpeakerAuto() ? 1 : 0;
}

/* ════ Navigation ════ */
void Menu_Toggle(Menu_Handle_t *m)
{
  edit_done(m);
  menu_set_open(m, !m->open);
  m->current_group = -1;
  m->prev_group    = -1;
  if (m->open) {
    menu_load_direct();
    m->time_field = 0U;
  }
  Menu_BuildView(m);
  m->cursor = 0U;
  m->scroll = 0U;
  if (m->open) Menu_Render(m);
}

static void clamp_scroll(Menu_Handle_t *m)
{
  if (m->cursor < m->scroll) m->scroll = m->cursor;
  if (m->cursor >= m->scroll + MENU_VISIBLE_ROWS)
    m->scroll = (uint8_t)(m->cursor - MENU_VISIBLE_ROWS + 1U);
}

static void change_val(Menu_Handle_t *m, int32_t d)
{
  MenuItem_t *it = Menu_CurrentItem(m);
  if (!it) return;
  menu_refresh_values();
  if (it->type == MENU_TYPE_TIME) clock_load();
  int32_t v = *it->value_ptr;
  if (it->type == MENU_TYPE_INT) {
    v += d * it->step;
    if (v < it->min) v = it->min;
    if (v > it->max) v = it->max;
  } else if (it->type == MENU_TYPE_TIME) {
    int32_t hh = (int32_t)((v / 3600) % 24);
    int32_t mm = (int32_t)((v % 3600) / 60);
    int32_t ss = (int32_t)(v % 60);
    if (m->time_field == 0U)      { hh = (hh + d + 24) % 24; }
    else if (m->time_field == 1U) { mm = (mm + d + 60) % 60; }
    else                          { ss = (ss + d + 60) % 60; }
    s_clk_ofs += hh * 3600 + mm * 60 + ss - v;
    clock_load();
    return;
  } else {
    v += d;
    if (v < 0) v = (int32_t)it->enum_count - 1;
    if (v >= (int32_t)it->enum_count) v = 0;
  }
  *it->value_ptr = v;
  if (it->on_change) it->on_change();
  menu_apply();
}

void Menu_Up(Menu_Handle_t *m)
{
  if (!m->open) return;
  if (m->editing) change_val(m, +1);
  else { if (m->cursor > 0U) m->cursor--; clamp_scroll(m); }
  Menu_Render(m);
}

void Menu_Down(Menu_Handle_t *m)
{
  if (!m->open) return;
  if (m->editing) change_val(m, -1);
  else {
    if (m->cursor + 1U < m->view_count) m->cursor++;
    clamp_scroll(m);
  }
  Menu_Render(m);
}

void Menu_Select(Menu_Handle_t *m)
{
  if (!m->open) return;
  MenuItem_t *it = Menu_CurrentItem(m);
  if (!it) return;
  if (it->type == MENU_TYPE_GROUP) {
    uint8_t gidx     = m->view[m->cursor];
    m->prev_group    = m->current_group;
    m->current_group = (int8_t)gidx;
    m->editing = false;
    Menu_BuildView(m);
    m->cursor = 0U;
    m->scroll = 0U;
  } else if (it->type == MENU_TYPE_TIME) {
    if (!m->editing) {
      m->editing    = true;
      m->time_field = 0U;
    } else {
      m->time_field++;
      if (m->time_field >= 3U) edit_done(m);
    }
  } else if (it->type != MENU_TYPE_ACTION && it->type != MENU_TYPE_INFO) {
    m->editing = !m->editing;
    menu_refresh_values();
    if (!m->editing) menu_apply();
  }
  Menu_Render(m);
}

void Menu_Confirm(Menu_Handle_t *m)
{
  if (!m->open) return;
  edit_done(m);
  menu_refresh_values();
  menu_apply();
  Menu_Render(m);
}

void Menu_Back(Menu_Handle_t *m)
{
  if (!m->open) return;
  if (m->editing) {
    edit_done(m);
    Menu_Render(m);
  } else if (m->current_group >= 0) {
    int8_t was_group = m->current_group;
    m->current_group = m->prev_group;
    m->prev_group    = -1;
    m->editing = false;
    Menu_BuildView(m);
    for (uint8_t i = 0U; i < m->view_count; i++) {
      if ((int8_t)m->view[i] == was_group) { m->cursor = i; break; }
    }
    clamp_scroll(m);
    Menu_Render(m);
  } else {
    menu_set_open(m, false);
  }
}

void Menu_EncoderEdit(Menu_Handle_t *m, int32_t delta)
{
  if (!m->open) return;
  int32_t d = (delta > 0) ? 1 : (delta < 0) ? -1 : 0;
  if (m->editing) {
    change_val(m, d);
  } else {
    if (d > 0 && m->cursor + 1U < m->view_count) m->cursor++;
    else if (d < 0 && m->cursor > 0U) m->cursor--;
    clamp_scroll(m);
  }
  Menu_Render(m);
}

/* MCU die temperature text; true when it changed since the last call */
static bool mcut_text_update(void)
{
  char t[sizeof(s_mcut_txt)];
  if (g_analog.mcu_temp_valid) snprintf(t, sizeof(t), "%dC", (int)g_analog.mcu_temp_c);
  else                         snprintf(t, sizeof(t), "--");
  if (strcmp(t, s_mcut_txt) == 0) return false;
  memcpy(s_mcut_txt, t, sizeof(t));
  return true;
}

/* ════ Access from the PC (usb_flash_proto.c) ════
 * Same values, limits and apply path as the knob.  Main loop only. */
void Menu_RemoteLoad(Menu_Handle_t *m)
{
  menu_refresh_values();
  /* Open: these follow the screen (Menu_LiveRefresh compares the clock and the
   * temperature with what is drawn) and an edit of the clock may be going on. */
  if (m->open) return;
  menu_load_direct();
  (void)mcut_text_update();
}

int32_t Menu_RemoteValue(const Menu_Handle_t *m, uint8_t slot)
{
  if (slot >= m->item_count || m->items[slot].value_ptr == NULL) return 0;
  return *m->items[slot].value_ptr;
}

static bool remote_put(uint8_t *out, uint16_t max, uint16_t *n, const char *s)
{
  size_t len = (s != NULL) ? strlen(s) : 0U;
  if (*n + len + 1U > max) return false;
  if (len > 0U) memcpy(&out[*n], s, len);
  out[*n + len] = 0U;
  *n = (uint16_t)(*n + len + 1U);
  return true;
}

uint16_t Menu_RemoteInfo(const Menu_Handle_t *m, uint8_t slot, uint8_t *out, uint16_t max)
{
  if (slot >= m->item_count || max < 16U) return 0U;
  const MenuItem_t *it = &m->items[slot];
  if (it->label == NULL) return 0U;
  uint8_t rank = 0xFFU;
  for (uint8_t k = 0U; k < (uint8_t)sizeof(s_view_order); k++)
    if (s_view_order[k] == slot) { rank = k; break; }
  bool list = (it->type == MENU_TYPE_ENUM || it->type == MENU_TYPE_BOOL || it->type == MENU_TYPE_INFO);
  uint8_t cnt = (list && it->enum_strs != NULL) ? it->enum_count : 0U;
  const int32_t lim[3] = { it->min, it->max, it->step };
  uint16_t n = 0U;
  out[n++] = (uint8_t)it->type;
  out[n++] = (uint8_t)it->parent;
  out[n++] = rank;
  out[n++] = cnt;
  memcpy(&out[n], lim, sizeof(lim));
  n = (uint16_t)(n + sizeof(lim));
  if (!remote_put(out, max, &n, it->label) || !remote_put(out, max, &n, it->suffix)) return 0U;
  for (uint8_t i = 0U; i < cnt; i++)
    if (!remote_put(out, max, &n, it->enum_strs[i])) return 0U;
  return n;
}

bool Menu_RemoteSet(Menu_Handle_t *m, uint8_t slot, int32_t v)
{
  if (m->open || slot >= m->item_count) return false;
  MenuItem_t *it = &m->items[slot];
  if (it->value_ptr == NULL) return false;      /* group, action, info */
  Menu_RemoteLoad(m);                           /* also sets the limits for this mode */
  int32_t lo = 0, hi = (int32_t)it->enum_count - 1;
  if (it->type == MENU_TYPE_INT || it->type == MENU_TYPE_TIME) { lo = it->min; hi = it->max; }
  if (v < lo || v > hi) return false;
  if (it->type == MENU_TYPE_TIME) {
    SDR_UI_SetClock((uint8_t)(v / 3600), (uint8_t)((v % 3600) / 60), (uint8_t)(v % 60));
    clock_load();
    return true;
  }
  if (*it->value_ptr == v) return true;
  *it->value_ptr = v;
  if (it->on_change) it->on_change();
  menu_apply();
  return true;
}

/* Hint row: a status message of the radio if there is one (the strip it is
 * normally drawn on is covered), else what the keys do. */
static char s_hint_msg[48];         /* message on screen, "" = key hint */
static void render_hint(Menu_Handle_t *m)
{
  const uint16_t txt_hint = (uint16_t)((MENU_HINT_H - MCH_H) / 2U);
  const uint16_t hint_y   = (uint16_t)(LCD_H - MENU_HINT_H);
  const char *msg = SDR_UI_GetMessage();
  snprintf(s_hint_msg, sizeof(s_hint_msg), "%s", (msg != NULL) ? msg : "");
  const char *hint = (msg != NULL) ? s_hint_msg
                   : m->editing
                   ? "ENC=CHANGE  BTN/F4=DONE"
                   : (m->current_group >= 0)
                   ? "ENC=MOVE BTN=EDIT F4=BACK"
                   : "ENC=MOVE BTN=SEL  F4=EXIT";
  uint16_t fg = (msg != NULL) ? UI_STATUS_WARN : MENU_LBL_COLOR;
  char cnt[12];
  snprintf(cnt, sizeof(cnt), "%d/%d", m->cursor + 1, m->view_count);
  uint16_t cnt_w = LCD_TextWidth(cnt, MFONT);
  for (uint16_t fr = 0U; fr < MENU_HINT_H; fr++) {
    uint16_t *ln = LN;
    LCD_LineFill(ln, 0U, LCD_W, UI_BG);
    if (fr >= txt_hint && fr < txt_hint + MCH_H) {
      (void)mtxt(ln, (uint16_t)(MENU_X + MENU_PAD), fr - txt_hint, hint, fg, UI_BG);
      (void)mtxt(ln, (uint16_t)(MENU_X + MENU_W - MENU_PAD - cnt_w), fr - txt_hint,
                 cnt, MENU_LBL_COLOR, UI_BG);
    }
    push_ln((uint16_t)(hint_y + fr));
  }
}

static void render_slot_row(Menu_Handle_t *m, uint8_t slot)
{
  for (uint8_t vi = 0U; vi < m->view_count; vi++) {
    if (m->view[vi] != slot) continue;
    uint16_t y = row_y(m, vi);
    if (y != 0xFFFFU) render_item(m, vi, y);
    return;
  }
}

void Menu_LiveRefresh(Menu_Handle_t *m)
{
  if (!m->open || !s_rc.valid) return;
  if (mcut_text_update()) render_slot_row(m, MENU_IDX_MCUTEMP);
  int32_t t = _clk_val;
  clock_load();
  if (_clk_val != t) render_slot_row(m, MENU_IDX_SETTIME);
  const char *msg = SDR_UI_GetMessage();
  if (strcmp((msg != NULL) ? msg : "", s_hint_msg) != 0) render_hint(m);
}

/* ════ Menu_Render ════ */
void Menu_Render(Menu_Handle_t *m)
{
  /* USER CODE BEGIN Menu_Render_0 */
  if (!m->open) return;

  /* Full repaint only when the page itself changed; plain cursor moves and
   * value edits repaint just the affected rows + hint (≈ 2–3 ms instead of a
   * 480×320 push on every encoder detent). */
  bool full = !s_rc.valid
           || s_rc.group      != m->current_group
           || s_rc.scroll     != m->scroll
           || s_rc.view_count != m->view_count
           || s_rc.editing    != m->editing;

  const uint16_t txt_hdr  = (uint16_t)((MENU_HDR_H  - MCH_H) / 2U);
  const uint16_t items_y  = (uint16_t)(MENU_Y + MENU_HDR_H);
  const uint16_t items_h  = (uint16_t)(MENU_VISIBLE_ROWS * MENU_ITEM_H);
  const uint16_t hint_y   = (uint16_t)(LCD_H - MENU_HINT_H);

  if (full) {
    /* Header: title bar (group path) */
    char title[40];
    if (m->current_group >= 0) {
      const char *g = m->items[(uint8_t)m->current_group].label;
      if (m->prev_group >= 0)
        snprintf(title, sizeof(title), "%s > %s",
                 m->items[(uint8_t)m->prev_group].label, g);
      else
        snprintf(title, sizeof(title), "%s", g);
    } else {
      snprintf(title, sizeof(title), "MENU");
    }
    for (uint16_t fr = 0U; fr < MENU_HDR_H; fr++) {
      uint16_t *ln = LN;
      bool bot = (fr == MENU_HDR_H - 1U);
      LCD_LineFill(ln, MENU_X, MENU_W, bot ? MENU_BORDER_COLOR : MENU_HEADER_BG);
      if (!bot && fr >= txt_hdr && fr < txt_hdr + MCH_H) {
        uint16_t tw = LCD_TextWidth(title, MFONT);
        uint16_t tx = (tw < MENU_W) ? (uint16_t)(MENU_X + (MENU_W - tw) / 2U) : MENU_X;
        (void)mtxt(ln, tx, fr - txt_hdr, title, 0xFFFFU, MENU_HEADER_BG);
        if (m->editing)
          (void)mtxt(ln, (uint16_t)(MENU_X + MENU_W - MENU_PAD - LCD_TextWidth("EDIT", MFONT)),
                     fr - txt_hdr, "EDIT", 0xFFFFU, MENU_HEADER_BG);
      }
      push_ln((uint16_t)(MENU_Y + fr));
    }
    /* A full page takes ~10 ms, about what the SAI ping-pong can wait: without
     * a pump, opening the menu dropped audio blocks and starved the USB ring.
     * Safe here: push_ln is synchronous (no LCD DMA in flight) and every line
     * is rebuilt in LN after the pump. */
    CSDR_ProcessAudioPending();

    /* Items (+ blank filler for a short page / leftover pixels) */
    uint16_t y = items_y;
    for (uint8_t r = 0U; r < MENU_VISIBLE_ROWS; r++) {
      uint8_t vi = (uint8_t)(m->scroll + r);
      if (vi < m->view_count) render_item(m, vi, y);
      else                    render_blank_rows(y, MENU_ITEM_H);
      y += (uint16_t)MENU_ITEM_H;
      CSDR_ProcessAudioPending();
    }
    if (items_y + items_h < hint_y)
      render_blank_rows((uint16_t)(items_y + items_h),
                        (uint16_t)(hint_y - items_y - items_h));
  } else {
    if (s_rc.cursor != m->cursor) {
      uint16_t oy = row_y(m, s_rc.cursor);
      if (oy != 0xFFFFU) render_item(m, s_rc.cursor, oy);
    }
    uint16_t ny = row_y(m, m->cursor);
    if (ny != 0xFFFFU) render_item(m, m->cursor, ny);
  }

  render_hint(m);

  s_rc.valid      = true;
  s_rc.group      = m->current_group;
  s_rc.scroll     = m->scroll;
  s_rc.cursor     = m->cursor;
  s_rc.view_count = m->view_count;
  s_rc.editing    = m->editing;
  /* USER CODE END Menu_Render_0 */
}

/* ════ Load / Save SDR state ════ */
/* External ALC input range — kept out of the wide LoadFromSDR/SaveToSDR
 * parameter lists (same idea as the ATU block). */
void Menu_SetExtAlcRange(uint8_t range)
{
  _alcrange_val = (range <= 2U) ? (int32_t)range : 0;
}

uint8_t Menu_GetExtAlcRange(void)
{
  return (_alcrange_val >= 0 && _alcrange_val <= 2) ? (uint8_t)_alcrange_val : 0U;
}

void Menu_SetRfAgc(bool on) { _rfagc_val = on ? 1 : 0; }
bool Menu_GetRfAgc(void)    { return _rfagc_val != 0; }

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
                       MenuApplyFn apply_cb)
{
  /* USER CODE BEGIN Menu_LoadFromSDR_0 */
  static const uint32_t sv[6] = {1,10,100,1000,10000,100000};
  _agc_val  = (int32_t)(agc_speed <= 2U ? agc_speed : 1U);
  _nb_val   = nb  ? 1 : 0;
  _nblvl_val = (nb_level <= 100U) ? (int32_t)nb_level : 50;
  _nr_val   = (nr_mode <= 2U) ? (int32_t)nr_mode : 0;
  _nrlvl_val = (nr_level <= 100U) ? (int32_t)nr_level : 50;
  _bc_val   = (bc_mode <= 2U) ? (int32_t)bc_mode : 0;
  _rit_val  = (int32_t)rit;
  _rxshift_val = (int32_t)rx_shift_hz;
  _notch_val   = notch_on ? 1 : 0;
  _notchhz_val = (notch_hz >= 100 && notch_hz <= 4000) ? (int32_t)notch_hz : 1000;
  _vol_val  = (int32_t)vol;
  _bass_val   = (bass_db   >= -10 && bass_db   <= 10) ? (int32_t)bass_db   : 0;
  _treble_val = (treble_db >= -10 && treble_db <= 10) ? (int32_t)treble_db : 0;
  _mic_val  = (int32_t)mic_gain;
  _digi_val = (int32_t)digi_gain;
  _sq_val   = (int32_t)sq;
  _step_val = 2;
  for (uint8_t i = 0; i < 6U; i++) if (step == sv[i]) { _step_val = (int32_t)i; break; }
  _bw_val   = (bw_hz >= 50U && bw_hz <= 24000U) ? (int32_t)bw_hz : 3000;
  {   /* same limits as over CAT (cat_set_bw); in CW this is the CW filter */
    MenuItem_t *it = &m->items[MENU_IDX_BW];
    bool cw = (mode == (uint8_t)MODE_CW), am = (mode == (uint8_t)MODE_AM), fm = (mode == (uint8_t)MODE_FM);
    it->min  = cw ? 50  : am ? 1500 : fm ? 5000  : 100;
    it->max  = cw ? 500 : am ? 9000 : fm ? 15000 : 24000;
    it->step = cw ? 50  : 100;
  }
  _att_val  = (int32_t)att;
  _band_val = (int32_t)band;
  _mode_val = (int32_t)mode;
  _usb_val       = (int32_t)usb_mode;
  _iq_stream_val = usb_iq_stream ? 0 : 1;
  _tx_src_val    = (int32_t)(tx_src & 1U);
  _zoom_val      = (int32_t)zoom;
  _marker_val    = (marker_track != 0U) ? 1 : 0;
  _alc_val  = ext_alc ? 1 : 0;
  _extpa_val    = ext_pa ? 1 : 0;
  _extpadly_val = (ext_pa_delay_ms <= 50U) ? (int32_t)ext_pa_delay_ms : 25;
  _extpadrv_val = (ext_pa_max_drive >= 5U && ext_pa_max_drive <= 100U)
                  ? (int32_t)ext_pa_max_drive : 50;

  _tx_low_val  = (tx_audio_low_hz  >= 100U && tx_audio_low_hz  <= 500U)  ? (int32_t)tx_audio_low_hz  : 200;
  _tx_high_val = (tx_audio_high_hz >= 2200U && tx_audio_high_hz <= 3500U) ? (int32_t)tx_audio_high_hz : 2800;

  _vox_val      = vox_on ? 1 : 0;
  _voxgain_val  = (vox_gain  <= 100U) ? (int32_t)vox_gain  : 50;
  _voxdelay_val = (vox_delay >= 100U && vox_delay <= 2000U) ? (int32_t)vox_delay : 500;
  _cwdec_val    = cw_decode_on ? 1 : 0;
  _rttydec_val  = rtty_decode_on ? 1 : 0;
  _rttybaud_val  = (rtty_baud_idx  < 3U) ? (int32_t)rtty_baud_idx  : 0;
  _rttyshift_val = (rtty_shift_idx < 3U) ? (int32_t)rtty_shift_idx : 0;

  /* CW settings */
  _cw_pitch_val  = (cw_pitch_hz  >= 300U && cw_pitch_hz  <= 900U)  ? (int32_t)cw_pitch_hz  : 700;
  _cw_wpm_val    = (cw_wpm       >= 5U   && cw_wpm       <= 40U)   ? (int32_t)cw_wpm        : 20;
  _keyer_val     = (keyer_mode   <= 2U)                             ? (int32_t)keyer_mode    : 0;
  _paddlerev_val = paddle_reverse ? 1 : 0;
  _sidetone_val  = (sidetone_vol <= 100U)                           ? (int32_t)sidetone_vol  : 50;
  _bkin_val      = (cw_bkin      <= 2U)                             ? (int32_t)cw_bkin       : 0;
  _bkdelay_val   = (cw_bk_delay_ms >= 50U && cw_bk_delay_ms <= 2000U) ? (int32_t)cw_bk_delay_ms : 200;
  _cwrev_val     = cw_reverse ? 1 : 0;
  _cwfilter_val  = (cw_filter_hz >= 50U && cw_filter_hz <= 500U)   ? (int32_t)cw_filter_hz  : 500;

  /* RF Power: watts when a PA is configured, else percent.  Rounded to the
   * nearest both ways: with 45 W a watt is more than 2 %, and rounding down
   * twice gave the old value back on every step up. */
  s_pa_watts = pa_watts;
  if (rf_power_pct > 100U) rf_power_pct = 100U;
  {
    MenuItem_t *it = &m->items[MENU_IDX_RFPOWER];
    _rfpwr_val = (pa_watts > 0U) ? (int32_t)(((uint32_t)rf_power_pct * pa_watts + 50U) / 100U)
                                 : (int32_t)rf_power_pct;
    it->min    = 0;
    it->max    = (pa_watts > 0U) ? (int32_t)pa_watts : 100;
    it->step   = (pa_watts == 0U || pa_watts >= 50U) ? 5 : 1;
    it->suffix = (pa_watts > 0U) ? "W" : "%";
  }

  s_rfpwr_ref = _rfpwr_val;
  s_rfpct_ref = rf_power_pct;
  s_apply_cb = apply_cb;
  /* USER CODE END Menu_LoadFromSDR_0 */
}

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
                     int8_t *bass_db, int8_t *treble_db)
{
  /* USER CODE BEGIN Menu_SaveToSDR_0 */
  (void)m;
  static const uint32_t sv[6] = {1,10,100,1000,10000,100000};
  *agc_speed = (uint8_t)_agc_val;
  *nb        = (_nb_val   != 0);
  *nb_level  = (uint8_t)(_nblvl_val >= 0 && _nblvl_val <= 100 ? _nblvl_val : 50);
  *nr_mode   = (uint8_t)(_nr_val >= 0 && _nr_val <= 2 ? _nr_val : 0);
  *nr_level  = (uint8_t)(_nrlvl_val >= 0 && _nrlvl_val <= 100 ? _nrlvl_val : 50);
  *bc_mode   = (uint8_t)(_bc_val >= 0 && _bc_val <= 2 ? _bc_val : 0);
  *rit       = (int16_t)_rit_val;
  *rx_shift_hz = (int16_t)_rxshift_val;
  *notch_on    = (_notch_val != 0);
  *notch_hz    = (int16_t)_notchhz_val;
  *vox_on      = (_vox_val != 0);
  *vox_gain    = (uint8_t)(_voxgain_val  >= 0   && _voxgain_val  <= 100  ? _voxgain_val  : 50);
  *vox_delay   = (uint16_t)(_voxdelay_val >= 100 && _voxdelay_val <= 2000 ? _voxdelay_val : 500);
  *vol       = (uint8_t)_vol_val;
  *bass_db   = (int8_t)(_bass_val   >= -10 && _bass_val   <= 10 ? _bass_val   : 0);
  *treble_db = (int8_t)(_treble_val >= -10 && _treble_val <= 10 ? _treble_val : 0);
  *mic_gain  = (uint8_t)_mic_val;
  *digi_gain = (uint8_t)_digi_val;
  *sq        = (uint8_t)_sq_val;
  *step      = sv[(_step_val >= 0 && _step_val < 6) ? _step_val : 2];
  *bw_hz     = (uint32_t)(_bw_val >= 50 && _bw_val <= 24000 ? _bw_val : 3000);
  *att       = (uint8_t)_att_val;
  *band      = (uint8_t)_band_val;
  *mode      = (uint8_t)_mode_val;
  *usb_mode  = (uint8_t)_usb_val;
  *zoom      = (uint8_t)(_zoom_val >= 0 && _zoom_val < 4 ? _zoom_val : 0);
  *ext_alc   = (_alc_val != 0);
  *ext_pa           = (_extpa_val != 0);
  *ext_pa_delay_ms  = (uint8_t)(_extpadly_val >= 0 && _extpadly_val <= 50 ? _extpadly_val : 25);
  *ext_pa_max_drive = (uint8_t)(_extpadrv_val >= 5 && _extpadrv_val <= 100 ? _extpadrv_val : 50);
  if (_rfpwr_val == s_rfpwr_ref) {
    *rf_power = s_rfpct_ref;
  } else {
    uint32_t v   = (_rfpwr_val > 0) ? (uint32_t)_rfpwr_val : 0U;
    uint32_t pct = (s_pa_watts > 0U) ? (v * 100U + s_pa_watts / 2U) / s_pa_watts : v;
    *rf_power = (uint8_t)((pct > 100U) ? 100U : pct);
  }
  *tx_audio_low_hz  = (uint16_t)_tx_low_val;
  *tx_audio_high_hz = (uint16_t)_tx_high_val;
  *cw_decode_on     = (_cwdec_val != 0);
  *rtty_decode_on   = (_rttydec_val != 0);
  *rtty_baud_idx    = (uint8_t)(_rttybaud_val  >= 0 && _rttybaud_val  < 3 ? _rttybaud_val  : 0);
  *rtty_shift_idx   = (uint8_t)(_rttyshift_val >= 0 && _rttyshift_val < 3 ? _rttyshift_val : 0);
  *cw_pitch_hz      = (uint16_t)(_cw_pitch_val >= 300 && _cw_pitch_val <= 900 ? _cw_pitch_val : 700);
  *cw_wpm           = (uint8_t) (_cw_wpm_val   >= 5   && _cw_wpm_val   <= 40  ? _cw_wpm_val   : 20);
  *keyer_mode       = (uint8_t) (_keyer_val     >= 0   && _keyer_val    <= 2   ? _keyer_val    : 0);
  *paddle_reverse   = (_paddlerev_val != 0);
  *sidetone_vol     = (uint8_t) (_sidetone_val  >= 0   && _sidetone_val <= 100 ? _sidetone_val : 50);
  *cw_bkin          = (uint8_t) (_bkin_val      >= 0   && _bkin_val     <= 2   ? _bkin_val     : 0);
  *cw_bk_delay_ms   = (uint16_t)(_bkdelay_val   >= 50  && _bkdelay_val  <= 2000 ? _bkdelay_val : 200);
  *cw_reverse       = (_cwrev_val != 0);
  *cw_filter_hz     = (uint16_t)(_cwfilter_val  >= 50  && _cwfilter_val <= 500  ? _cwfilter_val : 500);
  *usb_iq_stream    = (_iq_stream_val == 0);
  *tx_src           = (uint8_t)(_tx_src_val != 0 ? 1U : 0U);
  *marker_track     = (uint8_t)(_marker_val != 0 ? 1U : 0U);
  /* USER CODE END Menu_SaveToSDR_0 */
}

/* USER CODE BEGIN 1 */
/* USER CODE END 1 */
