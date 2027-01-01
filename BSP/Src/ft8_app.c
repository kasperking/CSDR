/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    ft8_app.c
  * @brief   Full-screen FT8 monitor + beacon app (see ft8_app.h)
  *
  *  Keys (list view):  F1 station setup · F2 arm/disarm CQ beacon ·
  *                     F3 logbook · MENU/F4 exit.
  *  Keys (editor):     encoder = change char · ENC push = next position ·
  *                     F2 = position before · F1 save · MENU/F4 cancel.
  *  Keys (logbook):    encoder = scroll · F3/MENU/F4 back.
  *
  *  Beacon: transmits "CQ <call> <grid>" on every other 15 s slot (RX slots
  *  in between decode replies).  TX runs through CSDR_RequestTX → the full
  *  csdr_apply_tx chain, and the app loop keeps PA_Protect_Update /
  *  Analog_Update / Fan_Update alive (CSDR_Loop is not running while the
  *  app owns the radio); TX aborts the moment PA protection disallows it.
  ******************************************************************************
  */
/* USER CODE END Header */

#include "ft8_app.h"
#include "ft8_mode.h"
#include "csdr_app.h"
#include "sdr_ui.h"
#include "encoder.h"
#include "input_scan.h"
#include "gps_nmea.h"
#include "runtime_diag.h"
#include "pa_protect.h"
#include "pa_overcurrent.h"
#include "fsdr_analog.h"
#include "logbook.h"
#include "rtc_clock.h"

#include <string.h>
#include <stdio.h>
#include <stdlib.h>

/* ── Layout ───────────────────────────────────────────────────────────────
 * Header (22 px) / decode list (18 px per row) / footer (20 px); text is
 * anti-aliased DejaVu Sans Mono Bold (AA_MonoMed, fixed 10-px columns →
 * 47 cols at x=2; strings below were budgeted for 39, so they all fit).
 * Monospace keeps the decode-list columns and the editor caret aligned.
 * Sized from LCD_W/LCD_H (480×320: 1 column-header + 14 decode rows). */
#define APP_HDR_H   22U
#define APP_FTR_H   20U
#define APP_ROW_H   18U
#define APP_LIST_Y  (APP_HDR_H + 2U)
#define APP_ROWS    ((uint16_t)((LCD_H - APP_LIST_Y - APP_FTR_H) / APP_ROW_H))
#define APP_FTR_Y   ((uint16_t)(LCD_H - APP_FTR_H))

#define APP_BG      UI_BG
#define APP_HDR_BG  0x0843U   /* dark blue-gray (same family as menu)       */
#define APP_TX_BG   0xF800U   /* red header while transmitting              */
#define APP_HDR_FG  0x07FFU   /* cyan                                       */
#define APP_TXT     0xFFFFU   /* white — normal decode line                 */
#define APP_CQ      0xFFE0U   /* yellow — lines starting with "CQ "         */
#define APP_DIM     UI_STATUS_LBL

/* ── Decode history — persists across app sessions (static) ─────────────── */
#define APP_HIST 40U
static FT8_Decode_t s_hist[APP_HIST];
static uint16_t   s_hist_len;   /* entries stored, saturates at APP_HIST    */
static uint16_t   s_hist_wr;    /* ring write index                         */
static uint32_t   s_total_dec;  /* lifetime decode counter (footer)         */

/* ── App state ───────────────────────────────────────────────────────────── */
typedef enum { APP_VIEW_LIST = 0, APP_VIEW_EDIT, APP_VIEW_LOG } app_view_t;

#define EDIT_CALL_LEN 11U
#define EDIT_GRID_LEN 4U
#define EDIT_LEN      (EDIT_CALL_LEN + EDIT_GRID_LEN)

static app_view_t s_view;
static bool       s_station_page;         /* FT8_App_Station: only the editor */
static char       s_edit[EDIT_LEN + 1U];  /* positions 0-10 call, 11-14 grid */
static uint8_t    s_cursor;
static bool       s_beacon_arm;
static bool       s_tx_active;
static bool       s_cq_odd;               /* slot parity the CQ goes out in  */
static bool       s_slot_used;            /* this slot's transmission is done */
static char       s_cq_msg[32];           /* packed again before each CQ TX  */
static char       s_notice[40];
static uint32_t   s_notice_until;

/* A transmission may still join its slot this late: the decode of the slot
 * before can run over the boundary, and 0.5 s of 12.64 s lost still decodes. */
#define APP_TX_LATE_MS 1000

/* List selection (encoder): offset from the newest entry, 0 = newest.  The list
 * scrolls through the whole history; s_view_off is the entry on its last row.
 * While the operator is choosing, new lines do not move the selection. */
#define APP_SEL_HOLD_MS 30000U
static uint16_t   s_sel_off;
static uint16_t   s_view_off;
static uint32_t   s_sel_ms;
static bool       s_sel_hold;

/* ── QSO auto-sequencer (Phase 3) ─────────────────────────────────────────
 * Reactive machine keyed on the peer's last message to us:
 *   grid → send report · report → send R-report · R-report → send RR73 ·
 *   RRR/RR73 → send 73 · 73 → complete.  Each response goes out in a slot of
 *   the parity the peer does not use (taken from the decode being answered:
 *   the line picked from the list can be any number of slots old).  The current
 *   message is repeated while the peer stays silent in its own slots,
 *   QSO_MAX_RETRY of them → timeout.  A decode addressed to us while the CQ
 *   beacon is armed starts a QSO automatically. */
#define QSO_MAX_RETRY 4U
static bool    s_qso_active;
static bool    s_qso_tx_due;         /* transmit s_qso_msg in our next slot */
static bool    s_qso_tx_odd;         /* parity of our slots                 */
static bool    s_qso_done_after_tx;  /* current message is the QSO closer   */
static uint8_t s_qso_retries;
static int8_t  s_qso_rpt;            /* their signal SNR as measured by us  */
static char    s_qso_peer[14];
static char    s_qso_msg[40];

/* ── Log entry of the running QSO ─────────────────────────────────────────
 * Filled in as the messages come and written when the QSO is complete, with
 * both reports known.  Calling the same station again within APP_LOG_SAME_S on
 * the same frequency goes on with it: a repeated R-report is not a new contact. */
#define APP_LOG_SAME_S 600U
static LogRecord_t s_log;
static bool        s_log_sent, s_log_rcvd;    /* reports known                */
static bool        s_log_done;                /* already in the logbook       */
static uint32_t    s_log_lost;                /* LogBook_Lost() when last seen */
static uint32_t    s_log_tick;                /* last message of this QSO     */

/* Logbook view: entry on the first row, 0 = newest; drawn up to record s_log_next */
static uint32_t    s_log_top, s_log_next;
static bool        s_log_redraw;

static const char s_charset[] = " 0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ/";
#define CHARSET_LEN (sizeof(s_charset) - 1U)

/* Full-screen clear on entry: the header/list/footer grid leaves 1-2 px
 * seams (rows 14-15, above the footer) that would otherwise keep stale
 * SDR-UI pixels (spectrum/waterfall) forever.  Line-by-line with periodic
 * audio pumps instead of one blocking LCD_Clear. */
static void app_clear_screen(void)
{
  uint16_t *ln = LCD_GetLineBuf();
  for (uint16_t y = 0U; y < LCD_H; y++) {
    LCD_LineFill(ln, 0U, LCD_W, APP_BG);
    LCD_PushWindow(0U, y, (uint16_t)(LCD_W - 1U), y, ln, LCD_W);
    if ((y & 15U) == 0U) CSDR_ProcessAudioPending();
  }
}

/* ── Row renderer: one APP_ROW_H-pixel text row, full width ──────────────── */
static void app_row_render(uint16_t y, const char *text, uint16_t fg, uint16_t bg)
{
  uint16_t *ln = LCD_GetLineBuf();
  for (uint16_t fr = 0U; fr < APP_ROW_H; fr++) {
    LCD_LineFill(ln, 0U, LCD_W, bg);
    if (fr >= 1U && (fr - 1U) < AA_MonoMed.height && text[0] != '\0')
      (void)LCD_LineText(ln, 2U, (uint16_t)(fr - 1U), text, &AA_MonoMed, fg, bg);
    LCD_PushWindow(0U, (uint16_t)(y + fr), (uint16_t)(LCD_W - 1U),
                   (uint16_t)(y + fr), ln, LCD_W);
  }
}

static void app_draw_header(const FT8_Status_t *st)
{
  static const char *state_str[5] = { "IDLE", "WAIT", "CAPT", "SRCH", "DEC " };
  char line[64];
  uint32_t f = g_sdr.freq_hz;
  uint16_t bg = s_tx_active ? APP_TX_BG : APP_HDR_BG;
  uint16_t fg = s_tx_active ? 0xFFFFU : APP_HDR_FG;
  if (s_station_page) {
    snprintf(line, sizeof(line), "CALLSIGN & GRID");
  } else if (!st->init_ok) {
    snprintf(line, sizeof(line), "FT8 INIT FAIL (fft mem)");
  } else {
    char tag[20] = "";
    if (s_qso_active)      snprintf(tag, sizeof(tag), "  >%s", s_qso_peer);
    else if (s_beacon_arm) snprintf(tag, sizeof(tag), "  CQ*");
    snprintf(line, sizeof(line), "FT8 %lu.%03lu.%03lu  %s %02lds%s",
             (unsigned long)(f / 1000000UL),
             (unsigned long)((f / 1000UL) % 1000UL),
             (unsigned long)(f % 1000UL),
             s_tx_active ? "TX  "
                         : state_str[(st->state <= FT8_STATE_DECODE) ? st->state : 0],
             (long)(FT8_GetCycleMs() / 1000),
             tag);
  }
  uint16_t *ln = LCD_GetLineBuf();
  for (uint16_t fr = 0U; fr < APP_HDR_H; fr++) {
    LCD_LineFill(ln, 0U, LCD_W, bg);
    if (fr >= 3U && (fr - 3U) < AA_MonoMed.height)
      (void)LCD_LineText(ln, 2U, (uint16_t)(fr - 3U), line, &AA_MonoMed, fg, bg);
    LCD_PushWindow(0U, fr, (uint16_t)(LCD_W - 1U), fr, ln, LCD_W);
  }
}

static void app_draw_footer(const FT8_Status_t *st)
{
  char line[80];
  /* Wrap-safe remaining-time check (signed difference), not a raw compare */
  if (s_notice[0] != '\0' && (int32_t)(s_notice_until - HAL_GetTick()) > 0) {
    snprintf(line, sizeof(line), "%s", s_notice);
  } else if (s_view == APP_VIEW_EDIT) {
    line[0] = '\0';
  } else if (s_view == APP_VIEW_LOG) {
    uint32_t first, next;
    LogBook_Range(&first, &next);
    snprintf(line, sizeof(line), "%lu CONTACTS  ENC:SCROLL  F3:BACK", (unsigned long)(next - first));
  } else {
    /* Diagnostic chain readout: blk → tap+STFT · cand/top → Costas sync ·
     * dec → LDPC+CRC · dt → slot-phase correction */
    int dt = (int)st->dt_offset_ms;
    int dta = (dt < 0) ? -dt : dt;
    /* 47 columns: blk/top dropped, cand kept short */
    snprintf(line, sizeof(line), "F1:CALL F2:CQ F3:LOG c%u d%u/%lu dt%c%d.%02u",
             (unsigned)st->num_cand,
             (unsigned)st->num_dec, (unsigned long)s_total_dec,
             (dt < 0) ? '-' : '+', dta / 1000, (unsigned)((dta % 1000) / 10));
  }
  app_row_render(APP_FTR_Y, line, APP_DIM, APP_BG);
  /* fill the leftover rows below the text row, if any */
  uint16_t *ln = LCD_GetLineBuf();
  for (uint16_t y = (uint16_t)(APP_FTR_Y + APP_ROW_H); y < LCD_H; y++) {
    LCD_LineFill(ln, 0U, LCD_W, APP_BG);
    LCD_PushWindow(0U, y, (uint16_t)(LCD_W - 1U), y, ln, LCD_W);
  }
}

static void app_notice(const char *text)
{
  snprintf(s_notice, sizeof(s_notice), "%s", text);
  s_notice_until = HAL_GetTick() + 2500U;
}

/* History entry at "offset from newest" (0 = latest); NULL when empty */
static const FT8_Decode_t *app_hist_at(uint16_t off)
{
  if (s_hist_len == 0U || off >= s_hist_len) return NULL;
  return &s_hist[(uint16_t)((s_hist_wr + APP_HIST - 1U - off) % APP_HIST)];
}

/* Redraw the whole list (newest at the bottom) under a fixed column-header
 * row.  Pumps the audio ring between rows so a full redraw never stalls the
 * DSP pipeline. */
#define APP_DATA_ROWS ((uint16_t)(APP_ROWS - 1U))   /* row 0 = column header */

static void app_draw_list(void)
{
  /* Column marker — aligned with the "%02u%02u%02u %+03d %4u %s" data
   * format below (TIME cols 0-5, dB 7-9, FREQ 11-14, MSG 16+).  The DT column
   * was dropped for the old 39-col font; the slot dt is in the footer. */
  app_row_render(APP_LIST_Y, "TIME    dB FREQ MESSAGE", APP_HDR_FG, APP_BG);
  CSDR_ProcessAudioPending();

  uint16_t n = (s_hist_len < APP_DATA_ROWS) ? s_hist_len : APP_DATA_ROWS;
  if (s_sel_off >= s_hist_len)
    s_sel_off = (s_hist_len > 0U) ? (uint16_t)(s_hist_len - 1U) : 0U;
  /* Scroll just enough to keep the selected line in view */
  if (s_view_off > s_sel_off) s_view_off = s_sel_off;
  if (s_sel_off >= (uint16_t)(s_view_off + APP_DATA_ROWS))
    s_view_off = (uint16_t)(s_sel_off - APP_DATA_ROWS + 1U);
  if (s_view_off > (uint16_t)(s_hist_len - n)) s_view_off = (uint16_t)(s_hist_len - n);
  for (uint16_t r = 0U; r < APP_DATA_ROWS; r++) {
    char     line[64] = "";
    uint16_t fg = APP_TXT;
    uint16_t bg = APP_BG;
    /* bottom-align: row (APP_DATA_ROWS-n) .. APP_DATA_ROWS-1 hold the n entries */
    if (r >= (uint16_t)(APP_DATA_ROWS - n)) {
      uint16_t k   = (uint16_t)(r - (APP_DATA_ROWS - n));       /* 0..n-1   */
      uint16_t off = (uint16_t)(s_view_off + n - 1U - k);       /* 0 = newest */
      const FT8_Decode_t *h = app_hist_at(off);
      snprintf(line, sizeof(line), "%02u%02u%02u %+03d %4u %s",
               (unsigned)h->hh, (unsigned)h->mm, (unsigned)h->ss,
               (int)h->snr_db,
               (unsigned)h->freq_hz, h->text);
      if (strncmp(h->text, "CQ ", 3U) == 0) fg = APP_CQ;
      /* selection bar: inverse video (bright cyan bg, black text) so it
       * stands out against the black list background */
      if (off == s_sel_off) {
        bg = APP_HDR_FG;    /* bright cyan */
        fg = 0x0000U;
      }
    }
    app_row_render((uint16_t)(APP_LIST_Y + (1U + r) * APP_ROW_H), line, fg, bg);
    CSDR_ProcessAudioPending();
  }
}

static void app_hist_append(const FT8_Status_t *st)
{
  uint16_t added = 0U;
  for (uint8_t i = 0U; i < st->num_dec; i++) {
    const FT8_Decode_t *d = FT8_GetDecode(i);
    if (d == NULL) break;
    s_hist[s_hist_wr] = *d;
    s_hist_wr = (uint16_t)((s_hist_wr + 1U) % APP_HIST);
    if (s_hist_len < APP_HIST) s_hist_len++;
    s_total_dec++;
    added++;
  }
  if (s_sel_hold && (HAL_GetTick() - s_sel_ms) < APP_SEL_HOLD_MS) {
    s_sel_off  = (uint16_t)(s_sel_off + added);    /* same line; the draw clamps */
    s_view_off = (uint16_t)(s_view_off + added);
  } else {
    s_sel_hold = false;                            /* follow the newest entry */
    s_sel_off  = 0U;
    s_view_off = 0U;
  }
}

/* ── QSO auto-sequencer helpers ──────────────────────────────────────────── */

/* Split a decoded message into up to 3 tokens; strips <> around hashed calls */
static uint8_t app_split(const char *text, char tok[3][14])
{
  uint8_t n = 0U, len = 0U;
  for (uint8_t i = 0U; i < 3U; i++) tok[i][0] = '\0';
  for (const char *p = text; n < 3U; p++) {
    char c = *p;
    if (c == ' ' || c == '\0') {
      if (len > 0U) { tok[n][len] = '\0'; n++; len = 0U; }
      if (c == '\0') break;
    } else if (len < 13U) {
      if (c != '<' && c != '>') tok[n][len++] = c;
    }
  }
  return n;
}

/* ── Logbook ─────────────────────────────────────────────────────────────── */
static void app_log_begin(const char *peer)
{
  uint32_t hz  = CSDR_TxCarrierHz() + FT8_TX_F0_HZ;
  uint32_t now = HAL_GetTick();
  bool same = strncmp(s_log.call, peer, sizeof(s_log.call)) == 0 && s_log.freq_hz == hz
           && (now - s_log_tick) < APP_LOG_SAME_S * 1000U;
  s_log_tick = now;
  if (same) return;
  memset(&s_log, 0, sizeof(s_log));
  memcpy(s_log.call, peer, strnlen(peer, sizeof(s_log.call)));
  s_log.freq_hz = hz;
  s_log.t_on    = LogBook_Now();
  s_log_sent = s_log_rcvd = s_log_done = false;
}

/* The sender's grid, if the message ends with one ("RR73" looks like one) */
static void app_log_grid(const char *text)
{
  const char *last = strrchr(text, ' ');
  if (last != NULL && FT8_GridOk(last + 1) && strcmp(last + 1, "RR73") != 0)
    memcpy(s_log.grid, last + 1, sizeof(s_log.grid));
}

static void app_log_finish(void)
{
  if (s_log_done) { app_notice("QSO COMPLETE"); return; }
  if (!s_log_sent || !s_log_rcvd) { app_notice("QSO COMPLETE, NO REPORT: NOT LOGGED"); return; }
  s_log.t_off = LogBook_Now();
  memcpy(s_log.my_call, g_sdr.ft8_call, sizeof(s_log.my_call));
  memcpy(s_log.my_grid, g_sdr.ft8_grid, sizeof(s_log.my_grid));
  if (!LogBook_Add(&s_log)) { app_notice("QSO COMPLETE, LOG WRITE FAILED"); return; }
  s_log_done = true;
  app_notice(RTC_Clock_DateIsSet() ? "QSO COMPLETE, LOGGED" : "QSO COMPLETE, LOGGED WITHOUT DATE");
}

static void app_log_draw(void)
{
  uint32_t first, next;
  LogBook_Range(&first, &next);
  uint32_t n = next - first;
  s_log_next   = next;
  s_log_redraw = false;
  uint32_t max = (n > APP_DATA_ROWS) ? (n - APP_DATA_ROWS) : 0U;
  if (s_log_top > max) s_log_top = max;

  app_row_render(APP_LIST_Y, "DATE       UTC  CALL        GRID SNT RCV MHz", APP_HDR_FG, APP_BG);
  for (uint32_t r = 0U; r < APP_DATA_ROWS; r++) {
    char     line[64] = "";
    uint16_t fg = APP_TXT;
    if (s_log_top + r < n) {
      LogRecord_t e;
      uint32_t seq = next - 1U - s_log_top - r;
      if (LogBook_Read(seq, &e)) {
        char     date[12] = "----------";
        uint32_t sod = e.t_on % 86400U;
        if (e.t_on >= LOGBOOK_NO_DATE_S) {
          int32_t y, m, d;
          RTC_Clock_DateFromDay((int32_t)(e.t_on / 86400U), &y, &m, &d);
          snprintf(date, sizeof(date), "%04u-%02u-%02u", (unsigned)y % 10000U,
                   (unsigned)m % 100U, (unsigned)d % 100U);
        }
        snprintf(line, sizeof(line), "%s %02u%02u %-11.12s %-4.4s %+03d %+03d %lu.%03lu", date,
                 (unsigned)(sod / 3600U), (unsigned)(sod / 60U % 60U), e.call, e.grid,
                 (int)e.rpt_sent, (int)e.rpt_rcvd,
                 (unsigned long)(e.freq_hz / 1000000U), (unsigned long)(e.freq_hz / 1000U % 1000U));
      } else {
        snprintf(line, sizeof(line), "(damaged entry)");
        fg = APP_DIM;
      }
    } else if (n == 0U && r == 1U) {
      snprintf(line, sizeof(line), "%s", LogBook_Capacity() ? "THE LOGBOOK IS EMPTY" : "NO FLASH FOR A LOGBOOK");
      fg = APP_DIM;
    }
    app_row_render((uint16_t)(APP_LIST_Y + (1U + r) * APP_ROW_H), line, fg, APP_BG);
    CSDR_ProcessAudioPending();
  }
}

/* Our own callsign and grid, checked before anything is sent */
static bool app_station_ok(void)
{
  if (g_sdr.ft8_call[0] == '\0' || g_sdr.ft8_grid[0] == '\0') {
    app_notice("SET CALL+GRID FIRST (F1)");
    return false;
  }
  if (!FT8_CallsignOk(g_sdr.ft8_call) || !FT8_GridOk(g_sdr.ft8_grid)) {
    app_notice("BAD CALL/GRID - CHECK F1");
    return false;
  }
  return true;
}

/* Build our response to the peer's field x ("" = none yet → we call with
 * grid).  Returns true when a transmission is due; false = QSO ended. */
static bool app_qso_respond(const char *x)
{
  int rpt = s_qso_rpt;
  if (rpt < -30) rpt = -30;
  if (rpt >  30) rpt =  30;
  s_qso_done_after_tx = false;

  if (x[0] == 'R' && (x[1] == '-' || x[1] == '+')) {
    s_log.rpt_rcvd = (int8_t)atoi(&x[1]);
    s_log_rcvd     = true;
    snprintf(s_qso_msg, sizeof(s_qso_msg), "%s %s RR73", s_qso_peer, g_sdr.ft8_call);
    s_qso_done_after_tx = true;
  } else if (strcmp(x, "RRR") == 0 || strcmp(x, "RR73") == 0) {
    snprintf(s_qso_msg, sizeof(s_qso_msg), "%s %s 73", s_qso_peer, g_sdr.ft8_call);
    s_qso_done_after_tx = true;
  } else if (strcmp(x, "73") == 0) {
    s_qso_active = false;
    app_log_finish();
    return false;
  } else if (x[0] == '-' || x[0] == '+') {           /* their report to us */
    s_log.rpt_rcvd = (int8_t)atoi(x);
    s_log_rcvd     = true;
    s_log.rpt_sent = (int8_t)rpt;
    s_log_sent     = true;
    snprintf(s_qso_msg, sizeof(s_qso_msg), "%s %s R%+03d", s_qso_peer, g_sdr.ft8_call, rpt);
  } else {                                            /* grid / unknown     */
    s_log.rpt_sent = (int8_t)rpt;
    s_log_sent     = true;
    snprintf(s_qso_msg, sizeof(s_qso_msg), "%s %s %+03d", s_qso_peer, g_sdr.ft8_call, rpt);
  }
  return true;
}

/* Start a QSO from a decoded line (list selection or auto-answer to our CQ) */
static void app_qso_start(const FT8_Decode_t *d)
{
  if (!app_station_ok()) return;
  char tok[3][14];
  uint8_t n = app_split(d->text, tok);
  if (n < 2U) { app_notice("CANT PARSE MSG"); return; }
  const char *peer = tok[1];
  /* "CQ CALL GRID", "CQ DX CALL GRID" or "CQ 290 CALL GRID" */
  if (strcmp(tok[0], "CQ") == 0 && !FT8_CallsignOk(peer)) peer = tok[2];
  if (!FT8_CallsignOk(peer)) {
    bool unknown = strcmp(tok[1], "...") == 0 || strcmp(tok[2], "...") == 0;
    app_notice(unknown ? "CALLSIGN NOT KNOWN YET" : "NO CALLSIGN IN MSG");
    return;
  }
  if (strcmp(peer, g_sdr.ft8_call) == 0) { app_notice("THAT IS YOUR CALL"); return; }

  s_qso_done_after_tx = false;
  s_qso_retries       = 0U;
  s_qso_rpt           = d->snr_db;
  s_qso_tx_odd        = !d->slot_odd;
  s_beacon_arm        = false;   /* the sequencer owns TX from here */
  app_log_begin(peer);
  app_log_grid(d->text);

  bool tx_due;
  if (strcmp(tok[0], "CQ") == 0) {
    snprintf(s_qso_peer, sizeof(s_qso_peer), "%s", peer);
    snprintf(s_qso_msg, sizeof(s_qso_msg), "%s %s %s",
             s_qso_peer, g_sdr.ft8_call, g_sdr.ft8_grid);
    tx_due = true;
  } else if (strcmp(tok[0], g_sdr.ft8_call) == 0) {
    /* they are calling us — answer according to their third field */
    snprintf(s_qso_peer, sizeof(s_qso_peer), "%s", peer);
    s_qso_active = true;               /* respond may clear it on "73" */
    tx_due = app_qso_respond((n >= 3U) ? tok[2] : "");
    if (!tx_due) return;               /* was a lone 73 — nothing to send */
  } else {
    /* message between two other stations — cold-call the sender */
    snprintf(s_qso_peer, sizeof(s_qso_peer), "%s", peer);
    snprintf(s_qso_msg, sizeof(s_qso_msg), "%s %s %s",
             s_qso_peer, g_sdr.ft8_call, g_sdr.ft8_grid);
    tx_due = true;
  }
  s_qso_active = true;
  s_qso_tx_due = tx_due;
  char nl[28];
  snprintf(nl, sizeof(nl), "CALLING %s", s_qso_peer);
  app_notice(nl);
}

/* Per-RX-slot QSO progress: advance on a reply from the peer, otherwise
 * repeat the current message; auto-answer stations calling us while the
 * CQ beacon is armed. */
static void app_qso_on_slot(const FT8_Status_t *st)
{
  char tok[3][14];
  if (s_qso_active) {
    for (uint8_t i = 0U; i < st->num_dec; i++) {
      const FT8_Decode_t *d = FT8_GetDecode(i);
      if (d == NULL) break;
      if (app_split(d->text, tok) < 2U) continue;
      if (strcmp(tok[0], g_sdr.ft8_call) != 0) continue;
      if (strcmp(tok[1], s_qso_peer) != 0) continue;
      s_qso_rpt     = d->snr_db;
      s_qso_tx_odd  = !d->slot_odd;
      s_qso_retries = 0U;
      s_log_tick    = HAL_GetTick();
      app_log_grid(d->text);
      if (app_qso_respond(tok[2])) s_qso_tx_due = true;
      return;
    }
    /* Only the peer's own slots count as silence, and only once it has had
     * something from us to answer. */
    if (st->slot_odd == s_qso_tx_odd || s_qso_tx_due) return;
    /* peer silent in its slot — repeat, then give up */
    if (++s_qso_retries > QSO_MAX_RETRY) {
      s_qso_active = false;
      s_qso_tx_due = false;
      app_notice("QSO TIMEOUT");
    } else {
      s_qso_tx_due = true;
    }
  } else if (s_beacon_arm && g_sdr.ft8_call[0] != '\0') {
    for (uint8_t i = 0U; i < st->num_dec; i++) {
      const FT8_Decode_t *d = FT8_GetDecode(i);
      if (d == NULL) break;
      if (app_split(d->text, tok) < 2U) continue;
      if (strcmp(tok[0], g_sdr.ft8_call) != 0) continue;
      if (strcmp(tok[1], g_sdr.ft8_call) == 0) continue;
      if (!FT8_CallsignOk(tok[1])) continue;   /* "<...>": keep calling CQ */
      if (strcmp(tok[2], "73") == 0) continue; /* end of the last QSO    */
      app_qso_start(d);          /* answers with the right message type */
      break;
    }
  }
}

/* ── Station editor ──────────────────────────────────────────────────────── */
static void app_edit_draw(void)
{
  char line[64];
  app_row_render((uint16_t)(APP_LIST_Y + 0U * APP_ROW_H),
                 "== STATION SETUP ==", APP_HDR_FG, APP_BG);

  snprintf(line, sizeof(line), "CALL: %.11s", s_edit);
  app_row_render((uint16_t)(APP_LIST_Y + 1U * APP_ROW_H), line, APP_TXT, APP_BG);
  memset(line, ' ', 22U); line[22] = '\0';
  if (s_cursor < EDIT_CALL_LEN) line[6U + s_cursor] = '^';
  app_row_render((uint16_t)(APP_LIST_Y + 2U * APP_ROW_H), line, APP_CQ, APP_BG);

  snprintf(line, sizeof(line), "GRID: %.4s", &s_edit[EDIT_CALL_LEN]);
  app_row_render((uint16_t)(APP_LIST_Y + 3U * APP_ROW_H), line, APP_TXT, APP_BG);
  memset(line, ' ', 22U); line[22] = '\0';
  if (s_cursor >= EDIT_CALL_LEN) line[6U + (s_cursor - EDIT_CALL_LEN)] = '^';
  app_row_render((uint16_t)(APP_LIST_Y + 4U * APP_ROW_H), line, APP_CQ, APP_BG);

  app_row_render((uint16_t)(APP_LIST_Y + 5U * APP_ROW_H),
                 "ENC:NEXT  F2:BACK  F1:SAVE  F4:CANCEL", APP_DIM, APP_BG);
}

static void app_edit_open(void)
{
  memset(s_edit, ' ', EDIT_LEN);
  s_edit[EDIT_LEN] = '\0';
  for (uint8_t i = 0U; i < EDIT_CALL_LEN && g_sdr.ft8_call[i] != '\0'; i++)
    s_edit[i] = g_sdr.ft8_call[i];
  for (uint8_t i = 0U; i < EDIT_GRID_LEN && g_sdr.ft8_grid[i] != '\0'; i++)
    s_edit[EDIT_CALL_LEN + i] = g_sdr.ft8_grid[i];
  s_cursor = 0U;
  s_view   = APP_VIEW_EDIT;
  /* clear the list area, then draw the editor rows */
  for (uint16_t r = 6U; r < APP_ROWS; r++)
    app_row_render((uint16_t)(APP_LIST_Y + r * APP_ROW_H), "", APP_TXT, APP_BG);
  app_edit_draw();
}

/* false = not valid, a notice says what; an empty field is accepted */
static bool app_edit_save(void)
{
  /* strip spaces (callsigns/grids contain none) */
  char    call[EDIT_CALL_LEN + 1U] = "", grid[EDIT_GRID_LEN + 1U] = "";
  uint8_t n = 0U;
  for (uint8_t i = 0U; i < EDIT_CALL_LEN; i++)
    if (s_edit[i] != ' ') call[n++] = s_edit[i];
  n = 0U;
  for (uint8_t i = 0U; i < EDIT_GRID_LEN; i++)
    if (s_edit[EDIT_CALL_LEN + i] != ' ') grid[n++] = s_edit[EDIT_CALL_LEN + i];
  if (!CSDR_SetStation(call, grid)) {
    app_notice((call[0] != '\0' && !FT8_CallsignOk(call)) ? "CALLSIGN NOT VALID"
                                                          : "GRID NOT VALID (LIKE OK30)");
    return false;
  }
  return true;
}

/* Toggle the CQ beacon (F2).  Validates station data + packs the message. */
static void app_beacon_toggle(void)
{
  if (s_beacon_arm) {
    s_beacon_arm = false;
    return;
  }
  if (!app_station_ok()) return;
  snprintf(s_cq_msg, sizeof(s_cq_msg), "CQ %s %s", g_sdr.ft8_call, g_sdr.ft8_grid);
  if (!FT8_TxSetMessage(s_cq_msg)) {
    app_notice("BAD CALL/GRID - CHECK F1");
    return;
  }
  bool odd;
  (void)FT8_GetSlot(&odd);
  s_cq_odd     = !odd;   /* from the next slot on, every other one */
  s_beacon_arm = true;
}

/* complete: the whole message went out.  A QSO message that was cut short stays
 * due and goes out again in our next slot. */
static void app_tx_end(bool complete)
{
  FT8_TxStop();
  CSDR_RequestTX(false);
  s_tx_active = false;
  if (!s_qso_active) return;
  if (!complete) {
    s_qso_tx_due = true;
    if (++s_qso_retries > QSO_MAX_RETRY) {     /* cut short every time */
      s_qso_active = false;
      s_qso_tx_due = false;
      app_notice("QSO TIMEOUT");
    }
  } else if (s_qso_done_after_tx) {            /* RR73 / 73 fully sent */
    s_qso_active        = false;
    s_qso_done_after_tx = false;
    app_log_finish();
  }
}

/* Start the transmission this slot is meant for, if any: QSO sequencer first,
 * else the CQ beacon.  True when the header needs a redraw. */
static bool app_tx_schedule(const FT8_Status_t *st)
{
  bool    odd;
  int32_t cyc = FT8_GetSlot(&odd);
  if (s_slot_used || cyc >= APP_TX_LATE_MS) return false;
  /* The slot before is still being decoded (it may hold the answer): the engine
   * closes it on its next poll.  Transmitting now would throw it away. */
  if (!st->scanning && (st->state == FT8_STATE_SEARCH || st->state == FT8_STATE_DECODE))
    return false;

  const char *msg = NULL;
  if (s_qso_active) {
    if (s_qso_tx_due && odd == s_qso_tx_odd) msg = s_qso_msg;
  } else if (s_beacon_arm && odd == s_cq_odd) {
    msg = s_cq_msg;
  }
  if (msg == NULL) return false;
  s_slot_used = true;

  /* packed again each time: a QSO may have overwritten the tone buffer */
  if (!FT8_TxSetMessage(msg)) {        /* unpackable peer (nonstd call) */
    s_qso_active = false;
    s_beacon_arm = false;
    app_notice("CANT ENCODE MSG");
    return true;
  }
  if (!PA_Protect_IsTxAllowed()) {
    app_notice("TX HELD: PA PROTECTION");
    if (s_qso_active && ++s_qso_retries > QSO_MAX_RETRY) {
      s_qso_active = false;
      s_qso_tx_due = false;
      app_notice("QSO TIMEOUT");
    }
    return true;
  }
  FT8_TxStart(FT8_GetCycleMs());
  CSDR_RequestTX(true);
  if (!g_sdr.tx_mode) {                /* refused: band lock, INA226, NTC ... */
    const char *why = SDR_UI_GetMessage();
    FT8_TxStop();
    s_beacon_arm = false;
    s_qso_active = false;
    s_qso_tx_due = false;
    app_notice((why != NULL) ? why : "TX REFUSED");
    return true;
  }
  s_tx_active  = true;
  s_qso_tx_due = false;
  return true;
}

/* ── Main app loop ───────────────────────────────────────────────────────── */
static void app_run(void)
{
  /* Own key instances (cal.c pattern) — synced so the press that launched
   * the app never fires inside it. */
  Key_t k_f4 = {0}, k_menu = {0}, k_f1 = {0}, k_f2 = {0}, k_f3 = {0}, k_enc = {0};
  Key_InitPCA(&k_f4,   &g_pca9555_raw, PCA_BIT_F4);
  Key_InitPCA(&k_menu, &g_pca9555_raw, PCA_BIT_MENU);
  Key_InitPCA(&k_f1,   &g_pca9555_raw, PCA_BIT_F1);
  Key_InitPCA(&k_f2,   &g_pca9555_raw, PCA_BIT_F2);
  Key_InitPCA(&k_f3,   &g_pca9555_raw, PCA_BIT_F3);
  Key_Init   (&k_enc,  ENC_SW_GPIO_Port, ENC_SW_Pin);
  Key_Sync(&k_f4); Key_Sync(&k_menu); Key_Sync(&k_f1); Key_Sync(&k_f2);
  Key_Sync(&k_f3); Key_Sync(&k_enc);
  (void)Encoder_GetSteps(&g_encoder);   /* discard counts from before entry */

  FT8_SetStripUI(false);
  FT8_SetEnabled(!s_station_page);

  s_view       = APP_VIEW_LIST;
  s_beacon_arm = false;
  s_tx_active  = false;
  s_slot_used  = false;
  s_sel_hold   = false;
  s_sel_off    = 0U;
  s_view_off   = 0U;
  s_notice[0]  = '\0';
  s_log_lost   = LogBook_Lost();
  if (!s_station_page && !RTC_Clock_DateIsSet()) {
    app_notice("DATE NOT SET: SYSTEM > CLOCK");      /* the log needs it */
    s_notice_until += 5000U;
  }

  FT8_Status_t st;
  FT8_GetStatus(&st);
  uint32_t last_seq = st.slot_seq;
  int32_t  prev_cyc = FT8_GetCycleMs();

  SDR_UI_SetOverlayActive(true);   /* full screen: park main-UI renderers
                                    * (TX keying would blank SPEC/WF here) */
  app_clear_screen();
  app_draw_header(&st);
  if (s_station_page) app_edit_open();
  else                app_draw_list();
  app_draw_footer(&st);

  uint32_t t_hdr = 0U, t_pa = 0U, t_analog = 0U, t_fan = 0U;
  for (;;) {
    /* Keep the radio alive: audio pump, decoder tick, watchdog, protection,
     * and the T/R sequencing that CSDR_Loop would otherwise be running */
    CSDR_ProcessAudioPending();
    FT8_Poll();
    CSDR_ProcessAudioPending();
    GPS_NMEA_Poll();          /* giữ RTC sync khi GPS cắm — FT8 cần giờ đúng */
    CSDR_PollTxSequencing();
    CSDR_RfAgcPoll();         /* strong neighbours still overload the ADC here */
    Flash_SaveTick(&g_flash); /* finish a save armed before the app opened */
    PA_OC_HandleFaultInLoop();
    uint32_t now = HAL_GetTick();
    RuntimeDiag_WatchdogKick();
    if ((now - t_pa)     >=   20U) { t_pa     = now; PA_Protect_Update(); }
    if ((now - t_analog) >=  100U) { t_analog = now; Analog_Update(); }
    if ((now - t_fan)    >= 1000U) { t_fan    = now; Fan_Update(g_analog.temp_c); }

    Input_Scan();
    Key_Poll(&k_f4); Key_Poll(&k_menu); Key_Poll(&k_f1); Key_Poll(&k_f2);
    Key_Poll(&k_f3); Key_Poll(&k_enc);
    /* Step thô, KHÔNG gia tốc: ở đây mỗi nấc phải là đúng một dòng / một ký
     * tự.  Dùng Encoder_GetDelta() sẽ kéo theo hệ số nhân tới ×100 → con trỏ
     * và ký tự callsign nhảy loạn khi quay nhanh. */
    int32_t enc_delta = Encoder_GetSteps(&g_encoder);

    /* ── A slot just finalised: history + QSO progress, before the scheduler
     * below decides about the slot that is starting ── */
    FT8_GetStatus(&st);
    bool new_slot = (st.slot_seq != last_seq);
    if (new_slot) {
      last_seq = st.slot_seq;
      app_qso_on_slot(&st);                 /* advance/auto-start the QSO */
      app_hist_append(&st);
    }

    /* ── TX ── */
    int32_t cyc = FT8_GetCycleMs();
    if (prev_cyc - cyc > 7500) s_slot_used = false;   /* next slot */
    prev_cyc = cyc;
    bool redraw_hdr = false;
    if (s_tx_active) {
      bool done = FT8_TxDone();
      /* tx_mode off = ended from outside (overcurrent, lost INA226, ...) */
      if (done || !g_sdr.tx_mode || !PA_Protect_IsTxAllowed()) {
        app_tx_end(done);
        redraw_hdr = true;
      }
    } else if (s_view != APP_VIEW_EDIT) {
      redraw_hdr = app_tx_schedule(&st);
    }
    if (redraw_hdr) app_draw_header(&st);
    if (new_slot && s_view == APP_VIEW_LIST) app_draw_list();

    /* ── Logbook: failed writes, and entries added while it is shown ── */
    if (LogBook_Lost() != s_log_lost) {
      s_log_lost = LogBook_Lost();
      app_notice("LOG WRITE FAILED");
    }
    if (s_view == APP_VIEW_LOG) {
      uint32_t first, next;
      LogBook_Range(&first, &next);
      if ((s_log_redraw || next != s_log_next) && !Flash_SaveBusy()) app_log_draw();
    }

    /* ── Keys ── */
    if (s_view == APP_VIEW_LIST) {
      if (Key_Press(&k_f4) || Key_Press(&k_menu)) break;
      if (Key_Press(&k_f1) && !s_tx_active && !s_qso_active) {
        s_beacon_arm = false;          /* editing invalidates the message */
        app_edit_open();
      }
      if (Key_Press(&k_f3)) {
        s_view       = APP_VIEW_LOG;
        s_log_top    = 0U;
        s_log_redraw = true;           /* drawn when the flash is free */
      }
      if (Key_Press(&k_f2)) {
        if (s_qso_active) {            /* F2 = abort a running QSO */
          if (s_tx_active) app_tx_end(false);
          s_qso_active = false;
          s_qso_tx_due = false;
          app_notice("QSO ABORT");
          app_draw_header(&st);
        } else {
          app_beacon_toggle();
        }
      }
      /* Encoder: move the selection bar; ENC push = reply to that line */
      if (enc_delta != 0) {
        s_sel_ms   = HAL_GetTick();
        s_sel_hold = true;
        int32_t sel = (int32_t)s_sel_off + enc_delta;
        if (sel > (int32_t)s_hist_len - 1) sel = (int32_t)s_hist_len - 1;
        if (sel < 0) sel = 0;
        if ((uint16_t)sel != s_sel_off) {
          s_sel_off = (uint16_t)sel;
          app_draw_list();
        }
      }
      if (Key_Press(&k_enc) && !s_qso_active && !s_tx_active) {
        const FT8_Decode_t *h = app_hist_at(s_sel_off);
        if (h != NULL) app_qso_start(h);
        app_draw_header(&st);
      }
    } else if (s_view == APP_VIEW_LOG) {
      if (enc_delta != 0) {
        int32_t top = (int32_t)s_log_top + enc_delta;
        s_log_top    = (top > 0) ? (uint32_t)top : 0U;       /* the draw clamps */
        s_log_redraw = true;
      }
      if (Key_Press(&k_f3) || Key_Press(&k_f4) || Key_Press(&k_menu)) {
        s_view = APP_VIEW_LIST;
        app_draw_list();
      }
    } else { /* APP_VIEW_EDIT */
      if (enc_delta != 0) {
        /* rotate the char at the cursor through the charset */
        char cur = s_edit[s_cursor];
        int  ci  = 0;
        for (int i = 0; i < (int)CHARSET_LEN; i++)
          if (s_charset[i] == cur) { ci = i; break; }
        ci = (ci + (int)CHARSET_LEN + (enc_delta % (int)CHARSET_LEN)) % (int)CHARSET_LEN;
        s_edit[s_cursor] = s_charset[ci];
        app_edit_draw();
      }
      if (Key_Press(&k_enc)) {
        s_cursor = (uint8_t)((s_cursor + 1U) % EDIT_LEN);
        app_edit_draw();
      }
      if (Key_Press(&k_f2)) {
        s_cursor = (uint8_t)((s_cursor + EDIT_LEN - 1U) % EDIT_LEN);
        app_edit_draw();
      }
      if (Key_Press(&k_f1) && app_edit_save()) {
        if (s_station_page) break;
        s_view = APP_VIEW_LIST;
        app_draw_list();
        if (app_station_ok()) app_notice("STATION SAVED");
      }
      if (Key_Press(&k_f4) || Key_Press(&k_menu)) {
        if (s_station_page) break;
        s_view = APP_VIEW_LIST;
        app_draw_list();
      }
    }

    /* ── Display ── */
    now = HAL_GetTick();
    if ((now - t_hdr) >= 250U) {
      t_hdr = now;
      FT8_GetStatus(&st);
      app_draw_header(&st);
      CSDR_ProcessAudioPending();
      app_draw_footer(&st);   /* live diagnostics (blk counts up in capture) */
    }
  }

  /* Never leave the PA keyed */
  if (s_tx_active) app_tx_end(false);
  s_beacon_arm = false;
  s_qso_active = false;
  s_qso_tx_due = false;

  /* Drain the exit key so csdr_app's own key machines (polled again after we
   * return) don't see the held button as a fresh press (ghost-press rule).
   * 1 s cap: on a PCA9555 I2C fault Input_Scan skips key reads until its
   * retry/backoff recovers — never wedge the radio waiting on it. */
  uint32_t drain_t0 = HAL_GetTick();
  for (;;) {
    CSDR_ProcessAudioPending();
    Input_Scan();
    uint16_t raw = g_pca9555_raw;
    bool held = (((raw >> PCA_BIT_F4) & 1U) == 0U)
             || (((raw >> PCA_BIT_MENU) & 1U) == 0U);
    if (!held || (HAL_GetTick() - drain_t0) > 1000U) break;
  }

  /* Full-screen overlay exit rule: invalidate UI caches + clear INFO strip */
  FT8_SetStripUI(true);
  FT8_SetEnabled(false);   /* decode runs only inside this app */
  SDR_UI_SetOverlayActive(false);   /* caches + footer + INFO strip */
}

void FT8_App_Run(void)
{
  s_station_page = false;
  app_run();
}

void FT8_App_Station(void)
{
  s_station_page = true;
  app_run();
}
