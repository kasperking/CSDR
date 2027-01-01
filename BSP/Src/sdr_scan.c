/* USER CODE BEGIN Header */
/**
  * @file  sdr_scan.c
  * @brief SWR Scan mode – blocking sweep + plot
  *
  *  Full screen: title bar, SWR plot (1.0 at the bottom, 5.0 at the top),
  *  frequency axis, hint/result bar.  Sizes: "Layout constants" below.
  */
/* USER CODE END Header */

#include "sdr_scan.h"
#include "csdr_app.h"
#include "input_scan.h"
#include "fsdr_analog.h"
#include "sdr_ui.h"
#include "pa_protect.h"
#include "pa_bias.h"     /* PA_Bias_Settled — chờ ramp DAC trước khi đo */
#include "pa_overcurrent.h" /* g_pa_oc.fault_latched — abort khi quá dòng */
#include "tx_unlock.h"      /* TxUnlock_FreqAllowed — bỏ điểm ngoài band  */
#include "encoder.h"        /* xả xung encoder dồn lúc scan               */
#include "runtime_diag.h"   /* watchdog refresh trong vòng pump           */
#include "w25q.h"           /* Flash_SaveTick — save đang dở vẫn chạy     */
#include <string.h>
#include <stdio.h>
#include <math.h>


/* ── byte-swap helper (LCD SPI is big-endian) ── */
static inline uint16_t sw16(uint16_t c)
{ return (uint16_t)((c >> 8U) | (c << 8U)); }

/* ── Scanline push via FMC ── */
#define LN  LCD_GetLineBuf()
static void push_ln(uint16_t y)
{
    LCD_PushWindow(0U, y, (uint16_t)(LCD_W - 1U), y, LN, LCD_W);
}

/* ════════════════════════════════════════════════
 *  Layout constants
 * ════════════════════════════════════════════════ */
/* Full screen (overlay owns the LCD), text = anti-aliased Sans Bold 15 px
 * (AA_Med, SC_TXT_H = 16-row cell, proportional). */
#define SC_FONT       (&AA_Med)
#define SC_TXT_H      16U
#define SC_Y0          0U          /* top of scan screen                 */
#define SC_TITLE_H    24U          /* title bar rows                     */
#define SC_FREQ_H     20U          /* frequency axis rows below plot     */
#define SC_HINT_H     20U          /* hint / result bar rows at bottom   */
#define SC_PLT_Y      (SC_Y0 + SC_TITLE_H)                                    /* 24  */
#define SC_PLT_H      (LCD_H - SC_PLT_Y - SC_FREQ_H - SC_HINT_H)             /* 256 */
#define SC_PLT_Y2     (SC_PLT_Y + SC_PLT_H)                                   /* 280 */
#define SC_FREQ_Y     SC_PLT_Y2                                                /* 280 */
#define SC_HINT_Y     (SC_FREQ_Y + SC_FREQ_H)                                 /* 300 */
#define SC_LBL_W      40U          /* left margin for Y-axis labels ("5.0") */
#define SC_PLT_X      SC_LBL_W    /* plot left edge (px)                */
#define SC_PLT_W      (LCD_W - SC_LBL_W)   /* plot width = 440px        */

/* ── SWR axis: 1.0 (bottom) → 5.0 (top) ── */
#define SC_SWR_MIN    1.0f
#define SC_SWR_MAX    5.0f

/* ════════════════════════════════════════════════
 *  Colour palette (RGB565)
 * ════════════════════════════════════════════════ */
#define SC_BG        0x0000U   /* black background              */
#define SC_TITLE_BG  0x000FU   /* dark blue title               */
#define SC_TITLE_FG  0xFFFFU   /* white title text              */
#define SC_GRID      0x2945U   /* dark gray grid lines          */
#define SC_AXIS_FG   0x8410U   /* gray axis labels              */
#define SC_GOOD      0x07E0U   /* green  SWR < 1.5              */
#define SC_WARN      0xFFE0U   /* yellow SWR 1.5–2.0            */
#define SC_BAD       0xFD20U   /* orange SWR 2.0–3.0            */
#define SC_ALARM     0xF800U   /* red    SWR >= 3.0             */
#define SC_MIN_MRK   0x07FFU   /* cyan   minimum SWR marker     */
#define SC_PROG_BG   0x18C6U   /* progress bar track            */
#define SC_PROG_FG   0x07E0U   /* progress bar fill             */

/* ════════════════════════════════════════════════
 *  Scan result buffer (static – module-local)
 * ════════════════════════════════════════════════ */
static uint16_t s_swr[SCAN_MAX_POINTS];   /* SWR × 100 per step, 0 = unmeasured */
static uint16_t s_no_rf;                  /* points keyed but no forward power   */

/* ════════════════════════════════════════════════
 *  Helpers
 * ════════════════════════════════════════════════ */
static uint16_t swr_color(uint16_t swr_x100)
{
    if (swr_x100 < 150U) return SC_GOOD;
    if (swr_x100 < 200U) return SC_WARN;
    if (swr_x100 < 300U) return SC_BAD;
    return SC_ALARM;
}

/* Map SWR value → Y pixel in plot area.  1.0=bottom, 5.0=top. */
static uint16_t swr_to_y(uint16_t swr_x100)
{
    float swr = (float)swr_x100 * 0.01f;
    if (swr < SC_SWR_MIN) swr = SC_SWR_MIN;
    if (swr > SC_SWR_MAX) swr = SC_SWR_MAX;
    float norm = (swr - SC_SWR_MIN) / (SC_SWR_MAX - SC_SWR_MIN);
    return (uint16_t)(SC_PLT_Y2 - 1U - (uint16_t)(norm * (float)(SC_PLT_H - 1U)));
}

/* ════════════════════════════════════════════════
 *  Radio pump + TX via the standard chain (audit 2026-12-09 F-10)
 *
 *  The scan used to close T/R itself while the DSP was frozen, so the QSE
 *  re-played the last ~10 ms of RX audio at an uncontrolled level, with no
 *  ALC, no TX band lock and no ext-PA gate.  Each point is now a short TUNE
 *  carrier keyed through csdr_apply_tx (CSDR_SetTxFreqOverride moves the
 *  carrier, filters, ATU and LO to the point): TUNE_POWER_PCT drive, Power
 *  ALC, TxUnlock, keying gate, release drain, OC/thermal protection — and
 *  the radio (audio/USB/power key/watchdog) stays alive the whole time.
 * ════════════════════════════════════════════════ */
#define SCAN_READY_MAX_MS   150U   /* cap: gate + bias ramp before measuring */
#define SCAN_DRAIN_MAX_MS   100U   /* cap: TX→RX release drain                */
#define SCAN_RESULT_MAX_MS  120000U /* result screen closes by itself          */

static void scan_pump(void)
{
    static uint32_t t_pa = 0U, t_analog = 0U;
    CSDR_ProcessAudioPending();
    CSDR_PollTxSequencing();
    Flash_SaveTick(&g_flash);
    PA_OC_HandleFaultInLoop();
    uint32_t now = HAL_GetTick();
    RuntimeDiag_WatchdogKick();
    if ((now - t_pa)     >=  20U) { t_pa     = now; PA_Protect_Update(); }
    if ((now - t_analog) >= 100U) { t_analog = now; Analog_Update(); }
}

static void scan_wait(uint32_t ms)
{
    uint32_t t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < ms) scan_pump();
}

/* Wait until the TX→RX drain has released the hardware (bounded). */
static void scan_wait_rx(void)
{
    uint32_t t0 = HAL_GetTick();
    while (CSDR_TxHwActive() && (HAL_GetTick() - t0) < SCAN_DRAIN_MAX_MS)
        scan_pump();
}

static bool scan_key_down(void)
{
    return Input_F4_IsPressed()
        || HAL_GPIO_ReadPin(ENC_SW_GPIO_Port, ENC_SW_Pin) == GPIO_PIN_RESET;
}

static bool scan_exit_pressed(void)
{
    return scan_key_down()
        || HAL_GPIO_ReadPin(PTT_GPIO_Port, PTT_Pin) == GPIO_PIN_RESET;
}

/* One point: key the TUNE carrier on freq_hz, measure, unkey.
 * Returns SWR×100 (≥100), or 0 if TX was refused / dropped or the coupler saw no
 * forward power (its SWR reads 1.00 then, which would look like a perfect match). */
static uint16_t scan_measure_point(uint32_t freq_hz)
{
    CSDR_SetTxFreqOverride(freq_hz);
    CSDR_RequestTuneCarrier(true);
    if (!g_sdr.tx_mode) {                       /* refused: INA226 / band lock */
        CSDR_RequestTuneCarrier(false);         /* clear tune_mode flags */
        scan_wait_rx();
        return 0U;
    }

    /* RF is held at zero while the keying gate runs (relay settle, ext PA);
     * DAC bias ramps meanwhile.  Then let the carrier and Power ALC settle. */
    uint32_t t0 = HAL_GetTick();
    while ((CSDR_RfGatePending() || !PA_Bias_Settled())
           && g_sdr.tx_mode && (HAL_GetTick() - t0) < SCAN_READY_MAX_MS)
        scan_pump();
    scan_wait(SCAN_TX_SETTLE_MS);

    uint16_t swr = 0U;
    if (g_sdr.tx_mode && !g_pa_oc.fault_latched) {
        Analog_Update();
        scan_wait(5U);
        Analog_Update();
        if (Analog_SwrGammaRaw(g_analog.adc_swr_for, g_analog.adc_swr_ref) < 0.0f)
            s_no_rf++;
        else
            swr = g_analog.swr_x100;            /* ≥ 1.00 */
    }

    CSDR_RequestTuneCarrier(false);
    scan_wait_rx();
    return swr;
}

/* ════════════════════════════════════════════════
 *  scan_draw_zone – render entire scan display
 *  cur_pt : number of measured points so far
 *  npts   : total points planned
 *  done   : true = show final result, false = show progress
 * ════════════════════════════════════════════════ */
static void scan_draw_zone(uint32_t start_hz, uint32_t stop_hz,
                            uint32_t cur_pt, uint32_t npts, bool done)
{
    char buf[48];

    /* ── Precompute per-pixel-column SWR Y and color ── */
    static uint16_t col_y[SC_PLT_W];
    static uint16_t col_col[SC_PLT_W];

    /* Find minimum SWR among measured points */
    uint32_t min_idx = 0U;
    uint16_t min_swr = 0xFFFFU;
    for (uint32_t i = 0U; i < cur_pt; i++) {
        if (s_swr[i] != 0U && s_swr[i] < min_swr) {
            min_swr = s_swr[i];
            min_idx = i;
        }
    }

    for (uint16_t px = 0U; px < SC_PLT_W; px++) {
        if (cur_pt == 0U || npts == 0U) {
            col_y[px]   = SC_PLT_Y2;   /* off-screen = not drawn */
            col_col[px] = SC_BG;
            continue;
        }
        uint32_t pt = (npts > 1U)
            ? ((uint32_t)px * (npts - 1U) / (SC_PLT_W - 1U))
            : 0U;
        if (pt >= cur_pt || s_swr[pt] == 0U) {
            col_y[px]   = SC_PLT_Y2;
            col_col[px] = SC_BG;
        } else {
            col_y[px]   = swr_to_y(s_swr[pt]);
            col_col[px] = (done && pt == min_idx) ? SC_MIN_MRK
                                                  : swr_color(s_swr[pt]);
        }
    }

    /* ── Grid Y positions for SWR=1.5,2.0,3.0,4.0 ── */
    static const float    grid_swr[4] = {1.5f, 2.0f, 3.0f, 4.0f};
    uint16_t grid_y[4];
    for (int g = 0; g < 4; g++)
        grid_y[g] = swr_to_y((uint16_t)(grid_swr[g] * 100.0f + 0.5f));

    /* Y-axis label vertical start positions, centered on grid line */
    /* Index 0=1.0, 1=1.5, 2=2.0, 3=3.0, 4=4.0, 5=5.0 */
    uint16_t    lbl_y0[6];
    const char *lbl_str[6] = {"1.0", "1.5", "2.0", "3.0", "4.0", "5.0"};
    uint16_t    lbl_col[6] = {SC_GOOD, SC_WARN, SC_WARN, SC_BAD, SC_ALARM, SC_ALARM};
    uint16_t    lbl_gy[6]  = {SC_PLT_Y2 - 1U, grid_y[0], grid_y[1],
                               grid_y[2], grid_y[3], SC_PLT_Y};
    for (int l = 0; l < 6; l++) {
        int16_t y0 = (int16_t)lbl_gy[l] - (int16_t)(SC_TXT_H / 2U);
        if (y0 < (int16_t)SC_PLT_Y)                         y0 = (int16_t)SC_PLT_Y;
        if (y0 + (int16_t)SC_TXT_H > (int16_t)SC_PLT_Y2)
            y0 = (int16_t)SC_PLT_Y2 - (int16_t)SC_TXT_H;
        lbl_y0[l] = (uint16_t)y0;
    }

    /* ══ Title bar ══ */
    {
        uint32_t ctr_hz   = (start_hz + stop_hz) / 2U;
        uint32_t ctr_mhz  = ctr_hz / 1000000U;
        uint32_t ctr_khz  = (ctr_hz % 1000000U) / 1000U;
        uint32_t half_khz = (stop_hz - start_hz) / 2000U;
        snprintf(buf, sizeof(buf), " SWR SCAN  %lu.%03lu MHz  +/-%lu kHz",
                 (unsigned long)ctr_mhz, (unsigned long)ctr_khz,
                 (unsigned long)half_khz);

        for (uint16_t fr = 0U; fr < SC_TITLE_H; fr++) {
            uint16_t *ln = LN;
            bool edge = (fr == 0U || fr == SC_TITLE_H - 1U);
            LCD_LineFill(ln, 0U, LCD_W, edge ? UI_BORDER : SC_TITLE_BG);
            if (!edge && fr >= 4U && fr < 4U + SC_TXT_H) {
                (void)LCD_LineText(ln, 0U, fr - 4U, buf, SC_FONT, SC_TITLE_FG, SC_TITLE_BG);
            }
            push_ln((uint16_t)(SC_Y0 + fr));
        }
    }

    /* ══ Plot area ══ */
    for (uint16_t y = SC_PLT_Y; y < SC_PLT_Y2; y++) {
        uint16_t *ln = LN;
        LCD_LineFill(ln, 0U, LCD_W, SC_BG);

        /* Y-axis labels in left margin (one label occupies SC_TXT_H rows) */
        for (int l = 0; l < 6; l++) {
            if (y >= lbl_y0[l] && y < lbl_y0[l] + SC_TXT_H) {
                (void)LCD_LineText(ln, 1U, y - lbl_y0[l],
                            lbl_str[l], SC_FONT, lbl_col[l], SC_BG);
                break;
            }
        }

        /* Grid lines (horizontal) */
        if (y == SC_PLT_Y || y == SC_PLT_Y2 - 1U) {
            LCD_LineFill(ln, SC_PLT_X, SC_PLT_W, SC_GRID);
        } else {
            for (int g = 0; g < 4; g++) {
                if (y == grid_y[g]) {
                    LCD_LineFill(ln, SC_PLT_X, SC_PLT_W, SC_GRID);
                    break;
                }
            }
        }

        /* Data: bright dot at SWR level, dim fill below */
        for (uint16_t px = 0U; px < SC_PLT_W; px++) {
            if (col_col[px] == SC_BG) continue;
            if (y == col_y[px]) {
                /* Peak pixel – bright */
                ln[SC_PLT_X + px] = sw16(col_col[px]);
            } else if (y > col_y[px]) {
                /* Below peak – quarter-brightness fill */
                uint16_t dim = (uint16_t)(((col_col[px] & 0xF7DEU) >> 1U)
                                          & 0xF7DEU) >> 1U;
                ln[SC_PLT_X + px] = sw16(dim);
            }
        }

        push_ln(y);
        if ((y & 15U) == 15U) CSDR_ProcessAudioPending();
    }

    /* ══ Frequency axis ══ */
    {
        uint32_t sk = start_hz / 1000U;
        uint32_t ek = stop_hz  / 1000U;
        uint32_t ck = ((start_hz + stop_hz) / 2U) / 1000U;
        char s_str[14], e_str[14], c_str[14];
        snprintf(s_str, sizeof(s_str), "%lu.%03lu",
                 (unsigned long)(sk / 1000U), (unsigned long)(sk % 1000U));
        snprintf(e_str, sizeof(e_str), "%lu.%03lu",
                 (unsigned long)(ek / 1000U), (unsigned long)(ek % 1000U));
        snprintf(c_str, sizeof(c_str), "%lu.%03lu",
                 (unsigned long)(ck / 1000U), (unsigned long)(ck % 1000U));
        uint16_t e_x = (uint16_t)(LCD_W - LCD_TextWidth(e_str, SC_FONT) - 2U);
        uint16_t c_x = (uint16_t)(SC_PLT_X + SC_PLT_W / 2U
                        - LCD_TextWidth(c_str, SC_FONT) / 2U);

        for (uint16_t fr = 0U; fr < SC_FREQ_H; fr++) {
            uint16_t *ln = LN;
            LCD_LineFill(ln, 0U, LCD_W, SC_BG);
            if (fr == 0U) {
                LCD_LineFill(ln, SC_PLT_X, SC_PLT_W, SC_GRID);
            } else if (fr >= 3U && fr < 3U + SC_TXT_H) {
                uint16_t frow = fr - 3U;
                (void)LCD_LineText(ln, SC_PLT_X, frow, s_str, SC_FONT, SC_AXIS_FG, SC_BG);
                (void)LCD_LineText(ln, e_x,      frow, e_str, SC_FONT, SC_AXIS_FG, SC_BG);
                (void)LCD_LineText(ln, c_x,      frow, c_str, SC_FONT, SC_AXIS_FG, SC_BG);
            }
            push_ln((uint16_t)(SC_FREQ_Y + fr));
        }
    }

    /* ══ Hint / result bar ══ */
    for (uint16_t fr = 0U; fr < SC_HINT_H; fr++) {
        uint16_t *ln = LN;
        LCD_LineFill(ln, 0U, LCD_W, SC_BG);

        if (fr >= 2U && fr < 2U + SC_TXT_H) {
            uint16_t frow = (uint16_t)(fr - 2U);
            if (done) {
                if (min_swr != 0xFFFFU) {
                    uint32_t min_hz  = start_hz + min_idx * SCAN_STEP_HZ;
                    uint32_t min_mhz = min_hz / 1000000U;
                    uint32_t min_khz = (min_hz % 1000000U) / 1000U;
                    snprintf(buf, sizeof(buf),
                             " MIN %u.%02u @ %lu.%03lu MHz  [F4=EXIT]",
                             (unsigned)min_swr / 100U, (unsigned)min_swr % 100U,
                             (unsigned long)min_mhz, (unsigned long)min_khz);
                } else {
                    snprintf(buf, sizeof(buf), " %s  [F4=EXIT]",
                             (s_no_rf != 0U) ? "NO RF POWER MEASURED" : "No data");
                }
                (void)LCD_LineText(ln, 0U, frow, buf, SC_FONT, SC_MIN_MRK, SC_BG);
            } else {
                snprintf(buf, sizeof(buf), " %lu/%lu  [F4=ABORT]",
                         (unsigned long)cur_pt, (unsigned long)npts);
                (void)LCD_LineText(ln, 0U, frow, buf, SC_FONT, SC_AXIS_FG, SC_BG);
                /* Progress bar on the right */
                if (npts > 0U) {
                    uint16_t bar_x = (uint16_t)(LCD_W - 152U);
                    uint16_t bar_w = (uint16_t)((uint32_t)cur_pt * 150UL / npts);
                    LCD_LineFill(ln, bar_x, 150U, SC_PROG_BG);
                    if (bar_w > 0U) LCD_LineFill(ln, bar_x, bar_w, SC_PROG_FG);
                }
            }
        }
        push_ln((uint16_t)(SC_HINT_Y + fr));
    }
}

/* ════════════════════════════════════════════════
 *  SWR_Scan_Run – public entry point
 * ════════════════════════════════════════════════ */
void SWR_Scan_Run(void)
{
    if (!PA_Protect_IsTxAllowed()) return;
    if (g_sdr.pa_watts == 0U) { SDR_UI_ShowMessage("SWR SCAN: NO PA"); return; }
    if (g_sdr.tx_mode) return;                  /* already keyed (PTT/CAT/TUNE) */
    scan_wait_rx();                             /* previous over still draining */

    uint32_t center_hz = g_sdr.freq_hz;

    /* Clamp scan range to valid frequency bounds */
    uint32_t start_hz = (center_hz > SCAN_SPAN_HZ + CSDR_FREQ_MIN_HZ)
                        ? (center_hz - SCAN_SPAN_HZ) : CSDR_FREQ_MIN_HZ;
    uint32_t stop_hz  = (center_hz + SCAN_SPAN_HZ < CSDR_FREQ_MAX_HZ)
                        ? (center_hz + SCAN_SPAN_HZ) : CSDR_FREQ_MAX_HZ;

    uint32_t npts = (stop_hz - start_hz) / SCAN_STEP_HZ + 1U;
    if (npts > SCAN_MAX_POINTS) npts = SCAN_MAX_POINTS;

    memset(s_swr, 0, sizeof(s_swr));
    s_no_rf = 0U;

    /* Full screen: park the main-UI zone renderers (each point keys TX, which
     * would otherwise blank SPEC/WF and draw TX meters over the plot). */
    SDR_UI_SetOverlayActive(true);
    bool ina_fault = false;

    /* Initial display (empty plot, 0/N progress) */
    scan_draw_zone(start_hz, stop_hz, 0U, npts, false);

    /* ── Sweep loop ── */
    uint32_t done_pts = 0U;                     /* points visited (gaps = 0) */
    for (uint32_t i = 0U; i < npts; i++) {
        uint32_t freq = start_hz + i * SCAN_STEP_HZ;

        scan_pump();
        /* Abort: F4 held down */
        if (Input_F4_IsPressed()) break;
        /* Protection tripped / OC latched: stop the sweep */
        if (!PA_Protect_IsTxAllowed() || g_pa_oc.fault_latched) break;
        /* INA226 offline: csdr_apply_tx refuses every key-down — stop */
        if (!g_pa_oc.ina_ok) { ina_fault = true; break; }

        /* Out of the ham bands while locked: leave a gap, no RF */
        if (TxUnlock_FreqAllowed(freq))
            s_swr[i] = scan_measure_point(freq);
        done_pts = i + 1U;

        /* Incremental plot update */
        scan_draw_zone(start_hz, stop_hz, done_pts, npts, false);
    }

    /* Back to normal TX routing: RX LO / filters were restored by the
     * release drain (csdr_finish_rx_hw) for freq_hz, which never changed. */
    CSDR_SetTxFreqOverride(0U);

    /* Final result display */
    scan_draw_zone(start_hz, stop_hz, done_pts, npts, true);

    /* The result stays until F4, the encoder button or PTT; after
     * SCAN_RESULT_MAX_MS it closes by itself (CAT is not served in here).
     * Input_F4_IsPressed() reports released on any I2C fault (fail-safe), so
     * these loops cannot wedge on a dead PCA9555.  The radio stays alive
     * (scan_pump) the whole time. */
    while (scan_key_down())  scan_wait(5U);
    scan_wait(60U);   /* debounce */
    { uint32_t _t0 = HAL_GetTick();
      while (!scan_exit_pressed() && (HAL_GetTick() - _t0 < SCAN_RESULT_MAX_MS)) scan_wait(10U); }
    while (scan_key_down())  scan_wait(5U);

    /* Encoder steps / button events taken while the scan owned the input
     * would otherwise jump the VFO on return (same residue class as FT8/Cal). */
    (void)Encoder_GetDelta(&g_encoder);
    (void)Encoder_GetButton(&g_encoder);
    (void)Encoder_GetLongPress(&g_encoder);

    /* The scan painted the whole screen: overlay exit drops every
     * partial-redraw cache and repaints footer + INFO strip; DIRTY_ALL below
     * repaints the rest. */
    SDR_UI_SetOverlayActive(false);
    if (ina_fault) SDR_UI_ShowMessage("TX BLOCKED: INA226 FAULT");

    /* Signal main loop to redraw everything */
    g_sdr.display_dirty = DIRTY_ALL;
}
