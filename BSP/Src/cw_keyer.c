#include "cw_keyer.h"
#include "main.h"
#include "stm32h7xx_hal.h"

#define KEY_DEBOUNCE_MS  5U     /* a contact is followed at once, then locked  */
#define KEY_LAG_MAX_MS   100U   /* later than this: give up the old schedule   */

/* ── Paddle inputs ──────────────────────────────────────────── */

static void _contact(CWContact_t *c, bool raw, uint32_t now)
{
    c->edge = false;
    if (raw == c->on || (now - c->t_change) < KEY_DEBOUNCE_MS) return;
    c->on       = raw;
    c->edge     = raw;
    c->t_change = now;
}

static void _read_paddles(CWKeyer_t *k, uint32_t now)
{
    bool dit = (HAL_GPIO_ReadPin(DIT_GPIO_Port, DIT_Pin) == GPIO_PIN_RESET);
    bool dah = (HAL_GPIO_ReadPin(DAH_GPIO_Port, DAH_Pin) == GPIO_PIN_RESET);
    _contact(&k->dit, k->paddle_reverse ? dah : dit, now);
    _contact(&k->dah, k->paddle_reverse ? dit : dah, now);
}

static void _key(CWKeyer_t *k, bool down, uint32_t t)
{
    k->key_down = down;
    if (k->ev_n < CW_KEY_EVT_MAX) {
        k->ev[k->ev_n].t_ms = t;
        k->ev[k->ev_n].down = down;
        k->ev_n++;
    }
}

/* ── Init / config ──────────────────────────────────────────── */

void CWKeyer_Reset(CWKeyer_t *k)
{
    k->key_down     = false;
    k->ptt_out      = false;
    k->ev_n         = 0U;
    k->ky_state     = KY_IDLE;
    k->mem_dit      = false;
    k->mem_dah      = false;
    k->prev_was_dit = false;
    k->ever_keyed   = false;
}

void CWKeyer_Init(CWKeyer_t *k)
{
    CWKeyer_Reset(k);
    k->dit = (CWContact_t){0};
    k->dah = (CWContact_t){0};
    k->t_elem_start = 0U;
    k->t_last_up    = 0U;
    CWKeyer_SetWPM(k, k->wpm > 0U ? k->wpm : 20U);
}

void CWKeyer_SetWPM(CWKeyer_t *k, uint8_t wpm)
{
    if (wpm < 5U)  wpm = 5U;
    if (wpm > 40U) wpm = 40U;
    k->wpm    = wpm;
    k->dit_ms = 1200U / (uint32_t)wpm;
}

/* ── BK-IN PTT management (shared by straight + iambic) ─────── */

static void _bkin_update(CWKeyer_t *k, bool is_active, uint32_t now)
{
    switch (k->bkin) {
    case BKIN_OFF:
        k->ptt_out = false;
        break;

    case BKIN_SEMI:
        if (is_active) {
            k->ptt_out    = true;
            k->ever_keyed = true;
            k->t_last_up  = now;  /* keep resetting while active */
        } else if (k->ever_keyed) {
            /* idle: release after hang time */
            if ((now - k->t_last_up) >= (uint32_t)k->bk_delay_ms) {
                k->ptt_out    = false;
                k->ever_keyed = false;
            }
        }
        break;

    case BKIN_FULL:
        /* PTT follows key_down + 1-dit holdoff */
        if (is_active) {
            k->ptt_out   = true;
            k->t_last_up = now;
        } else if (k->ptt_out) {
            if ((now - k->t_last_up) >= k->dit_ms) {
                k->ptt_out = false;
            }
        }
        break;
    }
}

/* ── Main update ────────────────────────────────────────────── */

static void _element(CWKeyer_t *k, bool is_dit, uint32_t t)
{
    k->ky_state     = is_dit ? KY_DIT_ON : KY_DAH_ON;
    k->t_elem_start = t;
    if (is_dit) k->mem_dit = false; else k->mem_dah = false;
    _key(k, true, t);
}

void CWKeyer_Update(CWKeyer_t *k)
{
    uint32_t now = HAL_GetTick();
    k->ev_n = 0U;
    _read_paddles(k, now);

    /* ── Straight key ── */
    if (k->mode == KEYER_STRAIGHT) {
        bool key = k->dit.on || k->dah.on;
        if (k->key_down && !key) k->t_last_up = now;
        if (key != k->key_down) _key(k, key, now);
        k->ky_state = KY_IDLE;
        _bkin_update(k, key, now);
        return;
    }

    /* ── Iambic A/B ──
     * Memory: a paddle pressed while something is being sent is owed an
     * element, even if it is let go again before the gap is over.  B also owes
     * the opposite element when both paddles were held during this one. */
    if (k->ky_state == KY_IDLE) {
        k->mem_dit = false;
        k->mem_dah = false;
        if (k->key_down) _key(k, false, now);        /* left by another mode */
    }
    if (k->dit.edge) k->mem_dit = true;
    if (k->dah.edge) k->mem_dah = true;
    if (k->mode == KEYER_IAMBIC_B) {
        if (k->ky_state == KY_DIT_ON && k->dah.on) k->mem_dah = true;
        if (k->ky_state == KY_DAH_ON && k->dit.on) k->mem_dit = true;
    }

    /* Elements and gaps follow each other at their nominal lengths; a late main
     * loop catches up here instead of stretching them. */
    for (uint8_t guard = 0U; guard < CW_KEY_EVT_MAX; guard++) {
        bool on = (k->ky_state == KY_DIT_ON || k->ky_state == KY_DAH_ON);

        if (k->ky_state == KY_IDLE) {
            if      (k->dit.on || k->mem_dit) _element(k, true,  now);
            else if (k->dah.on || k->mem_dah) _element(k, false, now);
            break;
        }
        uint32_t len = (k->ky_state == KY_DAH_ON) ? k->dit_ms * 3U : k->dit_ms;
        uint32_t lag = now - k->t_elem_start;
        if (lag < len) break;
        uint32_t t = (lag - len > KEY_LAG_MAX_MS) ? now : k->t_elem_start + len;

        if (on) {
            k->prev_was_dit = (k->ky_state == KY_DIT_ON);
            k->t_last_up    = now;
            k->ky_state     = KY_INTER;
            k->t_elem_start = t;
            _key(k, false, t);
            continue;
        }
        /* Gap over: the opposite element goes first */
        bool dit = k->dit.on || k->mem_dit;
        bool dah = k->dah.on || k->mem_dah;
        if (!dit && !dah) { k->ky_state = KY_IDLE; break; }
        _element(k, k->prev_was_dit ? !dah : dit, t);
    }

    /* BK-IN PTT: active = element on, or the gap after it */
    _bkin_update(k, k->ky_state != KY_IDLE, now);
}
