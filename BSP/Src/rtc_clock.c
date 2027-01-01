#include "rtc_clock.h"
#include "stm32h7xx_hal.h"

/* BKP1R magic — indicates that SetTime has been called at least once */
#define RTC_CLOCK_MAGIC  0x52544300UL  /* "RTC\0" */

#define RTC_DAY_MS       86400000

/* Track whether init succeeded (LSE started, RTC running) */
static bool s_rtc_ok = false;
static uint32_t s_epoch;      /* times the clock was set, see RTC_Clock_Epoch */

/* ── helpers ─────────────────────────────────────────────────────────────── */

static void rtc_unlock(void)
{
  RTC->WPR = 0xCAU;
  RTC->WPR = 0x53U;
}

static void rtc_lock(void)
{
  RTC->WPR = 0xFFU;
}

/* Enter RTC init mode; returns false on timeout (LSE not running). */
static bool rtc_enter_init(void)
{
  SET_BIT(RTC->ISR, RTC_ISR_INIT);
  uint32_t t = 200000U;
  while (!READ_BIT(RTC->ISR, RTC_ISR_INITF) && --t) {}
  return (t != 0U);
}

static void rtc_exit_init(void)
{
  CLEAR_BIT(RTC->ISR, RTC_ISR_INIT);
}

/* Time of day in ms (SSR = 256 Hz down-counter).  After a SHIFTR operation SSR
 * can read above PREDIV_S for up to a second; the time is then one second less
 * than TR says, which the signed fraction below gives. */
static int32_t rtc_read_ms(void)
{
  uint32_t ss, tr;
  do {                         /* BYPSHAD: re-read until SSR/TR are coherent */
    ss = RTC->SSR;
    tr = RTC->TR;
  } while (ss != RTC->SSR || tr != RTC->TR);
  (void)RTC->DR;
  int32_t h = (int32_t)((((tr >> 20) & 0x3U) * 10U) + ((tr >> 16) & 0xFU));
  int32_t m = (int32_t)((((tr >> 12) & 0x7U) * 10U) + ((tr >>  8) & 0xFU));
  int32_t s = (int32_t)((((tr >>  4) & 0x7U) * 10U) + ( tr        & 0xFU));
  int32_t ms = (h * 3600 + m * 60 + s) * 1000
             + ((255 - (int32_t)(ss & 0xFFFFU)) * 1000) / 256;
  return (ms < 0) ? (ms + RTC_DAY_MS) : ms;
}

/* Write the time of day, ms = 0..86399999, to 1/256 s.  The calendar restarts
 * on the whole second when it leaves init mode; the fraction is added with the
 * shift register (one second more, minus SUBFS/256 s). */
static bool rtc_write_ms(int32_t ms)
{
  uint32_t sod  = (uint32_t)ms / 1000U;
  uint32_t frac = (((uint32_t)ms % 1000U) * 256U) / 1000U;      /* 0..255 */
  uint32_t h = sod / 3600U, m = (sod % 3600U) / 60U, s = sod % 60U;

  /* Pack BCD time register:
   *   [22:20] HT  [19:16] HU  [14:12] MNT  [11:8] MNU  [6:4] ST  [3:0] SU */
  uint32_t tr = ((h / 10U) << 20U) | ((h % 10U) << 16U)
              | ((m / 10U) << 12U) | ((m % 10U) <<  8U)
              | ((s / 10U) <<  4U) |  (s % 10U);

  rtc_unlock();
  if (!rtc_enter_init()) { rtc_lock(); return false; }
  RTC->TR = tr;
  rtc_exit_init();
  if (frac != 0U) {
    uint32_t t = 200000U;
    while (READ_BIT(RTC->ISR, RTC_ISR_SHPF) && --t) {}
    RTC->SHIFTR = RTC_SHIFTR_ADD1S | (256U - frac);
  }
  rtc_lock();
  return true;
}

/* LSE drive.  The reset value (lowest) is too weak for the crystal on this
 * board: it ran 4300 ppm slow (15 s an hour); at the highest drive it is within
 * 50 ppm.  The drive may only change while the LSE is stopped, so this runs
 * once; VBAT keeps the setting. */
static void rtc_lse_drive_high(void)
{
  if ((RCC->BDCR & RCC_BDCR_LSEDRV) == RCC_BDCR_LSEDRV) return;
  CLEAR_BIT(RCC->BDCR, RCC_BDCR_LSEON);
  uint32_t t0 = HAL_GetTick();
  while (READ_BIT(RCC->BDCR, RCC_BDCR_LSERDY) && (HAL_GetTick() - t0) < 100U) {}
  SET_BIT(RCC->BDCR, RCC_BDCR_LSEDRV);
  SET_BIT(RCC->BDCR, RCC_BDCR_LSEON);
  t0 = HAL_GetTick();
  while (!READ_BIT(RCC->BDCR, RCC_BDCR_LSERDY) && (HAL_GetTick() - t0) < 5000U) {}
}

/* ── RTC_Clock_Init ──────────────────────────────────────────────────────── */
void RTC_Clock_Init(void)
{
  /* Backup domain write access — may already be set by main.c DFU check */
  SET_BIT(PWR->CR1, PWR_CR1_DBP);
  SET_BIT(RCC->APB4ENR, RCC_APB4ENR_RTCAPBEN);
  __DSB();
  rtc_lse_drive_high();

  /* Check if RTC is already correctly configured (LSE selected + running) */
  uint32_t bdcr    = RCC->BDCR;
  bool     lse_rdy = ((bdcr & RCC_BDCR_LSERDY) != 0U);
  bool     rtc_en  = ((bdcr & RCC_BDCR_RTCEN)  != 0U);
  uint32_t rtc_sel = (bdcr & RCC_BDCR_RTCSEL);

  if (lse_rdy && rtc_en && (rtc_sel == RCC_BDCR_RTCSEL_0)) {
    /* RTC already running — just enable bypass shadow for direct reads */
    rtc_unlock();
    SET_BIT(RTC->CR, RTC_CR_BYPSHAD);
    rtc_lock();
    s_rtc_ok = true;
    return;
  }

  /* ── First-time configuration ── */

  /* RTCSEL is write-once only after it has been written: reset value 00 means
   * it can still be set directly.  Only force a backup-domain reset when it
   * already holds a wrong non-zero source — that reset also stops LSE. */
  if ((rtc_sel != 0U) && (rtc_sel != RCC_BDCR_RTCSEL_0)) {
    SET_BIT(RCC->BDCR, RCC_BDCR_BDRST);
    __DSB();
    CLEAR_BIT(RCC->BDCR, RCC_BDCR_BDRST);
    __DSB();
  }

  /* LSE normally still runs from SystemClock_Config; it only needs a restart
   * after the backup-domain reset above.  LSE crystals take hundreds of ms
   * (up to seconds) to start, so wait on the HAL tick, not a spin count. */
  if (!READ_BIT(RCC->BDCR, RCC_BDCR_LSERDY)) {
    SET_BIT(RCC->BDCR, RCC_BDCR_LSEON);
    uint32_t t0 = HAL_GetTick();
    while (!READ_BIT(RCC->BDCR, RCC_BDCR_LSERDY)) {
      if ((HAL_GetTick() - t0) > 5000U)
        return;  /* LSE failed to start — leave s_rtc_ok = false */
    }
  }

  /* Select LSE as RTC clock source */
  MODIFY_REG(RCC->BDCR, RCC_BDCR_RTCSEL, RCC_BDCR_RTCSEL_0);

  /* Enable RTC */
  SET_BIT(RCC->BDCR, RCC_BDCR_RTCEN);
  __DSB();

  /* Unlock + init mode */
  rtc_unlock();
  if (!rtc_enter_init()) { rtc_lock(); return; }

  /* PREDIV_A=127, PREDIV_S=255 → (128×256)=32768 Hz → 1 Hz */
  RTC->PRER = (127U << 16U) | 255U;

  /* 24-hour format, bypass shadow registers */
  CLEAR_BIT(RTC->CR, RTC_CR_FMT);
  SET_BIT(RTC->CR,   RTC_CR_BYPSHAD);

  /* Start at 00:00:00, date 01-01-01 (arbitrary, unused) */
  RTC->TR = 0U;
  RTC->DR = 0x00210101U;

  rtc_exit_init();
  rtc_lock();

  /* BKP1R = 0: time not yet set by user */
  RTC->BKP1R = 0U;

  s_rtc_ok = true;
}

/* ── RTC_Clock_IsSet ─────────────────────────────────────────────────────── */
bool RTC_Clock_IsSet(void)
{
  return s_rtc_ok && (RTC->BKP1R == RTC_CLOCK_MAGIC);
}

/* ── Set / shift ─────────────────────────────────────────────────────────── */
void RTC_Clock_SetMsOfDay(int32_t ms)
{
  ms %= RTC_DAY_MS;
  if (ms < 0) ms += RTC_DAY_MS;
  if (!s_rtc_ok || !rtc_write_ms(ms)) return;
  s_epoch++;
  /* Mark as user-set (survives soft reset; cleared by backup domain reset) */
  RTC->BKP1R = RTC_CLOCK_MAGIC;
}

void RTC_Clock_SetTime(uint8_t h, uint8_t m, uint8_t s)
{
  RTC_Clock_SetMsOfDay(((int32_t)h * 3600 + (int32_t)m * 60 + (int32_t)s) * 1000);
}

int32_t RTC_Clock_ShiftMs(int32_t shift_ms)
{
  if (!s_rtc_ok || shift_ms == 0) return 0;
  int32_t ms = (rtc_read_ms() + shift_ms % RTC_DAY_MS) % RTC_DAY_MS;
  if (ms < 0) ms += RTC_DAY_MS;
  return rtc_write_ms(ms) ? shift_ms : 0;
}

int32_t RTC_Clock_GetMsOfDay(void)
{
  return s_rtc_ok ? rtc_read_ms() : -1;
}

uint32_t RTC_Clock_Epoch(void)
{
  return s_epoch;
}

/* ── RTC_Clock_GetTime ───────────────────────────────────────────────────── */
void RTC_Clock_GetTime(uint8_t *h, uint8_t *m, uint8_t *s)
{
  if (!s_rtc_ok) { *h = 0U; *m = 0U; *s = 0U; return; }

  uint32_t sod = (uint32_t)rtc_read_ms() / 1000U;
  *h = (uint8_t)(sod / 3600U);
  *m = (uint8_t)((sod % 3600U) / 60U);
  *s = (uint8_t)(sod % 60U);
}
