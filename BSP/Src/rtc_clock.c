#include "rtc_clock.h"
#include "stm32h7xx_hal.h"

/* BKP1R magic — indicates that SetTime has been called at least once */
#define RTC_CLOCK_MAGIC  0x52544300UL  /* "RTC\0" */
/* BKP8R magic: the date has been set (BKP2R..BKP7R belong to runtime_diag.c) */
#define RTC_DATE_MAGIC   0x44415445UL  /* "DATE" */

#define RTC_DAY_MS       86400000
#define RTC_DAY_MIN      10957         /* 2000-01-01 */
#define RTC_DAY_MAX      47481         /* 2099-12-31 */
#define LSE_START_MS     3000U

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

/* Days since 1970-01-01 <-> calendar date (Gregorian, year >= 1970) */
int32_t RTC_Clock_DayFromDate(int32_t y, int32_t m, int32_t d)
{
  if (m <= 2) { y--; m += 12; }                 /* the year starts in March */
  return 365 * y + y / 4 - y / 100 + y / 400 + (153 * (m - 3) + 2) / 5 + d - 719469;
}

void RTC_Clock_DateFromDay(int32_t day, int32_t *y, int32_t *m, int32_t *d)
{
  int32_t z   = day + 719468;
  int32_t era = z / 146097, doe = z % 146097;
  int32_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
  int32_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
  int32_t mp  = (5 * doy + 2) / 153;
  *d = doy - (153 * mp + 2) / 5 + 1;
  *m = (mp < 10) ? (mp + 3) : (mp - 9);
  *y = yoe + era * 400 + ((*m <= 2) ? 1 : 0);
}

/* Time of day in ms (SSR = 256 Hz down-counter).  After a SHIFTR operation SSR
 * can read above PREDIV_S for up to a second; the time is then one second less
 * than TR says, which the signed fraction below gives. */
static int32_t rtc_read(int32_t *day)
{
  uint32_t ss, tr, dr;
  do {                         /* BYPSHAD: re-read until all three are coherent */
    ss = RTC->SSR;
    tr = RTC->TR;
    dr = RTC->DR;
  } while (ss != RTC->SSR || tr != RTC->TR || dr != RTC->DR);
  int32_t h = (int32_t)((((tr >> 20) & 0x3U) * 10U) + ((tr >> 16) & 0xFU));
  int32_t m = (int32_t)((((tr >> 12) & 0x7U) * 10U) + ((tr >>  8) & 0xFU));
  int32_t s = (int32_t)((((tr >>  4) & 0x7U) * 10U) + ( tr        & 0xFU));
  int32_t ms = (h * 3600 + m * 60 + s) * 1000
             + ((255 - (int32_t)(ss & 0xFFFFU)) * 1000) / 256;
  *day = RTC_Clock_DayFromDate(2000 + (int32_t)((((dr >> 20) & 0xFU) * 10U) + ((dr >> 16) & 0xFU)),
                               (int32_t)((((dr >> 12) & 0x1U) * 10U) + ((dr >> 8) & 0xFU)),
                               (int32_t)((((dr >>  4) & 0x3U) * 10U) + ( dr       & 0xFU)));
  if (ms < 0) { ms += RTC_DAY_MS; (*day)--; }
  return ms;
}

/* Write day and time of day, ms = 0..86399999, to 1/256 s.  The calendar restarts
 * on the whole second when it leaves init mode; the fraction is added with the
 * shift register (one second more, minus SUBFS/256 s). */
static bool rtc_write(int32_t day, int32_t ms)
{
  uint32_t sod  = (uint32_t)ms / 1000U;
  uint32_t frac = (((uint32_t)ms % 1000U) * 256U) / 1000U;      /* 0..255 */
  uint32_t h = sod / 3600U, m = (sod % 3600U) / 60U, s = sod % 60U;

  /* Pack BCD time register:
   *   [22:20] HT  [19:16] HU  [14:12] MNT  [11:8] MNU  [6:4] ST  [3:0] SU */
  uint32_t tr = ((h / 10U) << 20U) | ((h % 10U) << 16U)
              | ((m / 10U) << 12U) | ((m % 10U) <<  8U)
              | ((s / 10U) <<  4U) |  (s % 10U);

  /* Date register: [23:16] year  [15:13] weekday 1..7 = Mon..Sun  [12:8] month  [5:0] day */
  if (day < RTC_DAY_MIN || day > RTC_DAY_MAX) day = RTC_DAY_MIN;
  int32_t yy, mo, dd;
  RTC_Clock_DateFromDay(day, &yy, &mo, &dd);
  yy -= 2000;
  uint32_t dr = ((uint32_t)(yy / 10) << 20U) | ((uint32_t)(yy % 10) << 16U)
              | ((uint32_t)((day + 3) % 7 + 1) << 13U)
              | ((uint32_t)(mo / 10) << 12U) | ((uint32_t)(mo % 10) << 8U)
              | ((uint32_t)(dd / 10) <<  4U) |  (uint32_t)(dd % 10);

  rtc_unlock();
  if (!rtc_enter_init()) { rtc_lock(); return false; }
  RTC->TR = tr;
  RTC->DR = dr;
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
 * 50 ppm.  The drive may only change while the LSE is stopped, so this does
 * something once; VBAT keeps the setting. */
void RTC_Clock_StartLse(void)
{
  if ((RCC->BDCR & RCC_BDCR_LSEDRV) != RCC_BDCR_LSEDRV) {
    CLEAR_BIT(RCC->BDCR, RCC_BDCR_LSEON);
    uint32_t t0 = HAL_GetTick();
    while (READ_BIT(RCC->BDCR, RCC_BDCR_LSERDY) && (HAL_GetTick() - t0) < 100U) {}
    SET_BIT(RCC->BDCR, RCC_BDCR_LSEDRV);
  }
  SET_BIT(RCC->BDCR, RCC_BDCR_LSEON);
}

/* ── RTC_Clock_Init ──────────────────────────────────────────────────────── */
void RTC_Clock_Init(void)
{
  /* Backup domain write access — may already be set by main.c DFU check */
  SET_BIT(PWR->CR1, PWR_CR1_DBP);
  SET_BIT(RCC->APB4ENR, RCC_APB4ENR_RTCAPBEN);
  __DSB();

  /* RTCSEL is write-once only after it has been written: reset value 00 means
   * it can still be set directly.  Only force a backup-domain reset when it
   * already holds a wrong non-zero source — that reset also stops LSE. */
  uint32_t sel = RCC->BDCR & RCC_BDCR_RTCSEL;
  if ((sel != 0U) && (sel != RCC_BDCR_RTCSEL_0)) {
    SET_BIT(RCC->BDCR, RCC_BDCR_BDRST);
    __DSB();
    CLEAR_BIT(RCC->BDCR, RCC_BDCR_BDRST);
    __DSB();
  }

  /* The LSE runs from VBAT, or was started at the top of main().  0.3-0.6 s here,
   * the datasheet says 2 s.  A dead crystal costs the clock only, not the radio:
   * SystemClock_Config must not wait for it. */
  RTC_Clock_StartLse();
  uint32_t t0 = HAL_GetTick();
  while (!READ_BIT(RCC->BDCR, RCC_BDCR_LSERDY)) {
    if ((HAL_GetTick() - t0) > LSE_START_MS) return;   /* s_rtc_ok stays false */
  }

  /* Check if RTC is already correctly configured (LSE selected + running) */
  uint32_t bdcr = RCC->BDCR;
  if ((bdcr & RCC_BDCR_RTCEN) != 0U && (bdcr & RCC_BDCR_RTCSEL) == RCC_BDCR_RTCSEL_0) {
    /* RTC already running — just enable bypass shadow for direct reads */
    rtc_unlock();
    SET_BIT(RTC->CR, RTC_CR_BYPSHAD);
    rtc_lock();
    s_rtc_ok = true;
    return;
  }

  /* ── First-time configuration ── */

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

  /* Start at 00:00:00, 2021-01-01 (means nothing until the date is set) */
  RTC->TR = 0U;
  RTC->DR = 0x00210101U;

  rtc_exit_init();
  rtc_lock();

  /* Neither time nor date has been set */
  RTC->BKP1R = 0U;
  RTC->BKP8R = 0U;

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
  if (!s_rtc_ok) return;
  int32_t day;
  (void)rtc_read(&day);
  if (!rtc_write(day, ms)) return;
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
  int32_t day;
  int32_t ms = rtc_read(&day) + shift_ms % RTC_DAY_MS;
  day += shift_ms / RTC_DAY_MS;
  if (ms < 0)           { ms += RTC_DAY_MS; day--; }
  if (ms >= RTC_DAY_MS) { ms -= RTC_DAY_MS; day++; }
  return rtc_write(day, ms) ? shift_ms : 0;
}

/* ── Date ────────────────────────────────────────────────────────────────── */
bool RTC_Clock_DateIsSet(void)
{
  return s_rtc_ok && (RTC->BKP8R == RTC_DATE_MAGIC);
}

int32_t RTC_Clock_Read(int32_t *day)
{
  *day = RTC_DAY_MIN;
  return s_rtc_ok ? rtc_read(day) : -1;
}

void RTC_Clock_SetDate(int32_t day)
{
  int32_t old;
  if (!s_rtc_ok || day < RTC_DAY_MIN || day > RTC_DAY_MAX) return;
  int32_t ms = rtc_read(&old);
  if (day != old && !rtc_write(day, ms)) return;
  RTC->BKP8R = RTC_DATE_MAGIC;
}

void RTC_Clock_SetDateTime(int32_t day, int32_t ms)
{
  if (!s_rtc_ok || day < RTC_DAY_MIN || day > RTC_DAY_MAX
      || ms < 0 || ms >= RTC_DAY_MS || !rtc_write(day, ms)) return;
  s_epoch++;
  RTC->BKP1R = RTC_CLOCK_MAGIC;
  RTC->BKP8R = RTC_DATE_MAGIC;
}

int32_t RTC_Clock_GetMsOfDay(void)
{
  int32_t day;
  return RTC_Clock_Read(&day);
}

uint32_t RTC_Clock_Epoch(void)
{
  return s_epoch;
}

/* ── RTC_Clock_GetTime ───────────────────────────────────────────────────── */
void RTC_Clock_GetTime(uint8_t *h, uint8_t *m, uint8_t *s)
{
  if (!s_rtc_ok) { *h = 0U; *m = 0U; *s = 0U; return; }

  int32_t day;
  uint32_t sod = (uint32_t)rtc_read(&day) / 1000U;
  *h = (uint8_t)(sod / 3600U);
  *m = (uint8_t)((sod % 3600U) / 60U);
  *s = (uint8_t)(sod % 60U);
}
