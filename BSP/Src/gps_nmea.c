/**
  ******************************************************************************
  * @file    gps_nmea.c
  * @brief   GPS NMEA time sync — USART2 RX (PD6) → RTC.
  *
  *  ISR đẩy byte vào ring 256 B; GPS_NMEA_Poll (main-loop) ráp câu, kiểm
  *  checksum, parse $GxRMC.  Status 'A' (có fix) + giờ UTC hợp lệ → so với
  *  RTC (RTC = UTC + utc_offset_h).  Câu RMC có ngày thì so và ghi cả ngày.
  *
  *  Phần dưới giây: module phát cả chùm câu một lần mỗi giây, byte đầu ra
  *  khoảng GPSNMEA_BURST_LAG_MS sau sườn PPS của giây nó mô tả.  ISR ghi mốc
  *  đầu chùm (sau ≥ GPSNMEA_GAP_MS im lặng) nên giờ tính được tới ~0.1 s dù
  *  câu RMC nằm ở đâu trong chùm.  Lệch > GPSNMEA_DIFF_MIN_MS ở hai câu RMC
  *  liền nhau thì ghi lại RTC.  Module phát liên tục (không có khoảng lặng)
  *  → không có mốc, chỉ sửa khi lệch ≥ GPSNMEA_DIFF_COARSE_MS.
  ******************************************************************************
  */
#include "gps_nmea.h"
#include "rtc_clock.h"
#include "stm32h7xx_hal.h"
#include <string.h>

#define GPSNMEA_IRQ_PRIO   12U        /* dưới audio DMA (0) — như gps_cal   */
#define GPSNMEA_BAUD       9600U      /* mặc định NEO-6M/7M/8M/M10          */
#define GPSNMEA_LINE_MAX   90U        /* NMEA tối đa 82 ký tự               */
#define GPSNMEA_STALE_MS   3000U      /* không byte/fix > 3 s → NO_DATA/NO_FIX */
#define GPSNMEA_GAP_MS     150U       /* im lặng bấy lâu = byte kế mở chùm  */
#define GPSNMEA_BURST_LAG_MS 100      /* PPS → byte đầu của chùm (ước chừng) */
#define GPSNMEA_BURST_MAX_MS 1000U    /* mốc đầu chùm cũ hơn → không dùng   */
#define GPSNMEA_POLL_GAP_MS  250U     /* không poll bấy lâu → bỏ byte cũ    */
#define GPSNMEA_DIFF_MIN_MS    250    /* lệch RTC tối thiểu mới ghi lại     */
#define GPSNMEA_DIFF_COARSE_MS 2000   /* ... khi không có mốc đầu chùm      */
#define GPSNMEA_AGREE_MS       150    /* hai câu liền nhau phải khớp nhau   */
#define GPSNMEA_SET_GAP_MS 5000U      /* hai lần ghi RTC cách nhau ≥ 5 s    */

/* ── RX ring (ISR ghi head, Poll ghi tail; index uint8_t wrap tự nhiên) ── */
static volatile uint8_t s_rb[256];
static volatile uint8_t s_head;
static volatile uint8_t s_tail;   /* ISR đọc để check full */
static volatile uint32_t s_rx_ms;      /* tick của byte gần nhất            */
static volatile uint32_t s_burst_ms;   /* tick của byte mở chùm hiện tại    */

/* ── Parser / sync state (chỉ main-loop) ─────────────────────────────────── */
static char     s_line[GPSNMEA_LINE_MAX];
static uint8_t  s_len;
static bool     s_in_line;

static int32_t  s_utc_off_h;      /* RTC = UTC + offset (giờ nguyên)        */
static uint8_t  s_utc_h, s_utc_m, s_utc_s;
static int32_t  s_utc_frac_ms;    /* phần .sss của RMC                      */
static int32_t  s_utc_day;        /* ngày UTC (từ 1970), -1 = câu không có  */
static uint32_t s_line_burst_ms;  /* mốc đầu chùm của câu đang ráp          */
static int32_t  s_prev_diff_ms;   /* lệch ở câu RMC trước                   */
static bool     s_prev_diff_ok;   /* câu trước cũng lệch quá ngưỡng         */
static uint32_t s_last_poll_ms;
static uint32_t s_last_byte_ms, s_last_fix_ms, s_last_set_ms;
static bool     s_seen_byte, s_seen_fix;
static uint8_t  s_sats;           /* $GxGGA field 7 (số vệ tinh dùng)       */
static uint32_t s_last_gga_ms;
static GPSNMEA_Ant_t s_ant;       /* $GxTXT ANTENNA ... — module CASIC chỉ  */
                                  /* phát khi đổi trạng thái nên KHÔNG stale */

/* Counters — volatile để xem trực tiếp trong debugger */
volatile uint32_t dbg_gps_nmea_sentences;
volatile uint32_t dbg_gps_nmea_cksum_err;
volatile uint32_t dbg_gps_nmea_syncs;
volatile int32_t  dbg_gps_nmea_diff_ms;

/* ── ISR: chỉ buffer byte, lỗi line (ORE/FE/NE) xóa cờ rồi đọc tiếp ─────── */
void USART2_IRQHandler(void)
{
  uint32_t isr = USART2->ISR;
  if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) {
    USART2->ICR = USART_ICR_ORECF | USART_ICR_FECF
                | USART_ICR_NECF  | USART_ICR_PECF;
  }
  uint32_t now = HAL_GetTick();
  while (USART2->ISR & USART_ISR_RXNE_RXFNE) {
    if ((now - s_rx_ms) >= GPSNMEA_GAP_MS) s_burst_ms = now;
    s_rx_ms = now;
    uint8_t b    = (uint8_t)USART2->RDR;
    uint8_t next = (uint8_t)(s_head + 1U);
    if (next != s_tail) {             /* đầy → drop byte, parser tự phục hồi */
      s_rb[s_head] = b;
      s_head = next;
    }
  }
}

/* ── API ─────────────────────────────────────────────────────────────────── */
void GPS_NMEA_Init(void)
{
  __HAL_RCC_GPIOD_CLK_ENABLE();
  GPIO_InitTypeDef gi = {0};
  gi.Pin       = GPIO_PIN_6;              /* USART2_RX ← GPS TX */
  gi.Mode      = GPIO_MODE_AF_PP;
  gi.Alternate = GPIO_AF7_USART2;
  gi.Speed     = GPIO_SPEED_FREQ_LOW;
  gi.Pull      = GPIO_PULLUP;             /* không GPS → idle cao, im lặng */
  HAL_GPIO_Init(GPIOD, &gi);

  __HAL_RCC_USART2_CLK_ENABLE();
  USART2->CR1 = 0U;                       /* UE=0 trước khi cấu hình        */
  USART2->CR2 = 0U;
  USART2->CR3 = 0U;
  /* Kernel clock đọc runtime (rcc_pclk1 = 120 MHz với cấu hình hiện tại,
   * BRR = 12500).  Hằng cứng ở đây từng là bẫy: đổi clock tree qua
   * hw_config.py sẽ làm sai baud âm thầm và GPS chết không báo. */
  USART2->BRR = HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_USART2) / GPSNMEA_BAUD;
  USART2->ICR = 0xFFFFFFFFU;
  USART2->CR1 = USART_CR1_RE | USART_CR1_RXNEIE_RXFNEIE | USART_CR1_UE;

  HAL_NVIC_SetPriority(USART2_IRQn, GPSNMEA_IRQ_PRIO, 0U);
  HAL_NVIC_ClearPendingIRQ(USART2_IRQn);
  HAL_NVIC_EnableIRQ(USART2_IRQn);
}

void GPS_NMEA_SetUtcOffset(int32_t hours)
{
  if (hours < -12) hours = -12;
  if (hours >  14) hours =  14;
  s_utc_off_h = hours;
}

int32_t GPS_NMEA_GetUtcOffset(void)
{
  return s_utc_off_h;
}

/* ── RTC sync: so sánh vòng tròn trong ngày, chỉ ghi khi đáng ─────────────── */
static void nmea_try_sync(void)
{
  uint32_t now   = HAL_GetTick();
  uint32_t since = now - s_line_burst_ms;
  bool     fine  = (since <= GPSNMEA_BURST_MAX_MS);

  int32_t t = ((int32_t)s_utc_h * 3600 + (int32_t)s_utc_m * 60 + (int32_t)s_utc_s
               + s_utc_off_h * 3600) * 1000
            + s_utc_frac_ms + (fine ? (int32_t)since + GPSNMEA_BURST_LAG_MS : 0);
  int32_t day = s_utc_day;
  if (t < 0)         { t += 86400000; if (day >= 0) day--; }
  if (t >= 86400000) { t -= 86400000; if (day >= 0) day++; }

  int32_t rtc_day;
  int32_t rtc = RTC_Clock_Read(&rtc_day);
  if (rtc < 0) return;                       /* RTC không chạy */
  int32_t diff = t - rtc;
  if (diff >  43200000) diff -= 86400000;
  if (diff < -43200000) diff += 86400000;
  bool no_date = (day >= 0) && !RTC_Clock_DateIsSet();
  if (day >= 0 && !no_date) {                /* sai cả ngày: tính luôn vào độ lệch */
    int64_t full = (int64_t)(day - rtc_day) * 86400000 + (t - rtc);
    if (full >  1000000000) full =  1000000000;
    if (full < -1000000000) full = -1000000000;
    diff = (int32_t)full;
  }
  dbg_gps_nmea_diff_ms = diff;

  if (RTC_Clock_IsSet()) {
    int32_t lim  = fine ? GPSNMEA_DIFF_MIN_MS : GPSNMEA_DIFF_COARSE_MS;
    int32_t step = diff - s_prev_diff_ms;
    bool    prev = s_prev_diff_ok;
    s_prev_diff_ms = diff;
    s_prev_diff_ok = (no_date || diff > lim || diff < -lim);
    if (!s_prev_diff_ok) return;
    if (!prev) return;                       /* chờ câu sau xác nhận */
    if (fine && (step > GPSNMEA_AGREE_MS || step < -GPSNMEA_AGREE_MS)) return;
  }
  if (s_last_set_ms != 0U && (now - s_last_set_ms) < GPSNMEA_SET_GAP_MS)
    return;

  if (day >= 0) RTC_Clock_SetDateTime(day, t);
  else          RTC_Clock_SetMsOfDay(t);
  s_last_set_ms  = now;
  s_prev_diff_ok = false;
  dbg_gps_nmea_syncs++;
}

/* ── Vị trí ký tự đầu của field n (field 0 = "$GxXXX"); = star nếu thiếu ─── */
static uint8_t nmea_field(uint8_t n, uint8_t star)
{
  uint8_t i = 0U;
  while (n > 0U && i < star) {
    if (s_line[i] == ',') n--;
    i++;
  }
  return (n == 0U) ? i : star;
}

/* Field 9 của RMC: ddmmyy → ngày từ 1970; -1 = rỗng/sai.  Năm trước 2026 là module
 * đếm tuần GPS bị tràn: bỏ. */
static int32_t nmea_rmc_day(uint8_t star)
{
  uint8_t i = nmea_field(9U, star);
  int32_t v[3];
  if ((uint8_t)(star - i) < 6U) return -1;
  for (uint8_t k = 0U; k < 3U; k++) {
    char a = s_line[i + 2U * k], b = s_line[i + 2U * k + 1U];
    if (a < '0' || a > '9' || b < '0' || b > '9') return -1;
    v[k] = (a - '0') * 10 + (b - '0');
  }
  if (v[0] < 1 || v[0] > 31 || v[1] < 1 || v[1] > 12 || v[2] < 26) return -1;
  return RTC_Clock_DayFromDate(2000 + v[2], v[1], v[0]);
}

/* $GxGGA,time,lat,N,lon,E,quality,numSV,... — chỉ lấy numSV (field 7) */
static void nmea_gga(uint8_t star)
{
  uint8_t  i = nmea_field(7U, star);
  uint16_t n = 0U;
  while (i < star && s_line[i] >= '0' && s_line[i] <= '9') {
    n = (uint16_t)(n * 10U + (uint16_t)(s_line[i] - '0'));
    if (n > 99U) n = 99U;
    i++;
  }
  s_sats        = (uint8_t)n;
  s_last_gga_ms = HAL_GetTick();
}

/* $GxTXT,01,01,01,ANTENNA OK|OPEN|SHORT — CASIC (GP-02/ATGM336H) */
static void nmea_txt(uint8_t star)
{
  uint8_t i = nmea_field(4U, star);
  if ((uint8_t)(star - i) < 10U || memcmp(&s_line[i], "ANTENNA ", 8U) != 0)
    return;
  const char *st = &s_line[i + 8U];
  if      (st[0] == 'O' && st[1] == 'K')  s_ant = GPSNMEA_ANT_OK;
  else if (st[0] == 'O' && st[1] == 'P')  s_ant = GPSNMEA_ANT_OPEN;
  else if (st[0] == 'S' && st[1] == 'H')  s_ant = GPSNMEA_ANT_SHORT;
}

/* ── Một câu hoàn chỉnh "$....*hh" (không CR/LF) ─────────────────────────── */
static void nmea_line(void)
{
  /* Checksum: XOR các byte giữa '$' và '*' */
  if (s_len < 9U || s_line[0] != '$') { dbg_gps_nmea_cksum_err++; return; }
  uint8_t star = 0U;
  for (uint8_t i = (uint8_t)(s_len - 1U); i > 0U; i--) {
    if (s_line[i] == '*') { star = i; break; }
  }
  if (star == 0U || (uint8_t)(s_len - star) != 3U) { dbg_gps_nmea_cksum_err++; return; }
  uint8_t cs = 0U;
  for (uint8_t i = 1U; i < star; i++) cs ^= (uint8_t)s_line[i];
  uint8_t rx = 0U;
  for (uint8_t i = 1U; i <= 2U; i++) {
    char c = s_line[star + i];
    rx <<= 4;
    if      (c >= '0' && c <= '9') rx |= (uint8_t)(c - '0');
    else if (c >= 'A' && c <= 'F') rx |= (uint8_t)(c - 'A' + 10);
    else { dbg_gps_nmea_cksum_err++; return; }
  }
  if (cs != rx) { dbg_gps_nmea_cksum_err++; return; }

  dbg_gps_nmea_sentences++;

  if (star < 6U) return;
  if (s_line[3] == 'G' && s_line[4] == 'G' && s_line[5] == 'A') { nmea_gga(star); return; }
  if (s_line[3] == 'T' && s_line[4] == 'X' && s_line[5] == 'T') { nmea_txt(star); return; }

  /* Còn lại chỉ quan tâm RMC (talker 2 ký tự bất kỳ): $GxRMC,hhmmss.ss,A,... */
  if (s_line[3] != 'R' || s_line[4] != 'M' || s_line[5] != 'C')
    return;

  /* Field 1 = time, field 2 = status, field 9 = ngày */
  uint8_t f1 = 7U;                       /* sau "$GxRMC,"                   */
  if (s_line[6] != ',') return;
  /* hhmmss — 6 chữ số liền, rồi tới 3 chữ số phần lẻ */
  for (uint8_t i = 0U; i < 6U; i++) {
    if (f1 + i >= star || s_line[f1 + i] < '0' || s_line[f1 + i] > '9')
      return;                            /* time rỗng (chưa có giờ) → bỏ    */
  }
  uint8_t h = (uint8_t)((s_line[f1]     - '0') * 10 + (s_line[f1 + 1U] - '0'));
  uint8_t m = (uint8_t)((s_line[f1 + 2U] - '0') * 10 + (s_line[f1 + 3U] - '0'));
  uint8_t s = (uint8_t)((s_line[f1 + 4U] - '0') * 10 + (s_line[f1 + 5U] - '0'));
  if (h > 23U || m > 59U || s > 60U) return;
  int32_t frac = 0;
  if (f1 + 6U < star && s_line[f1 + 6U] == '.') {
    int32_t w = 100;
    for (uint8_t k = (uint8_t)(f1 + 7U);
         k < star && w > 0 && s_line[k] >= '0' && s_line[k] <= '9'; k++, w /= 10)
      frac += (int32_t)(s_line[k] - '0') * w;
  }

  /* Nhảy tới field 2 (status) */
  uint8_t i = f1;
  while (i < star && s_line[i] != ',') i++;
  if (i + 1U >= star || s_line[i + 1U] != 'A')
    return;                              /* 'V' = chưa fix → giờ chưa tin   */

  s_utc_h = h; s_utc_m = m; s_utc_s = s; s_utc_frac_ms = frac;
  s_utc_day = nmea_rmc_day(star);
  s_seen_fix    = true;
  s_last_fix_ms = HAL_GetTick();
  nmea_try_sync();
}

void GPS_NMEA_Poll(void)
{
  uint32_t now = HAL_GetTick();
  bool     gap = (now - s_last_poll_ms) > GPSNMEA_POLL_GAP_MS;
  s_last_poll_ms = now;
  if (s_tail == s_head) return;
  s_last_byte_ms = now;
  s_seen_byte    = true;
  if (gap) {
    /* Vòng lặp vừa bị một màn hình giữ: byte trong ring là của các giây trước
     * và ring có thể đã đầy giữa chừng → giờ trong đó không còn đúng. */
    s_tail    = s_head;
    s_in_line = false;
    s_len     = 0U;
    return;
  }

  while (s_tail != s_head) {
    char b = (char)s_rb[s_tail];
    s_tail++;
    if (b == '$') {                      /* luôn restart tại '$'            */
      s_line[0] = '$';
      s_len     = 1U;
      s_in_line = true;
      s_line_burst_ms = s_burst_ms;
    } else if (!s_in_line) {
      /* rác giữa các câu — bỏ */
    } else if (b == '\r' || b == '\n') {
      s_in_line = false;
      if (s_len > 1U) nmea_line();
      s_len = 0U;
    } else if (s_len < GPSNMEA_LINE_MAX - 1U) {
      s_line[s_len++] = b;
    } else {                             /* câu quá dài → hỏng, chờ '$' mới */
      s_in_line = false;
      s_len     = 0U;
    }
  }
}

void GPS_NMEA_GetStatus(GPSNMEA_Status_t *out)
{
  uint32_t now = HAL_GetTick();
  out->utc_h       = s_utc_h;
  out->utc_m       = s_utc_m;
  out->utc_s       = s_utc_s;
  out->sentences   = dbg_gps_nmea_sentences;
  out->cksum_err   = dbg_gps_nmea_cksum_err;
  out->rtc_syncs   = dbg_gps_nmea_syncs;
  out->last_diff_s = dbg_gps_nmea_diff_ms / 1000;
  if (!s_seen_byte || (now - s_last_byte_ms) > GPSNMEA_STALE_MS)
    out->state = GPSNMEA_NO_DATA;
  else if (!s_seen_fix || (now - s_last_fix_ms) > GPSNMEA_STALE_MS)
    out->state = GPSNMEA_NO_FIX;
  else
    out->state = GPSNMEA_OK;
  out->seen = s_seen_byte;
  out->sats = (s_last_gga_ms != 0U && (now - s_last_gga_ms) <= GPSNMEA_STALE_MS)
              ? s_sats : 0U;
  out->ant  = (out->state == GPSNMEA_NO_DATA) ? GPSNMEA_ANT_UNKNOWN : s_ant;
}
