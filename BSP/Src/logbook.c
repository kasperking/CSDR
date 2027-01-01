/**
  * @file  logbook.c
  * @brief FT8 contacts in the SPI flash (see logbook.h)
  */
#include "logbook.h"
#include "w25q.h"
#include "rtc_clock.h"
#include "gps_nmea.h"
#include <string.h>

#define PER_SECTOR   (W25Q_SECTOR_SIZE / FLASH_LOG_REC_SIZE)         /* 64   */
#define SLOTS        (FLASH_LOG_SECTORS * PER_SECTOR)                /* 4096 */
#define QUEUE        4U
#define TRIES        4U       /* a record that reads back wrong goes to the next place */

_Static_assert(sizeof(LogRecord_t) == FLASH_LOG_REC_SIZE, "LogRecord_t size");

static bool        s_ok;              /* chip there and large enough             */
static uint32_t    s_next;            /* number of the next record               */
static uint32_t    s_base;            /* first one still part of the log         */
static LogRecord_t s_queue[QUEUE];    /* [0] is being written while s_writing    */
static uint8_t     s_queued;
static bool        s_writing;
static uint8_t     s_tries;
static uint32_t    s_lost;

static uint32_t rec_addr(uint32_t seq)
{
  return FLASH_ADDR_LOG + (seq % SLOTS) * FLASH_LOG_REC_SIZE;
}

static uint32_t rec_crc(const LogRecord_t *r)
{
  return W25Q_Crc32((const uint8_t *)r, sizeof(*r) - sizeof(r->crc32));
}

/* Valid record in this place, whatever its number */
static bool read_slot(uint32_t slot, LogRecord_t *r)
{
  return W25Q_Read(&g_flash, rec_addr(slot), (uint8_t *)r, sizeof(*r)) == HAL_OK
      && r->magic == LOGBOOK_MAGIC && r->seq % SLOTS == slot % SLOTS && r->crc32 == rec_crc(r);
}

/* Find the newest record: the sector with the highest numbers, then its last
 * valid record.  Sectors fill from the front; reading goes on past a damaged
 * record but stops at an empty place. */
void LogBook_Init(void)
{
  LogRecord_t r;
  s_ok = g_flash.present
      && FLASH_ADDR_LOG + FLASH_LOG_SECTORS * W25Q_SECTOR_SIZE <= W25Q_TOTAL_SIZE;
  s_next = s_base = 0U;
  s_queued = 0U;
  s_writing = false;
  if (!s_ok) return;
  for (uint32_t sec = 0U; sec < FLASH_LOG_SECTORS; sec++) {
    for (uint32_t i = 0U; i < PER_SECTOR; i++) {
      if (read_slot(sec * PER_SECTOR + i, &r)) {
        if (r.seq >= s_next) { s_next = r.seq + 1U; s_base = r.base; }
        else if (i == 0U) break;            /* an older sector: nothing newer in it */
      } else if (r.magic == 0xFFFFFFFFUL) {
        break;
      }
    }
  }
}

/* The sector of the newest record has been erased for it: what was there before,
 * 4096 numbers earlier, is gone. */
static uint32_t log_first(void)
{
  uint32_t first = 0U;
  if (s_next > 0U) {
    uint32_t end = ((s_next - 1U) / PER_SECTOR + 1U) * PER_SECTOR;
    if (end > SLOTS) first = end - SLOTS;
  }
  return (s_base > first) ? s_base : first;
}

void LogBook_Range(uint32_t *first, uint32_t *next)
{
  *first = log_first();
  *next  = s_next;
}

uint32_t LogBook_Capacity(void) { return s_ok ? (SLOTS - PER_SECTOR) : 0U; }
bool     LogBook_Busy(void)     { return s_queued != 0U; }
uint32_t LogBook_Lost(void)     { return s_lost; }

bool LogBook_Read(uint32_t seq, LogRecord_t *r)
{
  return s_ok && read_slot(seq, r) && r->seq == seq;
}

static void write_start(void)
{
  LogRecord_t *r = &s_queue[0];
  r->magic = LOGBOOK_MAGIC;
  r->seq   = s_next;
  r->base  = (r->kind == LOGBOOK_CLEAR) ? (s_next + 1U) : log_first();
  r->crc32 = rec_crc(r);
  s_writing = Flash_LogWrite(&g_flash, rec_addr(s_next), r, s_next % PER_SECTOR == 0U) == HAL_OK;
}

void LogBook_Tick(void)
{
  if (s_queued == 0U) return;
  if (s_writing) {
    if (Flash_SaveBusy()) return;           /* this record, or another save: cannot read */
    LogRecord_t back;
    bool good = W25Q_Read(&g_flash, rec_addr(s_next), (uint8_t *)&back, sizeof(back)) == HAL_OK
             && memcmp(&back, &s_queue[0], sizeof(back)) == 0;
    s_writing = false;
    s_next++;                               /* good or spoilt, this place is used */
    if (good || ++s_tries >= TRIES) {
      if (good) s_base = back.base;
      else      s_lost++;
      s_tries = 0U;
      s_queued--;
      memmove(&s_queue[0], &s_queue[1], s_queued * sizeof(s_queue[0]));
    }
    if (s_queued == 0U) return;
  }
  write_start();
}

static bool enqueue(const LogRecord_t *r)
{
  if (!s_ok || s_queued >= QUEUE) return false;
  s_queue[s_queued++] = *r;
  LogBook_Tick();                           /* in the flash engine at once: power-off waits for it */
  return true;
}

bool LogBook_Add(const LogRecord_t *r)
{
  LogRecord_t c = *r;
  c.kind  = LOGBOOK_CONTACT;
  c.spare = 0U;
  return enqueue(&c);
}

bool LogBook_Clear(void)
{
  LogRecord_t c;
  memset(&c, 0, sizeof(c));
  c.kind = LOGBOOK_CLEAR;
  c.t_on = c.t_off = LogBook_Now();
  return enqueue(&c);
}

uint32_t LogBook_Now(void)
{
  int32_t day;
  int32_t ms = RTC_Clock_Read(&day);
  if (ms < 0) ms = 0;
  int32_t s = ms / 1000 - GPS_NMEA_GetUtcOffset() * 3600;
  if (!RTC_Clock_DateIsSet()) return (uint32_t)((s + 86400) % 86400);
  return (uint32_t)day * 86400U + (uint32_t)s;
}
