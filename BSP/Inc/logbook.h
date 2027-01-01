/**
  ******************************************************************************
  * @file    logbook.h
  * @brief   FT8 contacts kept in the SPI flash, read out by the PC tool
  *
  *  The log area (FLASH_ADDR_LOG, 64 sectors) holds 4096 records of 64 bytes.
  *  Record number n ("seq", never reused) lies at n modulo 4096, so a record is
  *  found without an index, and a sector is erased only when its first record is
  *  written: once every 64 contacts.  When all is full the 64 oldest go.
  *
  *  "Clear" writes a record of its own that says where the log starts now; every
  *  later record repeats that number.  Nothing is erased and a power cut cannot
  *  leave half a log.  A damaged record is skipped, never a reason to stop.
  ******************************************************************************
  */
#ifndef __LOGBOOK_H
#define __LOGBOOK_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

#define LOGBOOK_MAGIC       0x31474F4CUL   /* "LOG1" */
#define LOGBOOK_CONTACT     0U
#define LOGBOOK_CLEAR       1U
#define LOGBOOK_NO_DATE_S   86400U         /* a time below this is a time of day only */

/* Texts are NUL-padded and may fill their field.  Sent to the PC as it is. */
typedef struct {
  uint32_t magic;
  uint32_t seq;          /* number of this record                          */
  uint32_t base;         /* first record that is still part of the log     */
  uint32_t t_on, t_off;  /* UTC, seconds since 1970; no date: < 86400      */
  uint32_t freq_hz;      /* our transmit frequency                         */
  char     call[12];
  char     grid[4];
  char     my_call[12];
  char     my_grid[4];
  int8_t   rpt_sent, rpt_rcvd;   /* dB */
  uint8_t  kind;         /* LOGBOOK_CONTACT or LOGBOOK_CLEAR               */
  uint8_t  spare;
  uint32_t crc32;        /* over everything before                         */
} LogRecord_t;

/* Boot, after W25Q_Init. */
void     LogBook_Init(void);

/* Queue one contact; magic, seq, base, kind and crc32 are filled in here.
 * false = no flash, or too many waiting. */
bool     LogBook_Add(const LogRecord_t *r);
bool     LogBook_Clear(void);

/* Every main loop turn and in full-screen pages, right after Flash_SaveTick(). */
void     LogBook_Tick(void);

/* Records first..next-1 are in the flash. */
void     LogBook_Range(uint32_t *first, uint32_t *next);
uint32_t LogBook_Capacity(void);           /* contacts kept at least, 0 = no flash */
bool     LogBook_Busy(void);               /* a record is not written yet     */
uint32_t LogBook_Lost(void);               /* records that could not be written */

/* Read record seq.  false = damaged or not there.  Only while !Flash_SaveBusy(). */
bool     LogBook_Read(uint32_t seq, LogRecord_t *r);

/* Now, UTC, as in t_on */
uint32_t LogBook_Now(void);

#ifdef __cplusplus
}
#endif
#endif /* __LOGBOOK_H */
