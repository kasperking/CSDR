#ifndef __RTC_CLOCK_H
#define __RTC_CLOCK_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/*
 * rtc_clock.h — bare-metal STM32H7 RTC driver (LSE, 24-hour BCD)
 *
 *  Clock source : LSE 32.768 kHz (started at the top of main(), not waited for)
 *  Prescalers   : PREDIV_A=127, PREDIV_S=255 → (128×256)=32768 → 1 Hz tick
 *  Persistence  : RTC keeps time across soft-reset and power-off when VBAT
 *                 is connected; BKP1R magic tracks whether time has been set.
 *
 *  Call RTC_Clock_Init() once at boot (before CSDR_Init flash restore).
 *  Call RTC_Clock_SetTime() to set time (also marks BKP1R as valid).
 *  Call RTC_Clock_GetTime() to read current HH:MM:SS from RTC counters.
 *  Call RTC_Clock_IsSet() to check if a user-set time is available.
 *
 *  The calendar also keeps the date, as days since 1970-01-01 here.  It is set
 *  separately (GPS, PC tool, menu) and BKP8R tells whether it ever was.  Time and
 *  date are local: UTC + the Time Zone setting.
 */

/* Start the 32 kHz crystal without waiting for it.  Needs backup-domain write
 * access (PWR_CR1_DBP). */
void RTC_Clock_StartLse(void);
void RTC_Clock_Init(void);
void RTC_Clock_SetTime(uint8_t h, uint8_t m, uint8_t s);
void RTC_Clock_GetTime(uint8_t *h, uint8_t *m, uint8_t *s);
bool RTC_Clock_IsSet(void);

/* Time of day in ms, 1/256 s resolution; -1 when the RTC is not running.
 * SetMsOfDay marks the clock as set, as SetTime does. */
int32_t RTC_Clock_GetMsOfDay(void);
void    RTC_Clock_SetMsOfDay(int32_t ms);

/* Goes up each time the clock is set (by hand or from GPS), not on ShiftMs:
 * anything learnt against the old time is then void. */
uint32_t RTC_Clock_Epoch(void);

/* Day and ms of day read together; -1 when the RTC is not running.  The day means
 * nothing until RTC_Clock_DateIsSet(). */
int32_t RTC_Clock_Read(int32_t *day);
bool    RTC_Clock_DateIsSet(void);
void    RTC_Clock_SetDate(int32_t day);                /* the time goes on */
void    RTC_Clock_SetDateTime(int32_t day, int32_t ms);
int32_t RTC_Clock_DayFromDate(int32_t y, int32_t m, int32_t d);
void    RTC_Clock_DateFromDay(int32_t day, int32_t *y, int32_t *m, int32_t *d);

/* Shift the running calendar by shift_ms (positive = advance), to 1/256 s.
 * Returns the shift applied: 0 when the RTC is not running.
 * Does NOT touch BKP1R (user-set flag stays as-is). */
int32_t RTC_Clock_ShiftMs(int32_t shift_ms);

#ifdef __cplusplus
}
#endif
#endif /* __RTC_CLOCK_H */
