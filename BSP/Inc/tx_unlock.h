/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    tx_unlock.h
  * @brief   Out-of-band TX limiter + secret-code unlock (MARS/CAP-style)
  *
  *  Policy
  *  ------
  *  By default the transmitter is gated to the amateur band edges declared in
  *  bpf_lpf.h (BAND_FREQ_MIN / BAND_FREQ_MAX): a new TX keying whose carrier
  *  falls outside every ham band is refused.  An operator who is authorised to
  *  transmit outside the ham bands (e.g. MARS / CAP / service test) obtains a
  *  signed license from the vendor and applies it on the (hidden) front-panel
  *  screen — physical presence is required.
  *
  *  License (audit 2026-12-09 redesign)
  *  -----------------------------------
  *  Ed25519 signature (tools/txul_sign.py, private key held by the vendor)
  *  over the device UID + the next unlock sequence number.  The firmware holds
  *  ONLY the public key (txul_pubkey.h): dumping or reversing the image does
  *  not yield a way to make licenses.  One license = one radio, one unlock
  *  (re-locking and unlocking again needs a new one).  It is delivered into
  *  FLASH_ADDR_TX_LICENSE over USB and checked when the operator confirms.
  *  Limit (by design, documented): someone who rewrites the firmware itself
  *  can remove the gate — that is a deliberate, unlawful modification.
  *
  *  Audit trail ("leaves a trace")
  *  ------------------------------
  *  Every unlock, re-lock, refused license, and out-of-band transmission is
  *  recorded in a dedicated flash sector (FLASH_ADDR_TX_UNLOCK) together with
  *  the RTC time of the last unlock.  That sector is NOT part of the settings
  *  region (Factory Reset keeps it) and the USB flash protocol refuses to
  *  write or erase it.  Its CRC is keyed with the device UID, so a record
  *  edited or copied from another radio is detected: the radio stays locked
  *  and tamper_count is raised.  The unlocked state also raises a persistent
  *  amber "OOB TX" tag in the header while it is active.
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __TX_UNLOCK_H
#define __TX_UNLOCK_H

#ifdef __cplusplus
extern "C" {
#endif

#include "w25q.h"          /* W25Q_Handle_t */
#include <stdint.h>
#include <stdbool.h>

/* Persistent out-of-band TX unlock audit record.
 * Stored on its own flash sector so it survives a settings Factory Reset.
 * Layout: 4-byte fields first, 1-byte flags, crc32 last.  v2: crc32 covers
 * the 12-byte device UID followed by every byte before crc32 (UID-bound). */
typedef struct {
  uint32_t magic;          /* TX_UNLOCK_MAGIC when valid                      */
  uint32_t unlock_count;   /* successful license unlocks                      */
  uint32_t relock_count;   /* manual re-locks from the unlock screen          */
  uint32_t fail_count;     /* refused license attempts                        */
  uint32_t oob_tx_count;   /* out-of-band TX keyings performed while unlocked */
  uint32_t last_uptime_s;  /* HAL uptime (s) at the last successful unlock    */
  uint8_t  unlocked;       /* 1 = out-of-band TX currently permitted          */
  uint8_t  last_hh;        /* RTC time-of-day of the last unlock (if RTC set) */
  uint8_t  last_mm;
  uint8_t  last_ss;
  uint8_t  last_time_valid;/* 1 = RTC was set when the last unlock happened   */
  uint8_t  tamper_count;   /* boots that found an edited/foreign record (sat.)*/
  uint8_t  pad[2];         /* keep crc32 4-byte aligned; memset to 0          */
  uint32_t crc32;
} TxUnlockLog_t;

#define TX_UNLOCK_MAGIC     0x5701C0DFUL   /* v2: UID-keyed CRC            */
#define TX_UNLOCK_MAGIC_V1  0x5701C0DEUL   /* v1: plain CRC (migrated, relocked) */

/* Signed license as written to FLASH_ADDR_TX_LICENSE (96 bytes, LE).
 * Must match tools/txul_sign.py.  Signature covers TXUL_LIC_DOMAIN (16 B)
 * followed by bytes [0, 32) of this struct. */
typedef struct {
  uint32_t magic;          /* TXUL_LIC_MAGIC                                  */
  uint8_t  uid[12];        /* STM32 UID bytes as stored at UID_BASE           */
  uint32_t seq;            /* must equal unlock_count + 1 (single use)        */
  uint8_t  reserved[12];   /* 0                                               */
  uint8_t  sig[64];        /* Ed25519                                         */
} TxUnlockLicense_t;

#define TXUL_LIC_MAGIC   0x314C5854UL      /* "TXL1"                       */
#define TXUL_LIC_DOMAIN  "CSDR-TXUL-v1\0\0\0\0"   /* 16 bytes incl. padding */

void TxUnlock_Init(W25Q_Handle_t *dev);

/* True while out-of-band TX is permitted (persisted across power cycles). */
bool TxUnlock_IsUnlocked(void);

/* TX policy gate: true when tx_hz sits inside a ham band OR the unlock is
 * active. Cheap (table lookup + flag) — safe to call from csdr_apply_tx. */
bool TxUnlock_FreqAllowed(uint32_t tx_hz);

/* Count one out-of-band transmission (RAM only; flushed to flash on the next
 * unlock/relock event and at shutdown — never writes flash in the hot path). */
void TxUnlock_NoteOobTx(void);

/* Read-only access to the live audit record (UI / diagnostics). */
const TxUnlockLog_t *TxUnlock_GetLog(void);

/* Queue the RAM audit record (incl. oob_tx_count) for writing if it differs from
 * the one in flash.  Shutdown path: call with no flash save running, and
 * Flash_SaveFlush() afterwards. */
void TxUnlock_PersistCounters(void);

/* Full-screen blocking unlock/status screen (hidden entry).
 * Shows the audit trace + Device ID / sequence, verifies the license in
 * FLASH_ADDR_TX_LICENSE on confirm, and engages or re-locks the
 * out-of-band TX permission. Pumps CSDR_ProcessAudioPending() every iteration
 * (same pattern as Cal_Run / SWR_Scan_Run) and calls SDR_UI_InvalidateCaches()
 * + SDR_UI_ClearCWText() on exit (full-screen overlay rule). */
void TxUnlock_Run(void);

#ifdef __cplusplus
}
#endif
#endif /* __TX_UNLOCK_H */
