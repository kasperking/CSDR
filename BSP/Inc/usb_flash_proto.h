/**
 * @file  usb_flash_proto.h
 * @brief Binary protocol multiplexed on the CAT CDC channel: NOR flash access,
 *        radio state and menu for the PC tool (tools/csdr_control).
 *
 *  Any USB packet whose first byte is 0xFF is routed here instead of the
 *  CAT parser.  0xFF is never a valid ASCII CAT character so flrig/Hamlib
 *  will never send it — zero risk of collision.
 *
 *  ┌──────────────────────────────────────────────────────────────────────┐
 *  │ FRAME FORMAT (host → device)                                         │
 *  │   Byte  0   : 0xFF  (magic)                                          │
 *  │   Byte  1   : CMD                                                    │
 *  │   Bytes 2-4 : ADDR  (big-endian, 24-bit)                             │
 *  │   Bytes 5-6 : DLEN  (big-endian) — payload bytes that follow (WRITE) │
 *  │              OR bytes to read (READ), OR 0 for other commands        │
 *  │   Bytes 7+  : DATA[DLEN]  (only for CMD_WRITE)                       │
 *  ├──────────────────────────────────────────────────────────────────────┤
 *  │ RESPONSE (device → host)                                             │
 *  │   Byte  0   : 0xFF  (magic)                                          │
 *  │   Byte  1   : STATUS                                                 │
 *  │   Bytes 2-3 : RLEN  (big-endian) — data bytes that follow            │
 *  │   Bytes 4+  : DATA[RLEN]                                             │
 *  ├──────────────────────────────────────────────────────────────────────┤
 *  │ COMMANDS                                                             │
 *  │  0x01 READ        addr dlen         → 0xFF 0x00 dlen data[dlen]      │
 *  │  0x02 WRITE       addr dlen data[dlen] → 0xFF 0x00 0x00 0x00         │
 *  │  0x03 SECTOR_ERASE addr 0x00 0x00   → 0xFF 0x00 0x00 0x00  (4 KB)   │
 *  │  0x04 CHIP_ID     0x00 0x00 0x00 0x00 0x00 → 0xFF 0x00 0x00 0x04 id[4]│
 *  │  0x05 BLOCK64_ERASE addr 0x00 0x00  → 0xFF 0x00 0x00 0x00  (64 KB)  │
 *  │  0x06 READ_SR1    0x00 0x00 0x00 0x00 0x00 → 0xFF 0x00 0x00 0x01 sr  │
 *  │  0x07 WRITE_SR1   0x00 0x00 0x00 0x00 0x01 new_sr → 0xFF 0x00 0x00 0x00│
 *  │  PC tool (values little-endian; ADDR = menu slot; none touch flash)  │
 *  │  0x10 HELLO       → proto, menu slots, state size (u8), then         │
 *  │                     version and build date, NUL-terminated           │
 *  │  0x11 STATE       → CSDR_RemoteState_t                               │
 *  │  0x12 MENU_INFO   slot → see Menu_RemoteInfo (menu.h)                │
 *  │  0x13 MENU_VALUES first slot, dlen = count 1..60 → i32[count]        │
 *  │  0x14 MENU_SET    slot, dlen 4, i32 → i32 value now in the radio     │
 *  │  0x15 PTT         addr 0 = off, 1 = on, 2 = keep on → u8             │
 *  │                     bit 0 transmitting, bit 1 keyed by this command. │
 *  │                     Without "keep on" the radio goes back to RX      │
 *  │                     after CSDR_PTT_LEASE_MS.                         │
 *  │  0x16 DIAG        addr 1 = zero the audio peaks after reading        │
 *  │                     → CSDR_RemoteDiag_t                              │
 *  │  0x17 TEXT        → CSDR_RemoteText_t: decoded CW / RTTY text        │
 *  │  0x18 RESTART     restarts 0.1 s later WITHOUT saving the settings:  │
 *  │                     makes the radio use settings written to flash.   │
 *  │                     Its own saves wait 3 s after the last flash      │
 *  │                     command, once settings or calibration were       │
 *  │                     written, so they cannot overwrite them before.   │
 *  │                     ERR_BUSY while transmitting or saving            │
 *  │  0x19 STATION     dlen 0 → call[12] grid[5], NUL-padded (empty = not │
 *  │                     set); dlen 17 with both → sets and answers them  │
 *  │  0x1A LOG_INFO    → u32 first, next (record numbers), capacity, lost;│
 *  │                     u8 a record is still being written               │
 *  │  0x1B LOG_READ    record number, dlen = count 1..4 → count x 64 B as │
 *  │                     stored (LogRecord_t); damaged ones come as zeros │
 *  │  0x1C LOG_CLEAR   addr = the "next" the PC has read up to, else      │
 *  │                     ERR_VALUE: a contact made meanwhile is not lost  │
 *  │  0x1D CLOCK       dlen 0 → u8 (bit 0 time set, bit 1 date set),      │
 *  │                     i8 time zone h, u16 ms, u32 UTC seconds since    │
 *  │                     1970 (time of day only while the date is not set)│
 *  │                     dlen 6: u32 UTC seconds, u16 ms → sets both      │
 *  ├──────────────────────────────────────────────────────────────────────┤
 *  │ STATUS CODES                                                         │
 *  │  0x00 OK  0x01 ERR_FLASH  0x02 ERR_ADDR  0x03 ERR_LEN  0x04 ERR_CMD │
 *  │  0x05 ERR_BUSY (not now)  0x06 ERR_VALUE (not accepted)             │
 *  │  Firmware before v1.19 answers ERR_CMD to 0x10: no PC tool commands │
 *  │  No answer: a full-screen page is open.  A command that could not    │
 *  │  run within 0.3 s (flash commands: 2 s) is dropped, not run late.    │
 *  ├──────────────────────────────────────────────────────────────────────┤
 *  │ CONSTRAINTS                                                          │
 *  │  • Max data per READ or WRITE = 256 bytes (one flash page)           │
 *  │  • WRITE does NOT auto-erase — caller must erase first               │
 *  │  • SECTOR_ERASE addr must be 4 KB aligned                            │
 *  │  • BLOCK64_ERASE addr must be 64 KB aligned                          │
 *  └──────────────────────────────────────────────────────────────────────┘
 */

#ifndef __USB_FLASH_PROTO_H
#define __USB_FLASH_PROTO_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/* ── Magic & commands ───────────────────────────────────────────────────── */
#define FLASH_PROTO_MAGIC       0xFFU

#define FP_CMD_READ             0x01U
#define FP_CMD_WRITE            0x02U
#define FP_CMD_SECTOR_ERASE     0x03U
#define FP_CMD_CHIP_ID          0x04U
#define FP_CMD_BLOCK64_ERASE    0x05U
#define FP_CMD_READ_SR1         0x06U   /* Read STATUS1 register (1-byte response) */
#define FP_CMD_WRITE_SR1        0x07U   /* Write STATUS1 — 1-byte payload (new SR value) */
#define FP_CMD_HELLO            0x10U   /* first of the PC tool commands */
#define FP_CMD_STATE            0x11U
#define FP_CMD_MENU_INFO        0x12U
#define FP_CMD_MENU_VALUES      0x13U
#define FP_CMD_MENU_SET         0x14U
#define FP_CMD_PTT              0x15U
#define FP_CMD_DIAG             0x16U
#define FP_CMD_TEXT             0x17U
#define FP_CMD_RESTART          0x18U
#define FP_CMD_STATION          0x19U
#define FP_CMD_LOG_INFO         0x1AU
#define FP_CMD_LOG_READ         0x1BU
#define FP_CMD_LOG_CLEAR        0x1CU
#define FP_CMD_CLOCK            0x1DU
#define FP_TOOL_PROTO           4U      /* HELLO byte 0; 2 = has PTT, 3 = DIAG to RESTART,
                                           4 = STATION to CLOCK */

/* ── Status codes ───────────────────────────────────────────────────────── */
#define FP_STATUS_OK            0x00U
#define FP_STATUS_ERR_FLASH     0x01U
#define FP_STATUS_ERR_ADDR      0x02U
#define FP_STATUS_ERR_LEN       0x03U
#define FP_STATUS_ERR_CMD       0x04U
#define FP_STATUS_ERR_BUSY      0x05U
#define FP_STATUS_ERR_VALUE     0x06U

/* ── Payload limits ─────────────────────────────────────────────────────── */
#define FP_MAX_DATA_LEN         256U   /* one flash page — read & write     */

/* ── API ────────────────────────────────────────────────────────────────── */

/** Reset all state (call on USB reconnect alongside CAT_Init). */
void FlashProto_Init(void);

/**
 * Feed raw bytes from CDC_Receive_FS into the frame assembler.
 * Call this (instead of CAT_Receive) when the first byte is 0xFF
 * or when FlashProto_IsActive() is true.
 */
void FlashProto_Receive(const uint8_t *data, uint16_t len);

/**
 * Execute a pending command and send the response.
 * Call once per main-loop tick (same cadence as CAT_FlushTX).
 */
void FlashProto_Process(void);

/** Returns true while a frame is being assembled or awaiting execution. */
bool FlashProto_IsActive(void);

/* ── Diagnostics ────────────────────────────────────────────────────────── */
extern volatile uint32_t dbg_fp_rx_frames;   /*!< complete frames received          */
extern volatile uint32_t dbg_fp_tx_frames;   /*!< responses successfully sent        */
extern volatile uint32_t dbg_fp_tx_drop;     /*!< requests too old to run, or answers not sent */
extern volatile uint32_t dbg_fp_err_frames;  /*!< frames that returned error         */
extern volatile uint32_t dbg_fp_last_cmd;    /*!< last CMD byte executed             */
extern volatile uint32_t dbg_fp_last_status; /*!< last STATUS returned               */

#ifdef __cplusplus
}
#endif
#endif /* __USB_FLASH_PROTO_H */
