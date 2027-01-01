/**
 * @file  usb_flash_proto.c
 * @brief NOR flash binary protocol — frame assembler + command executor.
 */

#include "usb_flash_proto.h"
#include "w25q.h"
#include "menu.h"
#include "csdr_app.h"
#include "build_info.h"
#include <string.h>

/* ── CDC transmit helpers (avoid cross-directory includes) ──────────────── */
extern uint8_t CDC_Transmit_FS(uint8_t *Buf, uint16_t Len);
extern uint8_t Composite_CDC_IsBusy(void);
extern W25Q_Handle_t g_flash;

/* ── Protocol constants ─────────────────────────────────────────────────── */
#define HDR_LEN   7U   /* magic(1) + cmd(1) + addr(3) + dlen(2) */

/* ── Protected range (TX-unlock audit log) ───────────────────────────────
 * The out-of-band TX permission and its audit counters live in this sector.
 * Writing or erasing it over USB used to unlock the radio (forged record +
 * CRC) or wipe the trace without any license — refuse every WRITE / ERASE
 * that overlaps it, incl. the 64 KB block that contains it.  The license
 * sector (FLASH_ADDR_TX_LICENSE) stays writable: that is how a signed
 * license is delivered.  (Audit 2026-12-09.) */
static bool fp_hits_protected(uint32_t addr, uint32_t len)
{
    const uint32_t p0 = FLASH_ADDR_TX_UNLOCK;
    const uint32_t p1 = FLASH_ADDR_TX_UNLOCK + W25Q_SECTOR_SIZE;
    return (addr < p1) && (addr + len > p0);
}

/* The host writes a block that the radio saves too (settings, calibration, ATU
 * memory, SWR cal): a save of the old values must not follow it.  See
 * Flash_HoldSaves; further flash commands prolong the hold. */
static void note_host_write(uint32_t addr, uint32_t len)
{
    if (addr < FLASH_ADDR_BAND_CAL) Flash_SettingsForget();
    if (addr < FLASH_ADDR_LOGO
        || (addr < FLASH_ADDR_TX_LICENSE && addr + len > FLASH_ADDR_ATU_MEM))
        Flash_HoldSaves();
}

/* ── State machine ──────────────────────────────────────────────────────── */
typedef enum {
    FPS_IDLE    = 0,
    FPS_HDR     = 1,
    FPS_DATA    = 2,
    FPS_PENDING = 3,
} FP_State_t;

/* s_state written by USB ISR (FlashProto_Receive), read by main loop
 * (FlashProto_Process / FlashProto_IsActive).  volatile prevents the
 * compiler caching the value in a register across ISR boundaries. */
static volatile FP_State_t s_state;
static uint8_t     s_hdr[HDR_LEN];
static uint8_t     s_hdr_cnt;
static uint8_t     s_data[FP_MAX_DATA_LEN];
static uint16_t    s_data_cnt;
static uint16_t    s_data_len;

/* A host stops waiting for an answer: 0.3 s for the PC tool commands, 2 s for a
 * flash read or write.  A full-screen page (FT8, SWR scan, Calibration) holds
 * this up for minutes, and a PTT or an erase must not run when it closes. */
#define FP_TOOL_AGE_MS   300U
#define FP_FLASH_AGE_MS  2000U
static volatile uint32_t s_pend_ms;   /* when the frame was complete */

/* Response buffer: magic(1) + status(1) + rlen(2) + data[256] = 260 bytes */
static uint8_t  s_resp[4U + FP_MAX_DATA_LEN];
static uint16_t s_resp_len;

/* ── Diagnostics ────────────────────────────────────────────────────────── */
volatile uint32_t dbg_fp_rx_frames;
volatile uint32_t dbg_fp_tx_frames;
volatile uint32_t dbg_fp_tx_drop;    /* request too old, or answer not sent */
volatile uint32_t dbg_fp_err_frames;
volatile uint32_t dbg_fp_last_cmd;
volatile uint32_t dbg_fp_last_status;

/* ── Private helpers ────────────────────────────────────────────────────── */

static void build_resp(uint8_t status, const uint8_t *data, uint16_t rlen)
{
    s_resp[0] = FLASH_PROTO_MAGIC;
    s_resp[1] = status;
    s_resp[2] = (uint8_t)(rlen >> 8);
    s_resp[3] = (uint8_t)(rlen & 0xFFU);
    if (data != NULL && rlen > 0U) {
        memcpy(&s_resp[4], data, rlen);
    }
    s_resp_len = 4U + rlen;
}

static void reset_assembler(void)
{
    s_state    = FPS_IDLE;
    s_hdr_cnt  = 0U;
    s_data_cnt = 0U;
    s_data_len = 0U;
    s_resp_len = 0U;
}

/* ── PC tool commands ───────────────────────────────────────────────────── */

#define FP_VALUES_MAX  60U   /* MENU_VALUES: the answer stays below 256 B */

static void exec_tool(uint8_t cmd, uint32_t slot, uint16_t dlen)
{
    uint8_t *out = &s_resp[4];

    switch (cmd) {
    case FP_CMD_HELLO: {
        static const char id[] = FW_VERSION_STR "\0" FW_BUILD_DATE;
        out[0] = FP_TOOL_PROTO;
        out[1] = MENU_ITEM_COUNT;
        out[2] = (uint8_t)sizeof(CSDR_RemoteState_t);
        memcpy(&out[3], id, sizeof(id));
        build_resp(FP_STATUS_OK, NULL, (uint16_t)(3U + sizeof(id)));
        break;
    }

    case FP_CMD_STATE: {
        CSDR_RemoteState_t st;
        CSDR_GetRemoteState(&st);
        build_resp(FP_STATUS_OK, (const uint8_t *)&st, (uint16_t)sizeof(st));
        break;
    }

    case FP_CMD_MENU_INFO: {
        uint16_t n = 0U;
        if (slot < MENU_ITEM_COUNT) {
            Menu_RemoteLoad(&g_menu);           /* BW and RF Power limits move */
            n = Menu_RemoteInfo(&g_menu, (uint8_t)slot, out, FP_MAX_DATA_LEN - 1U);
        }
        if (n == 0U) { build_resp(FP_STATUS_ERR_ADDR, NULL, 0U); break; }
        build_resp(FP_STATUS_OK, NULL, n);
        break;
    }

    case FP_CMD_MENU_VALUES:
        if (dlen == 0U || dlen > FP_VALUES_MAX) { build_resp(FP_STATUS_ERR_LEN, NULL, 0U); break; }
        if (slot + dlen > MENU_ITEM_COUNT)      { build_resp(FP_STATUS_ERR_ADDR, NULL, 0U); break; }
        Menu_RemoteLoad(&g_menu);
        for (uint16_t i = 0U; i < dlen; i++) {
            int32_t v = Menu_RemoteValue(&g_menu, (uint8_t)(slot + i));
            memcpy(&out[4U * i], &v, 4U);
        }
        build_resp(FP_STATUS_OK, NULL, (uint16_t)(4U * dlen));
        break;

    case FP_CMD_MENU_SET: {
        int32_t v;
        if (s_data_len != 4U)        { build_resp(FP_STATUS_ERR_LEN, NULL, 0U); break; }
        if (slot >= MENU_ITEM_COUNT) { build_resp(FP_STATUS_ERR_ADDR, NULL, 0U); break; }
        if (!CSDR_RemoteMenuSetOk((uint8_t)slot)) { build_resp(FP_STATUS_ERR_BUSY, NULL, 0U); break; }
        memcpy(&v, s_data, sizeof(v));
        if (!Menu_RemoteSet(&g_menu, (uint8_t)slot, v)) { build_resp(FP_STATUS_ERR_VALUE, NULL, 0U); break; }
        v = Menu_RemoteValue(&g_menu, (uint8_t)slot);
        build_resp(FP_STATUS_OK, (const uint8_t *)&v, sizeof(v));
        break;
    }

    case FP_CMD_PTT:
        if (slot > CSDR_PTT_KEEP) { build_resp(FP_STATUS_ERR_ADDR, NULL, 0U); break; }
        out[0] = CSDR_RemotePtt((CSDR_RemotePttOp_t)slot);
        build_resp(FP_STATUS_OK, NULL, 1U);
        break;

    case FP_CMD_DIAG: {
        CSDR_RemoteDiag_t d;
        CSDR_GetRemoteDiag(&d, slot == 1U);
        build_resp(FP_STATUS_OK, (const uint8_t *)&d, (uint16_t)sizeof(d));
        break;
    }

    case FP_CMD_TEXT: {
        CSDR_RemoteText_t t;
        CSDR_GetRemoteText(&t);
        build_resp(FP_STATUS_OK, (const uint8_t *)&t, (uint16_t)sizeof(t));
        break;
    }

    case FP_CMD_RESTART:
        build_resp(CSDR_RemoteRestart() ? FP_STATUS_OK : FP_STATUS_ERR_BUSY, NULL, 0U);
        break;

    default:
        build_resp(FP_STATUS_ERR_CMD, NULL, 0U);
        break;
    }
}

/* ── Command executor ───────────────────────────────────────────────────── */

static void execute(void)
{
    uint8_t  cmd  = s_hdr[1];
    uint32_t addr = ((uint32_t)s_hdr[2] << 16) |
                    ((uint32_t)s_hdr[3] <<  8) |
                     (uint32_t)s_hdr[4];
    /* For READ, dlen in header = bytes to read; for WRITE, = payload size. */
    uint16_t dlen = ((uint16_t)s_hdr[5] << 8) | s_hdr[6];

    dbg_fp_last_cmd = cmd;
    dbg_fp_rx_frames++;

    HAL_StatusTypeDef r;

    switch (cmd) {

    /* ── READ ─────────────────────────────────────────────────────────── */
    case FP_CMD_READ:
        if (dlen == 0U || dlen > FP_MAX_DATA_LEN) {
            build_resp(FP_STATUS_ERR_LEN, NULL, 0U);
            break;
        }
        if ((uint32_t)addr + dlen > W25Q_TOTAL_SIZE) {
            build_resp(FP_STATUS_ERR_ADDR, NULL, 0U);
            break;
        }
        /* Read directly into response payload slot */
        r = W25Q_Read(&g_flash, addr, &s_resp[4], dlen);
        if (r != HAL_OK) {
            build_resp(FP_STATUS_ERR_FLASH, NULL, 0U);
        } else {
            s_resp[0] = FLASH_PROTO_MAGIC;
            s_resp[1] = FP_STATUS_OK;
            s_resp[2] = (uint8_t)(dlen >> 8);
            s_resp[3] = (uint8_t)(dlen & 0xFFU);
            s_resp_len = 4U + dlen;
        }
        break;

    /* ── WRITE ────────────────────────────────────────────────────────── */
    case FP_CMD_WRITE:
        if (dlen == 0U || dlen > FP_MAX_DATA_LEN) {
            build_resp(FP_STATUS_ERR_LEN, NULL, 0U);
            break;
        }
        if ((uint32_t)addr + dlen > W25Q_TOTAL_SIZE) {
            build_resp(FP_STATUS_ERR_ADDR, NULL, 0U);
            break;
        }
        if (fp_hits_protected(addr, dlen)) {
            build_resp(FP_STATUS_ERR_ADDR, NULL, 0U);
            break;
        }
        note_host_write(addr, dlen);
        r = W25Q_Write(&g_flash, addr, s_data, dlen);
        build_resp((r == HAL_OK) ? FP_STATUS_OK : FP_STATUS_ERR_FLASH, NULL, 0U);
        break;

    /* ── SECTOR ERASE (4 KB) ──────────────────────────────────────────── */
    case FP_CMD_SECTOR_ERASE:
        if ((addr % W25Q_SECTOR_SIZE) != 0U) {
            build_resp(FP_STATUS_ERR_ADDR, NULL, 0U);
            break;
        }
        if (addr >= W25Q_TOTAL_SIZE) {
            build_resp(FP_STATUS_ERR_ADDR, NULL, 0U);
            break;
        }
        if (fp_hits_protected(addr, W25Q_SECTOR_SIZE)) {
            build_resp(FP_STATUS_ERR_ADDR, NULL, 0U);
            break;
        }
        note_host_write(addr, W25Q_SECTOR_SIZE);
        r = W25Q_SectorErase(&g_flash, addr);
        build_resp((r == HAL_OK) ? FP_STATUS_OK : FP_STATUS_ERR_FLASH, NULL, 0U);
        break;

    /* ── CHIP ID ──────────────────────────────────────────────────────── */
    case FP_CMD_CHIP_ID: {
        if (!g_flash.present) {
            build_resp(FP_STATUS_ERR_FLASH, NULL, 0U);
            break;
        }
        uint32_t id = g_flash.jedec_id;
        uint8_t  id_buf[4] = {
            (uint8_t)(id >> 24),
            (uint8_t)(id >> 16),
            (uint8_t)(id >>  8),
            (uint8_t)(id      ),
        };
        build_resp(FP_STATUS_OK, id_buf, 4U);
        break;
    }

    /* ── BLOCK ERASE 64 KB ────────────────────────────────────────────── */
    case FP_CMD_BLOCK64_ERASE:
        if ((addr % W25Q_BLOCK64_SIZE) != 0U) {
            build_resp(FP_STATUS_ERR_ADDR, NULL, 0U);
            break;
        }
        if (addr >= W25Q_TOTAL_SIZE) {
            build_resp(FP_STATUS_ERR_ADDR, NULL, 0U);
            break;
        }
        if (fp_hits_protected(addr, W25Q_BLOCK64_SIZE)) {
            build_resp(FP_STATUS_ERR_ADDR, NULL, 0U);
            break;
        }
        note_host_write(addr, W25Q_BLOCK64_SIZE);
        r = W25Q_BlockErase64K(&g_flash, addr);
        build_resp((r == HAL_OK) ? FP_STATUS_OK : FP_STATUS_ERR_FLASH, NULL, 0U);
        break;

    /* ── READ STATUS1 ────────────────────────────────────────────────── */
    case FP_CMD_READ_SR1: {
        uint8_t sr = 0U;
        r = W25Q_ReadSR1(&g_flash, &sr);
        if (r == HAL_OK) {
            build_resp(FP_STATUS_OK, &sr, 1U);
        } else {
            build_resp(FP_STATUS_ERR_FLASH, NULL, 0U);
        }
        break;
    }

    /* ── WRITE STATUS1 ───────────────────────────────────────────────── */
    case FP_CMD_WRITE_SR1:
        if (s_data_len < 1U) {
            build_resp(FP_STATUS_ERR_LEN, NULL, 0U);
            break;
        }
        /* Only "clear protection" (0x00) — setting BP/TB/SEC/SRP bits could
         * freeze the audit-log sector so the firmware can no longer record. */
        if (s_data[0] != 0x00U) {
            build_resp(FP_STATUS_ERR_ADDR, NULL, 0U);
            break;
        }
        r = W25Q_WriteSR1(&g_flash, s_data[0]);
        build_resp((r == HAL_OK) ? FP_STATUS_OK : FP_STATUS_ERR_FLASH, NULL, 0U);
        break;

    default:
        exec_tool(cmd, addr, dlen);
        break;
    }

    dbg_fp_last_status = s_resp[1];
    if (s_resp[1] != FP_STATUS_OK) {
        dbg_fp_err_frames++;
    }
}

/* ── Public API ─────────────────────────────────────────────────────────── */

void FlashProto_Init(void)
{
    reset_assembler();
    dbg_fp_rx_frames   = 0U;
    dbg_fp_tx_frames   = 0U;
    dbg_fp_tx_drop     = 0U;
    dbg_fp_err_frames  = 0U;
    dbg_fp_last_cmd    = 0U;
    dbg_fp_last_status = 0U;
}

/* USB ISR only.  A frame that stopped half way (host tool closed) would swallow
 * all CAT traffic and take it for the rest of its payload: give up 1 s after its first byte. */
#define FP_RX_TIMEOUT_MS  1000U
static uint32_t s_rx_tick;   /* first byte of the frame */

bool FlashProto_IsActive(void)
{
    if ((s_state == FPS_HDR || s_state == FPS_DATA) &&
        (HAL_GetTick() - s_rx_tick) > FP_RX_TIMEOUT_MS) {
        reset_assembler();
        dbg_fp_err_frames++;
    }
    return s_state != FPS_IDLE;
}

void FlashProto_Receive(const uint8_t *data, uint16_t len)
{
    if (s_state == FPS_IDLE) s_rx_tick = HAL_GetTick();
    for (uint16_t i = 0U; i < len; i++) {
        uint8_t b = data[i];

        switch (s_state) {

        case FPS_IDLE:
            if (b == FLASH_PROTO_MAGIC) {
                s_hdr[0]  = b;
                s_hdr_cnt = 1U;
                s_state   = FPS_HDR;
            }
            break;

        case FPS_HDR:
            s_hdr[s_hdr_cnt++] = b;
            if (s_hdr_cnt == HDR_LEN) {
                uint8_t cmd = s_hdr[1];
                s_data_len  = ((uint16_t)s_hdr[5] << 8) | s_hdr[6];
                s_data_cnt  = 0U;

                /* These carry a payload; everything else is header-only. */
                if ((cmd == FP_CMD_WRITE || cmd == FP_CMD_WRITE_SR1 || cmd == FP_CMD_MENU_SET)
                    && s_data_len > 0U) {
                    if (s_data_len > FP_MAX_DATA_LEN) {
                        reset_assembler(); /* reject oversized write */
                    } else {
                        s_state = FPS_DATA;
                    }
                } else {
                    s_pend_ms = HAL_GetTick();
                    s_state   = FPS_PENDING;
                }
            }
            break;

        case FPS_DATA:
            s_data[s_data_cnt++] = b;
            if (s_data_cnt == s_data_len) {
                s_pend_ms = HAL_GetTick();
                s_state   = FPS_PENDING;
            }
            break;

        case FPS_PENDING:
            /* Discard bytes that arrive before the response is sent. */
            break;
        }
    }
}

void FlashProto_Process(void)
{
    if (s_state != FPS_PENDING) {
        return;
    }

    bool flash = s_hdr[1] < FP_CMD_HELLO;
    if ((HAL_GetTick() - s_pend_ms) > (flash ? FP_FLASH_AGE_MS : FP_TOOL_AGE_MS)) {
        dbg_fp_tx_drop++;
        reset_assembler();
        return;
    }

    /* An async settings save owns the chip (erase/program in flight) —
     * defer a flash command until it completes; the frame stays PENDING. */
    if (flash && Flash_SaveBusy()) {
        return;
    }

    /* Not while the endpoint sends: s_resp may be what it is sending, and waiting
     * here would hold up the audio (the PC tool asks ten times a second).  The
     * frame stays PENDING until it is too old. */
    if (Composite_CDC_IsBusy()) return;

    if (flash) Flash_HoldProlong();
    execute();

    if (CDC_Transmit_FS(s_resp, s_resp_len) == 0U) {
        dbg_fp_tx_frames++;
    } else {
        dbg_fp_tx_drop++;
    }

    reset_assembler();
}
