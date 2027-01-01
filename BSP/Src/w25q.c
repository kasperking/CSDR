/* USER CODE BEGIN Header */
/**
  * @file w25q.c
  * @brief W25Q SPI NOR Flash Driver
  */
/* USER CODE END Header */

#include "w25q.h"
#include "runtime_diag.h"
#include <string.h>

/* USER CODE BEGIN PV */
W25Q_Handle_t g_flash;   /* zero-init → present=false; real init only when HW_STORAGE_W25Q==1 */
/* USER CODE END PV */

/* USER CODE BEGIN 0 */

#define _CS_L(d) HAL_GPIO_WritePin((d)->cs_port,(d)->cs_pin,GPIO_PIN_RESET)
#define _CS_H(d) HAL_GPIO_WritePin((d)->cs_port,(d)->cs_pin,GPIO_PIN_SET)

static HAL_StatusTypeDef spi_tx(W25Q_Handle_t *d, const uint8_t *b, uint16_t n)
{ return HAL_SPI_Transmit(d->hspi,(uint8_t*)b,n,W25Q_SPI_TIMEOUT_MS); }

/* STM32H7 SPI in 2LINES full-duplex: HAL_SPI_Transmit accumulates one dirty
 * byte in RXFIFO per call (MISO captured during TX is not discarded by HAL).
 * Drain before every HAL_SPI_Receive so we read real flash data, not stale
 * RXFIFO bytes from prior transmits. */
static inline void spi_rx_flush(W25Q_Handle_t *d)
{
    while ((d->hspi->Instance->SR & SPI_SR_RXP) != 0U) {
        (void)(*(volatile uint8_t *)&d->hspi->Instance->RXDR);
    }
}

static HAL_StatusTypeDef spi_rx(W25Q_Handle_t *d, uint8_t *b, uint16_t n)
{
    spi_rx_flush(d);
    return HAL_SPI_Receive(d->hspi,b,n,W25Q_SPI_TIMEOUT_MS);
}

static HAL_StatusTypeDef __attribute__((unused)) spi_txrx(W25Q_Handle_t *d,
  const uint8_t *tx, uint8_t *rx, uint16_t n)
{ return HAL_SPI_TransmitReceive(d->hspi,(uint8_t*)tx,rx,n,W25Q_SPI_TIMEOUT_MS); }

static HAL_StatusTypeDef w25q_cmd(W25Q_Handle_t *d, uint8_t cmd)
{ _CS_L(d); HAL_StatusTypeDef r=spi_tx(d,&cmd,1); _CS_H(d); return r; }

static HAL_StatusTypeDef w25q_write_enable(W25Q_Handle_t *d)
{ return w25q_cmd(d,W25Q_CMD_WRITE_ENABLE); }

static HAL_StatusTypeDef __attribute__((unused)) w25q_addr_cmd(W25Q_Handle_t *d, uint8_t cmd, uint32_t addr)
{ uint8_t b[4]={cmd,(uint8_t)(addr>>16),(uint8_t)(addr>>8),(uint8_t)addr};
  _CS_L(d); HAL_StatusTypeDef r=spi_tx(d,b,4); _CS_H(d); return r; }

/* Simple CRC32 */
uint32_t W25Q_Crc32(const uint8_t *data, uint32_t len)
{ uint32_t crc=0xFFFFFFFFUL;
  for(uint32_t i=0;i<len;i++){
    crc^=(uint32_t)data[i];
    for(uint8_t b=0;b<8;b++)
      crc=(crc&1)?((crc>>1)^0xEDB88320UL):(crc>>1);
  }
  return ~crc;
}

#define crc32_simple  W25Q_Crc32

/* Background saves, see "Async saves" below */
typedef enum {
  FSAVE_JOB_SETTINGS = 0,
  FSAVE_JOB_BAND_CAL,
  FSAVE_JOB_TX_IQ_CAL,
  FSAVE_JOB_SWR_CAL,
  FSAVE_JOB_ATU_MEM,
  FSAVE_JOB_TX_UNLOCK,
  FSAVE_JOB_LOG,
  FSAVE_JOB_COUNT
} FSave_Job_t;
static HAL_StatusTypeDef fsave_submit(W25Q_Handle_t *dev, FSave_Job_t job,
                                      const void *blk, uint32_t size);

/* USER CODE END 0 */

HAL_StatusTypeDef W25Q_Init(W25Q_Handle_t *dev, SPI_HandleTypeDef *hspi,
                             GPIO_TypeDef *cs_port, uint16_t cs_pin)
{
  /* USER CODE BEGIN W25Q_Init_0 */
#if !HW_STORAGE_W25Q
  /* No W25Q fitted per hw_config (HW_STORAGE_W25Q == 0). */
  (void)hspi; (void)cs_port; (void)cs_pin;
  dev->present = false;
  return HAL_ERROR;
#endif
  dev->hspi = hspi;
  dev->cs_port = cs_port;
  dev->cs_pin  = cs_pin;
  dev->present = false;
  dev->jedec_id = 0U;

  /* Stop SCK while the RX FIFO is full.  Without it a USB audio interrupt in the
   * middle of a receive overran the FIFO: 1.5 % of the 256 B reads failed while
   * the PC was recording.  Set here because CubeMX writes main.c. */
  hspi->Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_ENABLE;
  if (HAL_SPI_Init(hspi) != HAL_OK) return HAL_ERROR;

  _CS_H(dev);
  HAL_Delay(5U);

  /* Release from power-down */
  w25q_cmd(dev, W25Q_CMD_RELEASE_PD);
  HAL_Delay(1U);

  /* Read JEDEC ID — accept any non-trivial response (0x000000 / 0xFFFFFF = no chip) */
  uint32_t id = 0U;
  if (W25Q_ReadID(dev, &id) == HAL_OK) {
    dev->jedec_id = id;
    dev->present = (id != 0x000000U && id != 0xFFFFFFU);
  }

  if (!dev->present) return HAL_ERROR;

  /* Clear status register to remove any write protection (BP bits) */
  W25Q_WriteSR1(dev, 0x00U);

  return HAL_OK;
  /* USER CODE END W25Q_Init_0 */
}

HAL_StatusTypeDef W25Q_ReadID(W25Q_Handle_t *dev, uint32_t *jedec_id)
{
  /* USER CODE BEGIN W25Q_ReadID_0 */
  uint8_t cmd = W25Q_CMD_READ_JEDEC_ID;
  uint8_t buf[3] = {0};
  _CS_L(dev);
  HAL_StatusTypeDef r = spi_tx(dev, &cmd, 1U);
  if (r == HAL_OK) r = spi_rx(dev, buf, 3U);
  _CS_H(dev);
  *jedec_id = ((uint32_t)buf[0] << 16U) | ((uint32_t)buf[1] << 8U) | buf[2];
  return r;
  /* USER CODE END W25Q_ReadID_0 */
}

HAL_StatusTypeDef W25Q_WaitBusy(W25Q_Handle_t *dev, uint32_t timeout_ms)
{
  /* USER CODE BEGIN W25Q_WaitBusy_0 */
  uint32_t t0 = HAL_GetTick();
  uint8_t cmd = W25Q_CMD_READ_STATUS1, sr = 0U;
  while (1) {
    _CS_L(dev);
    HAL_StatusTypeDef r = spi_tx(dev, &cmd, 1U);
    if (r == HAL_OK) r = spi_rx(dev, &sr, 1U);
    _CS_H(dev);
    if (r != HAL_OK) return r;    /* no answer is not "ready" */
    if (!(sr & W25Q_SR1_BUSY)) return HAL_OK;
    if ((HAL_GetTick() - t0) > timeout_ms) return HAL_TIMEOUT;
    RuntimeDiag_WatchdogKick();   /* bounded by timeout_ms; a 64K erase takes up to 2 s */
    HAL_Delay(1U);
  }
  /* USER CODE END W25Q_WaitBusy_0 */
}

HAL_StatusTypeDef W25Q_Read(W25Q_Handle_t *dev, uint32_t addr,
                             uint8_t *buf, uint32_t len)
{
  /* USER CODE BEGIN W25Q_Read_0 */
  uint8_t hdr[4] = { W25Q_CMD_READ_DATA,
                     (uint8_t)(addr >> 16U),
                     (uint8_t)(addr >> 8U),
                     (uint8_t)(addr) };
  _CS_L(dev);
  HAL_StatusTypeDef r = spi_tx(dev, hdr, 4U);
  if (r == HAL_OK) r = spi_rx(dev, buf, (uint16_t)(len & 0xFFFFU));
  _CS_H(dev);
  return r;
  /* USER CODE END W25Q_Read_0 */
}

HAL_StatusTypeDef W25Q_PageProgram(W25Q_Handle_t *dev, uint32_t addr,
                                    const uint8_t *buf, uint16_t len)
{
  /* USER CODE BEGIN W25Q_PageProgram_0 */
  if (len > W25Q_PAGE_SIZE) len = W25Q_PAGE_SIZE;
  HAL_StatusTypeDef r;
  r = W25Q_WaitBusy(dev, W25Q_TIMEOUT_WRITE_MS);
  if (r != HAL_OK) return r;
  r = w25q_write_enable(dev);
  if (r != HAL_OK) return r;

  uint8_t hdr[4] = { W25Q_CMD_PAGE_PROGRAM,
                     (uint8_t)(addr >> 16U),
                     (uint8_t)(addr >> 8U),
                     (uint8_t)(addr) };
  _CS_L(dev);
  r = spi_tx(dev, hdr, 4U);
  if (r == HAL_OK) r = spi_tx(dev, buf, len);
  _CS_H(dev);
  if (r != HAL_OK) return r;
  return W25Q_WaitBusy(dev, W25Q_TIMEOUT_WRITE_MS);
  /* USER CODE END W25Q_PageProgram_0 */
}

HAL_StatusTypeDef W25Q_SectorErase(W25Q_Handle_t *dev, uint32_t addr)
{
  /* USER CODE BEGIN W25Q_SectorErase_0 */
  HAL_StatusTypeDef r = W25Q_WaitBusy(dev, W25Q_TIMEOUT_SECTOR_MS);
  if (r != HAL_OK) return r;
  r = w25q_write_enable(dev);
  if (r != HAL_OK) return r;
  uint8_t b[4] = { W25Q_CMD_SECTOR_ERASE,
                   (uint8_t)(addr>>16),(uint8_t)(addr>>8),(uint8_t)addr };
  _CS_L(dev); r = spi_tx(dev,b,4); _CS_H(dev);
  if (r != HAL_OK) return r;
  return W25Q_WaitBusy(dev, W25Q_TIMEOUT_SECTOR_MS);
  /* USER CODE END W25Q_SectorErase_0 */
}

HAL_StatusTypeDef W25Q_BlockErase64K(W25Q_Handle_t *dev, uint32_t addr)
{
  /* USER CODE BEGIN W25Q_BlockErase64K_0 */
  HAL_StatusTypeDef r = W25Q_WaitBusy(dev, W25Q_TIMEOUT_BLOCK_MS);
  if (r != HAL_OK) return r;
  r = w25q_write_enable(dev);
  if (r != HAL_OK) return r;
  uint8_t b[4] = { W25Q_CMD_BLOCK_ERASE_64K,
                   (uint8_t)(addr>>16),(uint8_t)(addr>>8),(uint8_t)addr };
  _CS_L(dev); r = spi_tx(dev,b,4); _CS_H(dev);
  if (r != HAL_OK) return r;
  return W25Q_WaitBusy(dev, W25Q_TIMEOUT_BLOCK_MS);
  /* USER CODE END W25Q_BlockErase64K_0 */
}

HAL_StatusTypeDef W25Q_ChipErase(W25Q_Handle_t *dev)
{
  /* USER CODE BEGIN W25Q_ChipErase_0 */
  HAL_StatusTypeDef r = w25q_write_enable(dev);
  if (r != HAL_OK) return r;
  r = w25q_cmd(dev, W25Q_CMD_CHIP_ERASE);
  if (r != HAL_OK) return r;
  return W25Q_WaitBusy(dev, W25Q_TIMEOUT_CHIP_MS);
  /* USER CODE END W25Q_ChipErase_0 */
}

/**
  * @brief  Ghi bất kỳ số byte (tự động chia page, erase sector nếu cần).
  */
HAL_StatusTypeDef W25Q_Write(W25Q_Handle_t *dev, uint32_t addr,
                              const uint8_t *buf, uint32_t len)
{
  /* USER CODE BEGIN W25Q_Write_0 */
  HAL_StatusTypeDef r;
  while (len > 0U) {
    uint32_t page_off = addr % W25Q_PAGE_SIZE;
    uint32_t chunk    = W25Q_PAGE_SIZE - page_off;
    if (chunk > len) chunk = len;
    r = W25Q_PageProgram(dev, addr, buf, (uint16_t)chunk);
    if (r != HAL_OK) return r;
    addr += chunk; buf += chunk; len -= chunk;
  }
  return HAL_OK;
  /* USER CODE END W25Q_Write_0 */
}

/* Settings slots: the 16 KB settings zone is 4 sectors used in turn, so one
 * sector is erased only every 4th save and the previous copy is still there if
 * power fails during a write.  A slot is the settings block followed by its
 * sequence number; the valid slot with the highest number is the current one.
 * Firmware before 2027-01-01 wrote sector 0 only, without a number: such a
 * block counts as number 0, the oldest. */
#define SETTINGS_SLOTS  ((FLASH_ADDR_BAND_CAL - FLASH_ADDR_SETTINGS) / W25Q_SECTOR_SIZE)

typedef struct {
  Flash_Settings_t s;
  uint32_t         seq;
  uint32_t         seq_inv;    /* ~seq; anything else = no number */
} SettingsSlot_t;

static SettingsSlot_t s_fsave_settings;     /* latest block saved or loaded     */
static bool           s_set_known;          /* it is (being) stored in flash    */
static uint8_t        s_set_slot = (uint8_t)(SETTINGS_SLOTS - 1U);  /* last good slot */
static uint32_t       s_set_seq;            /* its number                       */

HAL_StatusTypeDef Flash_LoadSettings(W25Q_Handle_t *dev,
                                      Flash_Settings_t *s)
{
  /* USER CODE BEGIN Flash_LoadSettings_0 */
  SettingsSlot_t slot;
  bool found = false;
  for (uint8_t i = 0U; i < (uint8_t)SETTINGS_SLOTS; i++) {
    if (W25Q_Read(dev, FLASH_ADDR_SETTINGS + (uint32_t)i * W25Q_SECTOR_SIZE,
                  (uint8_t *)&slot, sizeof(slot)) != HAL_OK) continue;
    if (slot.s.magic != FLASH_SETTINGS_MAGIC) continue;
    if (crc32_simple((const uint8_t *)&slot.s,
                     sizeof(slot.s) - sizeof(slot.s.crc32)) != slot.s.crc32) continue;
    uint32_t seq = (slot.seq_inv == ~slot.seq) ? slot.seq : 0U;
    if (found && seq <= s_set_seq) continue;
    found            = true;
    s_set_slot       = i;
    s_set_seq        = seq;
    s_fsave_settings = slot;
  }
  s_set_known = found;
  if (!found) return HAL_ERROR;
  *s = s_fsave_settings.s;
  return HAL_OK;
  /* USER CODE END Flash_LoadSettings_0 */
}

void Flash_SettingsForget(void)
{
  s_set_known = false;
}

HAL_StatusTypeDef Flash_ReadLogoScanline(W25Q_Handle_t *dev,
                                          uint16_t y, uint16_t width, uint16_t *line_buf)
{
  /* USER CODE BEGIN Flash_ReadLogoScanline_0 */
  uint32_t offset = FLASH_ADDR_LOGO + (uint32_t)y * width * 2U;
  return W25Q_Read(dev, offset, (uint8_t*)line_buf, (uint32_t)width * 2U);
  /* USER CODE END Flash_ReadLogoScanline_0 */
}

/* USER CODE BEGIN 1 */

HAL_StatusTypeDef W25Q_ReadSR1(W25Q_Handle_t *dev, uint8_t *sr)
{
  uint8_t cmd = W25Q_CMD_READ_STATUS1;
  *sr = 0U;
  _CS_L(dev);
  HAL_StatusTypeDef r = spi_tx(dev, &cmd, 1U);
  if (r == HAL_OK) r = spi_rx(dev, sr, 1U);
  _CS_H(dev);
  return r;
}

HAL_StatusTypeDef W25Q_WriteSR1(W25Q_Handle_t *dev, uint8_t new_sr)
{
  HAL_StatusTypeDef r = W25Q_WaitBusy(dev, 20U);
  if (r != HAL_OK) return r;
  r = w25q_write_enable(dev);
  if (r != HAL_OK) return r;
  uint8_t cmd[2] = { W25Q_CMD_WRITE_STATUS, new_sr };
  _CS_L(dev); r = spi_tx(dev, cmd, 2U); _CS_H(dev);
  if (r != HAL_OK) return r;
  return W25Q_WaitBusy(dev, 50U);
}

/* Adding the ATU flags carved two bytes off si5351_cal[] rather than growing
 * the struct, precisely so every stored blob keeps its offsets and CRC (no
 * settings reset on upgrade).  Freeze the size so that stays true. */
_Static_assert(sizeof(Flash_Settings_t) == 172U,
               "Flash_Settings_t size changed — existing blobs will fail CRC "
               "and every radio silently resets to defaults on upgrade");

HAL_StatusTypeDef Flash_LoadBandCal(W25Q_Handle_t *dev,
                                     BandCal_t band[BAND_COUNT])
{
  BandCalBlock_t blk;
  bool ok = (W25Q_Read(dev, FLASH_ADDR_BAND_CAL,
                        (uint8_t*)&blk, sizeof(blk)) == HAL_OK)
            && (blk.magic == BAND_CAL_MAGIC)
            && (crc32_simple((const uint8_t*)&blk,
                              sizeof(blk) - sizeof(blk.crc32)) == blk.crc32);
  if (ok) {
    /* Copy only the live bands; stored slots BAND_COUNT..BAND_CAL_SLOTS-1
     * (former 6m) are ignored. */
    memcpy(band, blk.band, BAND_COUNT * sizeof(BandCal_t));
  } else {
    /* Defaults: no gain trim, swr_scale=100 (×1.0 = no scaling) */
    for (uint8_t i = 0; i < BAND_COUNT; i++) {
      band[i].rx_gain_trim    = 0;
      band[i].noise_floor_off = 0;
      band[i].tx_drive_trim   = 0;
      band[i].swr_scale       = 100;
    }
  }
  return ok ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef Flash_SaveBandCal(W25Q_Handle_t *dev,
                                     const BandCal_t band[BAND_COUNT])
{
  BandCalBlock_t blk;
  blk.magic = BAND_CAL_MAGIC;
  memcpy(blk.band, band, BAND_COUNT * sizeof(BandCal_t));
  /* Unused tail slots (former 6m): write defaults so the block is fully
   * initialised and the CRC is deterministic. */
  for (uint8_t i = BAND_COUNT; i < BAND_CAL_SLOTS; i++) {
    blk.band[i].rx_gain_trim    = 0;
    blk.band[i].noise_floor_off = 0;
    blk.band[i].tx_drive_trim   = 0;
    blk.band[i].swr_scale       = 100;
  }
  blk.crc32 = crc32_simple((const uint8_t*)&blk,
                             sizeof(blk) - sizeof(blk.crc32));
  return fsave_submit(dev, FSAVE_JOB_BAND_CAL, &blk, sizeof(blk));
}

HAL_StatusTypeDef Flash_LoadTxIqCal(W25Q_Handle_t *dev,
                                     TxIqCal_t band[BAND_COUNT])
{
  TxIqCalBlock_t blk;
  bool ok = (W25Q_Read(dev, FLASH_ADDR_TX_IQ_CAL,
                        (uint8_t*)&blk, sizeof(blk)) == HAL_OK)
            && (blk.magic == TX_IQ_CAL_MAGIC)
            && (crc32_simple((const uint8_t*)&blk,
                              sizeof(blk) - sizeof(blk.crc32)) == blk.crc32);
  if (ok) {
    memcpy(band, blk.band, BAND_COUNT * sizeof(TxIqCal_t));
  } else {
    memset(band, 0, BAND_COUNT * sizeof(TxIqCal_t));   /* identity */
  }
  return ok ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef Flash_SaveTxIqCal(W25Q_Handle_t *dev,
                                     const TxIqCal_t band[BAND_COUNT])
{
  TxIqCalBlock_t blk;
  memset(&blk, 0, sizeof(blk));    /* unused tail slots = identity */
  blk.magic = TX_IQ_CAL_MAGIC;
  memcpy(blk.band, band, BAND_COUNT * sizeof(TxIqCal_t));
  blk.crc32 = crc32_simple((const uint8_t*)&blk,
                             sizeof(blk) - sizeof(blk.crc32));
  return fsave_submit(dev, FSAVE_JOB_TX_IQ_CAL, &blk, sizeof(blk));
}

void SwrCal_Defaults(SwrCal_t band[BAND_COUNT])
{
  for (uint8_t i = 0U; i < BAND_COUNT; i++) {
    band[i].leak_x1e4     = 0;
    band[i].ref_gain_x1e3 = 1000;
  }
}

HAL_StatusTypeDef Flash_LoadSwrCal(W25Q_Handle_t *dev,
                                    SwrCal_t band[BAND_COUNT])
{
  SwrCalBlock_t blk;
  bool ok = (W25Q_Read(dev, FLASH_ADDR_SWR_CAL,
                        (uint8_t*)&blk, sizeof(blk)) == HAL_OK)
            && (blk.magic == SWR_CAL_MAGIC)
            && (crc32_simple((const uint8_t*)&blk,
                              sizeof(blk) - sizeof(blk.crc32)) == blk.crc32);
  SwrCal_Defaults(band);
  if (ok) {
    for (uint8_t i = 0U; i < BAND_COUNT; i++) {
      int16_t l = blk.band[i].leak_x1e4;
      int16_t g = blk.band[i].ref_gain_x1e3;
      if (l >= 0 && l <= SWR_CAL_LEAK_MAX)                   band[i].leak_x1e4     = l;
      if (g >= SWR_CAL_GAIN_MIN && g <= SWR_CAL_GAIN_MAX)    band[i].ref_gain_x1e3 = g;
    }
  }
  return ok ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef Flash_SaveSwrCal(W25Q_Handle_t *dev,
                                    const SwrCal_t band[BAND_COUNT])
{
  SwrCalBlock_t blk;
  memset(&blk, 0, sizeof(blk));
  blk.magic = SWR_CAL_MAGIC;
  for (uint8_t i = 0U; i < BAND_CAL_SLOTS; i++) {   /* unused tail = defaults */
    blk.band[i].leak_x1e4     = 0;
    blk.band[i].ref_gain_x1e3 = 1000;
  }
  memcpy(blk.band, band, BAND_COUNT * sizeof(SwrCal_t));
  blk.crc32 = crc32_simple((const uint8_t*)&blk,
                             sizeof(blk) - sizeof(blk.crc32));
  return fsave_submit(dev, FSAVE_JOB_SWR_CAL, &blk, sizeof(blk));
}

_Static_assert(sizeof(SwrCalBlock_t) == 4U + 4U * BAND_CAL_SLOTS + 4U,
               "SwrCalBlock_t must have no implicit padding");

/* The ATU block's CRC covers sizeof(blk)-4 bytes and Flash_SaveAtuMem does NOT
 * pre-zero the struct, which is only safe because the layout has no implicit
 * padding.  ATU_MEM_SLOTS was chosen (284, not the 283 the band plan needs) to
 * make that true — pin it down here so a future slot-count edit fails the build
 * instead of silently producing blocks whose CRC depends on stack garbage. */
_Static_assert(sizeof(AtuMemSlot_t) == 3U,
               "AtuMemSlot_t must stay 3 bytes");
_Static_assert(sizeof(AtuMemBlock_t) == 4U + 3U * ATU_MEM_SLOTS + 4U,
               "AtuMemBlock_t has implicit padding: pick ATU_MEM_SLOTS so that "
               "4 + 3*ATU_MEM_SLOTS is a multiple of 4");

HAL_StatusTypeDef Flash_LoadAtuMem(W25Q_Handle_t *dev,
                                    AtuMemSlot_t slot[ATU_MEM_SLOTS])
{
  AtuMemBlock_t blk;
  bool ok = (W25Q_Read(dev, FLASH_ADDR_ATU_MEM,
                        (uint8_t*)&blk, sizeof(blk)) == HAL_OK)
            && (blk.magic == ATU_MEM_MAGIC)
            && (crc32_simple((const uint8_t*)&blk,
                              sizeof(blk) - sizeof(blk.crc32)) == blk.crc32);
  if (ok) {
    memcpy(slot, blk.slot, ATU_MEM_SLOTS * sizeof(AtuMemSlot_t));
  } else {
    /* Blank sector (no ATU ever fitted) or corrupt block: an all-zero table
     * means flags=0 in every slot, i.e. "no stored solution" — the correct
     * starting state, not an error condition the user needs to see. */
    memset(slot, 0, ATU_MEM_SLOTS * sizeof(AtuMemSlot_t));
  }
  return ok ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef Flash_SaveAtuMem(W25Q_Handle_t *dev,
                                    const AtuMemSlot_t slot[ATU_MEM_SLOTS])
{
  AtuMemBlock_t blk;
  blk.magic = ATU_MEM_MAGIC;
  memcpy(blk.slot, slot, ATU_MEM_SLOTS * sizeof(AtuMemSlot_t));
  /* No implicit padding in AtuMemBlock_t by construction (see w25q.h), so the
   * CRC covers real bytes only and needs no pre-memset of the struct. */
  blk.crc32 = crc32_simple((const uint8_t*)&blk,
                             sizeof(blk) - sizeof(blk.crc32));
  return fsave_submit(dev, FSAVE_JOB_ATU_MEM, &blk, sizeof(blk));
}

HAL_StatusTypeDef Flash_SaveTxUnlock(W25Q_Handle_t *dev, const void *rec, uint32_t size)
{
  return fsave_submit(dev, FSAVE_JOB_TX_UNLOCK, rec, size);
}

static uint32_t s_fsave_log_addr;      /* where the waiting log record goes */
static bool     s_fsave_log_erase;

HAL_StatusTypeDef Flash_LogWrite(W25Q_Handle_t *dev, uint32_t addr, const void *rec, bool erase)
{
  if (Flash_LogBusy()) return HAL_BUSY;
  s_fsave_log_addr  = addr;
  s_fsave_log_erase = erase;
  return fsave_submit(dev, FSAVE_JOB_LOG, rec, FLASH_LOG_REC_SIZE);
}

/* ── Async saves ──────────────────────────────────────────────────────────
 * State machine driven by Flash_SaveTick() from the main loop.  Each tick
 * costs one SR1 read (2-byte SPI transaction) while the flash is BUSY; the
 * erase command and each page program are issued without the internal
 * WaitBusy of the synchronous API, so the main loop never blocks on tERASE
 * (45–400 ms) or tPP (0.7–3 ms).
 *
 * One job per flash block (settings, band cal, TX IQ cal, SWR cal, ATU memory,
 * TX unlock record), each in its own sector; log records are added to a sector.
 * A job keeps only its latest snapshot; the one being written is a private copy,
 * so a new request never changes it half way.
 *
 * Interleaving with the synchronous erase/program API is safe: those begin with
 * W25Q_WaitBusy, so they wait out an in-flight step.  W25Q_Read does NOT wait:
 * runtime readers must check Flash_SaveBusy() first (usb_flash_proto,
 * tx_unlock do). */
#define FSAVE_RETRIES   1U

typedef enum {
  FSAVE_IDLE = 0,
  FSAVE_ERASE,      /* sector erase issued, waiting for BUSY to clear     */
  FSAVE_PROGRAM,    /* page program issued, waiting; s_fsave_off advanced */
} FSave_State_t;

typedef union {     /* large enough for any block */
  SettingsSlot_t   settings;
  BandCalBlock_t   band_cal;
  TxIqCalBlock_t   tx_iq;
  SwrCalBlock_t    swr;
  AtuMemBlock_t    atu;
  uint8_t          tx_unlock[FLASH_TX_UNLOCK_SIZE];
  uint8_t          log[FLASH_LOG_REC_SIZE];
} FSave_Blob_t;

/* latest snapshot per job (settings: s_fsave_settings above) */
static BandCalBlock_t   s_fsave_band_cal;
static TxIqCalBlock_t   s_fsave_tx_iq;
static SwrCalBlock_t    s_fsave_swr;
static AtuMemBlock_t    s_fsave_atu;
static uint8_t          s_fsave_tx_unlock[FLASH_TX_UNLOCK_SIZE];
static uint8_t          s_fsave_log[FLASH_LOG_REC_SIZE];

static const struct { uint32_t addr; void *snap; uint32_t size; }
s_fsave_job[FSAVE_JOB_COUNT] = {
  /* settings: the slot is chosen in fsave_start_next */
  [FSAVE_JOB_SETTINGS]  = { FLASH_ADDR_SETTINGS,  &s_fsave_settings, sizeof(s_fsave_settings) },
  [FSAVE_JOB_BAND_CAL]  = { FLASH_ADDR_BAND_CAL,  &s_fsave_band_cal, sizeof(s_fsave_band_cal) },
  [FSAVE_JOB_TX_IQ_CAL] = { FLASH_ADDR_TX_IQ_CAL, &s_fsave_tx_iq,    sizeof(s_fsave_tx_iq)    },
  [FSAVE_JOB_SWR_CAL]   = { FLASH_ADDR_SWR_CAL,   &s_fsave_swr,      sizeof(s_fsave_swr)      },
  [FSAVE_JOB_ATU_MEM]   = { FLASH_ADDR_ATU_MEM,   &s_fsave_atu,      sizeof(s_fsave_atu)      },
  [FSAVE_JOB_TX_UNLOCK] = { FLASH_ADDR_TX_UNLOCK, s_fsave_tx_unlock, sizeof(s_fsave_tx_unlock) },
  [FSAVE_JOB_LOG]       = { FLASH_ADDR_LOG,       s_fsave_log,       sizeof(s_fsave_log)       },
};

static FSave_State_t s_fsave_state = FSAVE_IDLE;
static FSave_Blob_t  s_fsave_blob;           /* block being written       */
static FSave_Job_t   s_fsave_cur;            /* its job                   */
static uint32_t      s_fsave_addr;           /* its sector                */
static uint32_t      s_fsave_pending;        /* bit per job: snapshot not started */
static uint8_t       s_fsave_retry[FSAVE_JOB_COUNT];
static uint32_t      s_fsave_off;            /* bytes programmed so far   */
static uint32_t      s_fsave_t0;             /* per-step timeout anchor   */

volatile uint32_t dbg_fsave_started  = 0U;
volatile uint32_t dbg_fsave_done     = 0U;
volatile uint32_t dbg_fsave_errors   = 0U;
volatile uint32_t dbg_fsave_queued   = 0U;
volatile uint32_t dbg_fsave_skipped  = 0U;   /* settings unchanged, not written */

/* Issue the sector erase without waiting for completion. */
static HAL_StatusTypeDef fsave_start_erase(W25Q_Handle_t *dev)
{
  uint32_t addr = s_fsave_addr;
  HAL_StatusTypeDef r = w25q_write_enable(dev);
  if (r != HAL_OK) return r;
  uint8_t b[4] = { W25Q_CMD_SECTOR_ERASE,
                   (uint8_t)(addr >> 16), (uint8_t)(addr >> 8), (uint8_t)addr };
  _CS_L(dev); r = spi_tx(dev, b, 4U); _CS_H(dev);
  s_fsave_t0 = HAL_GetTick();
  return r;
}

/* Program the next page-bounded chunk without waiting for completion.
 * The SPI transfer itself (≤260 B) is synchronous but takes only tens of µs. */
static HAL_StatusTypeDef fsave_program_chunk(W25Q_Handle_t *dev)
{
  uint32_t addr  = s_fsave_addr + s_fsave_off;
  uint32_t chunk = W25Q_PAGE_SIZE - (addr % W25Q_PAGE_SIZE);
  uint32_t left  = s_fsave_job[s_fsave_cur].size - s_fsave_off;
  if (chunk > left) chunk = left;

  HAL_StatusTypeDef r = w25q_write_enable(dev);
  if (r != HAL_OK) return r;
  uint8_t hdr[4] = { W25Q_CMD_PAGE_PROGRAM,
                     (uint8_t)(addr >> 16), (uint8_t)(addr >> 8), (uint8_t)addr };
  _CS_L(dev);
  r = spi_tx(dev, hdr, 4U);
  if (r == HAL_OK)
    r = spi_tx(dev, (const uint8_t *)&s_fsave_blob + s_fsave_off, (uint16_t)chunk);
  _CS_H(dev);
  if (r == HAL_OK) s_fsave_off += chunk;
  s_fsave_t0 = HAL_GetTick();
  return r;
}

/* Sector state unknown: write the block again once, then give up on it. */
static void fsave_abort(void)
{
  dbg_fsave_errors++;
  s_fsave_state = FSAVE_IDLE;
  if (s_fsave_pending & (1UL << s_fsave_cur)) return;   /* newer snapshot waits */
  if (s_fsave_retry[s_fsave_cur] < FSAVE_RETRIES) {
    s_fsave_retry[s_fsave_cur]++;
    s_fsave_pending |= 1UL << s_fsave_cur;              /* snapshot is still there */
  } else if (s_fsave_cur == FSAVE_JOB_SETTINGS) {
    s_set_known = false;                                /* the next request writes again */
  }
}

/* See Flash_HoldSaves. */
#define FSAVE_HOLD_MS  3000U
static bool     s_fsave_hold    = false;
static uint32_t s_fsave_hold_ms = 0U;

void Flash_HoldSaves(void)
{
  s_fsave_hold    = true;
  s_fsave_hold_ms = HAL_GetTick();
}

void Flash_HoldProlong(void)
{
  if (s_fsave_hold) s_fsave_hold_ms = HAL_GetTick();
}

/* Jobs that wait and may start now. */
static uint32_t fsave_ready(void)
{
  if (s_fsave_hold && (HAL_GetTick() - s_fsave_hold_ms) >= FSAVE_HOLD_MS) s_fsave_hold = false;
  const uint32_t never_held = (1UL << FSAVE_JOB_TX_UNLOCK) | (1UL << FSAVE_JOB_LOG);
  return s_fsave_hold ? (s_fsave_pending & never_held) : s_fsave_pending;
}

static void fsave_start_next(W25Q_Handle_t *dev)
{
  uint32_t ready = fsave_ready();
  for (uint8_t j = 0U; j < (uint8_t)FSAVE_JOB_COUNT; j++) {
    if (!(ready & (1UL << j))) continue;
    s_fsave_pending &= ~(1UL << j);
    s_fsave_cur = (FSave_Job_t)j;
    s_fsave_off = 0U;
    s_fsave_addr = s_fsave_job[j].addr;
    memcpy(&s_fsave_blob, s_fsave_job[j].snap, s_fsave_job[j].size);
    if (s_fsave_cur == FSAVE_JOB_SETTINGS) {
      /* The slot after the last good one; a retry takes the same slot again. */
      s_fsave_addr += (((uint32_t)s_set_slot + 1U) % SETTINGS_SLOTS) * W25Q_SECTOR_SIZE;
      s_fsave_blob.settings.seq     = s_set_seq + 1U;
      s_fsave_blob.settings.seq_inv = ~(s_set_seq + 1U);
    }
    if (s_fsave_cur == FSAVE_JOB_LOG) s_fsave_addr = s_fsave_log_addr;
    if (s_fsave_cur == FSAVE_JOB_LOG && !s_fsave_log_erase) {
      if (fsave_program_chunk(dev) != HAL_OK) { fsave_abort(); return; }
      s_fsave_state = FSAVE_PROGRAM;
    } else {
      if (fsave_start_erase(dev) != HAL_OK) { fsave_abort(); return; }
      s_fsave_state = FSAVE_ERASE;
    }
    dbg_fsave_started++;
    return;
  }
}

/* Take a snapshot of a finished block (magic + CRC set) and write it in the
 * background.  HAL_OK = queued. */
static HAL_StatusTypeDef fsave_submit(W25Q_Handle_t *dev, FSave_Job_t job,
                                      const void *blk, uint32_t size)
{
  if (!dev->present || size != s_fsave_job[job].size) return HAL_ERROR;
  memcpy(s_fsave_job[job].snap, blk, size);
  s_fsave_retry[job] = 0U;
  s_fsave_pending   |= 1UL << job;
  if (s_fsave_state != FSAVE_IDLE) dbg_fsave_queued++;
  else                             fsave_start_next(dev);
  return HAL_OK;
}

HAL_StatusTypeDef Flash_SaveSettingsAsync(W25Q_Handle_t *dev,
                                           const Flash_Settings_t *s)
{
  SettingsSlot_t tmp = { .s = *s };      /* seq is set when the write starts */
  tmp.s.magic = FLASH_SETTINGS_MAGIC;
  tmp.s.crc32 = crc32_simple((const uint8_t *)&tmp.s,
                             sizeof(tmp.s) - sizeof(tmp.s.crc32));
  /* CAT programs repeat FA with an unchanged frequency and every one of them
   * arms a save: do not wear the flash for a block that is already in it. */
  if (s_set_known && memcmp(&tmp.s, &s_fsave_settings.s, sizeof(tmp.s)) == 0) {
    dbg_fsave_skipped++;
    return HAL_OK;
  }
  HAL_StatusTypeDef r = fsave_submit(dev, FSAVE_JOB_SETTINGS, &tmp, sizeof(tmp));
  if (r == HAL_OK && Flash_SaveBusy()) s_set_known = true;
  return r;
}

void Flash_SaveTick(W25Q_Handle_t *dev)
{
  if (s_fsave_state == FSAVE_IDLE) {
    if (s_fsave_pending != 0U) fsave_start_next(dev);   /* retry after an abort, or held */
    return;
  }

  uint8_t sr = 0U;
  if (W25Q_ReadSR1(dev, &sr) != HAL_OK) { fsave_abort(); return; }
  if (sr & W25Q_SR1_BUSY) {
    /* Still working — bail with a per-step timeout guard.  Erase max 400 ms,
     * page program max ~3 ms; a stuck BUSY beyond that means a wedged chip. */
    uint32_t lim = (s_fsave_state == FSAVE_ERASE) ? 500U : 20U;
    if ((HAL_GetTick() - s_fsave_t0) > lim) fsave_abort();
    return;
  }

  /* BUSY clear: erase finished (state ERASE) or previous page finished
   * (state PROGRAM) — issue the next page, or finish. */
  if (s_fsave_off < s_fsave_job[s_fsave_cur].size) {
    if (fsave_program_chunk(dev) != HAL_OK) { fsave_abort(); return; }
    s_fsave_state = FSAVE_PROGRAM;
    return;
  }

  /* Last page confirmed done (BUSY clear, nothing left to program). */
  dbg_fsave_done++;
  if (s_fsave_cur == FSAVE_JOB_SETTINGS) {
    s_set_slot = (uint8_t)((s_set_slot + 1U) % SETTINGS_SLOTS);
    s_set_seq++;
  }
  s_fsave_state = FSAVE_IDLE;
  fsave_start_next(dev);
}

void Flash_SaveFlush(W25Q_Handle_t *dev)
{
  /* Shutdown path only: write out everything queued.  Every step has a timeout
   * and every job a retry limit, so this always ends. */
  while (Flash_SaveBusy()) {
    Flash_SaveTick(dev);
    if (Flash_SaveBusy()) HAL_Delay(1U);
  }
}

bool Flash_LogBusy(void)
{
  return (s_fsave_pending & (1UL << FSAVE_JOB_LOG)) != 0U
      || (s_fsave_state != FSAVE_IDLE && s_fsave_cur == FSAVE_JOB_LOG);
}

bool Flash_SaveBusy(void)
{
  return s_fsave_state != FSAVE_IDLE || fsave_ready() != 0U;
}

/* USER CODE END 1 */
