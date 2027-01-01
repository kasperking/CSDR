/* USER CODE BEGIN Header */
/**
  * @file usb_audio.c
  * @brief USB Audio Class 1.0 IQ Streaming – Ring Buffer Engine
  */
/* USER CODE END Header */

#include "usb_audio.h"
#include "runtime_diag.h"
#include <string.h>

/* USER CODE BEGIN PV */
USB_Audio_Handle_t g_usb_audio;
/* USER CODE END PV */

/* USER CODE BEGIN 0 */

void USB_Audio_Init(USB_Audio_Handle_t *au)
{
  /* USER CODE BEGIN USB_Audio_Init_0 */
  memset(au, 0, sizeof(*au));
  /* USER CODE END USB_Audio_Init_0 */
}

void USB_Audio_SetStreaming(USB_Audio_Handle_t *au, bool enable)
{
  /* USER CODE BEGIN USB_Audio_SetStreaming_0 */
  au->usb_streaming = enable;
  if (!enable) {
    /* Stop: clear ring state so stale data is not replayed on reconnect.
     * Keep error counters alive until the next session start so they remain
     * visible in the diagnostic snapshot after the host disconnects. */
    au->rx_streaming = false;
    au->tx_streaming = false;
    au->tx_primed    = false;
    au->rx_wr = au->rx_rd = au->rx_count = 0U;
    au->tx_wr = au->tx_rd = au->tx_count = 0U;
  } else {
    /* Start: reset per-session stats so counters reflect the new session only.
     * The RX prefill lives in USB_Audio_SetRxStreaming(): it must happen when
     * the AS-IN (capture) interface opens, not when either direction opens.
     * Filling the RX ring for an AS-OUT-only session (PC picks CSDR as its
     * playback device) leaves data that nobody drains. */
    au->rx_overrun        = 0U;
    au->rx_overrun_write  = 0U;
    au->rx_underrun       = 0U;
    au->tx_overrun        = 0U;
    au->tx_underrun       = 0U;
    au->dropped_packets   = 0U;
    au->usb_rx_frames     = 0U;
    au->usb_tx_frames     = 0U;
    au->rx_count_peak     = 0U;
    au->rx_overrun_pending = false;
  }
  /* USER CODE END USB_Audio_SetStreaming_0 */
}

void USB_Audio_SetRxStreaming(USB_Audio_Handle_t *au, bool enable)
{
  /* USER CODE BEGIN USB_Audio_SetRxStreaming_0 */
  au->rx_streaming = enable;
  au->rx_level_x64 = 0U;
  if (!enable) {
    /* AS-IN closed: the only consumer (ReadRXPacket, gated by s_as_in_alt)
     * has stopped.  Empty the ring so rx_count cannot sit above
     * USB_AUDIO_OVERRUN_BYTES and hold the spectrum/waterfall ring-pressure
     * suppression permanently asserted. */
    au->rx_wr = au->rx_rd = au->rx_count = 0U;
    return;
  }

  /* Pre-fill the RX ring with USB_AUDIO_RX_CUSHION_BYTES of silence when it is
   * empty.  Production ≈ consumption, so without a cushion the ring runs dry
   * before each WriteRX.  The former 8 packets left 640 B (3.3 ms, measured)
   * for the first minutes, less than one worst-case UI render.
   * Guard: only pre-fill when rx_count == 0 (ring was cleared by Stop, Init
   * or the disable branch above).  If this is called while already streaming
   * the ring already holds live data — skip. */
  if (au->rx_count == 0U) {
    const uint16_t prefill = (uint16_t)USB_AUDIO_RX_CUSHION_BYTES;
    memset(au->rx_ring, 0, prefill);
    au->rx_wr    = prefill;
    au->rx_rd    = 0U;
    au->rx_count = prefill;
  }
  /* USER CODE END USB_Audio_SetRxStreaming_0 */
}

/* SAI RX: 16-bit sample right-justified in bits[15:0].  Hardware slot 0 = Q,
 * slot 1 = I (QSD wiring); swapped here so USB Left=I, Right=Q matches the SDR
 * software convention.  ch: 0 = I, 1 = Q.  n = -2, -1: the previous block. */
static inline int16_t rx_frame(const USB_Audio_Handle_t *au, const int32_t *src,
                               int32_t n, uint32_t ch)
{
  if (n < 0)       return au->rx_hist[n + 2][ch];
  if (src == NULL) return 0;
  return (int16_t)(uint16_t)src[(uint32_t)n * 2U + 1U - ch];
}

static inline void rx_put(USB_Audio_Handle_t *au, int16_t v)
{
  uint16_t pos = au->rx_wr;
  au->rx_ring[pos]                              = (uint8_t)( v        & 0xFFU);
  au->rx_ring[(pos + 1U) % USB_AUDIO_RING_SIZE] = (uint8_t)((v >> 8U) & 0xFFU);
  au->rx_wr = (uint16_t)((pos + 2U) % USB_AUDIO_RING_SIZE);
}

/* Write n_in input frames as n_out frames.  The output instants run evenly from
 * the last frame of the previous block to the last frame of this one, so there
 * is no seam on either side.  4-point cubic: with USB IQ on, signals sit well
 * above 3 kHz, where linear interpolation would dip. */
static void rx_put_resampled(USB_Audio_Handle_t *au, const int32_t *src,
                             int32_t n_in, int32_t n_out)
{
  for (int32_t k = 1; k <= n_out; k++) {
    int32_t num = k * n_in;                       /* position + 1, × n_out */
    int32_t n   = num / n_out - 1;
    float   t   = (float)(num % n_out) / (float)n_out;
    for (uint32_t ch = 0U; ch < 2U; ch++) {
      float x1 = (float)rx_frame(au, src, n, ch);
      if (t > 0.0f) {
        float x0 = (float)rx_frame(au, src, n - 1, ch);
        float x2 = (float)rx_frame(au, src, n + 1, ch);
        /* The frame after this block is not known yet: continue the line. */
        float x3 = (n + 2 < n_in) ? (float)rx_frame(au, src, n + 2, ch)
                                  : 2.0f * x2 - x1;
        x1 += 0.5f * t * ((x2 - x0) + t * ((2.0f * x0 - 5.0f * x1 + 4.0f * x2 - x3)
                          + t * (3.0f * (x1 - x2) + x3 - x0)));
        x1 += (x1 >= 0.0f) ? 0.5f : -0.5f;
        if (x1 >  32767.0f) x1 =  32767.0f;
        if (x1 < -32768.0f) x1 = -32768.0f;
      }
      rx_put(au, (int16_t)x1);
    }
  }
}

/**
  * @brief  SAI DMA callback → ring buffer.
  *
  *  SAI format: int32_t, 16-bit right-justified in bits[15:0].
  *  (STM32H7 SAI: DataSize < SlotSize → RX right-justified.)
  *  USB format: int16_t little-endian, L=I, R=Q interleaved.
  *
  *  Pipeline:
  *   SAI_RX: [Q32][I32] (bits[15:0] valid, QSD wiring: slot0=Q slot1=I)
  *        → USB: [I16][Q16] × 48  (L=I R=Q — standard SDR convention)
  */
void USB_Audio_WriteRX(USB_Audio_Handle_t *au,
                        const int32_t *src, uint16_t samples)
{
  /* USER CODE BEGIN USB_Audio_WriteRX_0 */
  /* Gate on rx_streaming, NOT usb_streaming: the consumer (ReadRXPacket) only
   * runs while the host holds AS-IN open.  Producing into a ring nobody drains
   * pins rx_count at the ceiling, which trips the UI ring-pressure guard. */
  if (!au->rx_streaming) return;

  /* Clock drift: see USB_AUDIO_RX_LOW_BYTES.  Only for full audio blocks, not
   * for the one-packet silent top-up during TX. */
  uint16_t frames = samples;
  if (samples > 48U) {
    uint32_t now = au->rx_count, lvl = au->rx_level_x64;
    lvl = (lvl == 0U) ? now * 64U : lvl + now - lvl / 64U;
    au->rx_level_x64 = lvl;
    if (lvl < USB_AUDIO_RX_LOW_BYTES * 64U)       { frames++; au->rx_stretch++; }
    else if (lvl > USB_AUDIO_RX_HIGH_BYTES * 64U) { frames--; au->rx_squeeze++; }
  }
  uint16_t bytes = (uint16_t)(frames * USB_AUDIO_CHANNELS * USB_AUDIO_BYTES_PER_SAMPLE);

  /* Critical section: read rx_count + overrun check must be atomic.
   * USB IRQ (ReadRXPacket) can decrement rx_count at any time.  A stale
   * read here is conservative — the IRQ can only create MORE free space,
   * so if we see "no overrun" with a slightly high rx_count, that is safe.
   * BASEPRI = 0x20: masks USB OTG (priority 2 → 0x20) while leaving
   * SAI/DMA (priority 0 → 0x00) unmasked. */
  __set_BASEPRI(0x20U);
  if (au->rx_count + bytes > USB_AUDIO_RING_SIZE) {
    au->rx_overrun++;
    au->rx_overrun_write++;   /* hard-path: ring was genuinely full at produce time */
    __set_BASEPRI(0U);
    return;
  }
  __set_BASEPRI(0U);

  /* rx_wr is exclusively written by this function (main-loop context only).
   * USB IRQ never touches rx_wr, so the write loop needs no critical section. */
  if (frames == samples) {
    for (int32_t i = 0; i < (int32_t)samples; i++) {
      rx_put(au, rx_frame(au, src, i, 0U));
      rx_put(au, rx_frame(au, src, i, 1U));
    }
  } else {
    rx_put_resampled(au, src, samples, frames);
  }
  for (uint32_t ch = 0U; ch < 2U; ch++) {
    au->rx_hist[0][ch] = rx_frame(au, src, (int32_t)samples - 2, ch);
    au->rx_hist[1][ch] = rx_frame(au, src, (int32_t)samples - 1, ch);
  }

  /* Critical section: commit byte count.
   * USB IRQ may have decremented rx_count during the write loop — re-read it
   * inside the CS so the increment correctly accounts for that decrement.
   * If streaming was stopped (SetStreaming fired from IRQ) while we were
   * writing, the ring was already reset; discard this update to avoid
   * inflating rx_count against a zero'd ring.
   * BASEPRI = 0x20: masks USB OTG (priority 2 → 0x20); SAI/DMA unmasked. */
  __set_BASEPRI(0x20U);
  if (au->rx_streaming) {
    au->rx_count = (uint16_t)(au->rx_count + bytes);
    if (au->rx_count > au->rx_count_peak) au->rx_count_peak = au->rx_count;
  }
  __set_BASEPRI(0U);
  /* USER CODE END USB_Audio_WriteRX_0 */
}

/**
  * @brief  Đọc 1 USB packet (192 byte) từ RX ring.
  *         Nếu không đủ dữ liệu → zero-fill (underrun).
  *         Called exclusively from USB IRQ context (Comp_DataIn, Comp_SOF).
  *         rx_rd is written ONLY here — no concurrent modification, no CS needed.
  */
uint16_t USB_Audio_ReadRXPacket(USB_Audio_Handle_t *au, uint8_t *dst)
{
  /* USER CODE BEGIN USB_Audio_ReadRXPacket_0 */
  const uint16_t pkt = USB_AUDIO_BYTES_PER_FRAME;

  /* Overflow management: runs here (USB IRQ) so rx_rd has a single owner.
   * If the ring has grown beyond USB_AUDIO_OVERRUN_BYTES, discard the oldest
   * packet to catch up with the producer (WriteRX in the main loop).
   * This fires every 1 ms SOF frame, giving tighter rate control than the
   * former 10 ms poll in USB_Audio_Process. */
  if (au->rx_count > USB_AUDIO_OVERRUN_BYTES) {
    au->rx_rd    = (uint16_t)((au->rx_rd + pkt) % USB_AUDIO_RING_SIZE);
    au->rx_count = (uint16_t)(au->rx_count - pkt);
    au->rx_overrun++;
    au->dropped_packets++;
    /* Signal the main loop immediately — do not wait for the 1-second
     * rate window in RuntimeDiag_ServiceSlow.  The volatile write is a
     * single store instruction on Cortex-M7; no critical section needed. */
    au->rx_overrun_pending = true;
  }

  RuntimeDiag_RxRingLevel(au->rx_count);
  if (au->rx_count < pkt) {
    au->rx_underrun++;
    memset(dst, 0, pkt);
    return pkt;
  }

  /* Linear copy with wrap-around */
  for (uint16_t i = 0U; i < pkt; i++) {
    dst[i] = au->rx_ring[au->rx_rd];
    au->rx_rd = (uint16_t)((au->rx_rd + 1U) % USB_AUDIO_RING_SIZE);
  }
  au->rx_count = (uint16_t)(au->rx_count - pkt);
  au->usb_tx_frames++;
  return pkt;
  /* USER CODE END USB_Audio_ReadRXPacket_0 */
}

/**
  * @brief  USB OUT packet → TX ring (PC → SAI DAC).
  */
void USB_Audio_WriteTX(USB_Audio_Handle_t *au,
                        const uint8_t *src, uint16_t len)
{
  /* USER CODE BEGIN USB_Audio_WriteTX_0 */
  if (!au->usb_streaming) return;

  if (au->tx_count + len > USB_AUDIO_RING_SIZE) {
    au->tx_overrun++;
    return;
  }
  const uint8_t keep = au->tx_mute ? 0x00U : 0xFFU;   /* muted: silence, same timing */
  for (uint16_t i = 0U; i < len; i++) {
    au->tx_ring[au->tx_wr] = src[i] & keep;
    au->tx_wr = (uint16_t)((au->tx_wr + 1U) % USB_AUDIO_RING_SIZE);
  }
  au->tx_count = (uint16_t)(au->tx_count + len);
  au->usb_rx_frames++;
  /* USER CODE END USB_Audio_WriteTX_0 */
}

/* USB_Audio_ReadTX / USB_Audio_Process removed (audit F-06): the TX ring is
 * consumed directly by DSP_ProcessTX (sdr_dsp.c) with a snapshot + atomic
 * subtract; ReadTX duplicated that with an unprotected RMW on tx_count that
 * would race USB_Audio_WriteTX (USB IRQ) if it ever gained a caller. */

/* USER CODE BEGIN 1 */
/* USER CODE END 1 */
