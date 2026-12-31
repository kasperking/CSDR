#ifndef __RUNTIME_DIAG_H
#define __RUNTIME_DIAG_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32h7xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

#define FAULT_DMA_RX_OVR  (1UL << 0)
#define FAULT_I2S_TX_UND  (1UL << 1)
#define FAULT_CODEC       (1UL << 2)
#define FAULT_PLL         (1UL << 3)
#define FAULT_IRQ_CFG     (1UL << 4)  /* IRQ priority hierarchy violated (CubeMX regen risk) */

typedef enum {
  RUNTIME_DIAG_UI_WATERFALL = 0,
  RUNTIME_DIAG_UI_SPECTRUM,
  RUNTIME_DIAG_UI_LCD_FLUSH,
  RUNTIME_DIAG_UI_TEXT,
  RUNTIME_DIAG_UI_STATUS_BAR,
  RUNTIME_DIAG_UI_VOLUME_MODE,
  RUNTIME_DIAG_UI_SPI_TRANSFER,
  RUNTIME_DIAG_UI_WF_PRECOMPUTE,
  RUNTIME_DIAG_UI_WF_SCROLL,
  RUNTIME_DIAG_UI_SECTION_COUNT
} RuntimeDiag_UiSection_t;

typedef struct {
  uint32_t fault_flags;
  uint8_t  cpu_load_percent;
  uint32_t dsp_stack_words;
  uint32_t gui_stack_words;
  uint32_t cat_stack_words;
  uint32_t rx_overrun_total;
  uint32_t tx_underrun_total;
  uint32_t rx_overrun_per_sec;
  uint32_t tx_underrun_per_sec;
  uint32_t max_rx_overrun_per_sec;
  uint32_t max_tx_underrun_per_sec;
  uint32_t max_dsp_us;
  uint32_t max_ui_us;
  uint32_t max_loop_stall_us;
  uint32_t underrun_dsp_us;
  uint32_t underrun_ui_us;
  uint32_t underrun_loop_stall_us;
  uint32_t ui_section_max_us[RUNTIME_DIAG_UI_SECTION_COUNT];
  /* UI adaptive-skip state (reported by CSDR_Loop waterfall tick) */
  uint32_t wf_skip_count;      /*!< Waterfall frames suppressed by overload-hysteresis */
  uint32_t wf_render_max_us;   /*!< Alias: ui_section_max_us[RUNTIME_DIAG_UI_WATERFALL] */
  uint32_t spec_render_max_us; /*!< Alias: ui_section_max_us[RUNTIME_DIAG_UI_SPECTRUM]  */
  bool     ui_load_high;       /*!< true = system load too high for waterfall            */
  /* Chunked LCD push statistics (reported by sdr_ui via RuntimeDiag_LcdChunkReport) */
  uint32_t lcd_chunk_count;          /*!< Total 8-row LCD strips pushed since boot      */
  uint32_t lcd_chunk_abort_count;    /*!< Waterfall renders aborted mid-way by overload */
  uint32_t wf_partial_render_count;  /*!< Same as abort_count — partial waterfall frames*/
  uint32_t max_chunk_render_us;      /*!< Peak µs to push one 8-row LCD strip           */
  /* FFT execution timing — filled by RuntimeDiag_FftReport after each FFT call.
   * FFT runs at ~187 Hz (256 samples / 48 kHz); these counters let us compare
   * CMSIS arm_cfft_f32 against the custom fallback and detect regressions. */
  uint32_t max_fft_us;    /*!< Peak FFT execution time (µs)                  */
  uint32_t avg_fft_us;    /*!< Rolling-average FFT time (µs, EMA α=1/64)     */
  /* Spectrum partial-redraw statistics (reported by sdr_ui via RuntimeDiag_SpecReport) */
  uint32_t spec_partial_redraw_count; /*!< Spectrum frames pushed as partial column band */
  uint32_t spec_skip_count;           /*!< Spectrum frames skipped (delta < 2 px)        */
  uint32_t max_spec_partial_us;       /*!< Peak µs for a partial spectrum push            */
  /* VFO glyph-level redraw statistics (reported by sdr_ui via RuntimeDiag_VfoReport) */
  uint32_t vfo_glyph_redraw_count;    /*!< VFO partial glyph-band pushes since boot       */
  uint32_t vfo_skip_count;            /*!< VFO upper-section pushes skipped (unchanged)   */
  uint32_t max_vfo_redraw_us;         /*!< Peak µs for a glyph-level VFO push             */
  /* Async LCD DMA statistics (reported by sdr_ui via RuntimeDiag_LcdDmaReport) */
  uint32_t lcd_dma_max_latency_us;    /*!< Peak µs from DMA start to TC callback         */
  uint32_t lcd_dma_queued_count;      /*!< Total async DMA chunk launches since boot      */
  bool     lcd_dma_busy;              /*!< DMA transfer currently in progress             */
} RuntimeDiag_Snapshot_t;

extern volatile uint32_t rx_overrun_count;
extern volatile uint32_t tx_underrun_count;
extern volatile uint32_t runtime_fault_flags;

void RuntimeDiag_Init(void);
void RuntimeDiag_SetFault(uint32_t fault_mask);
void RuntimeDiag_ClearFaults(uint32_t fault_mask);
uint32_t RuntimeDiag_GetFaults(void);

void RuntimeDiag_AudioBlockBegin(void);
void RuntimeDiag_AudioBlockEnd(void);
void RuntimeDiag_UiRenderBegin(void);
void RuntimeDiag_UiRenderEnd(void);
void RuntimeDiag_UiSectionBegin(RuntimeDiag_UiSection_t section);
void RuntimeDiag_UiSectionEnd(RuntimeDiag_UiSection_t section);
void RuntimeDiag_MainLoopBeat(void);
void RuntimeDiag_ServiceSlow(uint32_t now_ms);
void RuntimeDiag_GetSnapshot(RuntimeDiag_Snapshot_t *out);
void RuntimeDiag_ResetPeaks(void);

/* Report waterfall adaptive-skip state from the main-loop waterfall tick */
void RuntimeDiag_WfSkipReport(uint32_t skip_count, bool load_high);

/* Quick overload query used by sdr_ui between LCD chunks.
 * Returns true when the adaptive waterfall hysteresis flag is raised,
 * signalling that the system is under enough load to warrant aborting
 * a partially-rendered waterfall strip rather than stalling further. */
bool RuntimeDiag_IsUiOverload(void);

/* Called by sdr_ui after every waterfall render to sync chunk counters
 * into the runtime-diag snapshot.  Passing the cumulative totals is safe
 * because this function simply copies them; it does not double-count. */
void RuntimeDiag_LcdChunkReport(uint32_t chunk_count, uint32_t abort_count,
                                 uint32_t partial_count, uint32_t max_chunk_us);

/* Called by sdr_dsp after each FFT_Precomp() invocation with the raw DWT
 * cycle count consumed.  Updates peak and rolling-average FFT timing so the
 * snapshot can compare CMSIS vs custom backend cost at any time. */
void RuntimeDiag_FftReport(uint32_t cycles);

/* Called by sdr_ui after each spectrum render with cumulative partial-push stats. */
void RuntimeDiag_SpecReport(uint32_t partial_count, uint32_t skip_count,
                             uint32_t max_partial_us);

/* Called by sdr_ui after each VFO render with cumulative glyph-push stats. */
void RuntimeDiag_VfoReport(uint32_t glyph_count, uint32_t skip_count,
                            uint32_t max_redraw_us);

/* Called by sdr_ui after each async DMA push with current DMA metrics.
 * Integrates DMA chunk latency and queue state into the snapshot. */
void RuntimeDiag_LcdDmaReport(uint32_t max_latency_us, uint32_t queued_count,
                               bool busy);

uint32_t RuntimeDiag_RxHalfIsr(uint8_t half_index);
void RuntimeDiag_RxHalfConsumed(uint8_t half_index, uint32_t sequence);
void RuntimeDiag_TxHalfFilled(uint8_t half_index);
void RuntimeDiag_TxHalfConsumedIsr(uint8_t half_index, bool tx_active);

/* Audio deadline and USB ring diagnostics.  Read (and zeroed) over SWD.
 *
 * A block is ready at its RX-half interrupt; 5.33 ms later the DMA starts to
 * overwrite that RX half and to play the matching TX half.  rx_overrun_count
 * only sees a block that is still waiting a full cycle (10.67 ms) later, so
 * everything between those two points used to go unnoticed. */
typedef struct {
  uint32_t blocks;             /* blocks processed                             */
  uint32_t start_max_cyc;      /* worst interrupt -> start of processing       */
  uint32_t end_max_cyc;        /* worst interrupt -> end of processing         */
  uint32_t late_start;         /* blocks started more than 5.0 ms after it     */
  uint32_t late_end;           /* blocks finished after it                     */
  uint32_t both_pending;       /* both halves were waiting at once             */
  uint32_t isr_gap_max_cyc;    /* longest time between two RX-half interrupts  */
  uint32_t isr_gap_long;       /* gaps over 8 ms: the SAI was stopped          */
  uint32_t rx_ring_low;        /* lowest PC-capture ring level, bytes; 0 = unset */
  uint32_t tx_ring_low;        /* lowest PC-playback ring level while primed   */
  uint32_t start_hist[8];      /* start delay, 1 ms bins, last = 7 ms and more */
  uint32_t tx_due_us;          /* RX-half interrupt -> TX DMA enters that half  */
} RuntimeDiag_Audio_t;
extern volatile RuntimeDiag_Audio_t g_audio_diag;

/* half: block about to be / just processed (main loop) */
uint32_t RuntimeDiag_AudioHalfStart(uint8_t half);   /* returns the delay since its ISR, µs */
void RuntimeDiag_AudioHalfEnd(uint8_t half);
/* Ring level in bytes just before a read; +1 is stored so that 0 = unset */
void RuntimeDiag_RxRingLevel(uint32_t bytes);
void RuntimeDiag_TxRingLevel(uint32_t bytes);

/* ── Watchdog and crash handling ─────────────────────────────────────────
 * A stuck CPU does not stop the transmitter: the circular SAI DMA replays the
 * last audio block into the QSE.  A CPU fault or Error_Handler therefore cuts
 * RF at once and restarts; any other hang is ended by IWDG1 (2 s).  On reset
 * the PA board's pull-downs clamp the bias and release T/R. */
typedef enum {
  CRASH_NONE = 0,
  CRASH_WATCHDOG,        /* main loop stopped for 2 s */
  CRASH_CPU_FAULT,       /* Hard, MemManage, Bus or Usage fault: see cfsr */
  CRASH_NMI,
  CRASH_ERROR_HANDLER,
} RuntimeDiag_CrashCode_t;

/* What ended the previous run; filled at boot, kept for SWD reading. */
typedef struct {
  uint32_t code;         /* RuntimeDiag_CrashCode_t */
  uint32_t pc, lr;       /* 0 for a watchdog reset */
  uint32_t cfsr, hfsr;
  uint32_t rsr;          /* RCC->RSR of this boot */
  uint32_t hold_ms;      /* reset → PW_HOLD driven again */
} RuntimeDiag_Crash_t;
extern volatile RuntimeDiag_Crash_t g_crash;

void RuntimeDiag_BootCause(void);        /* before the RCC reset flags are cleared */
void RuntimeDiag_WatchdogStart(void);    /* cannot be stopped again except by a reset */
/* Call from every loop that keeps the main loop waiting for more than ~1 s.
 * Not tied to the audio: a dead codec or SAI must not become a reset loop. */
void RuntimeDiag_WatchdogKick(void);
/* frame = stacked r0,r1,r2,r3,r12,lr,pc,xpsr, or NULL (then pc is used). */
void RuntimeDiag_Crash(const uint32_t *frame, uint32_t code, uint32_t pc)
  __attribute__((noreturn));

#if defined(__has_include)
# if __has_include("FreeRTOS.h") && __has_include("task.h")
#  include "FreeRTOS.h"
#  include "task.h"
#  define RUNTIMEDIAG_FREERTOS_AVAILABLE 1
void RuntimeDiag_RegisterTaskHandles(TaskHandle_t dsp_task,
                                     TaskHandle_t gui_task,
                                     TaskHandle_t cat_task);
# endif
#endif

#ifndef RUNTIMEDIAG_FREERTOS_AVAILABLE
#define RUNTIMEDIAG_FREERTOS_AVAILABLE 0
#endif

#ifdef __cplusplus
}
#endif

#endif /* __RUNTIME_DIAG_H */
