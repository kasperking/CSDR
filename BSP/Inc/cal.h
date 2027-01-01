#ifndef __CAL_H
#define __CAL_H
#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "sdr_dsp.h"
#include "pa_overcurrent.h"   /* PA_OC_LIMIT_DEFAULT_IDX */

/**
 * @file  cal.h
 * @brief Calibration parameter block and entry point.
 *
 *  Cal_Run() enters a two-level overlay menu that lets the user edit all
 *  calibration parameters.  Returns true when the user chooses
 *  "Save Settings"; caller is responsible for persisting to flash and
 *  applying the new values.
 *
 *  dsp: pointer to the live DSP state used by the auto-cal routines
 *  (DC offset measurement, IQ mismatch estimation, noise floor sampling).
 */

typedef struct {
  /* Frequency */
  int32_t  xtal_ppb;           /* XTAL correction, ppb (dương = xtal nhanh).
                                  GPS Cal ghi giá trị ppb chính xác; item
                                  "XTAL PPM" chỉnh tay theo bước 1 ppm.    */

  /* IQ */
  int16_t  iq_gain;            /* IQ gain balance    -50 .. +50         */
  int16_t  iq_phase;           /* IQ phase balance   -50 .. +50         */

  /* DC */
  int32_t  dc_i_offset;        /* ADC I DC offset  -2048 .. +2048       */
  int32_t  dc_q_offset;        /* ADC Q DC offset  -2048 .. +2048       */

  /* Audio */
  int16_t  audio_gain_db;      /* RX audio gain      -20 .. +20 dB      */
  int16_t  mic_gain;           /* TX mic gain          0 .. 100         */

  /* RF / Display */
  int16_t  smeter_offset_db;   /* S-meter offset     -20 .. +20 dB      */
  uint8_t  agc_max_gain;       /* AGC gain ceiling 1..200, 0 = default  */
  uint32_t lo_offset_hz;       /* LO offset       10000 .. 25000 Hz     */

  /* PA hardware */
  uint8_t  pa_watts;           /* PA power rating: 0=None, 20, 45, 100 W */
  uint8_t  pa_oc_limit_idx;    /* OC limit ×10 A — range 10..200 = 1.0A..20.0A, step 0.1A */
  uint8_t  pwr_scale;          /* Tandem-match FWD power cal 50..200 % (100 = ×1.0) */

  /* PA bias (section "PA Bias") — mirror g_sdr.pa_bias_* / pa_idq_ma */
  uint8_t  pa_bias_src;        /* 0 = FIXED (trimmer), 1 = DAC (MCP4822)  */
  uint8_t  pa_bias1;           /* DAC level 0..200, Q302 half             */
  uint8_t  pa_bias2;           /* DAC level 0..200, Q301 half             */
  uint16_t pa_idq_ma;          /* Bias Calibration target 50..2000 mA     */

  /* OUT: tool to start after Cal_Run returns (Save is implied).  Bias
   * Calibration / PA Current Monitor run non-blocking in CSDR_Loop, so the
   * blocking Cal screen hands them back to the caller instead of running
   * them itself. */
  uint8_t  post_action;        /* CAL_POST_* */
} Cal_Params_t;

#define CAL_POST_NONE         0U
#define CAL_POST_IDQ_MONITOR  1U   /* PA_IdqView_Open()         */
#define CAL_POST_BIAS_CAL     2U   /* PA_BiasCal_Start(idq_ma)  */

#define CAL_PARAMS_DEFAULT { \
  .mic_gain = 50, .pa_oc_limit_idx = PA_OC_LIMIT_DEFAULT_IDX, .pwr_scale = 100U, \
  .pa_bias_src = 1U /* PA_BIAS_SRC_DEFAULT (DAC) */, .pa_idq_ma = 500U }

/* Run the calibration overlay.  Blocks until the user exits.
 * Returns true  → user chose Save (or a PA Bias tool, see post_action);
 *                caller should apply + persist params, then start the tool.
 * Returns false → user cancelled; params are unchanged.
 * dsp: live DSP state; auto-cal routines read signal_power_db and arm
 *      DSP_CalStart/DSP_CalPoll via this pointer. */
bool Cal_Run(Cal_Params_t *params, DSP_State_t *dsp);

#ifdef __cplusplus
}
#endif
#endif /* __CAL_H */
