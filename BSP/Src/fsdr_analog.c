/* USER CODE BEGIN Header */
/**
  * @file fsdr_analog.c
  * @brief FSDR Analog: Power, SWR/ALC/Voltage, Fan/NTC
  */
/* USER CODE END Header */

#include "fsdr_analog.h"
#include "csdr_app.h"
#include "runtime_diag.h"
#include "stm32h7xx_ll_adc.h"   /* factory-calibration macros for the die sensor */
#include <math.h>
#include <string.h>

/* USER CODE BEGIN PV */
extern TIM_HandleTypeDef htim17;   /* Fan — TIM17_CH1 = PB9 */
FSDR_Analog_t g_analog = {0};
volatile uint32_t dbg_adc_cal_fail = 0U;   /* bit 0 = ADC1, bit 1 = ADC2 */

static uint8_t  s_fan_pct   = 0U;
static bool     s_fan_enabled = true;   /* false = máy fanless (menu Cooling Fan) */
static bool     s_pwr_held  = false;
static uint32_t s_btn_down_tick = 0U;
/* USER CODE END PV */

/* USER CODE BEGIN 0 */

/* ── SWR Tandem Match coupler constants ──────────────────────────────────
 *  Core   : BN-43-2402 binocular (PA board T500, both transformers on one
 *           core, one per hole — same as ATU-100), N = 15, 1 turn primary.
 *           2026-12-08: 202 → 2402 for size; N 10 → 15 because the hole-B
 *           winding sits across the 50 Ω line and the small core would run
 *           ~3.5× the flux density at N=10 (core loss ∝ 1/N²).
 *  Diode  : BAT54T1G Schottky (D500/D501, 2026-12-28; was BAT41 — it gives
 *           3 mV out for a 0.2 V peak where the BAT54 gives 48 mV).  The drop
 *           depends on level (0.1-0.2 V at small signal, 0.4 V at 20 W), so it
 *           is undone with a curve, k_swr_det[], not a fixed Vf.
 *  Load   : C500/C501 100nF → R502/R503 1.5k → R504/R505 9.1k to GND
 *           (k = 9.1/10.6 = 0.858; 10.6 kΩ load ≫ 50 Ω port)
 *  Ref    : STM32H7 16-bit ADC, Vref = 3.3V
 *
 *  Transfer function (Z0=50Ω):
 *    V_secondary_peak = sqrt(2·Z0·P_fwd_watts) / N   (= 2.98 V at 20 W, N=15)
 *    V_ADC            = V_det(V_secondary_peak) × k
 *    V_secondary_peak = V_det⁻¹(V_ADC/k)            (k_swr_det[] table)
 *    P_mW             = V_secondary_peak² × N²/(2·Z0) × 1000
 *
 *  20 W PA board headroom (N=15, R504/R505 9.1k):
 *    20 W → V_ADC ≈ 2.2 V (66 % FS);  full scale 3.3 V ≈ 43 W (+3 dB).
 *    Covers PA overshoot and an open antenna (REF ≈ FWD) without clipping.
 *
 *  Other PA tiers (no board yet) keep the formula
 *    k = 3.3 / (V_secondary_peak(pa_watts) − SWR_K_DESIGN_VF), clamped to 1.0
 *
 *  Per-band coupler cal (g_swr_cal, Cal menu "SWR Coupler"):
 *    Γ = g_ref × (Vr/Vf) − leak     (clamped ≥ 0)
 *    leak  : Γ read into a 50 Ω dummy load (finite directivity)
 *    g_ref : REF/FWD detector gain match, from an open-antenna reading
 *  PA protection uses Γ WITHOUT the leak subtraction: leakage can only make
 *  the uncorrected figure read high, so protection stays conservative.
 * ─────────────────────────────────────────────────────────────────────── */
#define SWR_N           15U                /* Secondary turns (BN-43-2402) */
#define SWR_Z0          50U                /* System impedance (Ω)         */
#define SWR_K_DESIGN_VF 0.22f              /* Vf used to size the divider table — do not change */
#define SWR_R_SER_PA20   1500.0f           /* R502/R503 (PA board 20 W)    */
#define SWR_R_SHUNT_PA20 9100.0f           /* R504/R505 (PA board 20 W)    */
#define SWR_ADC_SCALE   (3.3f / 65535.0f) /* 16-bit ADC, 3.3V Vref       */
#define SWR_MIN_VFOR    0.05f              /* FWD below this → no carrier, P=0 */
#define SWR_MIN_VREF    0.01f              /* REF below this → noise/ground offset, Γ=0 */
/* P_mW = V_secondary_peak^2 × N^2/(2×Z0) × 1000                          */
#define SWR_PWR_COEFF   ((float)(SWR_N * SWR_N) * 1000.0f / (2.0f * (float)SWR_Z0))

/* Divider ratio k for the fitted PA board.
 * Returns 1.0 when pa_watts=0 (no external PA / P_max≤12W). */
static inline float swr_k(void)
{
    uint8_t w = g_sdr.pa_watts;
    if (w <= 12U) return 1.0f;
    if (w == 20U) return SWR_R_SHUNT_PA20 / (SWR_R_SER_PA20 + SWR_R_SHUNT_PA20);
    float vsec = sqrtf(2.0f * (float)SWR_Z0 * (float)w) / (float)SWR_N;
    float k = 3.3f / (vsec - SWR_K_DESIGN_VF);
    return (k > 1.0f) ? 1.0f : k;
}

/* Current band's coupler cal; out-of-range (incl. zero-init) → identity. */
static inline float swr_cal_gain(void)
{
    uint8_t bi = CSDR_SwrBandIdx();   /* TX carrier band (split), else band_idx */
    if (bi >= BAND_COUNT) return 1.0f;
    int16_t g = g_swr_cal[bi].ref_gain_x1e3;
    if (g < SWR_CAL_GAIN_MIN || g > SWR_CAL_GAIN_MAX) return 1.0f;
    return (float)g * 0.001f;
}
static inline float swr_cal_leak(void)
{
    uint8_t bi = CSDR_SwrBandIdx();   /* TX carrier band (split), else band_idx */
    if (bi >= BAND_COUNT) return 0.0f;
    int16_t l = g_swr_cal[bi].leak_x1e4;
    if (l < 0 || l > SWR_CAL_LEAK_MAX) return 0.0f;
    return (float)l * 0.0001f;
}

/* Detector transfer curve: DC on C500/C501 (mV) → RF peak at the diode (mV).
 * Nominal BAT54 (Is 100 nA, n 1.02) behind 51 Ω into 10.6 kΩ at 25 °C, from
 * `python tools/pa_sim/s8b_det.py table`.  Part spread and temperature still
 * move a real SWR of 1.5 to 1.3-1.7 at 5 W.  Valid for BAT54 only: a BAT41
 * board needs its own table. */
static const struct { uint16_t det_mv, pk_mv; } k_swr_det[] = {
    {    0U,    0U }, {    8U,  106U }, {   12U,  121U }, {   20U,  145U },
    {   35U,  177U }, {   60U,  219U }, {  100U,  277U }, {  170U,  367U },
    {  300U,  522U }, {  500U,  750U }, {  800U, 1083U }, { 1300U, 1630U },
    { 2200U, 2605U }, { 3900U, 4435U },
};
#define SWR_DET_N  (sizeof(k_swr_det) / sizeof(k_swr_det[0]))

/* RF peak voltage at the detector (V); 0 below the noise gate vmin (V at the
 * ADC).  Above the table the last segment is extended. */
static float swr_vcomp(uint16_t raw, float vmin)
{
    float v = (float)raw * SWR_ADC_SCALE;
    if (v < vmin) return 0.0f;
    float mv = v * 1000.0f / swr_k();
    uint32_t i = 1U;
    while (i < SWR_DET_N - 1U && mv > (float)k_swr_det[i].det_mv) i++;
    float x0 = (float)k_swr_det[i - 1U].det_mv, x1 = (float)k_swr_det[i].det_mv;
    float y0 = (float)k_swr_det[i - 1U].pk_mv,  y1 = (float)k_swr_det[i].pk_mv;
    return (y0 + (mv - x0) * (y1 - y0) / (x1 - x0)) * 0.001f;
}

/* ── ADC single-shot ─────────────────────────────────────── */
static uint16_t adc_read(ADC_HandleTypeDef *hadc)
{
  HAL_ADC_Start(hadc);
  if (HAL_ADC_PollForConversion(hadc, 10U) == HAL_OK)
    return (uint16_t)HAL_ADC_GetValue(hadc);
  return 0U;
}

/* ── ADC single-shot with explicit channel select ────────── */
static uint16_t adc_read_ch_st(ADC_HandleTypeDef *hadc, uint32_t channel,
                               uint32_t sampling_time)
{
  ADC_ChannelConfTypeDef cfg = {0};
  cfg.Channel      = channel;
  cfg.Rank         = ADC_REGULAR_RANK_1;
  cfg.SamplingTime = sampling_time;
  cfg.SingleDiff   = ADC_SINGLE_ENDED;
  cfg.OffsetNumber = ADC_OFFSET_NONE;
  cfg.Offset       = 0;
  if (HAL_ADC_ConfigChannel(hadc, &cfg) != HAL_OK) return 0U;
  return adc_read(hadc);
}

static uint16_t adc_read_ch(ADC_HandleTypeDef *hadc, uint32_t channel)
{
  return adc_read_ch_st(hadc, channel, ADC_SAMPLETIME_1CYCLE_5);
}

/* USER CODE END 0 */

/* ══════════════════════════════════════════════════════════
 *  POWER MANAGEMENT
 * ══════════════════════════════════════════════════════════ */

void PWR_Init(void)
{
  /* USER CODE BEGIN PWR_Init_0 */
  /* PW_HOLD (PB1, GPIO_Output): already driven HIGH in MX_GPIO_Init_2
   * USER CODE to prevent latch dropout; assert again here as belt-and-suspenders. */
  HAL_GPIO_WritePin(PW_HOLD_GPIO_Port, PW_HOLD_Pin, GPIO_PIN_SET);
  s_pwr_held = true;
  /* USER CODE END PWR_Init_0 */
}

void PWR_BootGuard(void)
{
  /* USER CODE BEGIN PWR_BootGuard_0 */
  RuntimeDiag_BootCause();   /* reads the reset flags cleared below */
#if PWR_BOOT_REQUIRE_BUTTON
  bool por = (__HAL_RCC_GET_FLAG(RCC_FLAG_PORRST) != 0U) ||
             (__HAL_RCC_GET_FLAG(RCC_FLAG_BORRST) != 0U);
  __HAL_RCC_CLEAR_RESET_FLAGS();   /* reset mềm sau này không còn cờ POR */
  if (!por) return;

  uint32_t t0 = HAL_GetTick();
  while ((HAL_GetTick() - t0) < PWR_BOOT_BTN_WINDOW_MS) {
    if (HAL_GPIO_ReadPin(PW_GPIO_Port, PW_Pin) == GPIO_PIN_RESET) return;  /* bật bằng nút */
  }
  /* Không ai giữ nút: nhịp VIN do cắm nguồn nóng → nhả chốt, nguồn tắt. */
  HAL_GPIO_WritePin(PW_HOLD_GPIO_Port, PW_HOLD_Pin, GPIO_PIN_RESET);
  HAL_Delay(PWR_BOOT_RELEASE_WAIT_MS);
  /* Vẫn còn sống → board không có mạch chốt (dev board / nguồn USB): chạy tiếp. */
  HAL_GPIO_WritePin(PW_HOLD_GPIO_Port, PW_HOLD_Pin, GPIO_PIN_SET);
#endif
  /* USER CODE END PWR_BootGuard_0 */
}

void PWR_Hold(void)
{
  /* USER CODE BEGIN PWR_Hold_0 */
  HAL_GPIO_WritePin(PW_HOLD_GPIO_Port, PW_HOLD_Pin, GPIO_PIN_SET);
  s_pwr_held = true;
  /* USER CODE END PWR_Hold_0 */
}

void PWR_Shutdown(void)
{
  /* USER CODE BEGIN PWR_Shutdown_0 */
  HAL_GPIO_WritePin(PW_HOLD_GPIO_Port, PW_HOLD_Pin, GPIO_PIN_RESET);
  s_pwr_held = false;
  /* PW still held keeps the supply up after the latch opens.  Without the kick
   * the watchdog would restart the radio, which latches the supply again. */
  while (1) { RuntimeDiag_WatchdogKick(); __WFI(); }
  /* USER CODE END PWR_Shutdown_0 */
}

bool PWR_IsHeld(void)
{
  return s_pwr_held;
}

/**
  * @brief  Gọi mỗi 100ms: phát hiện nhấn giữ PW để tắt nguồn.
  *         Nhấn giữ > POWER_OFF_HOLD_MS → kích hoạt shutdown sequence.
  */
void PWR_Poll(void)
{
  /* USER CODE BEGIN PWR_Poll_0 */
  bool btn_pressed = (HAL_GPIO_ReadPin(PW_GPIO_Port, PW_Pin) == GPIO_PIN_RESET);
  uint32_t now = HAL_GetTick();

  /* The press that powered the radio on is usually still held when polling
   * starts: ignore PW until it has been released once, otherwise holding the
   * power-on press (or a missed DFU combo) shuts the radio straight back off. */
  static bool s_released_once = false;
  if (!btn_pressed) s_released_once = true;
  if (!s_released_once) return;

  if (btn_pressed) {
    if (s_btn_down_tick == 0U) { s_btn_down_tick = now; }
    else if ((now - s_btn_down_tick) >= POWER_OFF_HOLD_MS) {
      CSDR_PrepareShutdown();
    }
  } else {
    s_btn_down_tick = 0U;
  }
  /* USER CODE END PWR_Poll_0 */
}

/* ══════════════════════════════════════════════════════════
 *  ANALOG MEASUREMENTS
 * ══════════════════════════════════════════════════════════ */

void Analog_Init(void)
{
  /* USER CODE BEGIN Analog_Init_0 */
  memset(&g_analog, 0, sizeof(g_analog));
  /* Offset calibration, ADC still disabled.  Without it both converters read
   * 50-75 mV high (measured 2027-01-01): a 90 °C heatsink showed 83 °C and a
   * matched antenna SWR 1.3 at 5 W. */
  if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED) != HAL_OK)
    dbg_adc_cal_fail |= 1U;
  if (HAL_ADCEx_Calibration_Start(&hadc2, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED) != HAL_OK)
    dbg_adc_cal_fail |= 2U;
  /* USER CODE END Analog_Init_0 */
}

/* NTC has no RC at the pin (no room on the main board): the divider's
 * ~5 kOhm source impedance cannot charge the sample cap in 1.5 cycles, so this
 * channel gets a long sampling time plus a 4-sample average (~40 us total,
 * called every 100 ms from the main loop). */
uint16_t Analog_ReadNTC_Raw(void)
{
  uint32_t acc = 0U;
  for (uint32_t i = 0U; i < 4U; i++)
    acc += adc_read_ch_st(&hadc1, ADC_CHANNEL_18,       /* ADC1_INP18 = PA4 */
                          ADC_SAMPLETIME_64CYCLES_5);
  return (uint16_t)(acc >> 2);
}

uint16_t Analog_ReadVoltage_Raw(void)
{
  /* Divider source impedance 16.7 kΩ (100k||20k) + C194 100 nF at the pin:
   * longer sampling + 4× average, same as the NTC channel. */
  uint32_t acc = 0U;
  for (uint32_t i = 0U; i < 4U; i++)
    acc += adc_read_ch_st(&hadc1, ADC_CHANNEL_15,       /* ADC1_INP15 = PA3 */
                          ADC_SAMPLETIME_64CYCLES_5);
  return (uint16_t)(acc >> 2);
}

uint16_t Analog_ReadALC_Raw(void)
{
  return adc_read_ch(&hadc1, ADC_CHANNEL_16);   /* ADC1_INP16 = PA0 */
}

uint16_t Analog_ReadSWR_For_Raw(void)
{
  return adc_read_ch(&hadc1, ADC_CHANNEL_17);   /* ADC1_INP17 = PA1 */
}

uint16_t Analog_ReadSWR_Ref_Raw(void)
{
  return adc_read_ch(&hadc2, ADC_CHANNEL_14);   /* ADC2_INP14 = PA2 */
}

/**
  * @brief  NTC → Temperature (°C × 10), Steinhart-Hart simplified.
  *         Vcc - NTC_SERIES - ADC - GND
  *         V_adc = Vcc × R_ntc / (R_series + R_ntc)
  *         R_ntc = R_series × V_adc / (Vcc - V_adc)
  *         1/T = 1/T0 + (1/Beta) × ln(R/R0)
  */
int16_t Analog_NTC_to_Temp_C10(uint16_t adc_raw)
{
  /* USER CODE BEGIN Analog_NTC_to_Temp_C10_0 */
  if (adc_raw == 0U) return 250;   /* 25.0°C fallback */

  float v_ratio = (float)adc_raw / 65535.0f;          /* 0..1 */
  float r_ntc   = (float)NTC_R_SERIES_OHM * v_ratio   /* voltage divider */
                  / (1.0f - v_ratio + 1e-6f);

  /* Steinhart-Hart one-term: 1/T = 1/T0 + (1/B)*ln(R/R0) */
  float T0    = 298.15f;  /* 25°C in Kelvin */
  float ratio = r_ntc / (float)NTC_R_25C_OHM;
  float inv_T = (1.0f / T0) + (1.0f / (float)NTC_BETA) * logf(ratio);
  float T_K   = 1.0f / (inv_T + 1e-10f);
  float T_C   = T_K - 273.15f;

  return (int16_t)(T_C * 10.0f);
  /* USER CODE END Analog_NTC_to_Temp_C10_0 */
}

/**
  * @brief  ADC raw → millivolts (với hệ số voltage divider).
  * @param  gain_x1  Hệ số khuếch đại (1 nếu không có, VOLT_DIV_RATIO cho nguồn)
  */
uint16_t Analog_ADC_to_mV(uint16_t adc_raw, uint16_t gain_x1)
{
  /* USER CODE BEGIN Analog_ADC_to_mV_0 */
  uint32_t mv = ((uint32_t)adc_raw * ADC_VREF_MV) / ADC_FULL_SCALE;
  return (uint16_t)(mv * gain_x1);
  /* USER CODE END Analog_ADC_to_mV_0 */
}

/**
  * @brief  Tính SWR từ điện áp forward và reflected.
  *         SWR = (Vf + Vr) / (Vf - Vr)   → × 100 để tránh float
  * @retval SWR × 100 (ví dụ: 150 = SWR 1.50)
  */
float Analog_SwrGammaRaw(uint16_t vfor, uint16_t vref)
{
  /* Gamma = amplitude reflection coefficient = V_ref_wave / V_fwd_wave.
   * Both voltages are peak-detected secondary voltages minus a level-dependent
   * diode drop, which must be restored before taking the ratio
   * (Γ ≠ raw_vref / raw_vfor). */
  float vf_comp = swr_vcomp(vfor, SWR_MIN_VFOR);
  if (vf_comp <= 0.0f) return -1.0f;     /* no TX signal */
  return swr_vcomp(vref, SWR_MIN_VREF) / vf_comp;
}

/* Γ → SWR×100.  Γ ≥ 1 = open/short antenna. */
static uint16_t swr_from_gamma(float gamma)
{
  if (gamma < 0.0f)  gamma = 0.0f;
  if (gamma >= 1.0f) return 9999U;
  float swr = (1.0f + gamma) / (1.0f - gamma + 1e-6f);
  return (swr < 99.99f) ? (uint16_t)(swr * 100.0f) : 9999U;
}

static uint16_t swr_calc(uint16_t vfor, uint16_t vref, bool sub_leak)
{
  float g = Analog_SwrGammaRaw(vfor, vref);
  if (g < 0.0f) return 100U;             /* no TX signal */
  g *= swr_cal_gain();
  if (sub_leak) g -= swr_cal_leak();
  return swr_from_gamma(g);
}

uint16_t Analog_Calc_SWR_x100(uint16_t vfor, uint16_t vref)
{
  /* USER CODE BEGIN Analog_Calc_SWR_x100_0 */
  return swr_calc(vfor, vref, true);
  /* USER CODE END Analog_Calc_SWR_x100_0 */
}

/* Per-band SWR scale (Cal menu, 50-200 %), for the meter and PA protection on
 * every screen that runs Analog_Update.  Protection only follows a scale that
 * makes it stricter: at 50 % it would let a real SWR of 8 through. */
static uint16_t swr_band_scale(uint16_t swr_x100, bool prot)
{
  int32_t sc = g_band_cal[CSDR_SwrBandIdx()].swr_scale;   /* TX band in split */
  if (sc < (prot ? 100 : 50)) sc = prot ? 100 : 50;
  if (sc > 200) sc = 200;
  uint32_t v = ((uint32_t)swr_x100 * (uint32_t)sc + 50U) / 100U;
  if (v < 100U) v = 100U;
  return (uint16_t)((v > 0xFFFFU) ? 0xFFFFU : v);
}

/* ── SSB peak hold for FWD/REF ───────────────────────────────────────────
 * One sample per 100 ms Analog_Update lands anywhere on the SSB envelope
 * (pauses between syllables → FWD under the noise gate, power/SWR jumping).
 * Analog_SwrPeakTick() samples the pair every ~2 ms while transmitting and
 * keeps the pair with the highest FWD; Analog_Update consumes it.  REF is
 * taken from the SAME instant as the FWD peak (not its own max) so Γ is a
 * true ratio — same idea as the ATU-100's 120×3 ms peak detector.
 * The detector RC (C500 100 nF, 3.3 kΩ → τ 330 µs) is far shorter than the
 * 2 ms spacing, so each sample is an independent envelope reading. */
#define SWR_PK_MAX_AGE_MS  250U   /* older window (sampling stopped) = stale */

static uint16_t s_pk_for, s_pk_ref, s_pk_n;
static uint32_t s_pk_t0;

void Analog_SwrPeakTick(void)
{
  uint16_t f = Analog_ReadSWR_For_Raw();
  uint16_t r = Analog_ReadSWR_Ref_Raw();
  if (s_pk_n == 0U) { s_pk_t0 = HAL_GetTick(); s_pk_for = f; s_pk_ref = r; }
  else if (f > s_pk_for) { s_pk_for = f; s_pk_ref = r; }
  if (s_pk_n < 0xFFFFU) s_pk_n++;
}

/* ── MCU die temperature ──────────────────────────────────────────────────
 * The sensor and VREFINT exist only on ADC3, which nothing else uses, so it is
 * set up here rather than in CubeMX (HAL_ADC_MspInit knows only ADC1/2 — the
 * clock is enabled by hand).  Kernel clock = PLL2P / 2 = 6.144 MHz; 387.5
 * cycles = 63 us of sampling (datasheet asks >= 9 us).  VREFINT gives the real
 * VDDA, so the 3V3 tolerance drops out.  One pass blocks the main loop for
 * ~0.2 ms once a second; audio runs from interrupts and is not affected. */
#define MCU_TEMP_PERIOD_MS   1000U
#define MCU_TEMP_MIN_C       (-40)
#define MCU_TEMP_MAX_C       150

static ADC_HandleTypeDef s_hadc3;
static enum { MCUT_NEW, MCUT_READY, MCUT_FAILED } s_mcut = MCUT_NEW;

static bool mcu_temp_setup(void)
{
  __HAL_RCC_ADC3_CLK_ENABLE();
  s_hadc3.Instance                      = ADC3;
  s_hadc3.Init.ClockPrescaler           = ADC_CLOCK_ASYNC_DIV1;
  s_hadc3.Init.Resolution               = ADC_RESOLUTION_16B;
  s_hadc3.Init.ScanConvMode             = ADC_SCAN_DISABLE;
  s_hadc3.Init.EOCSelection             = ADC_EOC_SINGLE_CONV;
  s_hadc3.Init.LowPowerAutoWait         = DISABLE;
  s_hadc3.Init.ContinuousConvMode       = DISABLE;
  s_hadc3.Init.NbrOfConversion          = 1;
  s_hadc3.Init.DiscontinuousConvMode    = DISABLE;
  s_hadc3.Init.ExternalTrigConv         = ADC_SOFTWARE_START;
  s_hadc3.Init.ExternalTrigConvEdge     = ADC_EXTERNALTRIGCONVEDGE_NONE;
  s_hadc3.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DR;
  s_hadc3.Init.Overrun                  = ADC_OVR_DATA_OVERWRITTEN;
  s_hadc3.Init.LeftBitShift             = ADC_LEFTBITSHIFT_NONE;
  s_hadc3.Init.OversamplingMode         = DISABLE;
  if (HAL_ADC_Init(&s_hadc3) != HAL_OK) return false;
  return HAL_ADCEx_Calibration_Start(&s_hadc3, ADC_CALIB_OFFSET,
                                     ADC_SINGLE_ENDED) == HAL_OK;
}

/* The ADC is stopped (disabled) after each read: HAL only switches an internal
 * path on while the converter is off. */
static uint16_t mcu_temp_adc(uint32_t channel)
{
  uint16_t v = adc_read_ch_st(&s_hadc3, channel, ADC_SAMPLETIME_387CYCLES_5);
  (void)HAL_ADC_Stop(&s_hadc3);
  return v;
}

void Analog_McuTempTick(void)
{
  static uint32_t s_t = 0U;
  uint32_t now = HAL_GetTick();
  if (s_mcut == MCUT_FAILED) return;
  if (s_mcut == MCUT_READY && (now - s_t) < MCU_TEMP_PERIOD_MS) return;
  s_t = now;
  if (s_mcut == MCUT_NEW) {
    s_mcut = mcu_temp_setup() ? MCUT_READY : MCUT_FAILED;
    if (s_mcut == MCUT_FAILED) return;
    (void)mcu_temp_adc(ADC_CHANNEL_TEMPSENSOR);  /* paths on; first pair discarded */
    (void)mcu_temp_adc(ADC_CHANNEL_VREFINT);
  }

  int32_t  ts   = (int32_t)mcu_temp_adc(ADC_CHANNEL_TEMPSENSOR);
  uint32_t vr   = mcu_temp_adc(ADC_CHANNEL_VREFINT);
  uint32_t vcal = *VREFINT_CAL_ADDR;
  int32_t  c1   = (int32_t)*TEMPSENSOR_CAL1_ADDR, c2 = (int32_t)*TEMPSENSOR_CAL2_ADDR;
  if (ts == 0 || vr == 0U || c2 <= c1) { g_analog.mcu_temp_valid = false; return; }

  /* Reading rescaled to the 3.3 V calibration supply, then two-point line. */
  int32_t at3v3 = (int32_t)(((uint32_t)ts * vcal + vr / 2U) / vr);
  int32_t t = (int32_t)TEMPSENSOR_CAL1_TEMP
            + (at3v3 - c1) * (int32_t)(TEMPSENSOR_CAL2_TEMP - TEMPSENSOR_CAL1_TEMP) / (c2 - c1);
  g_analog.mcu_temp_valid = (t >= MCU_TEMP_MIN_C && t <= MCU_TEMP_MAX_C);
  if (g_analog.mcu_temp_valid) g_analog.mcu_temp_c = (int16_t)t;
}

/**
  * @brief  Đọc và cập nhật tất cả kênh analog.
  *         Gọi mỗi 100ms từ main loop.
  */
void Analog_Update(void)
{
  /* USER CODE BEGIN Analog_Update_0 */

  /* NTC temperature */
  g_analog.adc_ntc   = Analog_ReadNTC_Raw();
  g_analog.temp_c    = Analog_NTC_to_Temp_C10(g_analog.adc_ntc);
  { /* NTC hở/chập: hở đọc ~−40 °C, chập đọc 0 → fallback 25 °C — cả hai
     * làm bảo vệ nhiệt mù.  Debounce để một mẫu nhiễu không chặn TX. */
    static uint8_t s_ntc_bad = 0U;
    bool bad = (g_analog.adc_ntc < NTC_ADC_FAULT_LO) || (g_analog.adc_ntc > NTC_ADC_FAULT_HI);
    if (bad) { if (s_ntc_bad < NTC_FAULT_DEBOUNCE) s_ntc_bad++; }
    else     { s_ntc_bad = 0U; }
    g_analog.ntc_fault = (s_ntc_bad >= NTC_FAULT_DEBOUNCE);
  }

  Analog_McuTempTick();   /* self rate-limited to 1 s */

  /* Supply voltage (divider 1:6); the header shows it in red below 11.5 V */
  g_analog.adc_voltage  = Analog_ReadVoltage_Raw();
  g_analog.voltage_mv   = Analog_ADC_to_mV(g_analog.adc_voltage, VOLT_DIV_RATIO);

  /* ALC */
  g_analog.adc_alc      = Analog_ReadALC_Raw();
  g_analog.alc_percent  = (uint16_t)((uint32_t)g_analog.adc_alc * 100U / 65535U);

  /* SWR: peak-held pair from Analog_SwrPeakTick when a fresh window exists
   * (TX via CSDR_PollTxSequencing), otherwise a single read (RX, or loops
   * that call Analog_Update without the tick). */
  if (s_pk_n != 0U && (HAL_GetTick() - s_pk_t0) <= SWR_PK_MAX_AGE_MS) {
    g_analog.adc_swr_for = s_pk_for;
    g_analog.adc_swr_ref = s_pk_ref;
  } else {
    g_analog.adc_swr_for = Analog_ReadSWR_For_Raw();
    g_analog.adc_swr_ref = Analog_ReadSWR_Ref_Raw();
  }
  s_pk_n = 0U;   /* next window */
  g_analog.swr_x100      = swr_calc(g_analog.adc_swr_for,
                                     g_analog.adc_swr_ref, true);
  g_analog.swr_prot_x100 = swr_calc(g_analog.adc_swr_for,
                                     g_analog.adc_swr_ref, false);
  if (Analog_SwrGammaRaw(g_analog.adc_swr_for, g_analog.adc_swr_ref) >= 0.0f) {
    g_analog.swr_x100      = swr_band_scale(g_analog.swr_x100, false);
    g_analog.swr_prot_x100 = swr_band_scale(g_analog.swr_prot_x100, true);
  }

  /* Forward/reflected power (Z0=50Ω → P_mW = V_peak² × N²/(2·Z0) × 1000) */
  float vf_comp = swr_vcomp(g_analog.adc_swr_for, SWR_MIN_VFOR);
  float vr_comp = (vf_comp > 0.0f)   /* no carrier: REF offset is not power */
                  ? swr_vcomp(g_analog.adc_swr_ref, SWR_MIN_VREF) * swr_cal_gain() : 0.0f;
  /* User power cal (PWR Scale %, 50-200): corrects detector-vs-theory error
   * (diode Vf spread, divider tolerance).  Applied to both fwd and ref so
   * their ratio is preserved; SWR uses its own per-band scale. */
  float pscale  = (g_sdr.pwr_scale >= 50U && g_sdr.pwr_scale <= 200U)
                  ? (float)g_sdr.pwr_scale * 0.01f : 1.0f;
  float fwd_mw  = vf_comp * vf_comp * SWR_PWR_COEFF * pscale;
  float ref_mw  = vr_comp * vr_comp * SWR_PWR_COEFF * pscale;
  g_analog.fwd_power_mw = (uint32_t)fwd_mw;
  g_analog.ref_power_mw = (uint32_t)ref_mw;

  /* USER CODE END Analog_Update_0 */
}

/* ══════════════════════════════════════════════════════════
 *  FAN CONTROL (TIM17_CH1 = PB9)
 * ══════════════════════════════════════════════════════════ */

void Fan_Init(void)
{
  /* USER CODE BEGIN Fan_Init_0 */
  s_fan_pct = 0U;
  HAL_TIM_PWM_Start(&htim17, TIM_CHANNEL_1);
  __HAL_TIM_SET_COMPARE(&htim17, TIM_CHANNEL_1, 0U);
  /* USER CODE END Fan_Init_0 */
}

void Fan_SetPercent(uint8_t pct)
{
  /* USER CODE BEGIN Fan_SetPercent_0 */
  if (pct > 100U) { pct = 100U; }
  s_fan_pct = pct;
  uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim17);
  uint32_t duty   = 0U;
  if (pct > 0U) {
    duty = FAN_PWM_MIN + (uint32_t)(pct) * (FAN_PWM_MAX - FAN_PWM_MIN) / 100U;
    if (duty > period) duty = period;
  }
  __HAL_TIM_SET_COMPARE(&htim17, TIM_CHANNEL_1, duty);
  /* USER CODE END Fan_SetPercent_0 */
}

void Fan_SetEnabled(bool on)
{
  s_fan_enabled = on;
  Fan_Update(g_analog.temp_c);   /* áp dụng ngay, không chờ nhịp 1 s */
}

bool Fan_IsEnabled(void)
{
  return s_fan_enabled;
}

uint8_t Fan_GetPercent(void)
{
  return s_fan_pct;
}

/**
  * @brief  Điều chỉnh quạt tuyến tính theo nhiệt độ.
  *         temp_c10 < 400  → off (đang quay thì giữ mức nhỏ nhất tới 370)
  *         temp_c10 = 400  → minimum speed
  *         temp_c10 >= 650 → full speed
  *         Quạt bị tắt trong menu (fanless) → luôn off
  */
void Fan_Update(int16_t temp_c10)
{
  /* USER CODE BEGIN Fan_Update_0 */
  int16_t t_start = (int16_t)(FAN_TEMP_START_C * 10);
  int16_t t_full  = (int16_t)(FAN_TEMP_FULL_C  * 10);

  if (!s_fan_enabled) {
    Fan_SetPercent(0U);
  } else if (g_analog.ntc_fault) {
    Fan_SetPercent(100U);   /* không biết nhiệt độ → làm mát tối đa */
  } else if (temp_c10 < t_start) {
    /* Trễ FAN_TEMP_HYST_C: không thì quạt đóng ngắt liên tục quanh 40 °C. */
    bool hold = (s_fan_pct > 0U) && (temp_c10 >= t_start - (int16_t)(FAN_TEMP_HYST_C * 10));
    Fan_SetPercent(hold ? 1U : 0U);
  } else if (temp_c10 >= t_full) {
    Fan_SetPercent(100U);
  } else {
    /* Tuyến tính: pct = (T - T_start) / (T_full - T_start) × 100 */
    uint8_t pct = (uint8_t)(((int32_t)(temp_c10 - t_start) * 100)
                             / (int32_t)(t_full - t_start));
    Fan_SetPercent((pct > 0U) ? pct : 1U);
  }
  /* USER CODE END Fan_Update_0 */
}

/* USER CODE BEGIN 1 */
/* USER CODE END 1 */
