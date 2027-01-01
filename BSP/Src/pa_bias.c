/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    pa_bias.c
  * @brief   PA gate-bias — MCP4822 trên shared control bus / fixed trimmer
  *
  *  Mọi hàm ở đây chạy trong main-loop context (CSDR_Init/CSDR_Loop/
  *  csdr_apply_tx/PA_OC_HandleFaultInLoop) — cùng thread với BPF_Set và
  *  RF AGC (PE4312), những caller khác của bus CTL_SCK/CTL_SDO, nên một
  *  khung DAC không bao giờ chen vào giữa khung của thiết bị khác: không
  *  cần bus lock (luật của ctl_bus.h).
  ******************************************************************************
  */
/* USER CODE END Header */

#include "pa_bias.h"
#include "pa_overcurrent.h"   /* g_pa_oc.ina_ok/fault, PA_OC_ReadCurrent    */
#include "pa_protect.h"       /* PA_Protect_IsTxAllowed — trip dừng auto-cal  */
#include "fsdr_analog.h"      /* g_analog.temp_c (°C×10) — NTC bù nhiệt     */
#include "csdr_app.h"         /* g_sdr.tx_mode/pa_watts, CSDR_RequestTX     */
#include "ctl_bus.h"          /* CtlBus_Shift — SDI/SCK dùng chung          */

PA_Bias_State_t g_pa_bias;

static bool s_ready = false;   /* chặn ghi trước PA_Bias_Init */
static bool s_finals_mute = false;   /* PA_Bias_SetFinalsMute — target 0 */

/* Ramp: mỗi PA_BIAS_STEP_MS bước PA_BIAS_STEP_CODE về target →
 * full-scale 4095 hết ≈ 16 bước × 2 ms = 32 ms (trong blanking 100 ms). */
#define PA_BIAS_STEP_MS    2U
#define PA_BIAS_STEP_CODE  256U

/* ── MCP4822 write: 16-bit frame, [15]=B/A [13]=GA(1=×1) [12]=SHDN(1=on) ──
 * Bit-bang mode 0,0 trên bus chung, MSB trước.  CTL_BUS_DELAY() giữa mọi
 * sườn ≥ 40 ns (tCSSR/tHI/tLO/tSU của MCP4822); cả khung ≈ 4 µs.  Sau
 * sườn lên SCK cuối, CtlBus_Shift còn hạ SCK + delay → tCHS (10 ns) thừa. */
static void bias_dac_write(uint8_t ch, uint16_t code)
{
  if (!s_ready) return;
  uint16_t w = (uint16_t)(((ch != 0U) ? 0xB000U : 0x3000U) | (code & 0x0FFFU));

  HAL_GPIO_WritePin(PA_BIAS_CS_GPIO_PORT, PA_BIAS_CS_GPIO_PIN, GPIO_PIN_RESET);
  CTL_BUS_DELAY();                       /* tCSSR: CS low → SCK rise */
  CtlBus_Shift(w, 16U);
  HAL_GPIO_WritePin(PA_BIAS_CS_GPIO_PORT, PA_BIAS_CS_GPIO_PIN, GPIO_PIN_SET);
  CtlBus_FrameDone();   /* khôi phục shift register ATU (ctl_bus.h) */

  g_pa_bias.code[ch] = code;
  g_pa_bias.write_count++;
  g_pa_bias.last_write_ms = HAL_GetTick();
}

static inline uint16_t bias_level_to_code(uint8_t level)
{
  if (level > PA_BIAS_LEVEL_MAX) level = PA_BIAS_LEVEL_MAX;
  return (uint16_t)(((uint32_t)level * 4095U) / PA_BIAS_LEVEL_MAX);
}

/* Ghi 0 cả 2 kênh vô điều kiện — dùng cho boot/fault.  Ghi cả khi FIXED:
 * nếu DAC vắng mặt (DNP) thì frame rơi vào chân trống, vô hại; nếu DAC có
 * mặt nhưng jumper để FIXED thì output DAC không nối đi đâu, cũng vô hại. */
static void bias_force_zero(void)
{
  bias_dac_write(0U, 0U);
  bias_dac_write(1U, 0U);
  g_pa_bias.target[0] = 0U;
  g_pa_bias.target[1] = 0U;
  g_pa_bias.armed     = false;
}

/* Bù nhiệt NTC quanh 25 °C, lượng tử 4 code (5 mV gate) chống ghi lắt nhắt
 * khi nhiệt lững lờ quanh biên, clamp ±0.5 V gate.
 * NTC hở đọc ~−40 °C → bù sẽ NÂNG gate tới +0.5 V: mẫu ngoài dải hợp lệ (xét
 * từng mẫu, không chờ debounce của ntc_fault) thì giữ trị cũ và không nâng. */
static int16_t bias_temp_comp_codes(void)
{
  static int16_t s_last = 0;
  if (g_analog.ntc_fault || g_analog.adc_ntc < NTC_ADC_FAULT_LO ||
      g_analog.adc_ntc > NTC_ADC_FAULT_HI) {
    if (s_last > 0) s_last = 0;
    return s_last;
  }
  int32_t c = -((int32_t)g_analog.temp_c - PA_BIAS_TC_REF_C10)
              * PA_BIAS_TC_CODE_X100_PER_C10 / 100;
  if (c >  PA_BIAS_TC_CLAMP_CODE) c =  PA_BIAS_TC_CLAMP_CODE;
  if (c < -PA_BIAS_TC_CLAMP_CODE) c = -PA_BIAS_TC_CLAMP_CODE;
  s_last = (int16_t)((c / 4) * 4);
  return s_last;
}

void PA_Bias_Init(void)
{
  /* DAC_CS (PB14) đã được MX_GPIO_Init đặt output HIGH; init lại ở đây cho
   * module tự đứng được.  Ghi HIGH trước khi đổi mode để không glitch CS
   * xuống thấp lúc chuyển sang output. */
  __HAL_RCC_GPIOB_CLK_ENABLE();
  HAL_GPIO_WritePin(PA_BIAS_CS_GPIO_PORT, PA_BIAS_CS_GPIO_PIN, GPIO_PIN_SET);
  GPIO_InitTypeDef gi = {
    .Pin   = PA_BIAS_CS_GPIO_PIN,
    .Mode  = GPIO_MODE_OUTPUT_PP,
    .Pull  = GPIO_NOPULL,
    .Speed = GPIO_SPEED_FREQ_LOW,
  };
  HAL_GPIO_Init(PA_BIAS_CS_GPIO_PORT, &gi);

  /* PA_BIAS_EN (PA10): LOW trước khi chuyển output → bias kẹp suốt boot
   * (R201 47k trên PA board đã giữ LOW từ reset tới đây). */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  PA_Bias_SetEnable(false);
  gi.Pin = PA_BIAS_EN_GPIO_PIN;
  HAL_GPIO_Init(PA_BIAS_EN_GPIO_PORT, &gi);
  s_ready = true;

  g_pa_bias.src      = PA_BIAS_SRC_FIXED;
  g_pa_bias.level[0] = 0U;
  g_pa_bias.level[1] = 0U;

  /* MCU soft-reset không power-cycle DAC — code cũ có thể còn giữ trong
   * thanh ghi.  Ép 0 tại boot, không tin POR. */
  bias_force_zero();
}

void PA_Bias_Configure(uint8_t src, uint8_t level_a, uint8_t level_b)
{
  bool was_dac = (g_pa_bias.src == PA_BIAS_SRC_DAC);
  g_pa_bias.src      = (src == PA_BIAS_SRC_DAC) ? PA_BIAS_SRC_DAC
                                                : PA_BIAS_SRC_FIXED;
  g_pa_bias.level[0] = (level_a <= PA_BIAS_LEVEL_MAX) ? level_a : 0U;
  g_pa_bias.level[1] = (level_b <= PA_BIAS_LEVEL_MAX) ? level_b : 0U;

  if (g_pa_bias.src == PA_BIAS_SRC_FIXED) {
    if (was_dac) bias_force_zero();   /* rời DAC mode: hạ output rồi im lặng */
    return;
  }
  /* DAC mode: level mới có hiệu lực ngay qua Tick (target tính lại từ
   * level+comp mỗi vòng khi armed) — chỉnh Idq sống giữa TX. */
}

void PA_Bias_OnTxStart(void)
{
  /* Nhả kẹp bias — cả FIXED lẫn DAC (FIXED: trimmer có hiệu lực ngay;
   * DAC: output đang 0, Tick ramp lên).  Gọi sau PA_OC_SetCurrentLimit. */
  PA_Bias_SetEnable(true);
  if (g_pa_bias.src != PA_BIAS_SRC_DAC) return;
  if (PA_BiasCal_Active()) return;   /* máy cal đang giữ DAC — không arm đè */
  g_pa_bias.armed        = true;
  g_pa_bias.last_step_ms = HAL_GetTick();
}

void PA_Bias_OnRxFinish(void)
{
  PA_Bias_SetEnable(false);   /* kẹp bias — sau drain, trước khi relay nhả */
  if (g_pa_bias.src != PA_BIAS_SRC_DAC) return;
  bias_force_zero();
}

void PA_Bias_OnFault(void)
{
  /* Vô điều kiện (kể cả FIXED) — xem bias_force_zero.  Chạy TRƯỚC
   * INA226_ReadAndClearLatch để lúc ALERT nhả Q1, DAC đã là 0. */
  PA_Bias_SetEnable(false);   /* EN cũng LOW: nhả latch không mở lại bias */
  bias_force_zero();
}

void PA_Bias_Tick(void)
{
  if (PA_BiasCal_Active()) return;   /* máy cal ghi DAC trực tiếp */
  if (g_pa_bias.src != PA_BIAS_SRC_DAC) return;

  /* Target = level + bù nhiệt, tính lại mỗi vòng khi armed: level đổi từ
   * menu/cal và nhiệt trôi đều hội tụ qua cùng đường ramp. */
  int16_t comp = g_pa_bias.armed ? bias_temp_comp_codes() : 0;
  g_pa_bias.comp_codes = comp;
  for (uint8_t ch = 0U; ch < 2U; ch++) {
    int32_t des = 0;
    if (g_pa_bias.armed && !s_finals_mute && g_pa_bias.level[ch] > 0U) {
      des = (int32_t)bias_level_to_code(g_pa_bias.level[ch]) + comp;
      if (des < 0)    des = 0;
      if (des > 4095) des = 4095;
    }
    g_pa_bias.target[ch] = (uint16_t)des;
  }

  uint32_t now = HAL_GetTick();

  if (g_pa_bias.code[0] == g_pa_bias.target[0] &&
      g_pa_bias.code[1] == g_pa_bias.target[1]) {
    /* Settled.  Khi armed (đang TX, có RF), ghi lại shadow định kỳ để một
     * khung bị RF làm hỏng không tồn tại quá PA_BIAS_REFRESH_MS — xem
     * PA_BIAS_REFRESH_MS.  RX (không armed) không có RF, không cần. */
    if (g_pa_bias.armed &&
        (now - g_pa_bias.last_write_ms) >= PA_BIAS_REFRESH_MS) {
      bias_dac_write(0U, g_pa_bias.code[0]);
      bias_dac_write(1U, g_pa_bias.code[1]);
      g_pa_bias.refresh_count++;
    }
    return;
  }

  if ((now - g_pa_bias.last_step_ms) < PA_BIAS_STEP_MS) return;
  g_pa_bias.last_step_ms = now;

  for (uint8_t ch = 0U; ch < 2U; ch++) {
    uint16_t cur = g_pa_bias.code[ch];
    uint16_t tgt = g_pa_bias.target[ch];
    if (cur == tgt) continue;
    uint16_t next;
    if (tgt > cur)
      next = ((uint16_t)(tgt - cur) > PA_BIAS_STEP_CODE)
             ? (uint16_t)(cur + PA_BIAS_STEP_CODE) : tgt;
    else
      next = ((uint16_t)(cur - tgt) > PA_BIAS_STEP_CODE)
             ? (uint16_t)(cur - PA_BIAS_STEP_CODE) : tgt;
    bias_dac_write(ch, next);
  }
}

void PA_Bias_SetFinalsMute(bool mute)
{
  s_finals_mute = mute;   /* Tick hội tụ target mới qua đường ramp thường */
}

bool PA_Bias_Settled(void)
{
  if (g_pa_bias.src != PA_BIAS_SRC_DAC) return true;
  return g_pa_bias.code[0] == g_pa_bias.target[0] &&
         g_pa_bias.code[1] == g_pa_bias.target[1];
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  Auto-cal Idq closed-loop — cả hai nửa push-pull (kênh A rồi kênh B)
 *
 *  Chạy toàn bộ trong main-loop (CSDR_Loop → PA_BiasCal_Tick).  TX được key
 *  qua CSDR_RequestTX với drive=0 (csdr_apply_tx ép RF zero khi Active).
 *  Trong lúc cal máy này ghi DAC trực tiếp — PA_Bias_Tick/OnTxStart đứng
 *  ngoài (armed không set), nên bù nhiệt không can thiệp giữa chừng; mức
 *  lưu cuối được quy về 25 °C bằng cách trừ comp tại nhiệt lúc cal.
 *
 *  Mỗi kênh được dò khi kênh kia = 0, tới Idq/2 trên dòng nền đo ngay
 *  trước đó (nền đo lại trước kênh B để bám nhiệt/driver trôi).  Cuối cùng
 *  VERIFY bật cả hai và đo Idq tổng — chỉ để báo + chặn quá dòng, không
 *  hiệu chỉnh thêm (hai nửa cùng tản nhiệt, tổng ≈ tổng hai nửa).
 * ═══════════════════════════════════════════════════════════════════════════ */

#define BCAL_SETTLE_TX_MS    200U   /* relay + keying gate + INA ổn định     */
#define BCAL_BASE_PERIOD_MS   20U   /* nhịp lấy mẫu baseline / verify        */
#define BCAL_BASE_SAMPLES      4U
#define BCAL_COARSE_MS        30U   /* nhịp bước thô                         */
#define BCAL_COARSE_CODE      20U   /* ≈25 mV gate/bước                      */
#define BCAL_FINE_MS          25U
#define BCAL_FINE_CODE         5U   /* ≈6 mV gate/bước                       */
#define BCAL_VERIFY_SETTLE_MS 100U  /* cả hai kênh lên → chờ trước khi đo    */
#define BCAL_TIMEOUT_MS    20000U   /* 2 lượt quét (mỗi lượt ≤ ~6 s thang đủ) */

enum { BCAL_IDLE = 0, BCAL_KEYING, BCAL_BASELINE, BCAL_COARSE,
       BCAL_FINE, BCAL_VERIFY, BCAL_RESULT_OK, BCAL_RESULT_FAIL };

static struct {
  uint8_t  state;
  uint8_t  ch;           /* kênh đang dò: 0 = A, 1 = B               */
  uint16_t code;         /* mã DAC hiện tại của kênh đang dò         */
  uint16_t res_code[2];  /* mã đạt Idq/2 của từng kênh               */
  uint16_t idq_ma;       /* đích TỔNG của cặp                        */
  float    i_base;       /* dòng nền (A) — Idq driver + mạch phụ     */
  float    i_acc;
  uint8_t  n_acc;
  uint8_t  result_lvl[2];
  uint16_t result_ma;    /* Idq tổng đo ở VERIFY                     */
  uint32_t t_start, t_step;
} s_cal;

static void bcal_abort(void)
{
  bias_force_zero();
  CSDR_RequestTX(false);
  s_cal.state = BCAL_RESULT_FAIL;
}

/* Bắt đầu một lượt đo nền: kênh đang dò phải đã về 0 trước khi gọi. */
static void bcal_begin_baseline(uint32_t now)
{
  s_cal.i_acc  = 0.0f;
  s_cal.n_acc  = 0U;
  s_cal.code   = 0U;
  s_cal.state  = BCAL_BASELINE;
  s_cal.t_step = now;
}

/* Quy mã DAC lúc cal về mức 0..200 tại 25 °C (Tick cộng lại comp(T)). */
static uint8_t bcal_code_to_level(uint16_t code)
{
  int32_t base_code = (int32_t)code - (int32_t)bias_temp_comp_codes();
  if (base_code < 0) base_code = 0;
  int32_t lvl = (base_code * (int32_t)PA_BIAS_LEVEL_MAX + 2047) / 4095;
  if (lvl > (int32_t)PA_BIAS_LEVEL_MAX) lvl = (int32_t)PA_BIAS_LEVEL_MAX;
  return (uint8_t)lvl;
}

bool PA_BiasCal_Active(void)
{
  return (s_cal.state != BCAL_IDLE) &&
         (s_cal.state != BCAL_RESULT_OK) && (s_cal.state != BCAL_RESULT_FAIL);
}

bool PA_BiasCal_Start(uint16_t idq_target_ma)
{
  if (PA_BiasCal_Active())                  return false;
  if (g_pa_bias.src != PA_BIAS_SRC_DAC)     return false;
  if (g_sdr.pa_watts == 0U)                 return false;
  if (!g_pa_oc.ina_ok || g_pa_oc.fault_pending) return false;
  if (!PA_Protect_IsTxAllowed())            return false;   /* đang chờ nguội */
  if (g_sdr.tx_mode)                        return false;

  s_cal.idq_ma      = (idq_target_ma >= 50U) ? idq_target_ma : 500U;
  s_cal.ch          = 0U;
  s_cal.code        = 0U;
  s_cal.res_code[0] = 0U;
  s_cal.res_code[1] = 0U;
  s_cal.i_acc       = 0.0f;
  s_cal.n_acc       = 0U;
  s_cal.t_start     = HAL_GetTick();
  s_cal.t_step      = s_cal.t_start;
  s_cal.state       = BCAL_KEYING; /* Active TRƯỚC RequestTX: OnTxStart bỏ qua,
                                      csdr_apply_tx ép drive=0 ngay từ frame đầu */
  CSDR_RequestTX(true);
  return true;
}

void PA_BiasCal_Tick(void)
{
  if (!PA_BiasCal_Active()) return;
  uint32_t now = HAL_GetTick();

  /* Điều kiện sống còn — kiểm tra mọi state (src đổi FIXED giữa chừng từ
   * menu cũng phải dừng: cal ghi DAC trực tiếp, không qua Tick) */
  if (!g_sdr.tx_mode || !g_pa_oc.ina_ok || g_pa_oc.fault_pending ||
      g_pa_bias.src != PA_BIAS_SRC_DAC || !PA_Protect_IsTxAllowed() ||
      (now - s_cal.t_start) > BCAL_TIMEOUT_MS) {
    bcal_abort();
    return;
  }

  float tot_a  = (float)s_cal.idq_ma * 0.001f;   /* đích tổng của cặp   */
  float tgt_a  = 0.5f * tot_a;                   /* đích mỗi nửa        */
  float oc_cap = g_pa_oc.limit_a * 0.8f;
  uint8_t ch   = s_cal.ch;

  switch (s_cal.state) {

  case BCAL_KEYING:
    if ((now - s_cal.t_step) < BCAL_SETTLE_TX_MS) return;
    /* Cả hai nửa về 0 — nền chỉ còn driver (trimmer) + mạch phụ. */
    bias_dac_write(0U, 0U);
    bias_dac_write(1U, 0U);
    bcal_begin_baseline(now);
    return;

  case BCAL_BASELINE:
    if ((now - s_cal.t_step) < BCAL_BASE_PERIOD_MS) return;
    s_cal.t_step = now;
    s_cal.i_acc += PA_OC_ReadCurrent();
    if (++s_cal.n_acc < BCAL_BASE_SAMPLES) return;
    s_cal.i_base = s_cal.i_acc / (float)BCAL_BASE_SAMPLES;
    if (s_cal.i_base >= oc_cap) { bcal_abort(); return; }  /* nền đã quá cao */
    s_cal.state  = BCAL_COARSE;
    return;

  case BCAL_COARSE: {
    if ((now - s_cal.t_step) < BCAL_COARSE_MS) return;
    s_cal.t_step = now;
    float idq = PA_OC_ReadCurrent() - s_cal.i_base;
    /* FET dốc có thể nhảy quá 2×đích trong MỘT bước thô — đó là việc của
     * back-off, không abort; chỉ abort khi chạm trần OC. */
    if ((s_cal.i_base + idq) >= oc_cap) { bcal_abort(); return; }
    if (idq >= tgt_a) {
      /* Vượt đích bằng bước thô — lùi 3 bước rồi dò mịn lên lại */
      uint16_t back = 3U * BCAL_COARSE_CODE;
      s_cal.code   = (s_cal.code > back) ? (uint16_t)(s_cal.code - back) : 0U;
      bias_dac_write(ch, s_cal.code);
      s_cal.state  = BCAL_FINE;
      return;
    }
    if (s_cal.code >= 4095U) { bcal_abort(); return; }  /* hết thang — PA vắng? */
    s_cal.code = (uint16_t)((s_cal.code + BCAL_COARSE_CODE > 4095U)
                            ? 4095U : s_cal.code + BCAL_COARSE_CODE);
    bias_dac_write(ch, s_cal.code);
    return;
  }

  case BCAL_FINE: {
    if ((now - s_cal.t_step) < BCAL_FINE_MS) return;
    s_cal.t_step = now;
    float idq = PA_OC_ReadCurrent() - s_cal.i_base;
    if (idq >= 2.0f * tgt_a || (s_cal.i_base + idq) >= oc_cap) { bcal_abort(); return; }
    if (idq >= tgt_a) {
      s_cal.res_code[ch] = s_cal.code;
      bias_dac_write(ch, 0U);          /* nửa này về 0 trước khi dò nửa kia */
      if (ch == 0U) {
        s_cal.ch = 1U;
        bcal_begin_baseline(now);      /* nền đo lại: bám nhiệt/driver trôi */
        return;
      }
      /* Cả hai nửa xong → bật cả hai, đo Idq tổng. */
      bias_dac_write(0U, s_cal.res_code[0]);
      bias_dac_write(1U, s_cal.res_code[1]);
      s_cal.i_acc  = 0.0f;
      s_cal.n_acc  = 0U;
      s_cal.state  = BCAL_VERIFY;
      s_cal.t_step = now + BCAL_VERIFY_SETTLE_MS - BCAL_BASE_PERIOD_MS;
      return;
    }
    if (s_cal.code >= 4095U) { bcal_abort(); return; }
    s_cal.code = (uint16_t)((s_cal.code + BCAL_FINE_CODE > 4095U)
                            ? 4095U : s_cal.code + BCAL_FINE_CODE);
    bias_dac_write(ch, s_cal.code);
    return;
  }

  case BCAL_VERIFY: {
    if ((int32_t)(now - s_cal.t_step) < (int32_t)BCAL_BASE_PERIOD_MS) return;
    s_cal.t_step = now;
    float i_now = PA_OC_ReadCurrent();
    if ((i_now - s_cal.i_base) >= 2.0f * tot_a || i_now >= oc_cap) {
      bcal_abort();
      return;
    }
    s_cal.i_acc += i_now;
    if (++s_cal.n_acc < BCAL_BASE_SAMPLES) return;
    float idq_tot = s_cal.i_acc / (float)BCAL_BASE_SAMPLES - s_cal.i_base;
    if (idq_tot < 0.0f) idq_tot = 0.0f;
    s_cal.result_ma     = (uint16_t)(idq_tot * 1000.0f + 0.5f);
    /* Quy mức về 25 °C: code lưu = code hiện tại − comp(T_cal), để Tick
     * cộng lại comp(T) ở mọi nhiệt vẫn ra đúng Idq này. */
    s_cal.result_lvl[0] = bcal_code_to_level(s_cal.res_code[0]);
    s_cal.result_lvl[1] = bcal_code_to_level(s_cal.res_code[1]);
    CSDR_RequestTX(false);   /* finish_rx_hw → OnRxFinish hạ DAC về 0 */
    s_cal.state = BCAL_RESULT_OK;
    return;
  }

  default:
    return;
  }
}

uint8_t PA_BiasCal_Poll(uint8_t *level_a, uint8_t *level_b,
                        uint16_t *idq_total_ma)
{
  if (s_cal.state == BCAL_RESULT_OK) {
    s_cal.state = BCAL_IDLE;
    if (level_a)      *level_a      = s_cal.result_lvl[0];
    if (level_b)      *level_b      = s_cal.result_lvl[1];
    if (idq_total_ma) *idq_total_ma = s_cal.result_ma;
    return 1U;
  }
  if (s_cal.state == BCAL_RESULT_FAIL) {
    s_cal.state = BCAL_IDLE;
    return 2U;
  }
  return 0U;
}
