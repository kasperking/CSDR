/* USER CODE BEGIN Header */
/**
  * @file  pa_overcurrent.c
  * @brief PA Overcurrent Protection — policy layer trên INA226 driver.
  *        Xem pa_overcurrent.h để biết kiến trúc phần cứng và ALERT GPIO.
  */
/* USER CODE END Header */

#include "pa_overcurrent.h"
#include "csdr_app.h"   /* g_sdr.tx_mode, g_sdr.cat_tx_dirty, g_sdr.display_dirty */
#include "hw_fault.h"
#include "selftest.h"
#include "sdr_ui.h"     /* DIRTY_HDR */
#include "pa_bias.h"    /* PA_Bias_OnFault: DAC về 0 trước khi xóa latch */
#include <string.h>

PA_OC_State_t g_pa_oc = { 0 };

/* ═══════════════════════════════════════════════════════════════════════════
 *  Init
 * ═══════════════════════════════════════════════════════════════════════════ */

void PA_OC_Init(I2C_HandleTypeDef *hi2c)
{
    memset(&g_pa_oc, 0, sizeof(g_pa_oc));
    g_pa_oc.limit_a = PA_OC_LIMIT_DEFAULT_A;

    /* 1. Inialise INA226 handle + soft reset */
    HAL_StatusTypeDef st = INA226_Init(&g_pa_oc.ina, hi2c, PA_OC_INA226_ADDR_7BIT, PA_OC_SHUNT_OHM);
    if (st != HAL_OK) {
        /* INA226 không phản hồi — đánh dấu absent, retry sau PA_OC_I2C_RETRY_MS.
         * PA_OC_ReadCurrent() sẽ skip I2C cho đến khi retry thành công. */
        g_pa_oc.ina_ok       = false;
        g_pa_oc.ina_retry_ms = 0U;   /* elapsed sẽ lớn ngay → retry sau ~5 s */
        return;
    }

    /* 2. Tốc độ nhanh nhất (140 µs/sample), SOL latch, active-LOW alert
     * 3. Nạp ngưỡng mặc định
     * 4. Xóa latch còn sót từ lần boot trước (đọc MASK_EN = clear AFF)
     * Một bước lỗi = lớp cắt cứng chưa sẵn sàng → coi như vắng mặt (chặn TX),
     * PA_OC_ReadCurrent cấu hình lại sau PA_OC_I2C_RETRY_MS. */
    g_pa_oc.ina_ok =
        INA226_Configure(&g_pa_oc.ina, INA226_CFG_FASTEST, INA226_MASK_SOL_LATCH) == HAL_OK &&
        INA226_SetAlertLimitAmps(&g_pa_oc.ina, PA_OC_LIMIT_DEFAULT_A) == HAL_OK &&
        INA226_ReadAndClearLatch(&g_pa_oc.ina, NULL) == HAL_OK;
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  Runtime API
 * ═══════════════════════════════════════════════════════════════════════════ */

void PA_OC_SetCurrentLimit(float current_a)
{
    if (current_a > PA_OC_LIMIT_MAX_A) current_a = PA_OC_LIMIT_MAX_A;
    if (current_a < 0.0f)              current_a = 0.0f;
    g_pa_oc.limit_a = current_a;
    INA226_SetAlertLimitAmps(&g_pa_oc.ina, current_a);
}

/* PA_OC_I2C_RETRY_MS: khoảng thời gian chờ giữa các lần thử khôi phục I2C
 * sau khi INA226 không phản hồi.  5 s là đủ để tránh gây tải I2C liên tục
 * trong khi vẫn phát hiện được khi thiết bị được cắm vào hoặc bus phục hồi. */
#define PA_OC_I2C_RETRY_MS  5000U

#define PA_OC_READ_FAIL_MAX 3U

static uint8_t s_ina_reinit_fail_count = 0U;
static uint8_t s_read_fail = 0U;     /* số lần đọc lỗi liên tiếp */
static float   s_last_a    = 0.0f;   /* trị đọc đúng gần nhất    */

float PA_OC_ReadCurrent(void)
{
    uint32_t now = HAL_GetTick();

    if (!g_pa_oc.ina_ok) {
        /* INA226 đang offline — thử khôi phục định kỳ để bắt hot-plug.
         * ina_retry_ms = timestamp của lần fail gần nhất. */
        if ((now - g_pa_oc.ina_retry_ms) < PA_OC_I2C_RETRY_MS) return 0.0f;

        /* Thử đọc một thanh ghi bất kỳ để kiểm tra bus */
        uint16_t dummy = 0;
        if (INA226_ReadReg(&g_pa_oc.ina, INA226_REG_CONFIG, &dummy) != HAL_OK) {
            g_pa_oc.ina_retry_ms = now;
#if HW_FAULT_WARN
            if (++s_ina_reinit_fail_count >= 3U) HW_Fault_Set(HW_FAULT_INA226);
#endif
            return 0.0f;
        }
        /* Chip trả lời lại — tái cấu hình; chỉ coi là khôi phục khi ngưỡng cắt
         * cứng đã nạp được, không thì ALERT không bao giờ kích. */
        if (INA226_Configure(&g_pa_oc.ina, INA226_CFG_FASTEST, INA226_MASK_SOL_LATCH) != HAL_OK ||
            INA226_SetAlertLimitAmps(&g_pa_oc.ina, g_pa_oc.limit_a) != HAL_OK) {
            g_pa_oc.ina_retry_ms = now;
            return 0.0f;
        }
        g_pa_oc.ina_ok = true;
        /* Lỗi ghi lúc boot hết hiệu lực: không xóa thì mức drive bị giữ ở 0. */
        HW_Fault_Clear(HW_FAULT_INA226);
        SelfTest_MarkOk(3U);
        g_sdr.display_dirty |= DIRTY_HDR;
        s_ina_reinit_fail_count = 0U;
    }

    /* Lỗi thoáng qua: giữ trị cũ (0 A giả sẽ kéo bộ lọc bảo vệ xuống).
     * PA_OC_READ_FAIL_MAX lần liên tiếp (~60 ms ở nhịp 20 ms) = coi như mất
     * INA226: csdr_apply_tx chặn TX mới, pa_protect cắt drive của lượt phát
     * đang chạy, Idq cal / Current Monitor tự dừng.
     * Trước 2026-12-29 ina_ok không bao giờ hạ sau lúc boot nên các chốt đó
     * không chạy khi chip chết giữa chừng. */
    if (INA226_ReadCurrentAmps(&g_pa_oc.ina, &s_last_a) == HAL_OK) {
        s_read_fail = 0U;
        return s_last_a;
    }
    if (++s_read_fail < PA_OC_READ_FAIL_MAX) return s_last_a;
    s_read_fail          = 0U;
    s_last_a             = 0.0f;
    g_pa_oc.ina_ok       = false;
    g_pa_oc.ina_retry_ms = now;
    return 0.0f;
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  ISR — gọi từ EXTI15_10_IRQHandler trong stm32h7xx_it.c
 *
 *  KHÔNG gọi I2C, KHÔNG gọi HAL_Delay, KHÔNG gọi bất kỳ hàm blocking nào.
 * ═══════════════════════════════════════════════════════════════════════════ */

void PA_OC_AlertISR(void)
{
    g_pa_oc.fault_latched = true;
    g_pa_oc.fault_pending = true;
    g_pa_oc.fault_count++;
    g_pa_oc.fault_tick_ms = HAL_GetTick();

    /* Kẹp bias ngay (BSRR, atomic) — ALERT đã cắt cứng qua D200, đây là lớp
     * thứ 2 để khi INA226 nhả latch, EN đã LOW chứ không đợi drain TX→RX. */
    PA_Bias_SetEnable(false);

    /* Yêu cầu CSDR_Loop tắt TX qua cờ deferred (giống cat_tx_dirty pattern) */
    g_sdr.tx_mode      = false;
    g_sdr.cat_tx_dirty = true;
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  Main-loop fault handler
 * ═══════════════════════════════════════════════════════════════════════════ */

#define PA_OC_CLEAR_RETRY_MS  200U

bool PA_OC_HandleFaultInLoop(void)
{
    static uint32_t s_told  = 0U;     /* fault_count đã báo lên màn */
    static uint32_t s_try_ms = 0U;
    static bool     s_retry = false;  /* lần xóa latch trước bị lỗi I2C */

    if (!g_pa_oc.fault_pending) return false;

    /* Chờ 200ms để PA nguội trước khi nhả INA226 latch.
     * Không block: trả về true mỗi vòng lặp cho đến khi đủ thời gian. */
    if ((HAL_GetTick() - g_pa_oc.fault_tick_ms) < 200U) return true;

    if (s_retry && (HAL_GetTick() - s_try_ms) < PA_OC_CLEAR_RETRY_MS) return true;

    /* DAC bias về 0 TRƯỚC khi nhả latch: khi ALERT lên HIGH và Q1 dẫn lại,
     * nguồn bias phía sau đã là 0 V — không slam-back kể cả khi PA_BIAS_EN
     * kẹt HIGH vì lỗi khác.  Lần TX sau ramp lại từ 0 (PA_Bias_OnTxStart). */
    PA_Bias_OnFault();

    /* Xóa INA226 alert latch → ALERT pin trở về HIGH → Q1 gate pull-up kích hoạt.
     * PA chỉ phát lại được khi người dùng nhấn PTT sau khi TX đã tắt. */
    /* fault_pending hạ TRƯỚC khi đọc: quá dòng còn đó thì ALERT xuống lại ngay
     * sau khi nhả latch và ISR dựng cờ cho lượt sau.
     * I2C lỗi: latch còn giữ bias ở mức cắt → giữ cờ (TX vẫn bị chặn), thử lại. */
    g_pa_oc.fault_pending = false;
    s_retry = INA226_ReadAndClearLatch(&g_pa_oc.ina, NULL) != HAL_OK ||
              /* Tái nạp MASK_EN để đảm bảo cấu hình còn nguyên */
              INA226_Configure(&g_pa_oc.ina, INA226_CFG_FASTEST, INA226_MASK_SOL_LATCH) != HAL_OK;
    s_try_ms = HAL_GetTick();
    if (s_retry) g_pa_oc.fault_pending = true;
    else         g_pa_oc.fault_latched = g_pa_oc.fault_pending;

    /* Cập nhật UI một lần cho mỗi sự cố: TX=OFF, màn hình vẽ lại trạng thái RX */
    if (s_told != g_pa_oc.fault_count) {
        s_told = g_pa_oc.fault_count;
        g_sdr.tx_mode       = false;
        g_sdr.cat_tx_dirty  = true;    /* lượt phát lại trong 200 ms này cũng phải nhả phần cứng */
        g_sdr.display_dirty = 0xFFU;
        SDR_UI_ShowMessage("TX OFF: PA OVERCURRENT");
    }

    return true;
}
