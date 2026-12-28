/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    pa_bias.h
  * @brief   PA gate-bias source — fixed trimmer HOẶC MCP4822 DAC (dual-mode)
  *
  *  Hai cách cấp bias cho tầng PA, chọn bằng jumper phần cứng + menu:
  *
  *    FIXED (pa_bias_src=0, mặc định):
  *      Trimmer divider trên PCB cấp thẳng V_bias.  Firmware KHÔNG chạm SPI —
  *      module này hoàn toàn im lặng (MCP4822 có thể DNP).  Đóng/cắt bias vẫn
  *      do wired-AND Q1 (PA_BIAS_EN + INA226 ALERT, xem pa_overcurrent.h).
  *
  *    DAC (pa_bias_src=1):
  *      MCP4822 VOUTA/VOUTB (0-2.048V, GA=×1) → op-amp ×2.5 → 0-5.1V →
  *      qua mạch cắt Q201 → gate PA.  Hai kênh là HAI NỬA push-pull tầng
  *      final (2×RD16HHF1) — PA board 2026-12 có jumper chéo:
  *        kênh A → BIAS_1 → R221 0Ω → BIAS_2G → Q302
  *        kênh B → BIAS_2 → R220 0Ω → BIAS_1G → Q301
  *      Driver RD06HHF1 KHÔNG do DAC điều khiển: trimmer RV300 từ zener D302 6.8V,
  *      bị BIAS_KILL kẹp qua Q303 cùng lúc với 2 kênh trên.
  *      Firmware ramp bias khi vào TX, về 0 khi ra RX, và ghi 0
  *      trước khi xóa INA226 latch sau fault (chống slam-back).
  *
  *  Sơ đồ vai trò an toàn: DAC chỉ ĐẶT MỨC (chậm, main-loop); đường CẮT
  *  khẩn cấp vẫn là INA226 ALERT → Q1 (~140 µs, thuần phần cứng).  Không
  *  bao giờ dùng SPI làm đường cắt sự cố.
  *
  *  Phần cứng:
  *    SDI/SCK = shared control bus CTL_SDO (PA6) / CTL_SCK (PA5), bit-bang
  *    SPI mode 0,0, dùng chung với BPF 595 + PE4312 (xem ctl_bus.h).  Trước
  *    đây DAC nằm trên SPI3 cùng W25Q — đã tách ra để SPI3 không còn nhánh
  *    35 mm chạy sang U13 ở vùng PA, và để DAC nằm cùng cạnh MCU với PA.
  *    Mọi truy cập bus đều từ main loop, không ISR → không cần lock.
  *
  *    CS: DAC_CS = PB14 (main.h), MX_GPIO_Init đặt HIGH trước mọi sườn
  *    clock trên bus chung.  PB14 không có pull nội lúc reset → nên có 10k
  *    pull-up lên 3V3 trên PCB.  LDAC nối GND (update ngay khi CS nhả).
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __PA_BIAS_H
#define __PA_BIAS_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32h7xx_hal.h"
#include "main.h"          /* DAC_CS_Pin / DAC_CS_GPIO_Port */
#include <stdint.h>
#include <stdbool.h>

/* ─── CS GPIO — phải khớp routing PCB ──────────────────────────────────── */
#define PA_BIAS_CS_GPIO_PORT    DAC_CS_GPIO_Port
#define PA_BIAS_CS_GPIO_PIN     DAC_CS_Pin

/* ─── PA_BIAS_EN — PA10 (U1 pin 69) → FPC → PA board ─────────────────────
 *  PA board: PA_BIAS_EN → R200 4.7k → BIAS_OK (R201 47k kéo xuống, D200
 *  BAT54 về PA_OC_ALERT) → Q200 đảo → BIAS_KILL → Q201 kẹp BIAS_1/BIAS_2
 *  (và bias driver) về GND.  HIGH = cho phép bias, LOW = kẹp bias.
 *  Active-HIGH và R201 kéo xuống → lúc reset/hi-Z/rút cáp bias luôn bị kẹp.
 *  ALERT (INA226) vẫn cắt cứng qua D200 bất kể mức chân này.
 *  .ioc khai báo PA10 = GPIO_Output label PA_BIAS_EN (mặc định LOW) →
 *  MX_GPIO_Init kẹp bias ngay từ boot; PA_Bias_Init init lại (idempotent). */
#define PA_BIAS_EN_GPIO_PORT    PA_BIAS_EN_GPIO_Port
#define PA_BIAS_EN_GPIO_PIN     PA_BIAS_EN_Pin

/* Đóng/cắt đường bias trên PA board — 1 lần ghi BSRR, atomic, gọi được từ
 * ISR.  Dùng trực tiếp chỉ cho đường TX "bypass" csdr_apply_tx (SWR scan)
 * và ISR quá dòng; đường TX thường đi qua PA_Bias_OnTxStart/OnRxFinish. */
static inline void PA_Bias_SetEnable(bool on)
{
  HAL_GPIO_WritePin(PA_BIAS_EN_GPIO_PORT, PA_BIAS_EN_GPIO_PIN,
                    on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* Mức bias lưu ở đơn vị 0..200 = 0..100% full-scale DAC (bước 0.5% ≈ 10 mV
 * tại chân DAC ≈ 26 mV tại gate sau op-amp ×2.5) — đủ mịn cho chỉnh Idq. */
#define PA_BIAS_LEVEL_MAX       200U

/* Bù nhiệt NTC: Vgs(th) MOSFET trôi ≈ −2..−5 mV/°C → gate bias phải hạ theo
 * để giữ Idq.  −4 mV/°C tại gate = −3.2 code/°C (1 code = 1.25 mV gate).
 * Tham chiếu 25.0 °C; mức lưu (pa_bias1/2) là mức TẠI 25 °C — auto-cal đã
 * trừ comp lúc cal nên cal ở nhiệt nào cũng ra cùng mức lưu. */
#define PA_BIAS_TC_CODE_X100_PER_C10  32   /* code×100 per 0.1 °C (=3.2 code/°C) */
#define PA_BIAS_TC_REF_C10            250  /* 25.0 °C                            */
#define PA_BIAS_TC_CLAMP_CODE         400  /* ±0.5 V gate max correction         */

/* Ghi lại (refresh) cả 2 kênh khi armed và đã settle.  MCP4822 không đọc
 * lại được, còn CTL_SCK trên PA_PCB nằm chồng khác lớp với các nút ATU
 * (tệ nhất ~0.4 V gợn RF ở 10 m / 20 W, anten trở kháng cao — quét
 * 2026-12-13).  Một sườn SCK bị đếm đôi lúc TX làm lệch khung → code / GA /
 * SHDN sai, và trước đây giữ nguyên cho tới lần code đổi kế tiếp.  Refresh
 * giới hạn lỗi đó trong ≤ 1 chu kỳ (bảo vệ OC 6 A vẫn là lớp nhanh). */
#define PA_BIAS_REFRESH_MS            100U

typedef enum {
  PA_BIAS_SRC_FIXED = 0,   /*!< trimmer phần cứng — firmware không chạm SPI */
  PA_BIAS_SRC_DAC   = 1,   /*!< MCP4822 điều khiển                          */
} PA_Bias_Src_t;

/* PA_PCB production: trimmer path (RV200/RV201/R204–R207) is DNP, U28 fitted
 * (review GĐ7 2026-12-13) → DAC is the only working source; FIXED would leave
 * the gates at DAC = 0.  Fresh settings and pre-encoding blobs get this. */
#define PA_BIAS_SRC_DEFAULT   PA_BIAS_SRC_DAC
/* EEPROM encoding of Flash_Settings_t.pa_bias_src: 1 = DAC, 2 = FIXED,
 * 0 = old blob → PA_BIAS_SRC_DEFAULT.  (Older firmware reads 2 as FIXED.) */
#define PA_BIAS_SRC_EE_DAC    1U
#define PA_BIAS_SRC_EE_FIXED  2U

typedef struct {
  uint8_t  src;            /*!< PA_Bias_Src_t                               */
  uint8_t  level[2];       /*!< mức cấu hình 0..200 (A=Q302, B=Q301)        */
  bool     armed;          /*!< TX active — Tick tính target từ level+comp  */
  int16_t  comp_codes;     /*!< bù nhiệt NTC hiện tại, đơn vị code (debug)  */
  uint16_t code[2];        /*!< mã DAC 12-bit đã ghi lần cuối (shadow)      */
  uint16_t target[2];      /*!< mã DAC đích — Tick ramp code→target         */
  uint32_t last_step_ms;   /*!< tick của bước ramp gần nhất                 */
  uint32_t write_count;    /*!< tổng số lần ghi SPI (debug)                 */
  uint32_t last_write_ms;  /*!< tick của khung DAC gần nhất (mốc refresh)    */
  uint32_t refresh_count;  /*!< số lần refresh khi đã settle (debug)        */
} PA_Bias_State_t;

extern PA_Bias_State_t g_pa_bias;

/**
  * @brief  Init CS GPIO + ghi 0 vào cả 2 kênh (MCU soft-reset không reset DAC —
  *         không được tin POR).  Gọi trong CSDR_Init (sau MX_GPIO_Init),
  *         SAU csdr_load_settings rồi tiếp PA_Bias_Configure.
  */
void PA_Bias_Init(void);

/**
  * @brief  Nạp cấu hình từ settings/menu.  Đổi src→FIXED hoặc đổi mức giữa
  *         TX đều an toàn: target cập nhật, Tick ramp tới (mid-TX chỉnh Idq
  *         sống được).  src→FIXED ghi 0 ngay rồi thôi không chạm SPI nữa.
  */
void PA_Bias_Configure(uint8_t src, uint8_t level_a, uint8_t level_b);

/**
  * @brief  RX→TX transition (csdr_apply_tx): đặt target = mức cấu hình,
  *         ramp bắt đầu từ 0.  Toàn ramp ≈ 32 ms — nằm trong blanking 100 ms
  *         của pa_protect.  No-op khi src=FIXED.
  */
void PA_Bias_OnTxStart(void);

/**
  * @brief  Hạ bias về 0 ngay (2 lần ghi SPI, ~µs).  Gọi từ csdr_finish_rx_hw
  *         (sau drain 12 ms) và không cần thiết gọi chỗ khác.  No-op khi FIXED.
  */
void PA_Bias_OnRxFinish(void);

/**
  * @brief  Fault path: ghi 0 cả 2 kênh NGAY, gọi từ PA_OC_HandleFaultInLoop
  *         TRƯỚC khi xóa INA226 latch — khi ALERT nhả, bias vẫn 0, không
  *         slam-back.  Ghi cả khi src=FIXED (vô hại nếu DAC vắng mặt, và an
  *         toàn hơn nếu jumper đang ở DAC mà settings nói FIXED).
  */
void PA_Bias_OnFault(void);

/**
  * @brief  Ramp engine + bù nhiệt NTC — gọi mỗi vòng CSDR_Loop (và
  *         CSDR_PollTxSequencing cho app toàn màn hình).  Khi armed (TX),
  *         target = level + comp(g_analog.temp_c); mỗi ≥2 ms bước 256 code
  *         về target.  No-op khi src=FIXED hoặc auto-cal đang giữ DAC.
  */
void PA_Bias_Tick(void);

/**
  * @brief  true khi DAC đã tới target (ramp xong) — hoặc src=FIXED / không
  *         armed.  Dùng cho đường TX blocking (SWR scan) tự bơm Tick.
  */
bool PA_Bias_Settled(void);

/**
  * @brief  Giữ cả hai kênh DAC tầng cuối ở 0 dù đang armed (màn hình đo dòng
  *         PA, chế độ DRIVER: chỉ còn Idq driver RV300 để chỉnh tay).  Tick
  *         ramp về 0 / lên lại mức cấu hình khi đổi.  No-op khi FIXED (tầng
  *         cuối theo biến trở RV200/RV201, firmware không chạm được).
  */
void PA_Bias_SetFinalsMute(bool mute);

/* ─── Auto-cal Idq closed-loop (CẢ HAI nửa push-pull, kênh A rồi B) ───────
 * Máy trạng thái non-blocking chạy trong CSDR_Loop: key TX với drive = 0
 * (csdr_apply_tx ép RF zero khi PA_BiasCal_Active).  Idq Target là dòng
 * tĩnh TỔNG của cặp; mỗi nửa được cân riêng tới Idq/2 khi nửa kia = 0:
 *   A=B=0 → đo dòng nền INA226 (gồm Idq driver trimmer + mạch phụ) →
 *   nâng DAC A coarse (25 mV gate/30 ms) tới khi vượt Idq/2, lùi 3 bước,
 *   dò fine (6 mV/25 ms) → ghi A=0, đo nền lại → lặp cho DAC B →
 *   VERIFY: bật cả hai, đo Idq tổng (báo ra UI) → lưu 2 mức quy về 25 °C.
 * Cân riêng từng nửa giữ cặp cân bằng (dòng DC trong T302 triệt tiêu) dù
 * Vgs(th) hai con lệch nhau.
 * Abort: quá dòng (2×đích hoặc 80% ngưỡng OC), INA fault/offline, mất TX,
 * timeout 20 s, hết thang DAC.  Kết quả đổ về qua PA_BiasCal_Poll. */

/** @brief  Bắt đầu cal.  false nếu thiếu điều kiện: src≠DAC, pa_watts=0,
  *         INA226 offline, đang TX, hoặc fault đang treo. */
bool PA_BiasCal_Start(uint16_t idq_target_ma);

/** @brief  true khi máy cal đang chạy (csdr_apply_tx dùng để ép drive=0). */
bool PA_BiasCal_Active(void);

/** @brief  Bơm máy cal — gọi mỗi vòng CSDR_Loop, no-op khi IDLE. */
void PA_BiasCal_Tick(void);

/** @brief  Lấy kết quả (một lần): 0 = chưa có gì, 1 = OK (*level_a, *level_b
  *         = mức Bias 1/Bias 2 mới, caller commit vào g_sdr + arm save;
  *         *idq_total_ma = Idq tổng đo ở bước VERIFY), 2 = FAIL.
  *         Con trỏ nào NULL thì bỏ qua. */
uint8_t PA_BiasCal_Poll(uint8_t *level_a, uint8_t *level_b,
                        uint16_t *idq_total_ma);

#ifdef __cplusplus
}
#endif
#endif /* __PA_BIAS_H */
