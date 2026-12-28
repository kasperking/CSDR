/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    pa_idq_view.h
  * @brief   PA Current Monitor — màn hình toàn phần đo dòng tĩnh PA (INA226)
  *          để chỉnh biến trở bias bằng tay
  *
  *  Mở từ System → Calibration → PA Bias → "PA Current Monitor"
  *  (Cal_Run lưu cài đặt, thoát rồi csdr_run_calibration gọi Open).  Máy tự key TX với drive = 0
  *  (csdr_apply_tx ép RF zero khi PA_IdqView_HoldsTx), nên chỉ còn dòng
  *  tĩnh.  Dòng nền đo lúc TX đã key nhưng PA_BIAS_EN = LOW (kẹp MỌI bias:
  *  driver qua Q303 và hai sò cuối qua Q201); sau đó nhả kẹp, màn hình hiện
  *  Idq = dòng hiện tại − dòng nền, cập nhật ~5 lần/giây.
  *
  *  Chế độ (xoay encoder, chỉ khi Bias Source = DAC):
  *    DRIVER : DAC hai sò cuối giữ 0 → Idq chỉ còn driver PD85004 → vặn RV300.
  *    ALL    : sò cuối theo Bias 1/Bias 2 (DAC) hoặc RV200/RV201 (FIXED)
  *             → Idq tổng toàn PA.  Bias Source = FIXED chỉ có chế độ này.
  *
  *  Phím:
  *    F1           → chọn trường encoder chỉnh: MODE → BIAS 1 → BIAS 2
  *                   (chỉ DAC; chọn BIAS tự chuyển sang ALL)
  *    Encoder xoay → MODE: đổi DRIVER / ALL; BIAS n: ±1 mức/nấc, áp sống
  *                   giữa TX (PA_Bias_Configure → Tick ramp DAC)
  *    F2           → lưu Bias 1/2 vào settings (g_sdr + flash)
  *    BTN / F3     → đo lại dòng nền (đang đo) — hoặc phát lại (đã dừng)
  *    F4 / MENU / PTT → thoát (nhả TX); Bias chưa F2 trả về mức đã lưu
  *
  *  Tự dừng phát (màn hình giữ nguyên, báo lý do, BTN để phát lại) khi:
  *  dòng tổng ≥ 80 % ngưỡng OC, Idq driver ≥ PA_IDQV_DRIVER_MAX_MA (chế độ
  *  DRIVER), INA226 mất / OC trip, TX bị ngắt từ nơi khác, hoặc hết
  *  PA_IDQV_TX_MAX_MS.
  *
  *  Toàn bộ non-blocking trong CSDR_Loop (audio/USB không bị chặn): mỗi
  *  nhịp chỉ 1 lần đọc INA226 (≤ 2 ms timeout) và vẽ lại tối đa một vùng
  *  màn hình đã đổi.  Khi mở, SDR_UI_SetOverlayActive(true) giữ mọi zone
  *  renderer khác ngoài LCD (giống menu toàn màn hình).
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __PA_IDQ_VIEW_H
#define __PA_IDQ_VIEW_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/* Idq driver PD85004 tham chiếu (vạch trên thanh) — HD lắp ráp §4 bước I.
 * 150 mA từ mô phỏng tools/pa_sim 2026-12-28; [CẦN XÁC NHẬN] bằng đo thật. */
#define PA_IDQV_DRIVER_REF_MA  150U
/* Thang thanh ở chế độ DRIVER */
#define PA_IDQV_DRIVER_FS_MA   300U
/* Ngắt phát khi Idq driver vượt mức này (vặn nhầm chiều / PD85004 chập) */
#define PA_IDQV_DRIVER_MAX_MA  400U
/* Thời gian phát tối đa một lượt — đủ để vặn trimmer, không để quên máy phát */
#define PA_IDQV_TX_MAX_MS   180000U

/** @brief  Mở màn hình và bắt đầu phát không điều chế.  Gọi từ action menu
  *         (menu đã đóng).  Nếu thiếu điều kiện (chưa khai báo PA, INA226
  *         lỗi, đang TX…) màn hình vẫn mở ở trạng thái dừng và báo lý do. */
void PA_IdqView_Open(void);

/** @brief  Đóng màn hình: nhả TX, trả bias về bình thường, vẽ lại UI. */
void PA_IdqView_Close(void);

/** @brief  true khi màn hình đang mở (csdr_handle_keys/encoder chặn phím). */
bool PA_IdqView_IsOpen(void);

/** @brief  true khi màn hình đang giữ TX — csdr_apply_tx ép drive = 0. */
bool PA_IdqView_HoldsTx(void);

/** @brief  Bơm máy trạng thái + vẽ lại — gọi mỗi vòng CSDR_Loop. */
void PA_IdqView_Tick(void);

/** @brief  Xoay encoder: đổi chế độ DRIVER/ALL hoặc chỉnh Bias 1/2 đang chọn. */
void PA_IdqView_OnEncoder(int32_t delta);

/** @brief  F1: chọn trường encoder chỉnh (MODE → BIAS 1 → BIAS 2). */
void PA_IdqView_OnSelect(void);

/** @brief  F2: lưu Bias 1/2 đang chỉnh vào g_sdr + flash. */
void PA_IdqView_OnSave(void);

/** @brief  BTN/F3: đo lại dòng nền (đang đo) hoặc phát lại (đã dừng). */
void PA_IdqView_OnButton(void);

#ifdef __cplusplus
}
#endif
#endif /* __PA_IDQ_VIEW_H */
