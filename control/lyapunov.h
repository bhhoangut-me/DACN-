#ifndef LYAPUNOV_H
#define LYAPUNOV_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// Các biến trạng thái của bộ điều khiển đa phân đoạn Lyapunov và nhận diện Ngã 3
extern int   trackStage; // 1: Thẳng đầu | 2: Cua R500 | 3: Ngã 3 & R800 | 4: Thẳng cuối | 5: Giảm tốc cuối
extern bool  inR500Curve;
extern long  r500EncOffset; // Độ lệch xung tự động đồng bộ tại cửa cua R500 (bù đặt lệch vị trí & trượt bánh)
extern bool  forkMaskActive;
extern bool  forkAlreadyPassed;
extern float forkDetectedAtMm;

extern float lyapunovCorrDeg;
extern float e2_mm;
extern float e2_prev_mm;
extern float lastValidE2_mm;
extern float de2_dt_mms;
extern float e3_rad;

/**
 * @brief Khởi tạo các biến trạng thái của bộ điều khiển phi tuyến Lyapunov đa phân đoạn
 */
void lyapunov_init(void);

/**
 * @brief Đặt lại trạng thái sai số, phân đoạn và cờ Ngã 3 khi bắt đầu lượt chạy mới (START)
 */
void lyapunov_reset_run(void);

/**
 * @brief Thực hiện hiệu chuẩn điểm 0 cho sai số lệch ngang e2 (Zero Tâm Line)
 */
void lyapunov_zero_center(void);

/**
 * @brief Cập nhật bộ điều khiển dò line đa phân đoạn + chọn nhánh Ngã 3 + dừng đích +-5mm (100Hz)
 * @param dt Chu kỳ lấy mẫu tính bằng giây (0.01s)
 * @param enc_pulses Tổng số xung encoder (x4) kể từ lúc START
 * @param is_running Trạng thái xe đang chạy hay đang chờ
 * @param steer_left_at_fork Cờ chọn nhánh Trái tại Ngã 3 (do VL53L0X phát hiện vật cản)
 * @param out_should_stop Trả về true nếu xe cần dừng lại (hết line cuối bài hoặc mất line quá lâu)
 * @param out_instant_precision_brake Trả về true nếu dừng tức khắc ở cuối bài (Active Plugging + Hard Brake)
 */
void lyapunov_update_controller(float dt, long enc_pulses, bool is_running,
                                bool steer_left_at_fork,
                                bool *out_should_stop,
                                bool *out_instant_precision_brake);

#ifdef __cplusplus
}
#endif

#endif // LYAPUNOV_H
