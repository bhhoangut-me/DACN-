#ifndef PID_H
#define PID_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// Biến trạng thái bộ điều khiển PI + Feedforward động cơ (hiển thị trên Dashboard)
extern float cmdSpeedMS;          // Vận tốc đặt sau bộ tạo dốc tăng tốc mượt (m/s)
extern float activeTargetSpeedMS; // Vận tốc mục tiêu của phân đoạn hiện tại (m/s)
extern float motorRpmRef;         // Vận tốc góc trục động cơ mục tiêu (RPM)
extern float motorIntegral;       // Thành phần tích phân của bộ điều khiển PI

/**
 * @brief Khởi tạo bộ điều khiển PI + Feedforward cho động cơ JGB37-3530
 */
void pid_init(void);

/**
 * @brief Đặt lại bộ điều khiển PI và khởi tạo vận tốc đề pa mượt (0.50 m/s) khi START
 */
void pid_reset_for_start(void);

/**
 * @brief Xóa trạng thái tích phân & vận tốc đặt khi STOP xe
 */
void pid_reset(void);

/**
 * @brief Cập nhật bộ điều khiển vận tốc Động cơ PI + FF (Kp=0.2089, Ki=1.4412)
 *        Tự động chọn vận tốc theo phân đoạn, tạo dốc tăng tốc mượt và hãm trớn chủ động
 * @param dt Chu kỳ lấy mẫu (s)
 * @param enc_pulses Tổng xung encoder hiện tại từ lúc START
 * @param abs_e2 Trị tuyệt đối sai số lệch ngang e2 (mm)
 */
void pid_update_motor_speed(float dt, long enc_pulses, float abs_e2);

#ifdef __cplusplus
}
#endif

#endif // PID_H
