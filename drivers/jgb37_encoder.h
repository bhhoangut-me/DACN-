#ifndef JGB37_ENCODER_H
#define JGB37_ENCODER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Các biến trạng thái động học đo từ Encoder X4
extern volatile long encoderPulses;
extern volatile long encoderAbsSteps;

extern long  lastEncoderPulses;
extern long  runStartPulses;
extern volatile long currentRunPulses;

extern float distanceMm;
extern float wheelRpm;
extern float motorRpm;
extern float actualSpeedMmS;
extern float actualSpeedMS;

/**
 * @brief Khởi tạo GPIO và ngắt ngoài X4 cho Encoder động cơ JGB37-3530
 */
void jgb37_encoder_init(void);

/**
 * @brief Lấy tổng số xung Encoder đáng tin cậy (chống nhiễu thiếu pha)
 */
long jgb37_encoder_get_reliable_pulses(void);

/**
 * @brief Đặt lại mốc xung và quãng đường khi bắt đầu chạy (START)
 */
void jgb37_encoder_reset_run(void);

/**
 * @brief Cập nhật quãng đường (mm), vận tốc xe (m/s, mm/s) và tốc độ vòng quay (RPM) ở mỗi chu kỳ dt
 * @param dt Chu kỳ lấy mẫu tính bằng giây (ví dụ: 0.01s)
 * @return Tổng số xung kể từ lúc START
 */
long jgb37_encoder_update(float dt);

#ifdef __cplusplus
}
#endif

#endif // JGB37_ENCODER_H
