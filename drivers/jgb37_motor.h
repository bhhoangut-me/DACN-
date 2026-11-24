#ifndef JGB37_MOTOR_H
#define JGB37_MOTOR_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

extern int currentPwm;

/**
 * @brief Khởi tạo bộ phát xung PWM LEDC (20kHz, 8-bit) cho driver DRV8871 điều khiển động cơ JGB37-3530
 */
void jgb37_motor_init(void);

/**
 * @brief Đặt giá trị PWM điều khiển tốc độ và chiều quay động cơ (-255 .. +255)
 * @param pwm Giá trị PWM (-255 đến 255)
 */
void jgb37_motor_set_pwm(int pwm);

/**
 * @brief Phanh cứng động cơ tức thời (Active Brake cả 2 kênh H-Bridge)
 */
void jgb37_motor_brake_hard(void);

#ifdef __cplusplus
}
#endif

#endif // JGB37_MOTOR_H
