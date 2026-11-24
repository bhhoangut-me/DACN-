#ifndef SERVO_H
#define SERVO_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

extern float currentServoDeg;

/**
 * @brief Khởi tạo PWM 300Hz độ phân giải cao (14-bit) cho Digital Servo lái trước
 */
void servo_init(void);

/**
 * @brief Đặt góc lái cho Servo (độ), tự động giới hạn trong [90 - servoMaxDelta, 90 + servoMaxDelta]
 * @param degree Góc lái mục tiêu (độ), 90.0 là đi thẳng
 */
void servo_set_angle_float(float degree);

/**
 * @brief Đưa bánh lái về vị trí trung tâm đi thẳng (90.0 độ)
 */
void servo_set_straight(void);

#ifdef __cplusplus
}
#endif

#endif // SERVO_H
