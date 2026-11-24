#ifndef VL53L0X_H
#define VL53L0X_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53L0X_I2C_ADDR                    0x29
#define VL53L0X_HIGH_SPEED_BUDGET_US        20000U  // Timing budget 20ms (50Hz High-Speed Mode)

/**
 * @brief Khởi tạo bus I2C (SDA=16, SCL=4, 400kHz) và cảm biến VL53L0X theo chuẩn đầy đủ ST/Pololu:
 *        DataInit -> SPAD Calibration -> Default Tuning -> VHV/Phase Ref Calibration -> Timing Budget 20ms (50Hz)
 * @return ESP_OK nếu khởi tạo & hiệu chuẩn thành công, ESP_FAIL nếu không kết nối hoặc lỗi I2C
 */
esp_err_t vl53l0x_init(void);

/**
 * @brief Kiểm tra cảm biến VL53L0X có đang kết nối và đã hiệu chuẩn thành công hay không
 */
bool vl53l0x_is_online(void);

/**
 * @brief Đọc khoảng cách chế độ Continuous High-Speed 50Hz (tương đương Adafruit_VL53L0X)
 *        Tự động cộng offset +56mm (TOF_OFFSET_MM). Trả về 9999 nếu ngoài vùng đo.
 * @param out_distance_mm Con trỏ nhận khoảng cách sau cộng offset (mm)
 * @return true nếu mẫu đo hợp lệ (RangeStatus != 4 && 15 < raw < 8000), false nếu out-of-range
 */
bool vl53l0x_read_distance_mm(uint16_t *out_distance_mm);

#ifdef __cplusplus
}
#endif

#endif // VL53L0X_H
