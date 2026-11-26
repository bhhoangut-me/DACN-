#ifndef VL53L0X_H
#define VL53L0X_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53L0X_I2C_ADDR                    0x29

// Các thanh ghi cốt lõi của cảm biến Time-of-Flight VL53L0X
#define VL53L0X_REG_SYSRANGE_START          0x00
#define VL53L0X_REG_RESULT_INTERRUPT_STATUS 0x13
#define VL53L0X_REG_RESULT_RANGE_STATUS     0x14
#define VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR  0x0B
#define VL53L0X_REG_IDENTIFICATION_MODEL_ID 0xC0

// Cấu trúc dữ liệu chi tiết cho 1 khung hình đo VL53L0X (phục vụ lọc 2 tầng & chẩn đoán)
typedef struct {
    uint16_t raw_mm;            // Khoảng cách thô từ chip trước khi cộng offset (mm)
    uint16_t cal_mm;            // Khoảng cách sau hiệu chuẩn TOF_OFFSET_MM (9999 nếu không hợp lệ)
    uint16_t signal_rate_raw;   // Cường độ phản xạ 9.7 fixed-point MCPS (128 = 1.00 MCPS)
    uint8_t  status;            // Hardware device_range_status (11=Valid, 6=Sigma, 7=Signal, 9=Phase)
    bool     valid;             // true nếu mẫu vượt qua bộ lọc phần cứng
} vl53l0x_sample_t;

/**
 * @brief Khởi tạo bus I2C (SDA=16, SCL=4, 400kHz) và cảm biến VL53L0X chế độ Short-Range High-Speed 50Hz
 * @return ESP_OK nếu tìm thấy và cấu hình thành công, ESP_FAIL nếu không kết nối
 */
esp_err_t vl53l0x_init(void);

/**
 * @brief Kiểm tra cảm biến VL53L0X có đang kết nối trên bus I2C hay không
 */
bool vl53l0x_is_online(void);

/**
 * @brief Xóa cờ ngắt mẫu cũ khi vừa bước vào cửa sổ quét vật cản để tránh đọc dữ liệu tồn dư
 */
void vl53l0x_flush_sample(void);

/**
 * @brief Đọc đầy đủ 1 khung hình mới từ VL53L0X (gồm raw_mm, cal_mm, status, signal_rate_raw)
 * @param out_sample Con trỏ nhận cấu trúc mẫu đo mới nhất
 * @return true nếu nhận được khung hình MỚI (chưa chắc valid), false nếu lỗi I2C hoặc timeout
 */
bool vl53l0x_read_sample(vl53l0x_sample_t *out_sample);

/**
 * @brief Đọc 1 phép đo khoảng cách mới nhất từ chế độ đo liên tục 50Hz (đã cộng TOF_OFFSET_MM)
 * @param out_distance_mm Con trỏ nhận khoảng cách sau hiệu chuẩn (9999 nếu out-of-range / timeout)
 * @return true nếu có mẫu MỚI hợp lệ và trong vùng đo hữu ích, false nếu ngoài vùng đo hoặc quá thời gian
 */
bool vl53l0x_read_distance_mm(uint16_t *out_distance_mm);

#ifdef __cplusplus
}
#endif

#endif // VL53L0X_H
