#ifndef TCTR5000_H
#define TCTR5000_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// Mảng lưu giá trị ADC thô (0..4095) và giá trị chuẩn hóa [0..1000] của 8 mắt TCRT5000
extern int   lineAdc[8];
extern float normSensor[8];

/**
 * @brief Khởi tạo ADC1 Channel 0 (GPIO 36) và bộ chọn kênh Multiplexer HEF4051B
 */
void tctr5000_init(void);

/**
 * @brief Quét tuần tự 8 mắt cảm biến TCRT5000 qua IC HEF4051B và chuẩn hóa về thang [0..1000]
 */
void tctr5000_read_all(void);

/**
 * @brief Phân tích nhanh 8 mắt cảm biến (ADC lớn nhất, tổng mắt đen, số mắt giữa M3..M6 đen)
 */
void tctr5000_analyze(int *out_max_raw_adc, int *out_high_count, int *out_center4_high_count);

#ifdef __cplusplus
}
#endif

#endif // TCTR5000_H
