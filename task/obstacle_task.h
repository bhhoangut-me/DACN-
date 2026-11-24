#ifndef OBSTACLE_TASK_H
#define OBSTACLE_TASK_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

extern volatile bool     tofHwReady;
extern volatile bool     tofActiveInStage1; // True khi ở đoạn thẳng 1, False ngay khi vào R500
extern volatile uint16_t currentDistMm;     // Giá trị khoảng cách hiện tại (+56mm; 9999=OOR; 0=Đã tắt)
extern volatile int      obsHitCount;       // Số mẫu hợp lệ < obsThresMm trên đoạn thẳng đầu
extern volatile bool     selectLeftBranch;  // false = Rẽ PHẢI (Line Dưới), true = Rẽ TRÁI (Line Trên)

/**
 * @brief Khởi tạo cảm biến VL53L0X (SDA=16, SCL=4) và tạo FreeRTOS task 50Hz trên Core 0
 */
void obstacle_task_init(void);

/**
 * @brief Đặt lại cờ phát hiện vật cản và áp dụng chế độ chọn nhánh hiện tại khi bắt đầu chạy (START)
 */
void obstacle_task_reset(void);

/**
 * @brief Thay đổi chế độ chọn nhánh cho lượt chạy (0: Tự động VL53L0X, 1: Cố định Line Dưới/Phải, 2: Cố định Line Trên/Trái)
 */
void obstacle_task_set_branch_mode(int mode);

/**
 * @brief Kiểm tra cờ chọn nhánh Trái (Line Trên) tại Ngã 3
 */
bool obstacle_is_near_branch_blocked(void);

/**
 * @brief Lấy khoảng cách hiện tại (mm)
 */
uint16_t obstacle_get_distance_mm(void);

#ifdef __cplusplus
}
#endif

#endif // OBSTACLE_TASK_H
