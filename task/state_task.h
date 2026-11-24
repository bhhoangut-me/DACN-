#ifndef STATE_TASK_H
#define STATE_TASK_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ROBOT_STATE_IDLE = 0,       // Đang dừng chờ lệnh START từ Web GUI
    ROBOT_STATE_LINE_FOLLOWING, // Đang chạy bám line đa phân đoạn
    ROBOT_STATE_FORK_HANDLING,  // Đang xử lý che mắt chuyển nhánh tại Ngã 3 chữ Y
    ROBOT_STATE_FINISHED        // Đã dừng về đích hoặc hết thời gian bảo vệ
} RobotState;

extern volatile bool       isRunning;
extern volatile bool       isBraking;
extern volatile uint32_t   runStartMs;
extern volatile RobotState currentRobotState;

/**
 * @brief Khóa đồng bộ Recursive Mutex bảo vệ vùng dữ liệu điều khiển giữa Core 0 và Core 1
 */
void state_task_lock(void);

/**
 * @brief Mở khóa đồng bộ Recursive Mutex
 */
void state_task_unlock(void);

/**
 * @brief Khởi tạo máy trạng thái, Mutex đồng bộ và tạo FreeRTOS task giám sát trạng thái xe
 */
void state_task_init(void);

/**
 * @brief Bắt đầu chạy xe (đồng bộ an toàn đa luồng Core 0 / Core 1, không xung đột ADC)
 */
void state_task_start_robot(void);

/**
 * @brief Phanh dừng chính xác cao (Active Plugging + Hard Brake 180ms) đảm bảo sai số dừng <= +-5mm
 * @param instant_precision_brake true khi dừng tức khắc tại vạch kết thúc line cuối bài
 */
void state_task_stop_robot(bool instant_precision_brake);

/**
 * @brief Đảo trạng thái chạy/dừng từ nút bấm START/STOP trên Web Dashboard
 */
void state_task_toggle_robot(void);

/**
 * @brief Lấy thời gian đã chạy của lượt hiện tại tính bằng giây (s)
 */
float state_task_get_elapsed_sec(void);

#ifdef __cplusplus
}
#endif

#endif // STATE_TASK_H
