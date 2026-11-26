#ifndef STATE_TASK_H
#define STATE_TASK_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ROBOT_STATE_IDLE = 0,       // Đang dừng chờ lệnh START từ Web GUI
    ROBOT_STATE_LINE_FOLLOWING, // Đang chạy bám line đa phân đoạn (AUTO)
    ROBOT_STATE_FORK_HANDLING,  // Đang xử lý che mắt chuyển nhánh tại Ngã 3 chữ Y (AUTO)
    ROBOT_STATE_FINISHED,       // Đã dừng về đích hoặc hết thời gian bảo vệ (AUTO)
    ROBOT_STATE_MANUAL          // Đang ở chế độ điều khiển thủ công như xe RC (MANUAL)
} RobotState;

extern volatile bool       isRunning;
extern volatile uint32_t   runStartMs;
extern volatile RobotState currentRobotState;

// Biến trạng thái chế độ điều khiển thủ công (Manual RC Mode)
extern volatile bool       isManualMode;
extern volatile int        manualPwmCmd;
extern volatile float      manualServoDeg;

/**
 * @brief Khởi tạo máy trạng thái và tạo FreeRTOS task giám sát trạng thái xe
 */
void state_task_init(void);

/**
 * @brief Bắt đầu chạy xe tự động (AUTO) và ghi dữ liệu thực nghiệm 100Hz
 */
void state_task_start_robot(void);

/**
 * @brief Phanh dừng chính xác cao (Active Plugging + Hard Brake 180ms) đảm bảo sai số dừng <= +-5mm
 * @param instant_precision_brake true khi dừng tức khắc tại vạch kết thúc line cuối bài
 */
void state_task_stop_robot(bool instant_precision_brake);

/**
 * @brief Đảo trạng thái chạy/dừng chế độ AUTO từ nút bấm START/STOP trên Web Dashboard
 */
void state_task_toggle_robot(void);

/**
 * @brief Chuyển đổi giữa chế độ AUTO (dò line) và MANUAL (điều khiển tay RC)
 * @param enable_manual true = bật chế độ MANUAL, false = quay về chế độ AUTO (IDLE)
 */
void state_task_set_manual_mode(bool enable_manual);

/**
 * @brief Cập nhật lệnh điều khiển thủ công (PWM động cơ, góc Servo, hoặc phanh cứng)
 * @param pwm Giá trị PWM (-255..255): dương = tiến, âm = lùi, 0 = dừng
 * @param servo_deg Góc lái Servo (45..135 độ; 90 = thẳng, >90 = trái, <90 = phải)
 * @param hard_brake true = phanh cứng tức thời (Active Brake)
 */
void state_task_manual_control(int pwm, float servo_deg, bool hard_brake);

/**
 * @brief Đặt lại bộ đếm xung Encoder về 0 khi đang ở chế độ Manual (hỗ trợ đo mốc sa bàn)
 */
void state_task_manual_reset_encoder(void);

/**
 * @brief Lấy thời gian đã chạy của lượt hiện tại tính bằng giây (s)
 */
float state_task_get_elapsed_sec(void);

#ifdef __cplusplus
}
#endif

#endif // STATE_TASK_H
