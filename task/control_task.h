#ifndef CONTROL_TASK_H
#define CONTROL_TASK_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Khởi tạo và chạy vòng lặp điều khiển chính ở tần số lấy mẫu 100Hz (chu kỳ 10ms) trên Core 1
 */
void control_task_init(void);

#ifdef __cplusplus
}
#endif

#endif // CONTROL_TASK_H
