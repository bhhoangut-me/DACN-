#include "control_task.h"
#include "robot_config.h"
#include "jgb37_encoder.h"
#include "tctr5000.h"
#include "servo.h"
#include "lyapunov.h"
#include "obstacle_task.h"
#include "state_task.h"
#include "web_server.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_log.h"

static const char *TAG = "CONTROL_TASK";

static void control_task_loop(void *arg)
{
    (void)arg;
    TickType_t last_wake_time = xTaskGetTickCount();
    const TickType_t period_ticks = pdMS_TO_TICKS(CONTROL_LOOP_MS);

    int64_t last_control_us = esp_timer_get_time();

    while (1) {
        // Khi đang nạp firmware OTA, tạm nhường CPU trên Core 1 để ghi Flash mượt và không bị xung đột
        if (isOtaInProgress) {
            vTaskDelay(pdMS_TO_TICKS(50));
            last_wake_time  = xTaskGetTickCount();
            last_control_us = esp_timer_get_time();
            continue;
        }

        int64_t now_us = esp_timer_get_time();
        float dt = (float)(now_us - last_control_us) / 1000000.0f;
        if (dt <= 0.001f || dt > 0.1f) {
            dt = (float)CONTROL_LOOP_MS / 1000.0f;
        }
        last_control_us = now_us;

        // 1. Đọc xung Encoder (x4, đếm lên) và tính tốc độ thực tế của xe (m/s) & Motor RPM
        long total_pulses = jgb37_encoder_update(dt);

        // 2. Đọc 8 mắt cảm biến TCRT5000 & tính sai số (chỉ xuất lệnh Auto khi không ở chế độ Manual)
        tctr5000_read_all();

        if (isManualMode) {
            // Chế độ MANUAL: chỉ cập nhật preview e2/e3 để theo dõi cảm biến, không ghi đè Motor/Servo
            bool dummy_stop = false;
            bool dummy_brake = false;
            lyapunov_update_controller(dt, total_pulses, false, selectLeftBranch,
                                       &dummy_stop, &dummy_brake);
        } else {
            bool should_stop   = false;
            bool instant_brake = false;
            lyapunov_update_controller(dt, total_pulses, isRunning, selectLeftBranch,
                                       &should_stop, &instant_brake);

            if (should_stop && isRunning) {
                state_task_stop_robot(instant_brake);
            }

            // 3. Ghi mẫu dữ liệu (kèm cột Dist_mm ở cuối) vào RAM mỗi 10ms (100Hz)
            if (isRunning) {
                uint32_t now_ms     = (uint32_t)(now_us / 1000ULL);
                uint32_t elapsed_ms = now_ms - runStartMs;
                robot_config_record_sample(elapsed_ms,
                                           (uint32_t)total_pulses,
                                           actualSpeedMS,
                                           lineAdc,
                                           currentServoDeg,
                                           e2_mm,
                                           e3_rad,
                                           currentDistMm);
            }
        }

        vTaskDelayUntil(&last_wake_time, period_ticks);
    }
}

void control_task_init(void)
{
    xTaskCreatePinnedToCore(
        control_task_loop,
        "control_task",
        6144,
        NULL,
        10, // Độ ưu tiên cao trên Core 1 để đảm bảo chu kỳ lấy mẫu 10ms chính xác tuyệt đối
        NULL,
        1
    );

    ESP_LOGI(TAG, "Da khoi tao control_task (100Hz - 10ms) tren Core 1.");
}
