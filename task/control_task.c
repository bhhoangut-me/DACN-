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
        // Khi đang nạp firmware OTA hoặc đang giữ phanh dừng xe, nhường CPU sạch sẽ và đồng bộ lại mốc thời gian
        if (isOtaInProgress || isBraking) {
            vTaskDelay(pdMS_TO_TICKS(20));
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

        bool should_stop   = false;
        bool instant_brake = false;

        // Khóa đồng bộ vùng tính toán (~0.4ms) để chống Race Condition với lệnh START/STOP/SET từ Core 0
        state_task_lock();

        // 1. Đọc xung Encoder (x4, đếm lên) và tính tốc độ thực tế của xe (m/s) & Motor RPM
        long total_pulses = jgb37_encoder_update(dt);

        // 2. Chỉ duy nhất Core 1 đọc 8 mắt cảm biến TCRT5000 qua HEF4051B (không bao giờ xung đột ADC)
        tctr5000_read_all();

        bool running_now = isRunning && !isBraking;
        lyapunov_update_controller(dt, total_pulses, running_now, selectLeftBranch,
                                   &should_stop, &instant_brake);

        // 3. Ghi mẫu dữ liệu (kèm cột Dist_mm ở cuối) vào RAM mỗi 10ms (100Hz) nếu xe vẫn đang chạy
        if (running_now && !should_stop) {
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

        state_task_unlock();

        // Thực hiện quy trình phanh dừng bên ngoài vùng khóa và đồng bộ lại bộ đếm nhịp 10ms
        if (should_stop && running_now) {
            state_task_stop_robot(instant_brake);
            last_wake_time  = xTaskGetTickCount();
            last_control_us = esp_timer_get_time();
            continue;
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
