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
    TickType_t       last_wake = xTaskGetTickCount();
    const TickType_t period    = pdMS_TO_TICKS(CONTROL_LOOP_MS);
    int64_t          last_us   = esp_timer_get_time();

    while (1) {
        if (isOtaInProgress) {
            vTaskDelay(pdMS_TO_TICKS(50));
            last_wake = xTaskGetTickCount();
            last_us   = esp_timer_get_time();
            continue;
        }

        int64_t now_us = esp_timer_get_time();
        float   dt     = (float)(now_us - last_us) / 1000000.0f;
        if (dt <= 0.001f || dt > 0.1f) dt = (float)CONTROL_LOOP_MS / 1000.0f;
        last_us = now_us;

        long total_pulses = jgb37_encoder_update(dt);
        tctr5000_read_all();

        bool run_auto      = !isManualMode && isRunning;
        bool should_stop   = false;
        bool instant_brake = false;
        lyapunov_update_controller(dt, total_pulses, run_auto, selectLeftBranch,
                                   &should_stop, &instant_brake);

        if (should_stop && run_auto) {
            state_task_stop_robot(instant_brake);
        }

        if (!isManualMode && isRunning) {
            uint32_t elapsed_ms = (uint32_t)(now_us / 1000ULL) - runStartMs;
            robot_config_record_sample(elapsed_ms, (uint32_t)total_pulses, actualSpeedMS,
                                       lineAdc, currentServoDeg, e2_mm, e3_rad, currentDistMm);
        }

        vTaskDelayUntil(&last_wake, period);
    }
}

void control_task_init(void)
{
    xTaskCreatePinnedToCore(control_task_loop, "control_task", 6144, NULL, 10, NULL, 1);
    ESP_LOGI(TAG, "Da khoi tao control_task (100Hz) tren Core 1.");
}
