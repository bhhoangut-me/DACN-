#include "state_task.h"
#include "robot_config.h"
#include "jgb37_encoder.h"
#include "jgb37_motor.h"
#include "servo.h"
#include "tctr5000.h"
#include "lyapunov.h"
#include "pid.h"
#include "obstacle_task.h"
#include "web_server.h"

#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "esp_log.h"

static const char *TAG = "STATE_TASK";

volatile bool       isRunning         = false;
volatile bool       isBraking         = false;
volatile uint32_t   runStartMs        = 0;
volatile RobotState currentRobotState = ROBOT_STATE_IDLE;

static SemaphoreHandle_t s_ctrl_mutex = NULL;

static uint32_t get_millis(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

void state_task_lock(void)
{
    if (s_ctrl_mutex != NULL) {
        xSemaphoreTakeRecursive(s_ctrl_mutex, portMAX_DELAY);
    }
}

void state_task_unlock(void)
{
    if (s_ctrl_mutex != NULL) {
        xSemaphoreGiveRecursive(s_ctrl_mutex);
    }
}

void state_task_start_robot(void)
{
    if (isOtaInProgress || isBraking) {
        return;
    }

    // Khóa đồng bộ (~0.4ms tối đa) để Core 1 không đọc/ghi chồng chéo khi đang reset trạng thái
    state_task_lock();

    if (isRunning) {
        state_task_unlock();
        return;
    }

    jgb37_encoder_reset_run();
    pid_reset_for_start();
    lyapunov_reset_run();
    obstacle_task_reset();
    robot_config_clear_log();

    servo_set_angle_float(SERVO_STRAIGHT_DEG);
    jgb37_motor_set_pwm(60);

    // Dùng trực tiếp mảng lineAdc[8] mới nhất do Core 1 đọc liên tục ở 100Hz
    // (TUYỆT ĐỐI không gọi tctr5000_read_all() từ Core 0 để tránh xung đột chân Mux & ADC1)
    robot_config_record_sample(0, 0, 0.0f, lineAdc, currentServoDeg,
                               e2_mm, e3_rad, currentDistMm);

    runStartMs        = get_millis();
    currentRobotState = ROBOT_STATE_LINE_FOLLOWING;
    isRunning         = true; // Bật cờ chạy ở bước cuối cùng sau khi mọi biến đã sẵn sàng

    state_task_unlock();

    ESP_LOGI(TAG, "START Robot: V_thang=%.2fm/s, V_R500=%.2fm/s, V_R800=%.2fm/s, V_cuoi=%.2fm/s",
             targetSpeedMS, r500SpeedMS, r800SpeedMS, endSlowSpeedMS);
}

void state_task_stop_robot(bool instant_precision_brake)
{
    state_task_lock();

    if (!isRunning) {
        // Nếu xe đã dừng hoặc đang trong quá trình phanh từ tác vụ khác -> thoát an toàn, chống phanh kép
        if (!isBraking) {
            jgb37_motor_set_pwm(0);
            servo_set_angle_float(SERVO_STRAIGHT_DEG);
        }
        state_task_unlock();
        return;
    }

    isRunning         = false;
    isBraking         = true;
    currentRobotState = ROBOT_STATE_FINISHED;

    float speed_at_stop = actualSpeedMS;
    uint32_t elapsed_ms = get_millis() - runStartMs;
    uint32_t total_p    = (uint32_t)labs(jgb37_encoder_get_reliable_pulses() - runStartPulses);
    bool branch_left    = selectLeftBranch;

    pid_reset();
    servo_set_angle_float(SERVO_STRAIGHT_DEG);

    // Ghi mẫu cuối cùng ngay tại khoảnh khắc phát hiện hết line (bên trong vùng khóa an toàn)
    robot_config_record_sample(elapsed_ms, total_p, speed_at_stop, lineAdc,
                               currentServoDeg, e2_mm, e3_rad, currentDistMm);

    // Kích phanh ngay lập tức trước khi nhả khóa để Core 1 không thể ghi đè PWM tiến lên
    bool do_plugging = (instant_precision_brake && speed_at_stop > 0.20f);
    if (do_plugging) {
        jgb37_motor_set_pwm(-155);
    } else {
        jgb37_motor_brake_hard();
    }

    int final_samples = logCount;
    state_task_unlock();

    // Thực hiện trễ giữ phanh bên ngoài Mutex để không chặn Web Server hay vòng quét cảm biến
    if (do_plugging) {
        vTaskDelay(pdMS_TO_TICKS(18));
        jgb37_motor_brake_hard();
    }
    vTaskDelay(pdMS_TO_TICKS(180)); // Giữ khóa cứng hai cực động cơ 180ms để đứng yên hoàn toàn tại đích

    jgb37_motor_set_pwm(0);
    isBraking = false;

    ESP_LOGI(TAG, "STOP Robot (Precision=%s): elapsed=%lu ms, totalPulses=%lu, samples=%d, branch=%s",
             instant_precision_brake ? "YES" : "NO",
             (unsigned long)elapsed_ms, (unsigned long)total_p, final_samples,
             branch_left ? "TRAI" : "PHAI");
}

void state_task_toggle_robot(void)
{
    if (isRunning) {
        state_task_stop_robot(false);
    } else {
        state_task_start_robot();
    }
}

float state_task_get_elapsed_sec(void)
{
    if (!isRunning) {
        return 0.0f;
    }
    uint32_t now_ms = get_millis();
    return (float)(now_ms - runStartMs) / 1000.0f;
}

static void state_task_loop(void *arg)
{
    (void)arg;
    TickType_t last_wake_time = xTaskGetTickCount();
    const TickType_t period_ticks = pdMS_TO_TICKS(STATE_LOOP_MS);

    while (1) {
        if (isRunning) {
            uint32_t now_ms         = get_millis();
            uint32_t max_runtime_ms = (uint32_t)(maxRunTimeSec * 1000.0f);

            // Kiểm tra bảo vệ quá thời gian chạy tối đa (10 giây)
            if ((now_ms - runStartMs) >= max_runtime_ms) {
                ESP_LOGW(TAG, "Qua thoi gian chay toi da (%.1fs) -> Dung xe an toan.", maxRunTimeSec);
                state_task_stop_robot(false);
            } else if (forkMaskActive) {
                currentRobotState = ROBOT_STATE_FORK_HANDLING;
            } else {
                currentRobotState = ROBOT_STATE_LINE_FOLLOWING;
            }
        }

        vTaskDelayUntil(&last_wake_time, period_ticks);
    }
}

void state_task_init(void)
{
    if (s_ctrl_mutex == NULL) {
        s_ctrl_mutex = xSemaphoreCreateRecursiveMutex();
    }

    isRunning         = false;
    isBraking         = false;
    currentRobotState = ROBOT_STATE_IDLE;

    xTaskCreatePinnedToCore(
        state_task_loop,
        "state_task",
        4096,
        NULL,
        5,
        NULL,
        0
    );

    ESP_LOGI(TAG, "Da khoi tao state_task (50Hz - 20ms) kem Recursive Mutex tren Core 0.");
}
