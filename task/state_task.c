#include "state_task.h"
#include "robot_config.h"
#include "jgb37_encoder.h"
#include "jgb37_motor.h"
#include "servo.h"
#include "tctr5000.h"
#include "lyapunov.h"
#include "pid.h"
#include "obstacle_task.h"

#include <stdlib.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_log.h"

static const char *TAG = "STATE_TASK";

#define MANUAL_WATCHDOG_MS      1200UL  // Tự ngắt động cơ nếu mất tín hiệu giữ phím quá 1.2s

volatile bool       isRunning         = false;
volatile uint32_t   runStartMs        = 0;
volatile RobotState currentRobotState = ROBOT_STATE_IDLE;

volatile bool       isManualMode      = false;
volatile int        manualPwmCmd      = 0;
volatile float      manualServoDeg    = SERVO_STRAIGHT_DEG;
static volatile uint32_t s_manual_last_cmd_ms = 0;

static uint32_t get_millis(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

void state_task_start_robot(void)
{
    if (isManualMode) {
        // Không cho phép chạy AUTO khi đang ở chế độ MANUAL
        return;
    }

    jgb37_encoder_reset_run();
    pid_reset_for_start();
    lyapunov_reset_run();
    obstacle_task_reset();
    robot_config_clear_log();

    isRunning         = true;
    runStartMs        = get_millis();
    currentRobotState = ROBOT_STATE_LINE_FOLLOWING;

    servo_set_angle_float(SERVO_STRAIGHT_DEG);
    jgb37_motor_set_pwm(60);

    // Ghi mẫu gốc tại t = 0.000s
    tctr5000_read_all();
    robot_config_record_sample(0, 0, actualSpeedMS, lineAdc, currentServoDeg,
                               e2_mm, e3_rad, currentDistMm);

    ESP_LOGI(TAG, "START Robot: V_thang=%.2fm/s, V_R500=%.2f->%.2fm/s, V_R800=%.2f->%.2fm/s, V_cuoi=%.2fm/s",
             targetSpeedMS, r500SpeedMS, r500ExitSpeedMS, r800SpeedMS, r800ExitSpeedMS, endSlowSpeedMS);
}

void state_task_stop_robot(bool instant_precision_brake)
{
    bool was_running  = isRunning;
    isRunning         = false;
    currentRobotState = isManualMode ? ROBOT_STATE_MANUAL : ROBOT_STATE_FINISHED;

    pid_reset();
    servo_set_angle_float(SERVO_STRAIGHT_DEG);

    if (was_running) {
        // Ghi mẫu ngay tại khoảnh khắc phát hiện hết line
        uint32_t elapsed_ms = get_millis() - runStartMs;
        uint32_t total_p    = (uint32_t)labs(jgb37_encoder_get_reliable_pulses() - runStartPulses);
        robot_config_record_sample(elapsed_ms, total_p, actualSpeedMS, lineAdc,
                                   currentServoDeg, e2_mm, e3_rad, currentDistMm);

        // Nếu dừng ở vạch kết thúc line: kích xung ngược tỉ lệ theo tốc độ thực tế (bù sụt áp pin & đổi V_cuoi) rồi khóa cứng cầu H
        if (instant_precision_brake && actualSpeedMS > 0.15f) {
            int plug_ms = (int)roundf((actualSpeedMS / 0.50f) * 18.0f);
            if (plug_ms < 10) plug_ms = 10;
            if (plug_ms > 28) plug_ms = 28;
            jgb37_motor_set_pwm(-155);
            vTaskDelay(pdMS_TO_TICKS(plug_ms));
        }
        jgb37_motor_brake_hard();
        vTaskDelay(pdMS_TO_TICKS(180)); // Giữ khóa cứng hai cực động cơ 180ms để đứng yên hoàn toàn tại đích

        ESP_LOGI(TAG, "STOP Robot (Precision=%s): elapsed=%lu ms, totalPulses=%lu, samples=%d, branch=%s",
                 instant_precision_brake ? "YES" : "NO",
                 (unsigned long)elapsed_ms, (unsigned long)total_p, logCount,
                 selectLeftBranch ? "TRAI" : "PHAI");
    }

    jgb37_motor_set_pwm(0);
}

void state_task_toggle_robot(void)
{
    if (isManualMode) {
        return;
    }

    if (isRunning) {
        state_task_stop_robot(false);
    } else {
        state_task_start_robot();
    }
}

void state_task_set_manual_mode(bool enable_manual)
{
    if (enable_manual) {
        if (isRunning) {
            state_task_stop_robot(false);
        }
        isManualMode         = true;
        manualPwmCmd         = 0;
        manualServoDeg       = SERVO_STRAIGHT_DEG;
        s_manual_last_cmd_ms = get_millis();
        currentRobotState    = ROBOT_STATE_MANUAL;

        jgb37_motor_set_pwm(0);
        servo_set_angle_float(SERVO_STRAIGHT_DEG);
        ESP_LOGI(TAG, "Da chuyen sang che do MANUAL (Dieu khien tay RC).");
    } else {
        isManualMode         = false;
        manualPwmCmd         = 0;
        manualServoDeg       = SERVO_STRAIGHT_DEG;
        currentRobotState    = ROBOT_STATE_IDLE;

        jgb37_motor_set_pwm(0);
        servo_set_angle_float(SERVO_STRAIGHT_DEG);
        ESP_LOGI(TAG, "Da chuyen ve che do AUTO (Do line tu dong).");
    }
}

void state_task_manual_control(int pwm, float servo_deg, bool hard_brake)
{
    if (!isManualMode) {
        return;
    }

    if (pwm > 255)  pwm = 255;
    if (pwm < -255) pwm = -255;

    float min_deg = SERVO_STRAIGHT_DEG - servoMaxDelta;
    float max_deg = SERVO_STRAIGHT_DEG + servoMaxDelta;
    if (servo_deg < min_deg) servo_deg = min_deg;
    if (servo_deg > max_deg) servo_deg = max_deg;

    s_manual_last_cmd_ms = get_millis();
    manualServoDeg       = servo_deg;
    servo_set_angle_float(servo_deg);

    if (hard_brake) {
        manualPwmCmd = 0;
        jgb37_motor_brake_hard();
    } else {
        manualPwmCmd = pwm;
        jgb37_motor_set_pwm(pwm);
    }
}

void state_task_manual_reset_encoder(void)
{
    if (!isRunning) {
        jgb37_encoder_reset_run();
        ESP_LOGI(TAG, "Da reset xung Encoder & quang duong ve 0.");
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
        uint32_t now_ms = get_millis();

        if (isManualMode) {
            currentRobotState = ROBOT_STATE_MANUAL;
            // Watchdog an toàn cho chế độ Manual: mất kết nối/không nhận giữ phím > 1.2s -> tự ngắt motor
            if (manualPwmCmd != 0 && (now_ms - s_manual_last_cmd_ms) >= MANUAL_WATCHDOG_MS) {
                manualPwmCmd = 0;
                jgb37_motor_set_pwm(0);
                ESP_LOGW(TAG, "Manual Watchdog: Mat tin hieu giu phim > %lu ms -> Tu dung dong co.",
                         (unsigned long)MANUAL_WATCHDOG_MS);
            }
        } else if (isRunning) {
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
    isRunning         = false;
    isManualMode      = false;
    manualPwmCmd      = 0;
    manualServoDeg    = SERVO_STRAIGHT_DEG;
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

    ESP_LOGI(TAG, "Da khoi tao state_task (50Hz - 20ms) tren Core 0.");
}
