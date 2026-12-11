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

#define MANUAL_WATCHDOG_MS  1200UL

volatile bool     isRunning      = false;
volatile uint32_t runStartMs     = 0;
volatile bool     isManualMode   = false;
volatile int      manualPwmCmd   = 0;
volatile float    manualServoDeg = SERVO_STRAIGHT_DEG;

static volatile uint32_t s_manual_last_ms = 0;

static inline uint32_t get_millis(void) { return (uint32_t)(esp_timer_get_time() / 1000ULL); }

static void start_robot(void)
{
    if (isManualMode) return;

    jgb37_encoder_reset_run();
    pid_reset_for_start();
    lyapunov_reset_run();
    obstacle_task_reset();
    robot_config_clear_log();

    isRunning  = true;
    runStartMs = get_millis();

    servo_set_angle_float(SERVO_STRAIGHT_DEG);
    jgb37_motor_set_pwm(60);

    // Ghi mẫu gốc tại t = 0.000s
    tctr5000_read_all();
    robot_config_record_sample(0, 0, actualSpeedMS, lineAdc, currentServoDeg, e2_mm, e3_rad, currentDistMm);

    ESP_LOGI(TAG, "START: V_thang=%.2f | R500=%.2f->%.2f | R800=%.2f->%.2f | Cuoi=%.2f",
             targetSpeedMS, r500SpeedMS, r500ExitSpeedMS, r800SpeedMS, r800ExitSpeedMS, endSlowSpeedMS);
}

void state_task_stop_robot(bool instant_precision_brake)
{
    bool was_running = isRunning;
    isRunning        = false;

    pid_reset();
    servo_set_angle_float(SERVO_STRAIGHT_DEG);

    if (was_running) {
        uint32_t elapsed_ms = get_millis() - runStartMs;
        uint32_t total_p    = (uint32_t)jgb37_encoder_get_reliable_pulses();
        robot_config_record_sample(elapsed_ms, total_p, actualSpeedMS, lineAdc,
                                   currentServoDeg, e2_mm, e3_rad, currentDistMm);

        // Phanh ngược vòng kín theo Encoder X4 (Active Plugging) khi kết thúc vạch đích
        int  brake_ms = 0;
        long brake_p  = 0;
        if (instant_precision_brake && actualSpeedMS > 0.08f) {
            long p_start = encoderPulses;
            long p_prev  = p_start;
            if (labs(p_start) > 100L) {
                long fwd_sgn = (p_start >= 0L) ? 1L : -1L;
                long dp_lim  = (long)ceilf((actualSpeedMS * 5.0f) / (WHEEL_CIRCUM_MM / PULSES_PER_WHEEL_REV)) + 4L;

                jgb37_motor_set_pwm(-195);
                while (brake_ms < 140) {
                    vTaskDelay(pdMS_TO_TICKS(5));
                    brake_ms += 5;
                    long p_now = encoderPulses;
                    long dp    = (p_now - p_prev) * fwd_sgn;
                    p_prev     = p_now;
                    if (dp <= 0L || (brake_ms >= 20 && dp <= 1L) || dp > dp_lim) break;
                }
                brake_p = (p_prev - p_start) * fwd_sgn;
            } else {
                jgb37_motor_set_pwm(-180);
                vTaskDelay(pdMS_TO_TICKS(35));
                brake_ms = 35;
            }
        }
        jgb37_motor_set_pwm(0);

        ESP_LOGI(TAG, "STOP (Prec=%s, brake=%dms/%ldp): t=%lums, enc=%lu, samples=%d, branch=%s",
                 instant_precision_brake ? "YES" : "NO", brake_ms, brake_p,
                 (unsigned long)elapsed_ms, (unsigned long)total_p, logCount,
                 selectLeftBranch ? "TRAI" : "PHAI");
    }

    jgb37_motor_set_pwm(0);
}

void state_task_toggle_robot(void)
{
    if (isManualMode) return;
    if (isRunning) state_task_stop_robot(false);
    else           start_robot();
}

void state_task_set_manual_mode(bool enable_manual)
{
    if (enable_manual && isRunning) state_task_stop_robot(false);

    isManualMode   = enable_manual;
    manualPwmCmd   = 0;
    manualServoDeg = SERVO_STRAIGHT_DEG;
    if (enable_manual) s_manual_last_ms = get_millis();

    jgb37_motor_set_pwm(0);
    servo_set_angle_float(SERVO_STRAIGHT_DEG);
    ESP_LOGI(TAG, "Chuyen che do -> %s", enable_manual ? "MANUAL (RC)" : "AUTO");
}

void state_task_manual_control(int pwm, float servo_deg, bool hard_brake)
{
    if (!isManualMode) return;

    pwm       = clamp_i(pwm, -255, 255);
    servo_deg = clamp_f(servo_deg, SERVO_STRAIGHT_DEG - servoMaxDelta, SERVO_STRAIGHT_DEG + servoMaxDelta);

    s_manual_last_ms = get_millis();
    manualServoDeg   = servo_deg;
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
        ESP_LOGI(TAG, "Da reset xung Encoder ve 0.");
    }
}

float state_task_get_elapsed_sec(void)
{
    return isRunning ? ((float)(get_millis() - runStartMs) / 1000.0f) : 0.0f;
}

static void state_task_loop(void *arg)
{
    (void)arg;
    TickType_t       last_wake = xTaskGetTickCount();
    const TickType_t period    = pdMS_TO_TICKS(STATE_LOOP_MS);

    while (1) {
        uint32_t now_ms = get_millis();

        if (isManualMode) {
            if (manualPwmCmd != 0 && (now_ms - s_manual_last_ms) >= MANUAL_WATCHDOG_MS) {
                manualPwmCmd = 0;
                jgb37_motor_set_pwm(0);
                ESP_LOGW(TAG, "Manual Watchdog (> %lu ms) -> Ngat dong co.", (unsigned long)MANUAL_WATCHDOG_MS);
            }
        } else if (isRunning && (now_ms - runStartMs) >= (uint32_t)(maxRunTimeSec * 1000.0f)) {
            ESP_LOGW(TAG, "Qua thoi gian toi da (%.1fs) -> Dung xe.", maxRunTimeSec);
            state_task_stop_robot(false);
        }

        vTaskDelayUntil(&last_wake, period);
    }
}

void state_task_init(void)
{
    isRunning      = false;
    isManualMode   = false;
    manualPwmCmd   = 0;
    manualServoDeg = SERVO_STRAIGHT_DEG;

    xTaskCreatePinnedToCore(state_task_loop, "state_task", 4096, NULL, 5, NULL, 0);
    ESP_LOGI(TAG, "Da khoi tao state_task (50Hz) tren Core 0.");
}
