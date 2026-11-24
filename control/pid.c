#include "pid.h"
#include "robot_config.h"
#include "jgb37_encoder.h"
#include "jgb37_motor.h"
#include "lyapunov.h"
#include "state_task.h"

#include <math.h>
#include "esp_timer.h"

float cmdSpeedMS          = 0.0f;
float activeTargetSpeedMS = 0.0f;
float motorRpmRef         = 0.0f;
float motorIntegral       = 0.0f;

static inline float clamp_f(float val, float min_v, float max_v)
{
    if (val < min_v) return min_v;
    if (val > max_v) return max_v;
    return val;
}

void pid_init(void)
{
    pid_reset();
}

void pid_reset(void)
{
    cmdSpeedMS          = 0.0f;
    activeTargetSpeedMS = targetSpeedMS;
    motorRpmRef         = 0.0f;
    motorIntegral       = 0.0f;
}

void pid_reset_for_start(void)
{
    // Khởi tạo điểm xuất phát của bộ tạo dốc vận tốc ở 0.50 m/s để đề pa mượt
    cmdSpeedMS          = fminf(0.50f, targetSpeedMS);
    activeTargetSpeedMS = targetSpeedMS;
    motorRpmRef         = 0.0f;
    motorIntegral       = 0.0f;
}

void pid_update_motor_speed(float dt, long enc_pulses, float abs_e2)
{
    // Chỉ thêm khóa an toàn đa luồng isBraking, giữ nguyên 100% toán học đã tune trên sa bàn của bản .ino
    if (!isRunning || isBraking) {
        return;
    }

    // 1. Chọn vận tốc mục tiêu (m/s) theo từng phân đoạn sa bàn:
    if (enc_pulses >= ENC_FINAL_SLOWDOWN) {
        activeTargetSpeedMS = endSlowSpeedMS;
    } else if (trackStage == 2) {
        activeTargetSpeedMS = r500SpeedMS;
    } else if (trackStage == 3) {
        activeTargetSpeedMS = forkMaskActive ? fminf(r800SpeedMS, 0.84f) : r800SpeedMS;
    } else {
        activeTargetSpeedMS = targetSpeedMS;
    }

    // 2. Tạo quỹ đạo tăng tốc mượt (Smooth Ramp) chống giật lúc khởi hành và chuyển đoạn:
    if (cmdSpeedMS < activeTargetSpeedMS) {
        cmdSpeedMS += ACCEL_RAMP_MS2 * dt; // Tăng tốc mượt với gia tốc 2.0 m/s^2
        if (cmdSpeedMS > activeTargetSpeedMS) {
            cmdSpeedMS = activeTargetSpeedMS;
        }
    } else {
        cmdSpeedMS = activeTargetSpeedMS;
    }

    // 3. Tính ngược từ vận tốc xe mong muốn (m/s) -> Wheel RPM -> Motor RPM:
    float wheel_rps_ref = (cmdSpeedMS * 1000.0f) / WHEEL_CIRCUM_MM;
    float wheel_rpm_ref = wheel_rps_ref * 60.0f;
    motorRpmRef         = wheel_rpm_ref * GEAR_RATIO_DIFF;

    // 4. Tính Feedforward (FF) dựa trên đặc tính thực nghiệm (1.05 m/s ~ 626.6 RPM ~ 100 PWM):
    float pwm_ff = 10.0f + 0.1436f * motorRpmRef;

    // 5. Tính bộ điều khiển PI với Kp = 0.2089, Ki = 1.4412 trên sai số vòng quay Motor RPM:
    float err_rpm = motorRpmRef - motorRpm;
    float pwm_p   = KP_MOTOR_DEFAULT * err_rpm;

    motorIntegral += KI_MOTOR_DEFAULT * err_rpm * dt;
    motorIntegral  = clamp_f(motorIntegral, -45.0f, 45.0f); // Giữ nguyên giới hạn từ bản .ino

    int pwm_out = (int)roundf(pwm_ff + pwm_p + motorIntegral);

    // 6. Hãm trớn chủ động tại điểm chuyển tiếp giảm tốc (vào R500 và vào vùng giảm tốc cuối):
    bool entering_r500_fast  = (trackStage == 2) && (enc_pulses < 10750L) && (abs_e2 > 4.5f) && (actualSpeedMS > (r500SpeedMS + 0.06f));
    bool entering_final_fast = (enc_pulses >= ENC_FINAL_SLOWDOWN) && (enc_pulses < 26800L) && (actualSpeedMS > (endSlowSpeedMS + 0.06f));

    if (entering_r500_fast) {
        motorIntegral = 0.0f;
        pwm_out       = 20;
    } else if (entering_final_fast) {
        motorIntegral = 0.0f;
        pwm_out       = 10;
    }

    // 7. Giới hạn trần PWM mềm trong 250ms đầu tiên từ lúc START (giữ nguyên 70..115 như bản .ino):
    uint32_t now_ms     = (uint32_t)(esp_timer_get_time() / 1000ULL);
    uint32_t elapsed_ms = now_ms - runStartMs;
    if (elapsed_ms < 250U) {
        int startup_max_pwm = 70 + (int)(45.0f * ((float)elapsed_ms / 250.0f));
        if (pwm_out > startup_max_pwm) {
            pwm_out = startup_max_pwm;
        }
    }

    // Giữ nguyên trần 175 đã được thực nghiệm khớp với toàn bộ mốc xung cua R500 & Ngã 3
    if (pwm_out < 0)   pwm_out = 0;
    if (pwm_out > 175) pwm_out = 175;
    jgb37_motor_set_pwm(pwm_out);
}
