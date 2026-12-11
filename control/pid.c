#include "pid.h"
#include "robot_config.h"
#include "jgb37_encoder.h"
#include "jgb37_motor.h"
#include "lyapunov.h"
#include "state_task.h"

#include <math.h>

float cmdSpeedMS  = 0.0f;
float motorRpmRef = 0.0f;

static float s_motor_integral = 0.0f;

// Hệ số ổn định [0..1] theo |e2| và |e3| (chỉ tăng tốc thoát cua khi bám êm)
static float compute_curve_stability(float abs_e2, float abs_e3_rad)
{
    float s2 = clamp_f((7.5f - abs_e2) / 4.0f, 0.0f, 1.0f);
    float s3 = clamp_f((4.5f - abs_e3_rad * RAD_TO_DEG_F) / 2.5f, 0.0f, 1.0f);
    return s2 * s3;
}

static float select_stage_speed(long enc_pulses, float abs_e2)
{
    if (trackStage == 5 || (!forkAlreadyPassed && enc_pulses >= ENC_FINAL_SLOWDOWN)) {
        bool in_crawl = forkAlreadyPassed
                        ? ((distanceMm - forkDetectedAtMm) >= FINAL_CRAWL_AFTER_FORK_MM)
                        : (enc_pulses >= ENC_FINAL_CRAWL);
        return in_crawl ? fminf(endSlowSpeedMS, endCrawlSpeedMS) : endSlowSpeedMS;
    }

    if (trackStage == 2) {
        if (!inR500Curve || enc_pulses < 10800L) {
            return fminf(r500SpeedMS, r500EntrySpeedMS);
        }
        if (enc_pulses < ENC_R500_ACCEL_START) {
            return r500SpeedMS;
        }
        float prog = clamp_f((float)(enc_pulses - ENC_R500_ACCEL_START) /
                             (float)(ENC_R500_EXIT - ENC_R500_ACCEL_START), 0.0f, 1.0f);
        float stab = compute_curve_stability(abs_e2, fabsf(e3_rad));
        return r500SpeedMS + (fmaxf(r500ExitSpeedMS, r500SpeedMS) - r500SpeedMS) * prog * stab;
    }

    if (trackStage == 3) {
        float df = forkAlreadyPassed
                   ? (distanceMm - forkDetectedAtMm)
                   : ((float)(enc_pulses - ENC_FORK_DETECT_NOMINAL) * mmPerPulse);
        if (forkMaskActive) {
            return fminf(r800SpeedMS, 0.66f);
        }
        if ((endSlowSpeedMS > r800SpeedMS) &&
            (forkAlreadyPassed ? (df >= 1100.0f) : (enc_pulses >= ENC_R800_ACCEL_START))) {
            float prog = forkAlreadyPassed
                         ? clamp_f((df - 1100.0f) / (R800_END_AFTER_FORK_MM - 1100.0f), 0.0f, 1.0f)
                         : clamp_f((float)(enc_pulses - ENC_R800_ACCEL_START) /
                                   (float)(ENC_R800_END - ENC_R800_ACCEL_START), 0.0f, 1.0f);
            float stab = compute_curve_stability(abs_e2, fabsf(e3_rad));
            return r800SpeedMS + (fmaxf(r800ExitSpeedMS, r800SpeedMS) - r800SpeedMS) * prog * stab;
        }
        if (forkAlreadyPassed && (df >= 1140.0f) && (endSlowSpeedMS < r800SpeedMS)) {
            float r = clamp_f((df - 1140.0f) / (R800_END_AFTER_FORK_MM - 1140.0f), 0.0f, 1.0f);
            return r800SpeedMS + (endSlowSpeedMS - r800SpeedMS) * r;
        }
        return r800SpeedMS;
    }

    return (trackStage == 4) ? endSlowSpeedMS : targetSpeedMS;
}

void pid_reset(void)
{
    cmdSpeedMS       = 0.0f;
    motorRpmRef      = 0.0f;
    s_motor_integral = 0.0f;
}

void pid_reset_for_start(void)
{
    cmdSpeedMS       = fminf(0.50f, targetSpeedMS); // Đề pa mượt từ 0.50 m/s
    motorRpmRef      = 0.0f;
    s_motor_integral = 0.0f;
}

void pid_update_motor_speed(float dt, long enc_pulses, float abs_e2)
{
    if (!isRunning) return;

    // 1. Chọn vận tốc mục tiêu theo phân đoạn + tự ghìm nhẹ khi trượt cua > 6mm
    float target_v = select_stage_speed(enc_pulses, abs_e2);
    if ((trackStage == 2 || trackStage == 3) && (abs_e2 > 6.0f)) {
        float trim_ratio = 0.26f * clamp_f((abs_e2 - 6.0f) / 7.0f, 0.0f, 1.0f);
        float v_base     = (trackStage == 2) ? r500SpeedMS : r800SpeedMS;
        float v_cap      = fmaxf(v_base * (1.0f - trim_ratio), 0.60f);
        if (target_v > v_cap) target_v = v_cap;
    }

    // 2. Tạo dốc tăng tốc mượt (giảm tốc hạ ngay lập tức)
    float ramp = (trackStage == 2 || trackStage == 3) ? curveAccelMS2 : straightAccelMS2;
    cmdSpeedMS = (cmdSpeedMS < target_v) ? fminf(cmdSpeedMS + ramp * dt, target_v) : target_v;

    // 3. Bộ điều khiển PI + Feedforward theo vòng quay Motor RPM
    motorRpmRef = ((cmdSpeedMS * 1000.0f) / WHEEL_CIRCUM_MM) * 60.0f * GEAR_RATIO_DIFF;
    float pwm_ff  = 10.0f + 0.1436f * motorRpmRef;
    float err_rpm = motorRpmRef - motorRpm;
    float pwm_p   = KP_MOTOR_DEFAULT * err_rpm;

    s_motor_integral = clamp_f(s_motor_integral + KI_MOTOR_DEFAULT * err_rpm * dt, -75.0f, 75.0f);

    // 4. Chống tràn tích phân PI tại cửa R500 & Ngã 3
    float v_r500_entry = fminf(r500SpeedMS, r500EntrySpeedMS);
    if ((trackStage == 2) && (!inR500Curve || enc_pulses < 10800L)) {
        if ((actualSpeedMS > v_r500_entry) && (s_motor_integral > 0.0f)) s_motor_integral = 0.0f;
        else if (s_motor_integral > 12.0f)                             s_motor_integral = 12.0f;
    }
    if ((trackStage == 3) && forkMaskActive) {
        if ((actualSpeedMS > target_v) && (s_motor_integral > 0.0f)) s_motor_integral = 0.0f;
        else if (s_motor_integral > 10.0f)                           s_motor_integral = 10.0f;
    }

    int pwm_out = (int)roundf(pwm_ff + pwm_p + s_motor_integral);

    // 5. Hãm trớn chủ động khi vượt tốc lớn (bàn giao êm cho PI khi sát mục tiêu)
    bool r500_fast  = (trackStage == 2) && (!inR500Curve || enc_pulses < 10600L) &&
                      (actualSpeedMS > (v_r500_entry + 0.14f));
    bool fork_fast  = (trackStage == 3) && forkMaskActive &&
                      (actualSpeedMS > (target_v + 0.12f));
    bool final_fast = (trackStage == 4 || trackStage == 5 ||
                       (!forkAlreadyPassed && enc_pulses >= ENC_FINAL_SLOWDOWN)) &&
                      (actualSpeedMS > (target_v + 0.10f));

    if (r500_fast) {
        s_motor_integral = 0.0f;
        pwm_out = (actualSpeedMS > (v_r500_entry + 0.30f)) ? 8 : 16;
    } else if (fork_fast) {
        s_motor_integral = 0.0f;
        pwm_out = 10;
    } else if (final_fast) {
        s_motor_integral = 0.0f;
        pwm_out = 0;
    }

    jgb37_motor_set_pwm(clamp_i(pwm_out, 0, 255));
}
