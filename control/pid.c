#include "pid.h"
#include "robot_config.h"
#include "jgb37_encoder.h"
#include "jgb37_motor.h"
#include "lyapunov.h"
#include "state_task.h"

#include <math.h>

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

/**
 * @brief Tính hệ số ổn định [0.0 .. 1.0] theo CẢ sai số lệch ngang |e2| VÀ sai số góc hướng |e3|:
 *        - Chỉ tăng tốc thoát cua khi xe thực sự bám êm trên cung tròn (không phải lúc đang lao chéo!)
 *        - |e2| <= 3.5mm & |e3| <= 2.0° -> 1.0; |e2| >= 7.5mm hoặc |e3| >= 4.5° -> 0.0
 */
static float compute_curve_stability(float abs_e2, float abs_e3_rad)
{
    float stab_e2 = 1.0f;
    if (abs_e2 >= 7.5f) {
        stab_e2 = 0.0f;
    } else if (abs_e2 > 3.5f) {
        stab_e2 = (7.5f - abs_e2) / 4.0f;
    }

    float abs_e3_deg = abs_e3_rad * (180.0f / M_PI_F);
    float stab_e3 = 1.0f;
    if (abs_e3_deg >= 4.5f) {
        stab_e3 = 0.0f;
    } else if (abs_e3_deg > 2.0f) {
        stab_e3 = (4.5f - abs_e3_deg) / 2.5f;
    }

    return stab_e2 * stab_e3;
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
    if (!isRunning) {
        return;
    }

    // 1. Chọn vận tốc mục tiêu (m/s) theo từng phân đoạn sa bàn (nguyên lý Slow in, Fast out):
    if (enc_pulses >= ENC_FINAL_SLOWDOWN) {
        // Đoạn 5: Sau 26300 xung -> Giảm tốc về tốc độ chậm chờ bắt điểm kết thúc line (+-5mm)
        activeTargetSpeedMS = endSlowSpeedMS;
    } else if (trackStage == 2) {
        // Đoạn 2: Cua phải R500
        if (!inR500Curve || enc_pulses < ENC_R500_ACCEL_START) {
            // Pha 1 (đang giảm tốc trước cua hoặc đầu cua < 11200): Giữ tốc độ vào cua thấp để bánh lái trước bám chắc
            activeTargetSpeedMS = r500SpeedMS;
        } else {
            // Pha 2 (11200..16700): Đã ôm ổn định cung tròn -> Tăng tốc dần theo tiến độ & độ ổn định |e2|
            float progress  = (float)(enc_pulses - ENC_R500_ACCEL_START)
                            / (float)(ENC_R500_EXIT - ENC_R500_ACCEL_START);
            progress        = clamp_f(progress, 0.0f, 1.0f);
            float stability = compute_curve_stability(abs_e2, fabsf(e3_rad));
            float v_exit    = fmaxf(r500ExitSpeedMS, r500SpeedMS);
            activeTargetSpeedMS = r500SpeedMS + (v_exit - r500SpeedMS) * progress * stability;
        }
    } else if (trackStage == 3) {
        // Đoạn 3: Ngã 3 & Cua chữ S R800
        if (forkMaskActive) {
            // Đang trong vùng che mắt chuyển nhánh Ngã 3 -> Giữ tốc độ an toàn
            activeTargetSpeedMS = fminf(r800SpeedMS, 0.84f);
        } else if (enc_pulses >= ENC_R800_ACCEL_START) {
            // Nửa sau chữ S R800 (20500..22800): Tăng tốc dần thoát cua lao ra đường thẳng cuối
            float progress  = (float)(enc_pulses - ENC_R800_ACCEL_START)
                            / (float)(ENC_R800_END - ENC_R800_ACCEL_START);
            progress        = clamp_f(progress, 0.0f, 1.0f);
            float stability = compute_curve_stability(abs_e2, fabsf(e3_rad));
            float v_exit    = fmaxf(r800ExitSpeedMS, r800SpeedMS);
            activeTargetSpeedMS = r800SpeedMS + (v_exit - r800SpeedMS) * progress * stability;
        } else {
            activeTargetSpeedMS = r800SpeedMS;
        }
    } else {
        // Đoạn 1 (Thẳng đầu) & Đoạn 4 (Thẳng cuối): Chạy tốc độ đường thẳng
        activeTargetSpeedMS = targetSpeedMS;
    }

    // 1B. BẢO VỆ CHỐNG TRƯỢT BÁNH TRƯỚC TRONG CUA (AUTOMATIC CURVE-GRIP SPEED TRIM):
    //     - Khi đang bám tốt (|e2| <= 7mm): KHÔNG giảm tốc, chạy đúng tốc độ đặt.
    //     - Nếu xe bị văng |e2| > 7mm trong R500/R800: hạ dần tốc độ tối đa -28% (sàn 0.58 m/s)
    //       -> giảm lực ly tâm mv^2/R gần 50%, giúp lốp trước bám lại ngay thay vì trượt thẳng ra ngoài!
    if ((trackStage == 2 || trackStage == 3) && (enc_pulses < ENC_FINAL_SLOWDOWN) && (abs_e2 > 7.0f)) {
        float trim_ratio = 0.28f * clamp_f((abs_e2 - 7.0f) / 13.0f, 0.0f, 1.0f);
        float v_base_cur = (trackStage == 2) ? r500SpeedMS : r800SpeedMS;
        float v_grip_cap = fmaxf(v_base_cur * (1.0f - trim_ratio), 0.58f);
        if (activeTargetSpeedMS > v_grip_cap) {
            activeTargetSpeedMS = v_grip_cap;
        }
    }

    // 2. Tạo quỹ đạo tăng tốc mượt (Smooth Ramp):
    //    - Trong cua dùng gia tốc êm CURVE_ACCEL_RAMP_MS2 (0.75 m/s^2) để giữ tải N2 bánh lái trước
    //    - Trên đường thẳng dùng gia tốc mạnh ACCEL_RAMP_MS2 (2.0 m/s^2)
    float accel_ramp = (trackStage == 2 || trackStage == 3) ? CURVE_ACCEL_RAMP_MS2 : ACCEL_RAMP_MS2;
    if (cmdSpeedMS < activeTargetSpeedMS) {
        cmdSpeedMS += accel_ramp * dt;
        if (cmdSpeedMS > activeTargetSpeedMS) {
            cmdSpeedMS = activeTargetSpeedMS;
        }
    } else {
        // Khi cần giảm tốc (vào cua, lệch |e2| lớn hoặc giảm tốc cuối bài) -> Hạ ngay lập tức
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
    motorIntegral  = clamp_f(motorIntegral, -75.0f, 75.0f); // Nới trần Anti-windup (+-75) để tự bù mượt khi sụt áp pin (12.6V -> 10.5V)

    int pwm_out = (int)roundf(pwm_ff + pwm_p + motorIntegral);

    // 6. Hãm trớn chủ động ĐỒNG NHẤT tại điểm chuyển tiếp giảm tốc (không phụ thuộc |e2| để quãng phanh vào R500 luôn y hệt nhau):
    bool entering_r500_fast  = (trackStage == 2) && (enc_pulses < 9800L) && (actualSpeedMS > (r500SpeedMS + 0.10f));
    bool entering_final_fast = (enc_pulses >= ENC_FINAL_SLOWDOWN) && (enc_pulses < 26800L) && (actualSpeedMS > (endSlowSpeedMS + 0.06f));

    if (entering_r500_fast) {
        motorIntegral = 0.0f;
        // Giảm tốc êm hai bậc (thay vì cắt thẳng PWM=0 làm giật đuôi xe ở 2.1m/s!)
        pwm_out       = (actualSpeedMS > (r500SpeedMS + 0.35f)) ? 12 : 28;
    } else if (entering_final_fast) {
        motorIntegral = 0.0f;
        pwm_out       = 10; // Nhả trớn nhanh về endSlowSpeedMS ngay mốc giảm tốc cuối
    }

    // Xuất tối đa dải PWM 8-bit phần cứng (0..255), không giới hạn trần PWM
    if (pwm_out < 0)   pwm_out = 0;
    if (pwm_out > 255) pwm_out = 255;
    jgb37_motor_set_pwm(pwm_out);
}
