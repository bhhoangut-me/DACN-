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
    if (trackStage == 5 || (!forkAlreadyPassed && enc_pulses >= ENC_FINAL_SLOWDOWN)) {
        // Đoạn 5 (vùng rà đích): ~35..38cm cuối hạ xuống rà siêu êm <= endCrawlSpeedMS (0.26 m/s)
        bool in_crawl = forkAlreadyPassed
                        ? ((distanceMm - forkDetectedAtMm) >= FINAL_CRAWL_AFTER_FORK_MM)
                        : (enc_pulses >= ENC_FINAL_CRAWL);
        activeTargetSpeedMS = in_crawl ? fminf(endSlowSpeedMS, endCrawlSpeedMS) : endSlowSpeedMS;
    } else if (trackStage == 2) {
        // Đoạn 2: Cua phải R500 (hạ nhẹ riêng ~20cm cửa cua xuống <= r500EntrySpeedMS, giữa cua chạy đủ r500SpeedMS)
        if (!inR500Curve || enc_pulses < 10800L) {
            // Pha cửa cua (< 10800): Chạy tốc độ cửa cua r500EntrySpeedMS (0.76 m/s, chỉnh trên Web)
            activeTargetSpeedMS = fminf(r500SpeedMS, r500EntrySpeedMS);
        } else if (enc_pulses < ENC_R500_ACCEL_START) {
            // Pha giữa cung tròn (10800..15600): Chạy đủ tốc độ đặt r500SpeedMS (0.85 m/s, chỉnh tự do trên Web)
            activeTargetSpeedMS = r500SpeedMS;
        } else {
            // Pha thoát cua (15600..16450): Tăng tốc dần theo tiến độ & độ ổn định |e2|, |e3|
            float progress  = (float)(enc_pulses - ENC_R500_ACCEL_START)
                            / (float)(ENC_R500_EXIT - ENC_R500_ACCEL_START);
            progress        = clamp_f(progress, 0.0f, 1.0f);
            float stability = compute_curve_stability(abs_e2, fabsf(e3_rad));
            float v_exit    = fmaxf(r500ExitSpeedMS, r500SpeedMS);
            activeTargetSpeedMS = r500SpeedMS + (v_exit - r500SpeedMS) * progress * stability;
        }
    } else if (trackStage == 3) {
        // Đoạn 3: Ngã 3 & Cua chữ S R800 (định vị theo khoảng cách thực df từ Ngã 3)
        float df = forkAlreadyPassed
                   ? (distanceMm - forkDetectedAtMm)
                   : ((float)(enc_pulses - ENC_FORK_DETECT_NOMINAL) * mmPerPulse);
        if (forkMaskActive) {
            // Vùng che mắt chuyển nhánh Ngã 3 (240mm) -> Giữ <= 0.66 m/s kết hợp vào lái tức thì >=35° để đỉnh < 12mm!
            activeTargetSpeedMS = fminf(r800SpeedMS, 0.66f);
        } else if ((endSlowSpeedMS > r800SpeedMS) &&
                   (forkAlreadyPassed ? (df >= 1100.0f) : (enc_pulses >= ENC_R800_ACCEL_START))) {
            // Chỉ tăng tốc thoát R800 nếu người dùng cài V_cuối > V_R800 trên Web
            float progress  = forkAlreadyPassed
                              ? clamp_f((df - 1100.0f) / (R800_END_AFTER_FORK_MM - 1100.0f), 0.0f, 1.0f)
                              : clamp_f((float)(enc_pulses - ENC_R800_ACCEL_START) / (float)(ENC_R800_END - ENC_R800_ACCEL_START), 0.0f, 1.0f);
            float stability = compute_curve_stability(abs_e2, fabsf(e3_rad));
            float v_exit    = fmaxf(r800ExitSpeedMS, r800SpeedMS);
            activeTargetSpeedMS = r800SpeedMS + (v_exit - r800SpeedMS) * progress * stability;
        } else if (forkAlreadyPassed && (df >= 1140.0f) && (endSlowSpeedMS < r800SpeedMS)) {
            // 320mm cuối từ thoát Arc 2 qua cua nhập thẳng Arc 3 (1140..1460mm): giảm dần mượt về V_cuối (0.50 m/s)
            // -> vào cua nhập thẳng ở ~0.64 m/s thay vì 0.85 m/s, triệt tiêu hoàn toàn văng +22.9mm!
            float r = clamp_f((df - 1140.0f) / (R800_END_AFTER_FORK_MM - 1140.0f), 0.0f, 1.0f);
            activeTargetSpeedMS = r800SpeedMS + (endSlowSpeedMS - r800SpeedMS) * r;
        } else {
            // Giữ ổn định đúng r800SpeedMS suốt cung chữ S R800 (không vọt ga giữa cua khi đoạn cuối chỉ chạy 0.50 m/s!)
            activeTargetSpeedMS = r800SpeedMS;
        }
    } else if (trackStage == 4) {
        // Đoạn 4 (sau khi thoát R800): KHÔNG tăng tốc lên 2.0 m/s nữa!
        // Hạ thẳng về vận tốc cuối (endSlowSpeedMS = 0.50 m/s) để đi cực thẳng và chuẩn bị dừng đúng vạch đích
        activeTargetSpeedMS = endSlowSpeedMS;
    } else {
        // Đoạn 1 (Thẳng đầu): Chạy tốc độ đường thẳng (2.00 m/s)
        activeTargetSpeedMS = targetSpeedMS;
    }

    // 1B. BẢO VỆ CHỐNG TRƯỢT BÁNH TRƯỚC TRONG CUA (AUTOMATIC CURVE-GRIP SPEED TRIM):
    //     - Khi bám tốt (|e2| <= 6mm): CHẠY ĐỦ 100% TỐC ĐỘ ĐẶT (0.85 m/s), KHÔNG GIẢM TỐC!
    //     - Chỉ khi xe bị trượt quá 6mm (tối đa -26% tại 13mm, sàn 0.60 m/s): ghìm nhẹ đúng lúc lốp mất bám
    //       để giữ đỉnh < 13mm rồi tăng tốc lại ngay về 0.85 m/s!
    if ((trackStage == 2 || trackStage == 3) && (abs_e2 > 6.0f)) {
        float trim_ratio = 0.26f * clamp_f((abs_e2 - 6.0f) / 7.0f, 0.0f, 1.0f);
        float v_base_cur = (trackStage == 2) ? r500SpeedMS : r800SpeedMS;
        float v_grip_cap = fmaxf(v_base_cur * (1.0f - trim_ratio), 0.60f);
        if (activeTargetSpeedMS > v_grip_cap) {
            activeTargetSpeedMS = v_grip_cap;
        }
    }

    // 2. Tạo quỹ đạo tăng tốc mượt (Smooth Ramp - chỉnh trực tiếp từ Web Dashboard):
    //    - Trong cua (Đoạn 2 & 3) dùng curveAccelMS2 (mặc định 0.75 m/s^2)
    //    - Đường thẳng (Đoạn 1 & 4) dùng straightAccelMS2 (mặc định 2.00 m/s^2)
    float accel_ramp = (trackStage == 2 || trackStage == 3) ? curveAccelMS2 : straightAccelMS2;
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

    // 6. Hãm trớn chủ động & chống vọt tích phân PI tại cửa R500, Ngã 3 và đích:
    //    - Đoạn vào R500: khóa tràn tích phân PI <= 12 & giữ chắc cửa cua <= r500EntrySpeedMS (0.76 m/s)
    //    - Đoạn Ngã 3: khóa tràn tích phân PI <= 10 & giữ chắc <= 0.66 m/s (triệt vọt giữa chữ Y!)
    //    - Đoạn 4 & 5 về đích: cắt thẳng PWM = 0 (KHÔNG gọi brake_hard vì trên mạch Opto, brake_hard đẩy ~1.72 m/s!).
    float v_r500_entry = fminf(r500SpeedMS, r500EntrySpeedMS);
    if ((trackStage == 2) && (!inR500Curve || enc_pulses < 10800L)) {
        if ((actualSpeedMS > v_r500_entry) && (motorIntegral > 0.0f)) {
            motorIntegral = 0.0f;
        } else if (motorIntegral > 12.0f) {
            motorIntegral = 12.0f; // Chặn tích phân PI nạp thừa rồi đẩy vọt 0.88 m/s ngay cửa R500!
        }
    }
    if ((trackStage == 3) && forkMaskActive) {
        if ((actualSpeedMS > activeTargetSpeedMS) && (motorIntegral > 0.0f)) {
            motorIntegral = 0.0f;
        } else if (motorIntegral > 10.0f) {
            motorIntegral = 10.0f; // Chặn tích phân PI đẩy vọt ngược lên 0.75 m/s giữa Ngã 3!
        }
    }

    // Tính lại pwm_out sau khi kẹp motorIntegral để có tác dụng tức thì ngay chu kỳ hiện tại
    pwm_out = (int)roundf(pwm_ff + pwm_p + motorIntegral);

    // Chỉ cắt trớn mạnh (pwm = 8/10) khi còn vượt tốc LỚN (> +0.14 / +0.12 m/s);
    // khi đã sát mục tiêu (+0.00..+0.14 m/s) để bộ PI (với motorIntegral <= 0) hạ êm,
    // triệt tiêu hoàn toàn hiện tượng giật răng cưa vận tốc (0.70<->0.85 ở cửa R500 và 0.55<->0.73 ở Ngã 3)!
    bool entering_r500_fast  = (trackStage == 2) && (!inR500Curve || enc_pulses < 10600L) &&
                               (actualSpeedMS > (v_r500_entry + 0.14f));
    bool entering_fork_fast  = (trackStage == 3) && forkMaskActive &&
                               (actualSpeedMS > (activeTargetSpeedMS + 0.12f));
    bool entering_final_fast = (trackStage == 4 || trackStage == 5 ||
                                (!forkAlreadyPassed && enc_pulses >= ENC_FINAL_SLOWDOWN)) &&
                               (actualSpeedMS > (activeTargetSpeedMS + 0.10f));

    if (entering_r500_fast) {
        motorIntegral = 0.0f;
        // Giảm tốc nhanh từ 2.00 về sát v_r500_entry (0.76 m/s) rồi bàn giao êm cho bộ PI
        pwm_out       = (actualSpeedMS > (v_r500_entry + 0.30f)) ? 8 : 16;
    } else if (entering_fork_fast) {
        motorIntegral = 0.0f;
        // Hãm trớn gọn khi vừa chạm Ngã 3 (> 0.78 m/s) rồi bàn giao êm về 0.66 m/s không bị giật bật lại!
        pwm_out       = 10;
    } else if (entering_final_fast) {
        motorIntegral = 0.0f;
        pwm_out       = 0; // Ngắt hoàn toàn động cơ (0,0) để giảm tốc cực nhanh về đúng tốc độ rà đích
    }

    // Xuất tối đa dải PWM 8-bit phần cứng (0..255), không giới hạn trần PWM
    if (pwm_out < 0)   pwm_out = 0;
    if (pwm_out > 255) pwm_out = 255;
    jgb37_motor_set_pwm(pwm_out);
}
