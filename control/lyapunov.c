#include "lyapunov.h"
#include "robot_config.h"
#include "tctr5000.h"
#include "jgb37_encoder.h"
#include "servo.h"
#include "pid.h"

#include <math.h>
#include "esp_timer.h"
#include "esp_log.h"

static const char *TAG = "LYAPUNOV";

int   trackStage        = 1;
bool  inR500Curve       = false;
long  r500EncOffset     = 0;
bool  forkMaskActive    = false;
bool  forkAlreadyPassed = false;
float forkDetectedAtMm  = 0.0f;

float lyapunovCorrDeg   = 0.0f;
float e2_mm             = 0.0f;
float e2_prev_mm        = 0.0f;
float lastValidE2_mm    = 0.0f;
float de2_dt_mms        = 0.0f;
float e3_rad            = 0.0f;

static uint32_t s_all_white_start_ms = 0;
static bool     s_r500_synced        = false;
static int      s_r500_confirm_cnt   = 0;

static inline float clamp_f(float val, float min_v, float max_v)
{
    if (val < min_v) return min_v;
    if (val > max_v) return max_v;
    return val;
}

static inline int max_i(int a, int b) { return (a > b) ? a : b; }
static inline int min_i(int a, int b) { return (a < b) ? a : b; }

static uint32_t get_millis(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

void lyapunov_init(void)
{
    trackStage           = 1;
    inR500Curve          = false;
    r500EncOffset        = 0;
    s_r500_synced        = false;
    s_r500_confirm_cnt   = 0;
    forkMaskActive       = false;
    forkAlreadyPassed    = false;
    forkDetectedAtMm     = 0.0f;
    lyapunovCorrDeg      = 0.0f;
    e2_mm                = 0.0f;
    e2_prev_mm           = 0.0f;
    lastValidE2_mm       = 0.0f;
    de2_dt_mms           = 0.0f;
    e3_rad               = 0.0f;
    s_all_white_start_ms = 0;
}

void lyapunov_reset_run(void)
{
    trackStage           = 1;
    inR500Curve          = false;
    r500EncOffset        = 0;
    s_r500_synced        = false;
    s_r500_confirm_cnt   = 0;
    forkMaskActive       = false;
    forkAlreadyPassed    = false;
    forkDetectedAtMm     = 0.0f;
    lyapunovCorrDeg      = 0.0f;
    lastValidE2_mm       = 0.0f;
    s_all_white_start_ms = 0;
    e2_prev_mm           = e2_mm;
    de2_dt_mms           = 0.0f;
}

void lyapunov_zero_center(void)
{
    E2_OFFSET -= e2_mm;
    e2_mm      = 0.0f;
    e2_prev_mm = 0.0f;
}

void lyapunov_update_controller(float dt, long enc_pulses, bool is_running,
                                bool steer_left_at_fork,
                                bool *out_should_stop,
                                bool *out_instant_precision_brake)
{
    if (out_should_stop != NULL)             *out_should_stop = false;
    if (out_instant_precision_brake != NULL) *out_instant_precision_brake = false;

    int max_raw_adc        = 0;
    int high_sensor_count  = 0;
    int center4_high_count = 0;
    tctr5000_analyze(&max_raw_adc, &high_sensor_count, &center4_high_count);

    // Xung Encoder đã đồng bộ theo mốc chạm cua R500 thực tế (trước khi chạm R500 thì r500EncOffset = 0)
    long enc_sync = enc_pulses - r500EncOffset;
    if (enc_sync < 0) {
        enc_sync = 0;
    }

    // --- BƯỚC 1: XÁC ĐỊNH PHÂN ĐOẠN SA BÀN THEO XUNG ENCODER ĐÃ ĐỒNG BỘ ---
    if (!is_running) {
        trackStage = 1;
    } else if (enc_sync < ENC_R500_ENTRY) {
        trackStage = 1; // Đoạn 1: Đường thẳng đầu tiên
    } else if (enc_sync < ENC_R500_EXIT) {
        trackStage = 2; // Đoạn 2: Vùng giảm tốc & Cua phải R500
    } else if (enc_sync < ENC_R800_END) {
        trackStage  = 3; // Đoạn 3: Đoạn thẳng ngắn, Ngã 3 & Cua R800
        inR500Curve = false;
    } else if (enc_sync < ENC_FINAL_SLOWDOWN) {
        trackStage  = 4; // Đoạn 4: Đường thẳng cuối
        inR500Curve = false;
    } else {
        trackStage  = 5; // Đoạn 5: Giảm tốc cuối bài chờ dừng tức khắc khi hết line
        inR500Curve = false;
    }

    // --- BƯỚC 2: NHẬN DIỆN NGÃ 3 TRONG CỬA SỔ AN TOÀN (ENC_SYNC = 17,000 .. 19,600) ---
    bool is_fork_pattern = (center4_high_count >= 3 && high_sensor_count >= 4) || (high_sensor_count >= 5);

    if (is_running && !forkAlreadyPassed &&
        (enc_sync >= ENC_FORK_WIN_START) && (enc_sync <= ENC_FORK_WIN_END) && is_fork_pattern) {
        forkMaskActive    = true;
        forkAlreadyPassed = true;
        forkDetectedAtMm  = distanceMm;
    }

    if (forkMaskActive && ((distanceMm - forkDetectedAtMm) >= maskForkDistMm)) {
        forkMaskActive = false;
    }

    // --- BƯỚC 3: TÍNH SAI SỐ LỆCH NGANG e2 & DỪNG TỨC KHẮC KHI HẾT LINE CUỐI BÀI ---
    float weighted_sum = 0.0f;
    float total_weight = 0.0f;
    bool  is_line_visible = false;

    // Lọc nhiễu mối ghép bàn trước cửa cua R500 (tắt ngay khi đã vào cua R500 thật)
    bool is_seam_reflection = is_running &&
                              !inR500Curve &&
                              (enc_pulses >= ENC_SEAM_FILTER_START) &&
                              (enc_pulses < 10350L) &&
                              (high_sensor_count >= 4);

    if (is_seam_reflection) {
        s_all_white_start_ms = 0;
        e2_mm                = 0.0f;
        e2_prev_mm           = 0.0f;
        de2_dt_mms           = 0.0f;
    } else {
        if (is_running && forkMaskActive) {
            if (!steer_left_at_fork) {
                // Mặc định rẽ PHẢI: Bám cụm mắt bên phải (M4..M8)
                int right_most_idx = -1;
                for (int i = 7; i >= 3; i--) {
                    if (normSensor[i] > 240.0f) {
                        right_most_idx = i;
                        break;
                    }
                }
                int start_idx = 3;
                int end_idx   = 7;
                if (right_most_idx >= 3) {
                    end_idx   = right_most_idx;
                    start_idx = max_i(3, right_most_idx - 2);
                }
                for (int i = start_idx; i <= end_idx; i++) {
                    if (normSensor[i] > NORM_NOISE_FLOOR) {
                        float w = normSensor[i] - NORM_NOISE_FLOOR;
                        weighted_sum += w * SENSOR_POS_MM[i];
                        total_weight += w;
                    }
                }
            } else {
                // Có vật cản -> Rẽ TRÁI: Bám cụm mắt bên trái (M1..M5)
                int left_most_idx = -1;
                for (int i = 0; i <= 4; i++) {
                    if (normSensor[i] > 240.0f) {
                        left_most_idx = i;
                        break;
                    }
                }
                int start_idx = 0;
                int end_idx   = 4;
                if (left_most_idx >= 0) {
                    start_idx = left_most_idx;
                    end_idx   = min_i(4, left_most_idx + 2);
                }
                for (int i = start_idx; i <= end_idx; i++) {
                    if (normSensor[i] > NORM_NOISE_FLOOR) {
                        float w = normSensor[i] - NORM_NOISE_FLOOR;
                        weighted_sum += w * SENSOR_POS_MM[i];
                        total_weight += w;
                    }
                }
            }
        } else {
            for (int i = 0; i < 8; i++) {
                if (normSensor[i] > NORM_NOISE_FLOOR) {
                    float w = normSensor[i] - NORM_NOISE_FLOOR;
                    weighted_sum += w * SENSOR_POS_MM[i];
                    total_weight += w;
                }
            }
        }

        is_line_visible = (max_raw_adc >= RAW_LOST_THRES) && (total_weight > 10.0f);

        if (is_line_visible) {
            s_all_white_start_ms = 0;
            e2_mm                = (weighted_sum / total_weight) + E2_OFFSET;
            lastValidE2_mm       = e2_mm;

            if (dt > 0.0001f) {
                float de2_raw = (e2_mm - e2_prev_mm) / dt;
                de2_raw       = clamp_f(de2_raw, -1800.0f, 1800.0f);
                de2_dt_mms    = ALPHA_DE2 * de2_raw + (1.0f - ALPHA_DE2) * de2_dt_mms;
            }
            e2_prev_mm = e2_mm;
        } else {
            // KHI BẮT ĐƯỢC TOÀN TRẮNG:
            if (is_running) {
                // 1) Nếu xe đã qua mốc ENC_INSTANT_STOP_ARM (25,000 xung đồng bộ):
                // DỪNG NGAY LẬP TỨC (0ms delay) bằng phanh chủ động để sai số dịch dọc <= +-5mm!
                if (enc_sync >= ENC_INSTANT_STOP_ARM) {
                    if (out_should_stop != NULL)             *out_should_stop = true;
                    if (out_instant_precision_brake != NULL) *out_instant_precision_brake = true;
                    return;
                }

                // 2) Ở các phân đoạn trước đó: phân biệt giữa trượt mép cua và mất line trên đường thẳng
                bool in_curve_stage = (trackStage == 2) || (trackStage == 3 && fabsf(lastValidE2_mm) > 8.0f);
                uint32_t max_lost_ms = in_curve_stage ? LOST_LINE_EDGE_MS : LOST_LINE_FINISH_MS;
                uint32_t now_ms      = get_millis();

                if (s_all_white_start_ms == 0) {
                    s_all_white_start_ms = now_ms;
                } else if ((now_ms - s_all_white_start_ms) >= max_lost_ms) {
                    if (out_should_stop != NULL)             *out_should_stop = true;
                    if (out_instant_precision_brake != NULL) *out_instant_precision_brake = false;
                    return;
                }

                if (in_curve_stage) {
                    if (trackStage == 2) {
                        e2_mm = 28.0f;
                    } else {
                        e2_mm = (lastValidE2_mm >= 0.0f) ? 28.0f : -28.0f;
                    }
                }
            }
            de2_dt_mms = 0.0f;
        }
    }

    // --- BƯỚC 3B: XÁC NHẬN CHẠM CUA R500 THẬT & TỰ ĐỘNG ĐỒNG BỘ MỐC ENCODER ---
    // Loại bỏ hoàn toàn bẫy "bo sớm" (bẻ lái mù ở 10,200 xung hoặc chốt nhầm từ 1 nhịp lắc e2 > 3mm):
    // Chỉ bật inR500Curve (gamma_ff = 24.5° & khóa trần 73°) khi 8 mắt THẬT SỰ thấy cua rẽ phải:
    //   - e2 > 4.2 mm duy trì liên tiếp >= 30 ms (3 chu kỳ) với xu hướng không kéo ngược (de2/dt > -30)
    //   - HOẶC e2 > 6.5 mm đang tiến vào cua (de2/dt > 0)
    //   - Dự phòng an toàn cực biên ở 10,800 xung (~23cm sau mốc chuẩn) để không bao giờ bị treo
    if (is_running && (trackStage == 2) && !inR500Curve) {
        if (!is_seam_reflection && is_line_visible && (enc_pulses >= 9150L)) {
            if (e2_mm > 4.2f && de2_dt_mms > -30.0f) {
                s_r500_confirm_cnt++;
            } else {
                s_r500_confirm_cnt = 0;
            }
        } else {
            s_r500_confirm_cnt = 0;
        }

        bool curve_confirmed = (s_r500_confirm_cnt >= 3) ||
                               (!is_seam_reflection && is_line_visible && (enc_pulses >= 9150L) &&
                                (e2_mm > 6.5f) && (de2_dt_mms > 0.0f));
        bool backup_trigger  = (enc_pulses >= 10800L);

        if (curve_confirmed || backup_trigger) {
            inR500Curve = true;
            if (!s_r500_synced) {
                long raw_off = enc_pulses - ENC_R500_DETECT_NOMINAL;
                if (raw_off < ENC_R500_OFFSET_MIN) raw_off = ENC_R500_OFFSET_MIN;
                if (raw_off > ENC_R500_OFFSET_MAX) raw_off = ENC_R500_OFFSET_MAX;
                r500EncOffset = raw_off;
                s_r500_synced = true;
                enc_sync      = enc_pulses - r500EncOffset;
                ESP_LOGI(TAG, "R500 Sync (%s): rawEnc=%ld -> offset=%ld (syncEnc=%ld, e2=%.2fmm)",
                         curve_confirmed ? "LINE" : "BACKUP",
                         enc_pulses, r500EncOffset, enc_sync, e2_mm);
            }
        }
    }

    float e2_eff = (fabsf(e2_mm) < 0.4f) ? 0.0f : e2_mm;
    float abs_e2 = fabsf(e2_eff);

    // --- BƯỚC 4: CẬP NHẬT BỘ ĐIỀU KHIỂN ĐỘNG CƠ PI + FF (DÙNG ENC_SYNC) ---
    pid_update_motor_speed(dt, enc_sync, abs_e2);

    // --- BƯỚC 5: LUẬT ĐIỀU KHIỂN GÓC LÁI LYAPUNOV + BÙ ĐỘ CONG THEO PHÂN ĐOẠN ---
    float v_eff  = is_running ? fmaxf(actualSpeedMmS, 450.0f) : 600.0f;
    float sin_e3 = clamp_f(de2_dt_mms / v_eff, -0.80f, 0.80f);
    e3_rad       = asinf(sin_e3);

    float k2_stage_mult     = 1.0f;
    float k3_stage_mult     = 1.0f;
    float gamma_ff_deg      = 0.0f;
    float min_servo_allowed = SERVO_STRAIGHT_DEG - servoMaxDelta; // 45.0°
    float max_servo_allowed = SERVO_STRAIGHT_DEG + servoMaxDelta; // 135.0°

    if (trackStage == 1) {
        // === ĐOẠN 1: ĐƯỜNG THẲNG ĐẦU TIÊN (Enc < ENC_R500_ENTRY) ===
        k2_stage_mult = 0.95f;
        k3_stage_mult = 1.15f;
        gamma_ff_deg  = 0.0f;

        float max_straight_delta = (enc_pulses < 1600L) ? 18.0f : 13.0f;
        min_servo_allowed = SERVO_STRAIGHT_DEG - max_straight_delta;
        max_servo_allowed = SERVO_STRAIGHT_DEG + max_straight_delta;
    } else if (trackStage == 2) {
        // === ĐOẠN 2: VÙNG GIẢM TỐC VÀO CUA & CUA PHẢI R500 ===
        float r500_slope = 0.10f * (r500K2Boost / 1.45f);
        float r500_boost = (abs_e2 > 3.0f) ? (1.0f + clamp_f((abs_e2 - 3.0f) * r500_slope, 0.0f, r500K2Boost)) : 1.0f;
        k2_stage_mult = r500_boost;

        float r500_inward_damp = 0.70f * (r500K3Gain / 1.30f);
        k3_stage_mult = ((e2_eff * de2_dt_mms) >= 0.0f) ? r500K3Gain : r500_inward_damp;

        if (inR500Curve) {
            if (enc_sync <= ENC_R500_CORE_END) {
                gamma_ff_deg = 24.5f;
                if (enc_sync >= ENC_R500_CORE_START && e2_eff > -2.5f) {
                    max_servo_allowed = 73.0f;
                } else {
                    max_servo_allowed = 85.0f;
                }
            } else {
                float exit_ratio  = (float)(enc_sync - ENC_R500_CORE_END) / (float)(ENC_R500_EXIT - ENC_R500_CORE_END);
                exit_ratio        = clamp_f(exit_ratio, 0.0f, 1.0f);
                gamma_ff_deg      = 24.5f * (1.0f - exit_ratio);
                max_servo_allowed = 73.0f + 32.0f * exit_ratio;
            }
        } else {
            // Đang giảm tốc trên đoạn thẳng trước khi mắt chạm mép cong R500:
            // Giữ lái thẳng êm (gamma_ff = 0), vẫn mở hết góc phải 45° để sẵn sàng đón cua ngay khi chạm
            gamma_ff_deg      = 0.0f;
            min_servo_allowed = SERVO_STRAIGHT_DEG - servoMaxDelta; // 45.0°
            max_servo_allowed = 105.0f;
        }
    } else if (trackStage == 3) {
        // === ĐOẠN 3: ĐOẠN THẲNG NGẮN, NGÃ 3 & CUA CHỮ S R800 ===
        float r800_slope = (r800K2Boost > 0.01f) ? (0.045f * (r800K2Boost / 0.45f)) : 0.0f;
        float r800_boost = (abs_e2 > 4.0f) ? (1.0f + clamp_f((abs_e2 - 4.0f) * r800_slope, 0.0f, r800K2Boost)) : 1.0f;
        k2_stage_mult = r800_boost;

        float r800_inward_damp = 1.10f * (r800K3Gain / 1.25f);
        k3_stage_mult = ((e2_eff * de2_dt_mms) >= 0.0f) ? r800K3Gain : r800_inward_damp;

        if (forkMaskActive) {
            if (!steer_left_at_fork) {
                gamma_ff_deg      = 12.5f;
                min_servo_allowed = 56.0f;
                max_servo_allowed = 94.0f;
            } else {
                gamma_ff_deg      = -12.5f;
                min_servo_allowed = 86.0f;
                max_servo_allowed = 124.0f;
            }
        } else if (enc_sync < 17800L) {
            gamma_ff_deg      = 0.0f;
            min_servo_allowed = 55.0f;
            max_servo_allowed = 106.0f;
        } else {
            if (!steer_left_at_fork) {
                if (enc_sync < 20400L && e2_eff > 2.5f) {
                    gamma_ff_deg = 8.0f;
                } else if (enc_sync >= 20500L && e2_eff < -2.5f) {
                    gamma_ff_deg = -10.0f;
                } else {
                    gamma_ff_deg = 0.0f;
                }
                min_servo_allowed = (e2_eff > 18.0f)  ? 48.0f  : 56.0f;
                max_servo_allowed = (e2_eff < -18.0f) ? 122.0f : 116.0f;
            } else {
                if (enc_sync < 20400L && e2_eff < -2.5f) {
                    gamma_ff_deg = -8.0f;
                } else if (enc_sync >= 20500L && e2_eff > 2.5f) {
                    gamma_ff_deg = 10.0f;
                } else {
                    gamma_ff_deg = 0.0f;
                }
                min_servo_allowed = (e2_eff > 18.0f)  ? 58.0f  : 64.0f;
                max_servo_allowed = (e2_eff < -18.0f) ? 132.0f : 124.0f;
            }
        }
    } else {
        // === ĐOẠN 4 & 5: ĐƯỜNG THẲNG CUỐI & VÙNG GIẢM TỐC VỀ ĐÍCH ===
        k2_stage_mult     = 1.0f;
        k3_stage_mult     = 1.15f;
        gamma_ff_deg      = 0.0f;
        min_servo_allowed = SERVO_STRAIGHT_DEG - 14.0f; // 76.0°
        max_servo_allowed = SERVO_STRAIGHT_DEG + 14.0f; // 104.0°
    }

    float k2_active   = k2_lyapunov * k2_stage_mult;
    float k3_adaptive = (k3_damping * k3_stage_mult) * (v_eff / L2_SENSOR_MM);

    float omega_ctrl  = (k2_active * v_eff * e2_eff) + (k3_adaptive * sin_e3);
    float v_ctrl      = fmaxf(v_eff * cosf(e3_rad), 350.0f);

    float gamma_rad   = atan2f(L1_WHEELBASE_MM * omega_ctrl, v_ctrl);
    float fb_deg      = gamma_rad * (180.0f / M_PI_F);

    // Khóa chống dội lái ngược chiều cua (Anti-Countersteer Clamp)
    if ((e2_eff * de2_dt_mms) < 0.0f) {
        if (e2_eff > 4.5f && fb_deg < -2.0f) {
            fb_deg = -2.0f;
        } else if (e2_eff < -4.5f && fb_deg > 2.0f) {
            fb_deg = 2.0f;
        }
    }

    lyapunovCorrDeg = gamma_ff_deg + fb_deg;
    lyapunovCorrDeg = clamp_f(lyapunovCorrDeg, -servoMaxDelta, servoMaxDelta);

    float target_servo_deg = SERVO_STRAIGHT_DEG - lyapunovCorrDeg;
    target_servo_deg       = clamp_f(target_servo_deg, min_servo_allowed, max_servo_allowed);
    lyapunovCorrDeg        = SERVO_STRAIGHT_DEG - target_servo_deg;

    if (is_running) {
        servo_set_angle_float(target_servo_deg);
    }
}
