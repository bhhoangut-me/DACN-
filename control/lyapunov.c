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

// Góc bù độ cong cân bằng thực đo cho cung tròn R500 (bánh sau mới bám khỏe -> cân bằng ~62.5°..63°, gamma_ff ~ 27.2°).
// Kết hợp tích phân tự học chậm s_r500_ff_trim [-1.5°..+6.0°] để tự thích nghi theo pin & độ bám mặt sân.
#define R500_GAMMA_FF_DEG       27.2f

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
static float    s_r500_curve_blend   = 0.0f; // Bộ ước lượng độ cong vòng kín [0.0 .. 1.0]
static float    s_r500_ff_trim       = 0.0f; // Tích phân tự chỉnh góc bù nền R500 [-3.5° .. +6.0°]
static float    s_straight_trim_deg  = 0.0f; // Tích phân bù lệch cơ khí nhẹ (+-3.5°) trên đường thẳng để kéo e2 về 0mm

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
    s_r500_curve_blend   = 0.0f;
    s_r500_ff_trim       = 0.0f;
    s_straight_trim_deg  = 0.0f;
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
    s_r500_curve_blend   = 0.0f;
    s_r500_ff_trim       = 0.0f;
    s_straight_trim_deg  = 0.0f;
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

    // Điểm bắt đầu giảm tốc vào R500 thích nghi theo tốc độ thẳng
    long r500_entry_enc = ENC_R500_ENTRY;
    if (targetSpeedMS > 2.10f && mmPerPulse > 0.05f) {
        float extra_m      = (targetSpeedMS * targetSpeedMS - 2.10f * 2.10f) / (2.0f * 6.0f);
        long  extra_pulses = (long)((extra_m * 1000.0f) / mmPerPulse);
        if (extra_pulses > 900L) extra_pulses = 900L;
        if (extra_pulses > 0L)   r500_entry_enc -= extra_pulses;
    }

    // Xung Encoder đã tự đồng bộ 2 điểm (Cửa cua R500 + Ngã 3)
    long enc_sync = enc_pulses - r500EncOffset;
    if (enc_sync < 0) {
        enc_sync = 0;
    }

    // --- BƯỚC 1: XÁC ĐỊNH PHÂN ĐOẠN SA BÀN THEO XUNG ENCODER ĐÃ ĐỒNG BỘ ---
    if (!is_running) {
        trackStage = 1;
    } else if (enc_sync < r500_entry_enc) {
        trackStage = 1; // Đoạn 1: Đường thẳng đầu tiên
    } else if (enc_sync < ENC_R500_EXIT) {
        trackStage = 2; // Đoạn 2: Vùng giảm tốc chuẩn bị cua & Cua phải R500
    } else if (enc_sync < ENC_R800_END) {
        trackStage         = 3; // Đoạn 3: Đoạn thẳng ngắn, Ngã 3 & Cua R800
        inR500Curve        = false;
        s_r500_curve_blend = 0.0f;
    } else {
        // Sau đoạn R800 (enc_sync >= ENC_R800_END): kích Đoạn 5 (phanh về đích) theo khoảng cách thực từ Ngã 3
        // (khắc phục hoàn toàn lệch mốc khi SyncOff âm như -216 làm vạch đích nằm ở enc_sync=26570!)
        bool in_final_slowdown = (enc_sync >= ENC_FINAL_SLOWDOWN) ||
                                 (forkAlreadyPassed && ((distanceMm - forkDetectedAtMm) >= FINAL_SLOWDOWN_AFTER_FORK_MM));
        trackStage         = in_final_slowdown ? 5 : 4;
        inR500Curve        = false;
        s_r500_curve_blend = 0.0f;
    }

    // --- BƯỚC 2: NHẬN DIỆN NGÃ 3 TRONG CỬA SỔ AN TOÀN (ENC_SYNC = 17,000 .. 19,600) ---
    bool is_fork_pattern = (center4_high_count >= 3 && high_sensor_count >= 4) || (high_sensor_count >= 5);

    if (is_running && !forkAlreadyPassed &&
        (enc_sync >= ENC_FORK_WIN_START) && (enc_sync <= ENC_FORK_WIN_END) && is_fork_pattern) {
        forkMaskActive    = true;
        forkAlreadyPassed = true;
        forkDetectedAtMm  = distanceMm;

        // Đồng bộ điểm thứ 2 tại Ngã 3 (giới hạn +-250 xung = +-6.3cm)
        long fork_delta = enc_sync - ENC_FORK_DETECT_NOMINAL;
        if (fork_delta < -250L) fork_delta = -250L;
        if (fork_delta >  250L) fork_delta =  250L;
        r500EncOffset += fork_delta;
        enc_sync       = enc_pulses - r500EncOffset;
        ESP_LOGI(TAG, "Fork Sync: rawEnc=%ld -> totalOff=%+ld (forkDelta=%+ld, syncEnc=%ld)",
                 enc_pulses, r500EncOffset, fork_delta, enc_sync);
    }

    if (forkMaskActive && ((distanceMm - forkDetectedAtMm) >= maskForkDistMm)) {
        forkMaskActive = false;
    }

    // --- BƯỚC 3: TÍNH SAI SỐ LỆCH NGANG e2 & DỪNG TỨC KHẮC KHI HẾT LINE CUỐI BÀI ---
    float weighted_sum    = 0.0f;
    float total_weight    = 0.0f;
    bool  is_line_visible = false;

    // Lọc nhiễu mối ghép bàn trước cửa cua R500 (tắt ngay khi đã vào cua R500 thật)
    bool is_seam_reflection = is_running &&
                              !inR500Curve &&
                              (enc_pulses >= ENC_SEAM_FILTER_START) &&
                              (enc_pulses < 10600L) &&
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
                if (enc_sync >= ENC_INSTANT_STOP_ARM || trackStage == 5) {
                    if (out_should_stop != NULL)             *out_should_stop = true;
                    if (out_instant_precision_brake != NULL) *out_instant_precision_brake = true;
                    return;
                }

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
                        e2_mm = (lastValidE2_mm >= -4.0f) ? 28.0f : -28.0f;
                    } else {
                        e2_mm = (lastValidE2_mm >= 0.0f) ? 28.0f : -28.0f;
                    }
                }
            }
            de2_dt_mms = 0.0f;
        }
    }

    // --- BƯỚC 3B: BỘ ƯỚC LƯỢNG ĐỘ CONG VÒNG KÍN CHỐNG BO CUA R500 SỚM (REVERSIBLE INTEGRATOR) ---
    // Chỉ cho phép tích lũy chốt cua khi:
    //  1) Đã vượt mốc 9550 xung (không bao giờ kích hoạt nhầm lúc đang phanh thẳng ở 9000..9500!)
    //  2) Đã giảm tốc xong (< 1.35 m/s)
    //  3) Xe thực sự kéo phải bền bỉ (~50..90ms, tối đa +0.22/chu kỳ) thay vì dao động chớp nhoáng 20ms
    if (is_running && (trackStage == 2)) {
        if (!inR500Curve) {
            bool early_curve_onset = (enc_pulses >= 9680L) && (actualSpeedMS < 1.10f) &&
                                     ((e2_mm > 1.8f && de2_dt_mms > 45.0f) ||
                                      (e2_mm > -1.0f && de2_dt_mms > 110.0f));
            bool genuine_right_pull = !is_seam_reflection &&
                                      is_line_visible &&
                                      (enc_pulses >= 9550L) &&
                                      (actualSpeedMS < 1.35f) &&
                                      (early_curve_onset ||
                                       ((e2_mm > 4.0f) && ((currentServoDeg < 75.0f) || (e2_mm > 7.5f && de2_dt_mms > 20.0f))));

            if (genuine_right_pull) {
                // Từ 9680 trở đi (đã phanh xong, áp sát cửa cua R500): chốt cua cực nhanh (~20ms) để bật đủ FF 25.5° sớm!
                float step = ((enc_pulses >= 9680L) && (actualSpeedMS < 1.10f))
                             ? clamp_f((e2_mm + 2.5f) * 0.065f, 0.32f, 0.48f)
                             : clamp_f((e2_mm - 3.0f) * 0.030f, 0.10f, 0.22f);
                s_r500_curve_blend += step;
            } else if ((e2_mm < 1.5f && !(enc_pulses >= 9680L && de2_dt_mms > 90.0f)) ||
                       currentServoDeg > 85.0f || is_seam_reflection) {
                s_r500_curve_blend -= 0.25f;
            } else {
                s_r500_curve_blend -= 0.05f;
            }
            s_r500_curve_blend = clamp_f(s_r500_curve_blend, 0.0f, 1.0f);

            bool curve_locked   = (s_r500_curve_blend >= 0.70f);
            bool backup_trigger = (enc_pulses >= 10600L);

            if (curve_locked || backup_trigger) {
                inR500Curve = true;

                if (!s_r500_synced) {
                    long raw_off = enc_pulses - ENC_R500_DETECT_NOMINAL;
                    if (raw_off < ENC_R500_OFFSET_MIN) raw_off = ENC_R500_OFFSET_MIN;
                    if (raw_off > ENC_R500_OFFSET_MAX) raw_off = ENC_R500_OFFSET_MAX;
                    r500EncOffset = raw_off;
                    s_r500_synced = true;
                    enc_sync      = enc_pulses - r500EncOffset;
                    ESP_LOGI(TAG, "R500 Sync (%s): rawEnc=%ld -> offset=%+ld (syncEnc=%ld, e2=%.2fmm, sdeg=%.1f)",
                             curve_locked ? "CURVE" : "BACKUP",
                             enc_pulses, r500EncOffset, enc_sync, e2_mm, currentServoDeg);
                }
            }
        } else if (s_r500_curve_blend < 1.0f) {
            // Tăng dốc mượt s_r500_curve_blend lên 1.0 (~80ms) để không giật Servo khi kích backup_trigger
            s_r500_curve_blend = clamp_f(s_r500_curve_blend + 0.12f, 0.0f, 1.0f);
        }
    }

    float e2_eff = (fabsf(e2_mm) < 0.4f) ? 0.0f : e2_mm;
    float abs_e2 = fabsf(e2_eff);

    // Tính góc hướng e3 TRƯỚC khi gọi pid_update_motor_speed để bộ tăng tốc trong cua kiểm tra được cả |e3|!
    float v_eff  = is_running ? fmaxf(actualSpeedMmS, 450.0f) : 600.0f;
    float sin_e3 = clamp_f(de2_dt_mms / v_eff, -0.80f, 0.80f);
    e3_rad       = asinf(sin_e3);

    // --- BƯỚC 4: CẬP NHẬT BỘ ĐIỀU KHIỂN ĐỘNG CƠ PI + FF (DÙNG ENC_SYNC & e3_rad MỚI NHẤT) ---
    pid_update_motor_speed(dt, enc_sync, abs_e2);

    // --- BƯỚC 5: LUẬT ĐIỀU KHIỂN GÓC LÁI LYAPUNOV + BÙ ĐỘ CONG THEO PHÂN ĐOẠN ---
    float k2_stage_mult     = 1.0f;
    float k3_stage_mult     = 1.0f;
    float gamma_ff_deg      = 0.0f;
    float trim_deg          = 0.0f;
    float min_servo_allowed = SERVO_STRAIGHT_DEG - servoMaxDelta; // 45.0°
    float max_servo_allowed = SERVO_STRAIGHT_DEG + servoMaxDelta; // 135.0°

    // Tích phân bù lệch cơ khí nhẹ (chỉ học trên đoạn thẳng khi bám tốt |e2| < 10mm để kéo sai số tĩnh về 0mm)
    if (is_running && is_line_visible && !is_seam_reflection &&
        (trackStage == 1 || trackStage == 4) && (actualSpeedMS > 0.50f) && (abs_e2 < 10.0f)) {
        s_straight_trim_deg += (0.45f * e2_eff) * dt;
        s_straight_trim_deg  = clamp_f(s_straight_trim_deg, -3.5f, 3.5f);
    }

    if (trackStage == 1) {
        // === ĐOẠN 1: ĐƯỜNG THẲNG ĐẦU TIÊN (bù giảm chấn theo vận tốc v để dập sạch lắc đuôi ở 2.1 m/s!) ===
        float v_k2_scale = 1500.0f / fmaxf(v_eff, 1500.0f);                    // 1.00 ở <=1.5m/s -> 0.71 ở 2.1m/s
        float v_k3_scale = clamp_f(v_eff / 1150.0f, 1.00f, 1.90f);             // 1.00 ở <=1.15m/s -> 1.83 ở 2.1m/s
        k2_stage_mult = 0.95f * v_k2_scale;
        k3_stage_mult = 1.15f * v_k3_scale;
        gamma_ff_deg  = 0.0f;
        trim_deg      = s_straight_trim_deg;

        float max_straight_delta = (enc_pulses < 1600L) ? 18.0f : 13.0f;
        min_servo_allowed = SERVO_STRAIGHT_DEG - max_straight_delta;
        max_servo_allowed = SERVO_STRAIGHT_DEG + max_straight_delta;
    } else if (trackStage == 2) {
        // === ĐOẠN 2: VÙNG GIẢM TỐC VÀO CUA & CUA PHẢI R500 ===
        if (!inR500Curve) {
            // Pha chờ chạm cua thật (đang ổn định ở 0.76 m/s trước mép cua):
            // 1) Mớm Pre-Steer 0° -> 11.5° sang phải từ 9680..9880 (tự tắt nếu e2 <= -3.5mm) để kéo Peak R500 dưới 17mm
            // 2) Từ 9500 khóa bẻ trái <= 94°; từ 9680 khóa <= 91° để mũi xe thẳng tắp vào cửa cua phải!
            float v_k3_scale   = clamp_f(v_eff / 1150.0f, 1.00f, 1.75f);
            float pre_steer_ff = 0.0f;
            if ((enc_pulses >= 9680L) && (actualSpeedMS < 1.15f) && (e2_eff > -3.5f) && !is_seam_reflection) {
                float pre_ratio = clamp_f((float)(enc_pulses - 9680L) / 200.0f, 0.0f, 1.0f);
                pre_steer_ff    = 11.5f * pre_ratio;
            }
            k2_stage_mult     = 0.95f + 0.35f * s_r500_curve_blend;
            k3_stage_mult     = 1.20f * v_k3_scale;
            gamma_ff_deg      = fmaxf(R500_GAMMA_FF_DEG * s_r500_curve_blend, pre_steer_ff);
            trim_deg          = s_straight_trim_deg * (1.0f - s_r500_curve_blend);
            min_servo_allowed = SERVO_STRAIGHT_DEG - servoMaxDelta; // 45.0°
            if (enc_pulses >= 9680L) {
                max_servo_allowed = 91.0f;
            } else if (enc_pulses >= 9500L) {
                max_servo_allowed = 94.0f;
            } else {
                max_servo_allowed = 104.0f;
            }
        } else {
            // 1) Hệ số k2 mượt & chắc ngay từ 0mm (1.15 -> 2.00 thay vì vùng trơ 1.0 rồi bùng nổ 2.7x gây giật 45°!)
            float k2_max_extra = 0.50f * r500K2Boost;
            k2_stage_mult = 1.15f + ((abs_e2 > 4.0f) ? clamp_f((abs_e2 - 4.0f) * 0.06f, 0.0f, k2_max_extra) : 0.0f);

            // 2) Hệ số giảm chấn k3 ĐỐI XỨNG hoàn toàn cả chiều ra và chiều hồi về 0mm (dập tắt dao động tắt dần!)
            k3_stage_mult = r500K3Gain;

            // 3) Tích phân tự chỉnh góc bù nền R500 (chỉ học sau 11500 khi đã qua quá độ cửa cua, sàn -1.5° chống tụt FF giữa cua!)
            if (is_line_visible && !is_seam_reflection &&
                (enc_sync >= 11500L) && (enc_sync <= ENC_R500_CORE_END) && (abs_e2 < 16.0f)) {
                s_r500_ff_trim += (0.35f * e2_eff) * dt;
                s_r500_ff_trim  = clamp_f(s_r500_ff_trim, -1.5f, 6.0f);
            }
            float base_ff = (R500_GAMMA_FF_DEG + s_r500_ff_trim) * s_r500_curve_blend;

            if (enc_sync <= ENC_R500_CORE_END) {
                // LUÔN GIỮ BÙ ĐỘ CONG CUNG TRÒN R500 + MỞ DƯ ĐỊA NHẢ LÁI ĐỐI XỨNG (76°..86°) ĐỂ k3 HÃM ĐÚNG TÂM 0mm!
                // Tuyệt đối KHÔNG bẻ lái sang trái (>90°) giữa cua phải R500 gây bật văng lại ra +28mm!
                if (e2_eff >= -6.0f) {
                    gamma_ff_deg      = base_ff;
                    max_servo_allowed = 76.0f; // Vẫn rẽ phải 14°, đủ 11.5° dư địa nhả lái cho k3 hãm êm tại 0mm!
                } else if (e2_eff >= -14.0f) {
                    float r           = (-e2_eff - 6.0f) / 8.0f; // 0.0 -> 1.0
                    gamma_ff_deg      = fmaxf(base_ff - 5.0f * r, 19.0f);
                    max_servo_allowed = 76.0f + 10.0f * r;       // 76.0° -> 86.0° (thoát mép trong êm, không bẻ trái)
                } else {
                    gamma_ff_deg      = 18.0f;
                    max_servo_allowed = 86.0f;
                }
            } else {
                float exit_ratio  = (float)(enc_sync - ENC_R500_CORE_END) / (float)(ENC_R500_EXIT - ENC_R500_CORE_END);
                exit_ratio        = clamp_f(exit_ratio, 0.0f, 1.0f);
                gamma_ff_deg      = base_ff * (1.0f - exit_ratio);
                max_servo_allowed = 76.0f + 30.0f * exit_ratio; // 76° -> 106°
                // Hễ xe có dấu hiệu cắt vào trong > 4.5mm ở cửa thoát R500 -> nhả hẳn FF = 0° để thẳng xe trước Ngã 3!
                if (e2_eff < -4.5f) {
                    gamma_ff_deg      = 0.0f;
                    max_servo_allowed = 110.0f;
                }
            }
        }
    } else if (trackStage == 3) {
        // === ĐOẠN 3: ĐOẠN THẲNG NGẮN, NGÃ 3 & CUA CHỮ S R800 ===
        float r800_slope = (r800K2Boost > 0.01f) ? (0.045f * (r800K2Boost / 0.45f)) : 0.0f;
        float r800_boost = (abs_e2 > 4.0f) ? (1.0f + clamp_f((abs_e2 - 4.0f) * r800_slope, 0.0f, r800K2Boost)) : 1.0f;
        k2_stage_mult = r800_boost;
        k3_stage_mult = r800K3Gain; // Giảm chấn k3 đối xứng 2 chiều

        if (forkMaskActive) {
            if (!steer_left_at_fork) {
                gamma_ff_deg      = 18.0f;
                min_servo_allowed = 48.0f;
                max_servo_allowed = 94.0f;
            } else {
                gamma_ff_deg      = -18.0f;
                min_servo_allowed = 86.0f;
                max_servo_allowed = 132.0f;
            }
        } else if (enc_sync < 17800L && !forkAlreadyPassed) {
            // Vùng thoát R500 chuẩn bị vào Ngã 3: mở đủ góc lái phải (48°) nếu xe còn hơi văng từ R500
            gamma_ff_deg      = 0.0f;
            min_servo_allowed = (e2_eff > 8.0f) ? 48.0f : 56.0f;
            max_servo_allowed = 108.0f;
        } else {
            // Xác định điểm uốn đảo chiều chữ S R800 theo khoảng cách thực từ Ngã 3 (không bị lệch bởi SyncOff!):
            // - Nhánh Trái (TRAI): bật sớm từ 500mm + bù 18.5° để kéo đỉnh chữ S gọn dưới 18mm
            // - Nhánh Phải (PHAI): bật sớm từ 560mm + bù -18.5°
            float dist_after_fork = distanceMm - forkDetectedAtMm;
            if (!steer_left_at_fork) {
                bool in_second_half = forkAlreadyPassed ? (dist_after_fork >= 560.0f) : (enc_sync >= 20250L);
                if (!in_second_half && e2_eff > 2.0f) {
                    gamma_ff_deg = 12.0f;
                } else if (in_second_half && e2_eff < -0.5f) {
                    gamma_ff_deg = -18.5f;
                } else {
                    gamma_ff_deg = 0.0f;
                }
                min_servo_allowed = (e2_eff > 7.0f)  ? 46.0f  : 56.0f;
                max_servo_allowed = (e2_eff < -7.0f) ? 132.0f : 120.0f;
            } else {
                bool in_second_half = forkAlreadyPassed ? (dist_after_fork >= 500.0f) : (enc_sync >= 19300L);
                if (!in_second_half && e2_eff < -2.0f) {
                    gamma_ff_deg = -12.0f;
                } else if (in_second_half && e2_eff > 0.5f) {
                    gamma_ff_deg = 18.5f;
                } else {
                    gamma_ff_deg = 0.0f;
                }
                min_servo_allowed = (e2_eff > 7.0f)  ? 46.0f  : 58.0f;
                max_servo_allowed = (e2_eff < -7.0f) ? 134.0f : 124.0f;
            }
        }
    } else {
        // === ĐOẠN 4 & 5: ĐƯỜNG THẲNG CUỐI & VÙNG RÀ VỀ ĐÍCH (0.26 .. 0.50 m/s) ===
        float v_k2_scale    = 1500.0f / fmaxf(v_eff, 1500.0f);
        // Ở tốc độ thấp (0.26..0.55 m/s), giảm mạnh k3 theo vận tốc thực để không khuếch đại nhiễu de2/dt gây lắc Servo!
        float v_k3_scale    = clamp_f(actualSpeedMmS / 1000.0f, 0.30f, 1.85f);
        // Khi bám thẳng (<=6mm): giữ v_k2_scale êm; khi lệch lớn (>=12mm): tăng mượt lên 1.35 để kéo về tâm dứt khoát
        float recover_blend = clamp_f((abs_e2 - 6.0f) / 6.0f, 0.0f, 1.0f);
        k2_stage_mult       = (1.0f - recover_blend) * v_k2_scale + recover_blend * 1.35f;
        k3_stage_mult       = 1.00f * v_k3_scale;
        gamma_ff_deg        = 0.0f;
        trim_deg            = s_straight_trim_deg;

        // Mở biên độ lái theo đúng |e2| (KHÔNG mở theo e3 ở tốc độ chậm vì e3 dễ nhiễu gây giật 66°<->114°!)
        float st4_delta;
        if (abs_e2 > 10.0f) {
            st4_delta = 30.0f; // Kéo hồi dứt khoát nếu thoát R800 còn lệch lớn > 10mm
        } else if (abs_e2 > 5.5f) {
            st4_delta = 18.0f; // Kéo êm về tâm khi lệch trung bình 5.5..10mm
        } else if (trackStage == 5 || actualSpeedMS < 0.65f) {
            st4_delta = 8.0f;  // Đoạn rà thẳng cuối (0.26..0.55 m/s): khóa gọn +-8° (82°..98°) -> triệt sạch lắc đầu!
        } else {
            st4_delta = 14.0f;
        }
        min_servo_allowed = SERVO_STRAIGHT_DEG - st4_delta;
        max_servo_allowed = SERVO_STRAIGHT_DEG + st4_delta;
    }

    float k2_active   = k2_lyapunov * k2_stage_mult;
    float k3_adaptive = (k3_damping * k3_stage_mult) * (v_eff / L2_SENSOR_MM);

    float omega_ctrl  = (k2_active * v_eff * e2_eff) + (k3_adaptive * sin_e3);
    float v_ctrl      = fmaxf(v_eff * cosf(e3_rad), 350.0f);

    float gamma_rad   = atan2f(L1_WHEELBASE_MM * omega_ctrl, v_ctrl);
    float fb_deg      = gamma_rad * (180.0f / M_PI_F);

    // ĐÃ GỠ BỎ KHÓA +-2° CHẶN GIẢM CHẤN KHI HỒI VỀ TÂM:
    // Để thành phần đạo hàm k3*sin(e3) tự do hãm vận tốc ngang de2/dt -> 0 ngay khi chạm e2 = 0mm,
    // triệt tiêu hoàn toàn hiện tượng lố tâm sang -8..-10mm rồi dội bật ra +26..+28mm mất line!
    lyapunovCorrDeg = gamma_ff_deg + fb_deg + trim_deg;
    lyapunovCorrDeg = clamp_f(lyapunovCorrDeg, -servoMaxDelta, servoMaxDelta);

    float target_servo_deg = SERVO_STRAIGHT_DEG - lyapunovCorrDeg;
    target_servo_deg       = clamp_f(target_servo_deg, min_servo_allowed, max_servo_allowed);

    // Giới hạn tốc độ xoay Servo dịu (<= 2.5°/10ms) khi đang rà thẳng chậm ở đoạn cuối -> xe trôi êm như đường ray!
    if (is_running && (trackStage >= 4) && (abs_e2 <= 5.5f) && (actualSpeedMS < 0.65f)) {
        float diff = target_servo_deg - currentServoDeg;
        if (diff >  2.5f) target_servo_deg = currentServoDeg + 2.5f;
        if (diff < -2.5f) target_servo_deg = currentServoDeg - 2.5f;
    }

    lyapunovCorrDeg        = SERVO_STRAIGHT_DEG - target_servo_deg;

    if (is_running) {
        servo_set_angle_float(target_servo_deg);
    }
}
