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

#define R500_GAMMA_FF_DEG   27.2f

int   trackStage        = 1;
bool  inR500Curve       = false;
long  r500EncOffset     = 0;
bool  forkMaskActive    = false;
bool  forkAlreadyPassed = false;
float forkDetectedAtMm  = 0.0f;

float lyapunovCorrDeg   = 0.0f;
float e2_mm             = 0.0f;
float e3_rad            = 0.0f;

static float    s_e2_prev_mm         = 0.0f;
static float    s_last_valid_e2_mm   = 0.0f;
static float    s_de2_dt_mms         = 0.0f;
static uint32_t s_all_white_start_ms = 0;
static bool     s_r500_synced        = false;
static float    s_r500_curve_blend   = 0.0f;
static float    s_r500_ff_trim       = 0.0f;
static float    s_straight_trim_deg  = 0.0f;
static int      s_fork_confirm_cnt   = 0;
static int      s_seam_holdoff_ticks = 0;

static inline int max_i(int a, int b) { return (a > b) ? a : b; }
static inline int min_i(int a, int b) { return (a < b) ? a : b; }
static inline uint32_t get_millis(void) { return (uint32_t)(esp_timer_get_time() / 1000ULL); }

// Giới hạn biên độ Servo bất đối xứng theo chiều cua (sgn > 0: cua Phải, sgn < 0: cua Trái)
static inline void set_curve_limits(float sgn, float opp_deg, float *min_srv, float *max_srv)
{
    if (sgn > 0.0f) {
        *min_srv = SERVO_STRAIGHT_DEG - servoMaxDelta;
        *max_srv = SERVO_STRAIGHT_DEG + opp_deg;
    } else {
        *min_srv = SERVO_STRAIGHT_DEG - opp_deg;
        *max_srv = SERVO_STRAIGHT_DEG + servoMaxDelta;
    }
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
    s_last_valid_e2_mm   = 0.0f;
    s_all_white_start_ms = 0;
    s_fork_confirm_cnt   = 0;
    s_seam_holdoff_ticks = 0;
    s_e2_prev_mm         = e2_mm;
    s_de2_dt_mms         = 0.0f;
}

void lyapunov_init(void)
{
    e2_mm  = 0.0f;
    e3_rad = 0.0f;
    lyapunov_reset_run();
}

void lyapunov_zero_center(void)
{
    E2_OFFSET    -= e2_mm;
    e2_mm         = 0.0f;
    s_e2_prev_mm  = 0.0f;
}

// --- Bước 1 & 2: Phân đoạn sa bàn & nhận diện Ngã 3 (chống nhiễu 2 khung hình liên tiếp) ---
static long update_stage_and_fork(long enc_pulses, bool is_running, int high_cnt, int center4_cnt)
{
    long r500_entry_enc = ENC_R500_ENTRY;
    if (targetSpeedMS > 2.10f && mmPerPulse > 0.05f) {
        float extra_m = (targetSpeedMS * targetSpeedMS - 2.10f * 2.10f) / 12.0f;
        long  extra_p = clamp_l((long)((extra_m * 1000.0f) / mmPerPulse), 0L, 900L);
        r500_entry_enc -= extra_p;
    }

    long enc_sync = (enc_pulses > r500EncOffset) ? (enc_pulses - r500EncOffset) : 0L;
    bool r800_done = forkAlreadyPassed
                     ? ((distanceMm - forkDetectedAtMm) >= R800_END_AFTER_FORK_MM)
                     : (enc_sync >= ENC_R800_END);

    if (!is_running || enc_sync < r500_entry_enc) {
        trackStage = 1;
    } else if (!forkAlreadyPassed && enc_sync < ENC_R500_EXIT) {
        trackStage = 2;
    } else if (!r800_done) {
        trackStage         = 3;
        inR500Curve        = false;
        s_r500_curve_blend = 0.0f;
    } else {
        bool in_final = forkAlreadyPassed
                        ? ((distanceMm - forkDetectedAtMm) >= FINAL_SLOWDOWN_AFTER_FORK_MM)
                        : (enc_sync >= ENC_FINAL_SLOWDOWN);
        trackStage         = in_final ? 5 : 4;
        inR500Curve        = false;
        s_r500_curve_blend = 0.0f;
    }

    // Nhận diện Ngã 3 trong cửa sổ an toàn (yêu cầu >= 2 khung hình liên tiếp)
    bool is_fork = (center4_cnt >= 3 && high_cnt >= 4) || (high_cnt >= 5);
    if (is_running && !forkAlreadyPassed &&
        enc_sync >= ENC_FORK_WIN_START && enc_sync <= ENC_FORK_WIN_END) {
        s_fork_confirm_cnt = is_fork ? (s_fork_confirm_cnt + 1) : 0;
        if (s_fork_confirm_cnt >= 2) {
            forkMaskActive     = true;
            forkAlreadyPassed  = true;
            forkDetectedAtMm   = distanceMm;
            s_fork_confirm_cnt = 0;

            long fork_delta = clamp_l(enc_sync - ENC_FORK_DETECT_NOMINAL, -350L, 350L);
            r500EncOffset  += fork_delta;
            enc_sync        = (enc_pulses > r500EncOffset) ? (enc_pulses - r500EncOffset) : 0L;
            ESP_LOGI(TAG, "Fork Sync: rawEnc=%ld -> totalOff=%+ld (delta=%+ld, sync=%ld)",
                     enc_pulses, r500EncOffset, fork_delta, enc_sync);
        }
    } else {
        s_fork_confirm_cnt = 0;
    }

    if (forkMaskActive && (distanceMm - forkDetectedAtMm) >= maskForkDistMm) {
        forkMaskActive = false;
    }
    return enc_sync;
}

// --- Bước 3: Tính sai số lệch ngang e2, vận tốc ngang de2/dt & dừng khi hết/mất line ---
// Trả về false nếu cần dừng ngay lập tức
static bool update_line_error(float dt, long enc_pulses, long enc_sync,
                              bool is_running, bool steer_left,
                              int max_raw, int high_cnt,
                              bool *out_seam, bool *out_visible,
                              bool *out_stop, bool *out_brake)
{
    bool is_seam = is_running && !inR500Curve &&
                   enc_pulses >= ENC_SEAM_FILTER_START && enc_pulses < 10600L && high_cnt >= 4;
    *out_seam = is_seam;

    if (is_seam) {
        s_all_white_start_ms = 0;
        e2_mm        = 0.0f;
        s_e2_prev_mm = 0.0f;
        s_de2_dt_mms = 0.0f;
        *out_visible = false;
        return true;
    }

    // Chỉ che nửa thanh mắt tại Ngã 3 khi nhánh bỏ đi chưa rời khỏi thanh (tự mở sớm từ df >= 130mm)
    float df_mask   = forkAlreadyPassed ? (distanceMm - forkDetectedAtMm) : 0.0f;
    bool  opp_clear = !steer_left
                      ? (normSensor[0] < 160.0f && normSensor[1] < 160.0f)
                      : (normSensor[6] < 160.0f && normSensor[7] < 160.0f);
    bool  use_mask  = is_running && forkMaskActive && !(df_mask >= 130.0f && opp_clear);

    int start_idx = 0, end_idx = 7;
    if (use_mask) {
        if (!steer_left) {
            start_idx = 3; end_idx = 7;
            for (int i = 7; i >= 3; i--) {
                if (normSensor[i] > 240.0f) { end_idx = i; start_idx = max_i(3, i - 2); break; }
            }
        } else {
            start_idx = 0; end_idx = 4;
            for (int i = 0; i <= 4; i++) {
                if (normSensor[i] > 240.0f) { start_idx = i; end_idx = min_i(4, i + 2); break; }
            }
        }
    }

    float w_sum = 0.0f, w_tot = 0.0f;
    for (int i = start_idx; i <= end_idx; i++) {
        if (normSensor[i] > NORM_NOISE_FLOOR) {
            float w = normSensor[i] - NORM_NOISE_FLOOR;
            w_sum += w * SENSOR_POS_MM[i];
            w_tot += w;
        }
    }

    bool visible = (max_raw >= RAW_LOST_THRES) && (w_tot > 10.0f);
    *out_visible = visible;

    if (visible) {
        s_all_white_start_ms = 0;
        e2_mm                = (w_sum / w_tot) + E2_OFFSET;
        s_last_valid_e2_mm   = e2_mm;
        if (dt > 0.0001f) {
            float de2_raw = clamp_f((e2_mm - s_e2_prev_mm) / dt, -1800.0f, 1800.0f);
            s_de2_dt_mms  = ALPHA_DE2 * de2_raw + (1.0f - ALPHA_DE2) * s_de2_dt_mms;
        }
        s_e2_prev_mm = e2_mm;
        return true;
    }

    // Mất line toàn trắng: phanh đích tức khắc hoặc bảo vệ trượt mép
    if (is_running) {
        if (enc_sync >= ENC_INSTANT_STOP_ARM || trackStage == 5) {
            if (out_stop)  *out_stop  = true;
            if (out_brake) *out_brake = true;
            return false;
        }

        bool     in_curve    = (trackStage == 2) || (trackStage == 3 && fabsf(s_last_valid_e2_mm) > 8.0f);
        uint32_t max_lost_ms = in_curve ? LOST_LINE_EDGE_MS : LOST_LINE_FINISH_MS;
        uint32_t now_ms      = get_millis();

        if (s_all_white_start_ms == 0) {
            s_all_white_start_ms = now_ms;
        } else if ((now_ms - s_all_white_start_ms) >= max_lost_ms) {
            if (out_stop)  *out_stop  = true;
            if (out_brake) *out_brake = false;
            return false;
        }

        if (in_curve) {
            float edge_thr = (trackStage == 2) ? -4.0f : 0.0f;
            e2_mm = (s_last_valid_e2_mm >= edge_thr) ? 28.0f : -28.0f;
        }
    }
    s_de2_dt_mms = 0.0f;
    return true;
}

// --- Bước 3B: Bộ ước lượng độ cong chốt cua R500 & lọc mối ghép bàn ---
static void update_r500_lock(long enc_pulses, long *enc_sync, bool is_running,
                             bool is_seam, bool is_visible, int max_raw, int high_cnt)
{
    if (s_seam_holdoff_ticks > 0) s_seam_holdoff_ticks--;

    if (is_running && !inR500Curve &&
        enc_pulses >= ENC_SEAM_FILTER_START && enc_pulses < 10150L &&
        (is_seam || (high_cnt >= 3 && max_raw >= 2150))) {
        s_seam_holdoff_ticks = 4; // Khóa 40ms chống nhiễu mối ghép bàn
        if (is_seam) s_r500_curve_blend = 0.0f;
    }

    if (!is_running || trackStage != 2) return;

    if (!inR500Curve) {
        bool seam_clear  = !is_seam && (s_seam_holdoff_ticks == 0);
        bool early_onset = seam_clear && enc_pulses >= 9750L && actualSpeedMS < 1.05f &&
                           ((e2_mm > 2.5f && s_de2_dt_mms > 55.0f) ||
                            (e2_mm > 4.5f && s_de2_dt_mms > 20.0f));
        bool right_pull  = seam_clear && is_visible && enc_pulses >= 9600L && actualSpeedMS < 1.30f &&
                           (early_onset ||
                            (e2_mm > 4.2f && (currentServoDeg < 75.0f || (e2_mm > 7.5f && s_de2_dt_mms > 20.0f))));

        if (right_pull) {
            float step = (enc_pulses >= 9750L && actualSpeedMS < 1.05f)
                         ? clamp_f((e2_mm + 1.5f) * 0.055f, 0.24f, 0.36f)
                         : clamp_f((e2_mm - 3.0f) * 0.030f, 0.10f, 0.22f);
            s_r500_curve_blend += step;
        } else if ((e2_mm < 1.5f && !(seam_clear && enc_pulses >= 9750L && s_de2_dt_mms > 90.0f)) ||
                   currentServoDeg > 85.0f || !seam_clear) {
            s_r500_curve_blend -= 0.25f;
        } else {
            s_r500_curve_blend -= 0.05f;
        }
        s_r500_curve_blend = clamp_f(s_r500_curve_blend, 0.0f, 1.0f);

        bool locked = (s_r500_curve_blend >= 0.70f);
        if (locked || enc_pulses >= 10600L) {
            inR500Curve = true;
            if (!s_r500_synced) {
                r500EncOffset = clamp_l(enc_pulses - ENC_R500_DETECT_NOMINAL,
                                        ENC_R500_OFFSET_MIN, ENC_R500_OFFSET_MAX);
                s_r500_synced = true;
                *enc_sync     = (enc_pulses > r500EncOffset) ? (enc_pulses - r500EncOffset) : 0L;
                ESP_LOGI(TAG, "R500 Sync (%s): rawEnc=%ld -> off=%+ld (sync=%ld, e2=%.2f, srv=%.1f)",
                         locked ? "CURVE" : "BACKUP", enc_pulses, r500EncOffset, *enc_sync, e2_mm, currentServoDeg);
            }
        }
    } else if (s_r500_curve_blend < 1.0f) {
        s_r500_curve_blend = clamp_f(s_r500_curve_blend + 0.12f, 0.0f, 1.0f);
    }
}

// --- Bước 5: Tham số Lyapunov (k2, k3, FF, trim & giới hạn Servo) theo từng phân đoạn ---
static void compute_stage_steering(float dt, long enc_pulses, long enc_sync,
                                   bool is_running, bool steer_left,
                                   bool is_seam, bool is_visible,
                                   float e2_eff, float abs_e2, float v_eff,
                                   float *k2_mult, float *k3_mult,
                                   float *gamma_ff, float *trim_deg,
                                   float *min_srv, float *max_srv)
{
    *k2_mult  = 1.0f;
    *k3_mult  = 1.0f;
    *gamma_ff = 0.0f;
    *trim_deg = 0.0f;
    *min_srv  = SERVO_STRAIGHT_DEG - servoMaxDelta;
    *max_srv  = SERVO_STRAIGHT_DEG + servoMaxDelta;

    // Học bù lệch cơ khí nhẹ (+-3.5°) trên đoạn thẳng
    if (is_running && is_visible && !is_seam &&
        (trackStage == 1 || trackStage == 4) && actualSpeedMS > 0.50f && abs_e2 < 10.0f) {
        s_straight_trim_deg = clamp_f(s_straight_trim_deg + (0.45f * e2_eff) * dt, -3.5f, 3.5f);
    }

    if (trackStage == 1) {
        *k2_mult  = 1.15f * (1500.0f / fmaxf(v_eff, 1500.0f));
        *k3_mult  = 1.15f * clamp_f(v_eff / 1150.0f, 1.00f, 1.90f);
        *trim_deg = s_straight_trim_deg;
        float delta = (enc_pulses < 1600L) ? 18.0f : 13.0f;
        *min_srv = SERVO_STRAIGHT_DEG - delta;
        *max_srv = SERVO_STRAIGHT_DEG + delta;
        return;
    }

    if (trackStage == 2) {
        if (!inR500Curve) {
            float pre_ff = 0.0f;
            if (enc_pulses >= 9750L && actualSpeedMS < 1.05f && e2_eff > 0.0f &&
                !is_seam && s_seam_holdoff_ticks == 0) {
                pre_ff = 8.5f * clamp_f((float)(enc_pulses - 9750L) / 200.0f, 0.0f, 1.0f);
            }
            *k2_mult  = 0.95f + 0.35f * s_r500_curve_blend;
            *k3_mult  = 1.20f * clamp_f(v_eff / 1150.0f, 1.00f, 1.75f);
            *gamma_ff = fmaxf(R500_GAMMA_FF_DEG * s_r500_curve_blend, pre_ff);
            *trim_deg = s_straight_trim_deg * (1.0f - s_r500_curve_blend);
            if (enc_pulses >= 9750L)      *max_srv = (e2_eff < -2.5f) ? 94.5f : 91.0f;
            else if (enc_pulses >= 9550L) *max_srv = 94.0f;
            else                          *max_srv = 104.0f;
            return;
        }

        // Trong cua tròn R500: k2 nhạy sớm từ 2.5mm, k3 đối xứng, Anti-Windup trim & Anti-Plow lốp trước
        *k2_mult = 1.20f + ((abs_e2 > 2.5f) ? clamp_f((abs_e2 - 2.5f) * 0.095f, 0.0f, 0.55f * r500K2Boost) : 0.0f);
        *k3_mult = r500K3Gain;

        if (is_visible && !is_seam && enc_sync >= 11500L && enc_sync <= ENC_R500_CORE_END &&
            abs_e2 < 8.0f && currentServoDeg > 52.0f) {
            s_r500_ff_trim = clamp_f(s_r500_ff_trim + (0.25f * e2_eff) * dt, -1.5f, 2.8f);
        }
        float v_slip  = (e2_eff >= -3.0f) ? clamp_f((actualSpeedMS - 0.72f) * 18.0f, 0.0f, 3.5f) : 0.0f;
        float base_ff = (R500_GAMMA_FF_DEG + v_slip + s_r500_ff_trim) * s_r500_curve_blend;

        // Anti-Plow: giữ >= 51° (đỉnh bám lốp) khi e2 < 9.5mm, mở dần xuống 45° ở 9.5..14.5mm
        *min_srv = 51.0f - 6.0f * clamp_f((e2_eff - 9.5f) / 5.0f, 0.0f, 1.0f);

        if (enc_sync <= ENC_R500_CORE_END) {
            if (e2_eff >= -6.0f) {
                *gamma_ff = base_ff;
                *max_srv  = 76.0f;
            } else if (e2_eff >= -14.0f) {
                float r   = (-e2_eff - 6.0f) / 8.0f;
                *gamma_ff = fmaxf(base_ff - 5.0f * r, 19.0f);
                *max_srv  = 76.0f + 10.0f * r;
            } else {
                *gamma_ff = 18.0f;
                *max_srv  = 86.0f;
            }
        } else {
            float exit_r = clamp_f((float)(enc_sync - ENC_R500_CORE_END) /
                                   (float)(ENC_R500_EXIT - ENC_R500_CORE_END), 0.0f, 1.0f);
            *gamma_ff = base_ff * (1.0f - exit_r);
            *max_srv  = 76.0f + 30.0f * exit_r;
            if (e2_eff < -4.5f) {
                *gamma_ff = 0.0f;
                *max_srv  = 110.0f;
            }
        }
        return;
    }

    if (trackStage == 3) {
        float r8_slope   = (r800K2Boost > 0.01f) ? (0.055f * (r800K2Boost / 0.45f)) : 0.0f;
        *k2_mult         = 1.18f + ((abs_e2 > 2.5f) ? clamp_f((abs_e2 - 2.5f) * r8_slope, 0.0f, r800K2Boost) : 0.0f);
        *k3_mult         = r800K3Gain;

        float branch_sgn = steer_left ? -1.0f : 1.0f;
        float df         = forkAlreadyPassed
                           ? (distanceMm - forkDetectedAtMm)
                           : ((float)(enc_sync - ENC_FORK_DETECT_NOMINAL) * mmPerPulse);
        float v_slip_r8  = clamp_f((actualSpeedMS - 0.72f) * 14.0f, 0.0f, 2.5f);
        float arc1_ff    = (steer_left ? 15.5f : 16.5f) + v_slip_r8;
        float arc2_ff    = (steer_left ? 20.5f : 17.5f) + v_slip_r8;

        if (forkMaskActive) {
            float e2_out = e2_eff * branch_sgn;
            if (df < 75.0f && e2_out > -1.5f) {
                *gamma_ff = branch_sgn * 36.0f;
                set_curve_limits(branch_sgn, -35.0f, min_srv, max_srv); // Khóa >= 35° vào nhánh
            } else {
                float r   = clamp_f((df - 75.0f) / 165.0f, 0.0f, 1.0f);
                *gamma_ff = branch_sgn * (22.0f + (arc1_ff - 22.0f) * r);
                set_curve_limits(branch_sgn, 4.0f, min_srv, max_srv);   // 94° Phải / 86° Trái
            }
            return;
        }

        if (!forkAlreadyPassed && enc_sync < 17600L) {
            *min_srv = 48.0f;
            *max_srv = 112.0f;
            if (s_fork_confirm_cnt >= 1) {
                *gamma_ff = branch_sgn * 16.0f; // Mớm sớm 16° ở khung hình 1 & cấm bẻ ngược
                if (steer_left) *min_srv = SERVO_STRAIGHT_DEG;
                else            *max_srv = SERVO_STRAIGHT_DEG;
            }
            return;
        }

        // Quỹ đạo chữ S R800 liên tục theo khoảng cách thực df (240 .. 1460mm)
        if (df < 515.0f) {
            // Arc 1 (240..515mm)
            float e2_out = e2_eff * branch_sgn;
            float ff_mag = arc1_ff, opp_deg = -2.0f;
            if (e2_out < -10.0f) {
                ff_mag = 0.0f; opp_deg = 22.0f;
            } else if (e2_out < -4.0f) {
                float r = (-e2_out - 4.0f) / 6.0f;
                ff_mag  = arc1_ff * (1.0f - r);
                opp_deg = -2.0f + 20.0f * r;
            }
            *gamma_ff = branch_sgn * ff_mag;
            set_curve_limits(branch_sgn, opp_deg, min_srv, max_srv);
        } else if (df < 605.0f) {
            // Điểm uốn đảo chiều S (515..605mm, tâm 560mm)
            float s   = (df - 515.0f) / 90.0f;
            *gamma_ff = branch_sgn * (arc1_ff * (1.0f - s) - arc2_ff * s);
        } else if (df < 1150.0f) {
            // Arc 2 (605..1150mm)
            float curve_sgn = -branch_sgn;
            float e2_out    = e2_eff * curve_sgn;
            float base_opp  = (curve_sgn > 0.0f) ? -6.0f : -3.0f;
            float ff_mag    = arc2_ff, opp_deg = base_opp;
            if (e2_out < -10.0f) {
                ff_mag = 0.0f; opp_deg = 22.0f;
            } else if (e2_out < -3.5f) {
                float r = (-e2_out - 3.5f) / 6.5f;
                ff_mag  = arc2_ff * (1.0f - r);
                opp_deg = base_opp + (18.0f - base_opp) * r;
            }
            *gamma_ff = curve_sgn * ff_mag;
            set_curve_limits(curve_sgn, opp_deg, min_srv, max_srv);
        } else if (df < 1240.0f) {
            // Chuyển tiếp thoát Arc 2 (1150..1240mm)
            float curve_sgn = -branch_sgn;
            if (e2_eff * curve_sgn >= -2.0f) {
                float r        = clamp_f((df - 1150.0f) / 90.0f, 0.0f, 1.0f);
                float base_opp = (curve_sgn > 0.0f) ? -6.0f : -3.0f;
                *gamma_ff      = curve_sgn * arc2_ff * (1.0f - r);
                set_curve_limits(curve_sgn, base_opp + (servoMaxDelta - base_opp) * r, min_srv, max_srv);
            }
        } else {
            // Nhập thẳng Arc 3 (1240..1460mm)
            float dist_fade = clamp_f((1380.0f - df) / 100.0f, 0.0f, 1.0f);
            float err_blend = clamp_f((e2_eff * branch_sgn - 1.0f) / 4.0f, 0.0f, 1.0f);
            *gamma_ff       = branch_sgn * 10.0f * dist_fade * err_blend;
        }
        return;
    }

    // Đoạn 4 & 5: Đường thẳng cuối & vùng rà về đích
    float v_k2      = 1500.0f / fmaxf(v_eff, 1500.0f);
    float rec_blend = clamp_f((abs_e2 - 6.0f) / 6.0f, 0.0f, 1.0f);
    *k2_mult  = (1.0f - rec_blend) * v_k2 + rec_blend * 1.35f;
    *k3_mult  = clamp_f(actualSpeedMmS / 1000.0f, 0.30f, 1.85f);
    *trim_deg = s_straight_trim_deg;

    float st4_delta = (abs_e2 > 10.0f) ? 30.0f
                    : (abs_e2 > 5.5f)  ? 18.0f
                    : (trackStage == 5 || actualSpeedMS < 0.65f) ? 8.0f : 14.0f;
    *min_srv = SERVO_STRAIGHT_DEG - st4_delta;
    *max_srv = SERVO_STRAIGHT_DEG + st4_delta;
}

void lyapunov_update_controller(float dt, long enc_pulses, bool is_running,
                                bool steer_left_at_fork,
                                bool *out_should_stop,
                                bool *out_instant_precision_brake)
{
    if (out_should_stop)             *out_should_stop             = false;
    if (out_instant_precision_brake) *out_instant_precision_brake = false;

    int max_raw = 0, high_cnt = 0, center4_cnt = 0;
    tctr5000_analyze(&max_raw, &high_cnt, &center4_cnt);

    long enc_sync = update_stage_and_fork(enc_pulses, is_running, high_cnt, center4_cnt);

    bool is_seam = false, is_visible = false;
    if (!update_line_error(dt, enc_pulses, enc_sync, is_running, steer_left_at_fork,
                           max_raw, high_cnt, &is_seam, &is_visible,
                           out_should_stop, out_instant_precision_brake)) {
        return;
    }

    update_r500_lock(enc_pulses, &enc_sync, is_running, is_seam, is_visible, max_raw, high_cnt);

    float e2_eff = (fabsf(e2_mm) < 0.4f) ? 0.0f : e2_mm;
    float abs_e2 = fabsf(e2_eff);
    float v_eff  = is_running ? fmaxf(actualSpeedMmS, 450.0f) : 600.0f;
    float sin_e3 = clamp_f(s_de2_dt_mms / v_eff, -0.80f, 0.80f);
    e3_rad       = asinf(sin_e3);

    // Cập nhật vận tốc động cơ PI + FF (sau khi có enc_sync & e3_rad mới nhất)
    pid_update_motor_speed(dt, enc_sync, abs_e2);

    // Tính luật lái phi tuyến Lyapunov
    float k2_mult, k3_mult, gamma_ff, trim_deg, min_srv, max_srv;
    compute_stage_steering(dt, enc_pulses, enc_sync, is_running, steer_left_at_fork,
                           is_seam, is_visible, e2_eff, abs_e2, v_eff,
                           &k2_mult, &k3_mult, &gamma_ff, &trim_deg, &min_srv, &max_srv);

    float k2_active   = k2_lyapunov * k2_mult;
    float k3_adaptive = (k3_damping * k3_mult) * (v_eff / L2_SENSOR_MM);
    float omega_ctrl  = (k2_active * v_eff * e2_eff) + (k3_adaptive * sin_e3);
    float v_ctrl      = fmaxf(v_eff * cosf(e3_rad), 350.0f);
    float fb_deg      = atan2f(L1_WHEELBASE_MM * omega_ctrl, v_ctrl) * RAD_TO_DEG_F;

    float corr   = clamp_f(gamma_ff + fb_deg + trim_deg, -servoMaxDelta, servoMaxDelta);
    float target = clamp_f(SERVO_STRAIGHT_DEG - corr, min_srv, max_srv);

    // Làm mượt xoay Servo (<= 2.5°/10ms) khi rà thẳng chậm ở đoạn cuối
    if (is_running && trackStage >= 4 && abs_e2 <= 5.5f && actualSpeedMS < 0.65f) {
        target = clamp_f(target, currentServoDeg - 2.5f, currentServoDeg + 2.5f);
    }

    lyapunovCorrDeg = SERVO_STRAIGHT_DEG - target;
    if (is_running) {
        servo_set_angle_float(target);
    }
}
