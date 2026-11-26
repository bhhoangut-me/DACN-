#include "obstacle_task.h"
#include "vl53l0x.h"
#include "robot_config.h"
#include "jgb37_encoder.h"
#include "state_task.h"
#include "web_server.h"

#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

static const char *TAG = "OBSTACLE_TASK";

// Ngưỡng tín hiệu phản xạ mạnh (9.7 fixed-point MCPS: 45 / 128 = 0.352 MCPS)
// Khi xe chạy tốc độ cao > 2.0 m/s lướt qua trụ D=50mm trong cửa sổ hẹp [5500..7800]:
// 1 mẫu status == 11 (Range Valid) có cường độ >= 0.35 MCPS trong dải [320..680mm]
// đủ bằng chứng vật lý xác nhận trụ trắng nhánh gần (vật cản nhánh xa 1300mm < 0.05 MCPS, không khí ~0.01 MCPS)
#define OBS_STRONG_SINGLE_SIG_RAW   45

volatile bool     tofHwReady        = false;
volatile bool     tofActiveInStage1 = true;
volatile uint16_t currentDistMm     = 9999;
volatile int      obsHitCount       = 0;
volatile bool     selectLeftBranch  = false;

static int        s_consecutive_hits = 0;
static int        s_miss_streak      = 0;
static uint16_t   s_prev_valid_mm    = 0;
static bool       s_was_in_window    = false;

void obstacle_task_reset(void)
{
    obsHitCount        = 0;
    s_consecutive_hits = 0;
    s_miss_streak      = 0;
    s_prev_valid_mm    = 0;
    s_was_in_window    = false;
    selectLeftBranch   = false;
    tofActiveInStage1  = false;
    currentDistMm      = 0;
}

bool obstacle_is_near_branch_blocked(void)
{
    return selectLeftBranch;
}

uint16_t obstacle_get_distance_mm(void)
{
    return currentDistMm;
}

static void obstacle_task_loop(void *arg)
{
    (void)arg;

    while (1) {
        // Tạm dừng đọc I2C khi đang nạp OTA
        if (isOtaInProgress) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        if (!tofHwReady) {
            currentDistMm = 9999;
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        // Khi xe ĐANG CHẠY: chỉ kích hoạt VL53L0X trong đúng cửa sổ hẹp xung quanh vị trí vật cản
        // [tofScanStartEnc .. tofScanEndEnc] (mặc định 5500..7800 xung) để tối ưu độ sạch ở tốc độ 2.1 m/s!
        if (isRunning) {
            long enc = currentRunPulses;
            if (enc < tofScanStartEnc) {
                tofActiveInStage1  = false;
                s_was_in_window    = false;
                currentDistMm      = 0;
                s_consecutive_hits = 0;
                s_miss_streak      = 0;
                s_prev_valid_mm    = 0;
                vTaskDelay(pdMS_TO_TICKS(10));
                continue;
            }
            if (enc > tofScanEndEnc) {
                tofActiveInStage1 = false;
                s_was_in_window   = false;
                currentDistMm     = 0;
                vTaskDelay(pdMS_TO_TICKS(50));
                continue;
            }

            // Vừa mới bước vào cửa sổ quét -> Xóa mẫu cũ tồn dư trước khi đọc mẫu mới đầu tiên
            if (!s_was_in_window) {
                s_was_in_window = true;
                vl53l0x_flush_sample();
            }
        } else {
            s_was_in_window = false;
        }

        // Đang đứng yên (chế độ test trên Dashboard) hoặc đang nằm trong cửa sổ quét vật cản
        tofActiveInStage1 = true;

        vl53l0x_sample_t sample;
        bool got_frame = vl53l0x_read_sample(&sample);

        // Kiểm tra lại mốc Encoder sau khi hoàn thành phép đo
        if (isRunning && (currentRunPulses < tofScanStartEnc || currentRunPulses > tofScanEndEnc)) {
            tofActiveInStage1 = false;
            currentDistMm     = 0;
            continue;
        }

        if (got_frame && sample.valid) {
            uint16_t dist_cal = sample.cal_mm;
            currentDistMm = dist_cal;

            if (isRunning && (currentRunPulses >= tofScanStartEnc) && (currentRunPulses <= tofScanEndEnc)) {
                // Ghi log chẩn đoán ngắn gọn trên Serial (chỉ trong cửa sổ hẹp ~0.28s, không ảnh hưởng Core 1)
                ESP_LOGI(TAG, "Win Enc=%ld raw=%u cal=%u st=%u sig=%.2fMCPS",
                         currentRunPulses, sample.raw_mm, dist_cal, sample.status,
                         (float)sample.signal_rate_raw / 128.0f);

                // BỘ LỌC 2 TẦNG TỐC ĐỘ CAO (không cần giảm tốc xe):
                // - Mọi mẫu đều bắt buộc nằm trong dải [obsMinMm .. obsThresMm] (320..680mm) & không phải status=9
                // - TẦNG A (Phản xạ mạnh chắc chắn): 1 mẫu status == 11 và sig >= 0.35 MCPS -> Chốt ngay!
                // - TẦNG B (Phản xạ vừa / mép trụ): yêu cầu >= OBS_MIN_HITS (2) mẫu cách nhau <= 120mm (cho phép rớt tối đa 1 khung 9999 xen giữa)
                if ((int)dist_cal >= obsMinMm && (int)dist_cal <= obsThresMm) {
                    s_miss_streak = 0;

                    bool strong_clean_hit = (sample.status == 11) && (sample.signal_rate_raw >= OBS_STRONG_SINGLE_SIG_RAW);
                    if (strong_clean_hit) {
                        s_consecutive_hits = (s_consecutive_hits < OBS_MIN_HITS) ? OBS_MIN_HITS : (s_consecutive_hits + 1);
                        s_prev_valid_mm    = dist_cal;
                    } else if (s_consecutive_hits == 0) {
                        s_consecutive_hits = 1;
                        s_prev_valid_mm    = dist_cal;
                    } else {
                        int diff_mm = abs((int)dist_cal - (int)s_prev_valid_mm);
                        if (diff_mm <= OBS_MAX_JUMP_MM) {
                            s_consecutive_hits++;
                        } else {
                            s_consecutive_hits = 1;
                        }
                        s_prev_valid_mm = dist_cal;
                    }

                    if (s_consecutive_hits > obsHitCount) {
                        obsHitCount = s_consecutive_hits;
                    }

                    if (s_consecutive_hits >= OBS_MIN_HITS) {
                        selectLeftBranch = true; // Xác nhận chắc chắn có vật cản nhánh gần -> Chọn nhánh TRÁI
                    }
                } else {
                    // Ngoài dải [obsMinMm .. obsThresMm] (ví dụ rác 219mm < 320mm) -> Reset ngay
                    s_consecutive_hits = 0;
                    s_miss_streak      = 0;
                    s_prev_valid_mm    = 0;
                }
            }
        } else {
            currentDistMm = 9999;
            if (isRunning) {
                // Nếu chip đọc được raw < 1200mm nhưng bị lọc rớt (ví dụ status=7/9) thì in log để dễ soi
                if (got_frame && sample.raw_mm > 0 && sample.raw_mm < 1200) {
                    ESP_LOGI(TAG, "Drop Enc=%ld raw=%u st=%u sig=%.2fMCPS",
                             currentRunPulses, sample.raw_mm, sample.status,
                             (float)sample.signal_rate_raw / 128.0f);
                }

                if (s_consecutive_hits > 0) {
                    // Cho phép rớt tối đa 1 khung hình (20ms) do rung/lệch thân xe; rớt 2 khung liên tiếp (40ms) mới reset
                    s_miss_streak++;
                    if (s_miss_streak > 1) {
                        s_consecutive_hits = 0;
                        s_miss_streak      = 0;
                        s_prev_valid_mm    = 0;
                    }
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

void obstacle_task_init(void)
{
    obstacle_task_reset();
    tofHwReady = (vl53l0x_init() == ESP_OK);

    xTaskCreatePinnedToCore(
        obstacle_task_loop,
        "ToF_50Hz_Task",
        4096,
        NULL,
        1,
        NULL,
        0 // Chạy trên Core 0 tách biệt hoàn toàn với vòng điều khiển 100Hz trên Core 1
    );

    ESP_LOGI(TAG, "Da khoi tao ToF_50Hz_Task (Bandpass %d..%dmm, Hits>=%d, Strong>=0.35MCPS, Win %ld..%ld) tren Core 0 (Ready=%s).",
             obsMinMm, obsThresMm, OBS_MIN_HITS, tofScanStartEnc, tofScanEndEnc,
             tofHwReady ? "YES" : "NO");
}
