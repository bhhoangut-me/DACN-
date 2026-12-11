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

// Tầng A: 1 mẫu status == 11 có cường độ >= 0.352 MCPS (45/128) trong dải [obsMinMm..obsThresMm] -> chốt ngay
#define OBS_STRONG_SINGLE_SIG_RAW   45

volatile uint16_t currentDistMm    = 9999;
volatile int      obsHitCount      = 0;
volatile bool     selectLeftBranch = false;

static bool     s_hw_ready         = false;
static int      s_consecutive_hits = 0;
static int      s_miss_streak      = 0;
static uint16_t s_prev_valid_mm    = 0;
static bool     s_was_in_window    = false;

static void reset_hit_tracker(void)
{
    s_consecutive_hits = 0;
    s_miss_streak      = 0;
    s_prev_valid_mm    = 0;
}

void obstacle_task_reset(void)
{
    obsHitCount      = 0;
    selectLeftBranch = false;
    currentDistMm    = 0;
    s_was_in_window  = false;
    reset_hit_tracker();
}

static void obstacle_task_loop(void *arg)
{
    (void)arg;

    while (1) {
        if (isOtaInProgress || !s_hw_ready) {
            if (!s_hw_ready) currentDistMm = 9999;
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        // Khi đang chạy: chỉ quét VL53L0X trong cửa sổ [tofScanStartEnc .. tofScanEndEnc]
        if (isRunning) {
            long enc = currentRunPulses;
            if (enc < tofScanStartEnc || enc > tofScanEndEnc) {
                s_was_in_window = false;
                currentDistMm   = 0;
                if (enc < tofScanStartEnc) reset_hit_tracker();
                vTaskDelay(pdMS_TO_TICKS(enc < tofScanStartEnc ? 10 : 50));
                continue;
            }
            if (!s_was_in_window) {
                s_was_in_window = true;
                vl53l0x_flush_sample();
            }
        } else {
            s_was_in_window = false;
        }

        vl53l0x_sample_t sample;
        bool got_frame = vl53l0x_read_sample(&sample);

        if (isRunning && (currentRunPulses < tofScanStartEnc || currentRunPulses > tofScanEndEnc)) {
            currentDistMm = 0;
            continue;
        }

        if (got_frame && sample.valid) {
            currentDistMm = sample.cal_mm;

            if (isRunning) {
                ESP_LOGI(TAG, "Win Enc=%ld raw=%u cal=%u st=%u sig=%.2fMCPS",
                         currentRunPulses, sample.raw_mm, sample.cal_mm, sample.status,
                         (float)sample.signal_rate_raw / 128.0f);

                if ((int)sample.cal_mm >= obsMinMm && (int)sample.cal_mm <= obsThresMm) {
                    s_miss_streak = 0;
                    bool strong   = (sample.status == 11) && (sample.signal_rate_raw >= OBS_STRONG_SINGLE_SIG_RAW);
                    if (strong) {
                        s_consecutive_hits = (s_consecutive_hits < OBS_MIN_HITS) ? OBS_MIN_HITS : (s_consecutive_hits + 1);
                    } else if (s_consecutive_hits == 0 ||
                               abs((int)sample.cal_mm - (int)s_prev_valid_mm) <= OBS_MAX_JUMP_MM) {
                        s_consecutive_hits++;
                    } else {
                        s_consecutive_hits = 1;
                    }
                    s_prev_valid_mm = sample.cal_mm;

                    if (s_consecutive_hits > obsHitCount)   obsHitCount      = s_consecutive_hits;
                    if (s_consecutive_hits >= OBS_MIN_HITS) selectLeftBranch = true;
                } else {
                    reset_hit_tracker();
                }
            }
        } else {
            currentDistMm = 9999;
            if (isRunning) {
                if (got_frame && sample.raw_mm > 0 && sample.raw_mm < 1200) {
                    ESP_LOGI(TAG, "Drop Enc=%ld raw=%u st=%u sig=%.2fMCPS",
                             currentRunPulses, sample.raw_mm, sample.status,
                             (float)sample.signal_rate_raw / 128.0f);
                }
                if (s_consecutive_hits > 0 && ++s_miss_streak > 1) {
                    reset_hit_tracker();
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

void obstacle_task_init(void)
{
    obstacle_task_reset();
    s_hw_ready = (vl53l0x_init() == ESP_OK);
    xTaskCreatePinnedToCore(obstacle_task_loop, "ToF_50Hz_Task", 4096, NULL, 1, NULL, 0);
    ESP_LOGI(TAG, "Da khoi tao ToF_50Hz_Task (%d..%dmm, Win %ld..%ld, Ready=%s).",
             obsMinMm, obsThresMm, tofScanStartEnc, tofScanEndEnc, s_hw_ready ? "YES" : "NO");
}
