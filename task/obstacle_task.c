#include "obstacle_task.h"
#include "vl53l0x.h"
#include "robot_config.h"
#include "jgb37_encoder.h"
#include "state_task.h"
#include "web_server.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

static const char *TAG = "OBSTACLE_TASK";

volatile bool     tofHwReady        = false;
volatile bool     tofActiveInStage1 = true;
volatile uint16_t currentDistMm     = 9999;
volatile int      obsHitCount       = 0;     // Lưu chuỗi mẫu liên tiếp lớn nhất đạt được (hiển thị lên Web & Log)
volatile bool     selectLeftBranch  = false;

static int  s_consec_hits   = 0;     // Đếm số phép đo hợp lệ LIÊN TIẾP trong dải [350 .. obsThresMm]
static bool s_obs_confirmed = false; // Đã chốt phát hiện vật cản thật (>= OBS_MIN_HITS liên tiếp)

static void sync_branch_flag_from_mode(void)
{
    if (branchMode == BRANCH_MODE_FORCE_UP) {
        selectLeftBranch = true;  // Ép chạy LINE TRÊN (Rẽ Trái)
    } else if (branchMode == BRANCH_MODE_FORCE_DOWN) {
        selectLeftBranch = false; // Ép chạy LINE DƯỚI (Rẽ Phải)
    } else {
        // Chế độ AUTO: chỉ chuyển sang LINE TRÊN khi đã xác nhận >= 2 mẫu liên tiếp trúng vật cản
        selectLeftBranch = s_obs_confirmed;
    }
}

void obstacle_task_set_branch_mode(int mode)
{
    if (mode < BRANCH_MODE_AUTO || mode > BRANCH_MODE_FORCE_UP) {
        mode = BRANCH_MODE_AUTO;
    }
    branchMode = mode;
    sync_branch_flag_from_mode();
}

void obstacle_task_reset(void)
{
    obsHitCount       = 0;
    s_consec_hits     = 0;
    s_obs_confirmed   = false;
    tofActiveInStage1 = true;
    sync_branch_flag_from_mode();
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
            sync_branch_flag_from_mode();
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        // Khi đang chạy và đã chạm điểm vào cua R500 (Enc_x4 >= ENC_R500_ENTRY) -> TẮT NGAY cảm biến!
        if (isRunning && (currentRunPulses >= ENC_R500_ENTRY)) {
            tofActiveInStage1 = false;
            currentDistMm     = 0;
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        tofActiveInStage1 = true;

        uint16_t dist_with_offset = 9999;
        bool valid = vl53l0x_read_distance_mm(&dist_with_offset);

        long pulses_now = currentRunPulses;
        if (isRunning && (pulses_now >= ENC_R500_ENTRY)) {
            tofActiveInStage1 = false;
            currentDistMm     = 0;
            continue;
        }

        if (valid) {
            currentDistMm = dist_with_offset;

            // Chỉ xét vật cản khi xe đang chạy trong cửa sổ vị trí [2500 .. 8200] xung
            // và khoảng cách nằm trong dải vật lý hợp lý [350 .. obsThresMm] (loại bỏ tia sượt sàn < 350mm)
            if (isRunning && (pulses_now >= OBS_ENC_WIN_START) && (pulses_now <= OBS_ENC_WIN_END)) {
                if ((int)dist_with_offset >= OBS_MIN_VALID_MM && (int)dist_with_offset < obsThresMm) {
                    s_consec_hits++;
                    if (s_consec_hits > obsHitCount) {
                        obsHitCount = s_consec_hits;
                    }
                    if (s_consec_hits >= OBS_MIN_HITS && !s_obs_confirmed) {
                        s_obs_confirmed = true;
                        ESP_LOGI(TAG, "Xac nhan vat can (%d mau lien tiep, d=%u mm tai Enc=%ld) -> LINE TREN",
                                 s_consec_hits, dist_with_offset, pulses_now);
                    }
                } else {
                    // Khoảng cách ngoài vùng vật cản (< 350mm sượt sàn hoặc >= obsThresMm ở xa) -> reset chuỗi liên tiếp
                    s_consec_hits = 0;
                }
            } else {
                s_consec_hits = 0;
            }
        } else {
            currentDistMm = 9999;
            // Mất tín hiệu (9999 Out of Range) -> xóa ngay gai nhiễu đơn lẻ trước đó!
            s_consec_hits = 0;
        }

        // Đồng bộ cờ nhánh theo chế độ (AUTO / ÉP LINE DƯỚI / ÉP LINE TRÊN)
        sync_branch_flag_from_mode();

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

    ESP_LOGI(TAG, "Da khoi tao ToF_50Hz_Task (Chong nhieu 4 lop: 2 mau lien tiep, 350..%dmm, Enc %ld..%ld).",
             obsThresMm, OBS_ENC_WIN_START, OBS_ENC_WIN_END);
}
