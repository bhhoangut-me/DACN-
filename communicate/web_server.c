#include "web_server.h"
#include "dashboard.h"
#include "robot_config.h"
#include "jgb37_encoder.h"
#include "jgb37_motor.h"
#include "servo.h"
#include "tctr5000.h"
#include "pid.h"
#include "lyapunov.h"
#include "obstacle_task.h"
#include "state_task.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_http_server.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_system.h"
#include "esp_log.h"

static const char *TAG = "WEB_SERVER";
static httpd_handle_t s_server = NULL;
volatile bool isOtaInProgress  = false;

static inline float clamp_val(float v, float min_v, float max_v)
{
    if (v < min_v) return min_v;
    if (v > max_v) return max_v;
    return v;
}

static esp_err_t send_json_response(httpd_req_t *req)
{
    float elapsed = state_task_get_elapsed_sec();
    long total_p  = labs(jgb37_encoder_get_reliable_pulses() - runStartPulses);

    float preview_servo = clamp_val(SERVO_STRAIGHT_DEG - lyapunovCorrDeg,
                                    SERVO_STRAIGHT_DEG - servoMaxDelta,
                                    SERVO_STRAIGHT_DEG + servoMaxDelta);

    char buf[1200];
    snprintf(buf, sizeof(buf),
        "{\"run\":%s,\"manual\":%s,\"time\":%.1f,\"stg\":%d,"
        "\"dist\":%.1f,\"pulses\":%ld,\"lcnt\":%d,"
        "\"ms\":%.3f,\"vcmd\":%.2f,\"mrpm\":%.0f,\"mref\":%.0f,\"cpwm\":%d,"
        "\"vstr\":%.2f,\"vr5in\":%.2f,\"vr500\":%.2f,\"vr5out\":%.2f,\"vr800\":%.2f,\"vr8out\":%.2f,\"vend\":%.2f,\"vcrawl\":%.2f,"
        "\"accstr\":%.2f,\"acccur\":%.2f,"
        "\"sdeg\":%.1f,\"e2\":%.2f,\"e3d\":%.2f,"
        "\"k2\":%.6f,\"k3\":%.2f,\"mask\":%.0f,"
        "\"r5k2\":%.2f,\"r5k3\":%.2f,\"r8k2\":%.2f,\"r8k3\":%.2f,"
        "\"tof\":%u,\"obsmin\":%d,\"obsthr\":%d,\"ohit\":%d,\"leftb\":%s,\"tofs\":%ld,\"tofe\":%ld,"
        "\"line\":[%d,%d,%d,%d,%d,%d,%d,%d]}",
        isRunning ? "true" : "false", isManualMode ? "true" : "false", elapsed, trackStage,
        distanceMm, total_p, logCount,
        actualSpeedMS, isRunning ? cmdSpeedMS : targetSpeedMS, motorRpm, motorRpmRef, currentPwm,
        targetSpeedMS, r500EntrySpeedMS, r500SpeedMS, r500ExitSpeedMS, r800SpeedMS, r800ExitSpeedMS, endSlowSpeedMS, endCrawlSpeedMS,
        straightAccelMS2, curveAccelMS2,
        (isRunning || isManualMode) ? currentServoDeg : preview_servo, e2_mm, e3_rad * (180.0f / M_PI_F),
        k2_lyapunov, k3_damping, maskForkDistMm,
        r500K2Boost, r500K3Gain, r800K2Boost, r800K3Gain,
        (unsigned int)currentDistMm, obsMinMm, obsThresMm, obsHitCount, selectLeftBranch ? "true" : "false",
        tofScanStartEnc, tofScanEndEnc,
        lineAdc[0], lineAdc[1], lineAdc[2], lineAdc[3],
        lineAdc[4], lineAdc[5], lineAdc[6], lineAdc[7]
    );

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t handle_root(httpd_req_t *req)
{
    const char *html = dashboard_get_html();
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    return httpd_resp_send(req, html, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t handle_data(httpd_req_t *req)
{
    return send_json_response(req);
}

static esp_err_t handle_toggle(httpd_req_t *req)
{
    state_task_toggle_robot();
    return send_json_response(req);
}

static esp_err_t handle_zero(httpd_req_t *req)
{
    lyapunov_zero_center();
    return send_json_response(req);
}

static esp_err_t handle_mode(httpd_req_t *req)
{
    char query[64] = {0};
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        char param[16];
        if (httpd_query_key_value(query, "manual", param, sizeof(param)) == ESP_OK) {
            state_task_set_manual_mode(atoi(param) != 0);
        }
    }
    return send_json_response(req);
}

static esp_err_t handle_manual(httpd_req_t *req)
{
    int   pwm        = manualPwmCmd;
    float deg        = manualServoDeg;
    bool  hard_brake = false;

    char query[128] = {0};
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        char param[32];
        if (httpd_query_key_value(query, "pwm", param, sizeof(param)) == ESP_OK) {
            pwm = atoi(param);
        }
        if (httpd_query_key_value(query, "deg", param, sizeof(param)) == ESP_OK) {
            deg = strtof(param, NULL);
        }
        if (httpd_query_key_value(query, "brake", param, sizeof(param)) == ESP_OK) {
            hard_brake = (atoi(param) != 0);
        }
    }

    state_task_manual_control(pwm, deg, hard_brake);

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, "{\"ok\":true}", HTTPD_RESP_USE_STRLEN);
}

static esp_err_t handle_reset_enc(httpd_req_t *req)
{
    state_task_manual_reset_encoder();
    return send_json_response(req);
}

static esp_err_t handle_set(httpd_req_t *req)
{
    char query[512] = {0};
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        char param[64];

        if (httpd_query_key_value(query, "vstr", param, sizeof(param)) == ESP_OK) {
            targetSpeedMS = clamp_val(strtof(param, NULL), 0.30f, 2.60f);
        }
        if (httpd_query_key_value(query, "vr5in", param, sizeof(param)) == ESP_OK) {
            r500EntrySpeedMS = clamp_val(strtof(param, NULL), 0.30f, 1.80f);
        }
        if (httpd_query_key_value(query, "vr500", param, sizeof(param)) == ESP_OK) {
            r500SpeedMS = clamp_val(strtof(param, NULL), 0.30f, 1.80f);
        }
        if (httpd_query_key_value(query, "vr5out", param, sizeof(param)) == ESP_OK) {
            r500ExitSpeedMS = clamp_val(strtof(param, NULL), 0.30f, 2.20f);
        }
        if (httpd_query_key_value(query, "vr800", param, sizeof(param)) == ESP_OK) {
            r800SpeedMS = clamp_val(strtof(param, NULL), 0.30f, 1.80f);
        }
        if (httpd_query_key_value(query, "vr8out", param, sizeof(param)) == ESP_OK) {
            r800ExitSpeedMS = clamp_val(strtof(param, NULL), 0.30f, 2.20f);
        }
        if (httpd_query_key_value(query, "vend", param, sizeof(param)) == ESP_OK) {
            endSlowSpeedMS = clamp_val(strtof(param, NULL), 0.20f, 1.20f);
        }
        if (httpd_query_key_value(query, "vcrawl", param, sizeof(param)) == ESP_OK) {
            endCrawlSpeedMS = clamp_val(strtof(param, NULL), 0.15f, 0.80f);
        }
        if (httpd_query_key_value(query, "accstr", param, sizeof(param)) == ESP_OK) {
            straightAccelMS2 = clamp_val(strtof(param, NULL), 0.30f, 8.00f);
        }
        if (httpd_query_key_value(query, "acccur", param, sizeof(param)) == ESP_OK) {
            curveAccelMS2 = clamp_val(strtof(param, NULL), 0.15f, 4.00f);
        }
        if (httpd_query_key_value(query, "k2", param, sizeof(param)) == ESP_OK) {
            k2_lyapunov = strtof(param, NULL);
        }
        if (httpd_query_key_value(query, "k3", param, sizeof(param)) == ESP_OK) {
            k3_damping = clamp_val(strtof(param, NULL), 0.05f, 5.0f);
        }
        if (httpd_query_key_value(query, "r5k2", param, sizeof(param)) == ESP_OK) {
            r500K2Boost = clamp_val(strtof(param, NULL), 0.0f, 4.0f);
        }
        if (httpd_query_key_value(query, "r5k3", param, sizeof(param)) == ESP_OK) {
            r500K3Gain = clamp_val(strtof(param, NULL), 0.1f, 4.0f);
        }
        if (httpd_query_key_value(query, "r8k2", param, sizeof(param)) == ESP_OK) {
            r800K2Boost = clamp_val(strtof(param, NULL), 0.0f, 4.0f);
        }
        if (httpd_query_key_value(query, "r8k3", param, sizeof(param)) == ESP_OK) {
            r800K3Gain = clamp_val(strtof(param, NULL), 0.1f, 4.0f);
        }
        if (httpd_query_key_value(query, "mask", param, sizeof(param)) == ESP_OK) {
            maskForkDistMm = clamp_val(strtof(param, NULL), 0.0f, 800.0f);
        }
        if (httpd_query_key_value(query, "obsmin", param, sizeof(param)) == ESP_OK) {
            int mn = atoi(param);
            if (mn < 50)   mn = 50;
            if (mn > 1500) mn = 1500;
            obsMinMm = mn;
        }
        if (httpd_query_key_value(query, "obsthr", param, sizeof(param)) == ESP_OK) {
            int th = atoi(param);
            if (th < 100)  th = 100;
            if (th > 2000) th = 2000;
            obsThresMm = th;
        }
        if (obsMinMm > obsThresMm) {
            obsMinMm = obsThresMm;
        }
        if (httpd_query_key_value(query, "tofs", param, sizeof(param)) == ESP_OK) {
            long s = atol(param);
            if (s < 0) s = 0;
            if (s > ENC_R500_ENTRY) s = ENC_R500_ENTRY;
            tofScanStartEnc = s;
        }
        if (httpd_query_key_value(query, "tofe", param, sizeof(param)) == ESP_OK) {
            long e = atol(param);
            if (e < 0) e = 0;
            if (e > ENC_R500_ENTRY) e = ENC_R500_ENTRY;
            tofScanEndEnc = e;
        }
        if (tofScanEndEnc < tofScanStartEnc) {
            tofScanEndEnc = tofScanStartEnc;
        }
    }

    return send_json_response(req);
}

static esp_err_t handle_export_txt(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=\"Du_lieu_thuc_nghiem_robot.txt\"");

    // Dòng 1: Ghi lại toàn bộ điều kiện đầu vào lúc thử nghiệm
    char cond_line[600];
    snprintf(cond_line, sizeof(cond_line),
             "# Dieu kien: V_thang=%.2fm/s | V_R500=%.2f/%.2f->%.2fm/s | V_R800=%.2f->%.2fm/s | V_cuoi=%.2f->%.2fm/s | Acc(Str=%.2f,Cur=%.2f) | PI(Kp=%.4f,Ki=%.4f) | k2=%.6f | k3=%.2f | R500(BoostK2=%.2f,GainK3=%.2f,SyncOff=%+ld) | R800(BoostK2=%.2f,GainK3=%.2f) | ToF_Win=%ld..%ld | VatCan=%d..%dmm(Hit=%d/%d->%s)\r\n",
             targetSpeedMS, r500EntrySpeedMS, r500SpeedMS, r500ExitSpeedMS, r800SpeedMS, r800ExitSpeedMS, endSlowSpeedMS, endCrawlSpeedMS,
             straightAccelMS2, curveAccelMS2,
             KP_MOTOR_DEFAULT, KI_MOTOR_DEFAULT,
             k2_lyapunov, k3_damping,
             r500K2Boost, r500K3Gain, r500EncOffset,
             r800K2Boost, r800K3Gain,
             tofScanStartEnc, tofScanEndEnc,
             obsMinMm, obsThresMm, obsHitCount, OBS_MIN_HITS,
             selectLeftBranch ? "TRAI" : "PHAI");
    httpd_resp_sendstr_chunk(req, cond_line);

    // Dòng 2: Tiêu đề các cột dữ liệu (kèm cột Dist_mm ở cuối)
    const char *header = "Time_s\tEnc_x4\tSpeed_m_s\tM1\tM2\tM3\tM4\tM5\tM6\tM7\tM8\tServo_Deg\te2_mm\te3_rad\te3_deg\tDist_mm\r\n";
    httpd_resp_sendstr_chunk(req, header);

    // Xuất dữ liệu theo từng khối (chunk) 20 dòng để tối ưu tốc độ truyền HTTP
    char chunk[3600];
    size_t chunk_len = 0;
    char line_buf[180];

    int total_samples = logCount;
    for (int i = 0; i < total_samples; i++) {
        const LogSample *s = &logBuffer[i];
        float time_sec = (float)s->time_ms / 1000.0f;
        float e3_deg   = s->e3_rad * (180.0f / M_PI_F);

        int n = snprintf(line_buf, sizeof(line_buf),
                         "%.3f\t%lu\t%.3f\t%u\t%u\t%u\t%u\t%u\t%u\t%u\t%u\t%.2f\t%.2f\t%.4f\t%.2f\t%u\r\n",
                         time_sec,
                         (unsigned long)s->enc_raw_x4,
                         s->speed_ms,
                         s->adc[0], s->adc[1], s->adc[2], s->adc[3],
                         s->adc[4], s->adc[5], s->adc[6], s->adc[7],
                         s->servo_deg,
                         s->e2_mm,
                         s->e3_rad,
                         e3_deg,
                         (unsigned int)s->dist_mm);

        if (n > 0 && (chunk_len + (size_t)n < sizeof(chunk))) {
            memcpy(chunk + chunk_len, line_buf, (size_t)n);
            chunk_len += (size_t)n;
        }

        if ((i % 20 == 19) || (i == total_samples - 1)) {
            chunk[chunk_len] = '\0';
            httpd_resp_sendstr_chunk(req, chunk);
            chunk_len = 0;
        }
    }

    // Kết thúc HTTP Chunked Transfer
    return httpd_resp_sendstr_chunk(req, NULL);
}

static esp_err_t handle_ota_update(httpd_req_t *req)
{
    // Khóa an toàn: Dừng xe ngay lập tức trước khi ghi Flash OTA
    if (isManualMode) {
        state_task_set_manual_mode(false);
    }
    if (isRunning) {
        state_task_stop_robot(false);
    }

    if (req->content_len <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "File OTA rong hoac khong hop le!");
        return ESP_FAIL;
    }

    const esp_partition_t *update_partition = esp_ota_get_next_update_partition(NULL);
    if (update_partition == NULL) {
        ESP_LOGE(TAG, "Khong tim thay phan vung OTA (ota_0 / ota_1) trong bang Partition!");
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                            "Bang phan vung chua ho tro OTA (can nap USB 1 lan voi partitions.csv)!");
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Bat dau nap OTA (%d bytes) vao phan vung '%s' tai offset 0x%lx...",
             req->content_len, update_partition->label, (unsigned long)update_partition->address);

    isOtaInProgress = true;
    vTaskDelay(pdMS_TO_TICKS(40)); // Chờ control_task & obstacle_task tạm dừng hoàn toàn trước khi ghi Flash

    esp_ota_handle_t update_handle = 0;
    esp_err_t err = esp_ota_begin(update_partition, OTA_WITH_SEQUENTIAL_WRITES, &update_handle);
    if (err != ESP_OK) {
        isOtaInProgress = false;
        ESP_LOGE(TAG, "esp_ota_begin that bai (%s)", esp_err_to_name(err));
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Loi khoi tao vung nho OTA!");
        return ESP_FAIL;
    }

    char *ota_buf = (char *)malloc(2048);
    if (ota_buf == NULL) {
        isOtaInProgress = false;
        esp_ota_abort(update_handle);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Khong du RAM cho bo dem OTA!");
        return ESP_FAIL;
    }

    int remaining = req->content_len;
    int chunk_cnt = 0;
    while (remaining > 0) {
        int to_read = (remaining > 2048) ? 2048 : remaining;
        int recv_len = httpd_req_recv(req, ota_buf, to_read);
        if (recv_len < 0) {
            if (recv_len == HTTPD_SOCK_ERR_TIMEOUT) {
                continue;
            }
            ESP_LOGE(TAG, "Loi nhan du lieu OTA qua HTTP!");
            free(ota_buf);
            esp_ota_abort(update_handle);
            isOtaInProgress = false;
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Mat ket noi khi nhan file OTA!");
            return ESP_FAIL;
        } else if (recv_len == 0) {
            break;
        }

        err = esp_ota_write(update_handle, (const void *)ota_buf, (size_t)recv_len);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "esp_ota_write that bai (%s)", esp_err_to_name(err));
            free(ota_buf);
            esp_ota_abort(update_handle);
            isOtaInProgress = false;
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "File .bin khong hop le hoac loi ghi Flash!");
            return ESP_FAIL;
        }

        remaining -= recv_len;
        chunk_cnt++;
        // Nhường CPU định kỳ mỗi 16KB để tránh kích hoạt Task Watchdog Timer khi ghi Flash dài
        if ((chunk_cnt & 0x07) == 0) {
            vTaskDelay(1);
        }
    }

    free(ota_buf);

    err = esp_ota_end(update_handle);
    if (err != ESP_OK) {
        isOtaInProgress = false;
        ESP_LOGE(TAG, "esp_ota_end that bai (%s)", esp_err_to_name(err));
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Xac thuc Image OTA that bai!");
        return ESP_FAIL;
    }

    err = esp_ota_set_boot_partition(update_partition);
    if (err != ESP_OK) {
        isOtaInProgress = false;
        ESP_LOGE(TAG, "esp_ota_set_boot_partition that bai (%s)", esp_err_to_name(err));
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Khong the chuyen phan vung Boot!");
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Nap OTA thanh cong! Chuan bi khoi dong lai ESP32...");
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_sendstr(req, "OK");

    vTaskDelay(pdMS_TO_TICKS(500));
    esp_restart();
    return ESP_OK;
}

esp_err_t web_server_init(void)
{
    // Xác nhận phân vùng OTA hiện tại hoạt động tốt (tránh rollback ngoài ý muốn)
    esp_ota_mark_app_valid_cancel_rollback();

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.max_uri_handlers  = 14;
    config.stack_size        = 10240;
    config.recv_wait_timeout = 15;
    config.send_wait_timeout = 15;

    esp_err_t err = httpd_start(&s_server, &config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Khong the khoi dong HTTP Server: %d", err);
        return err;
    }

    const httpd_uri_t uri_root = {
        .uri       = "/",
        .method    = HTTP_GET,
        .handler   = handle_root,
        .user_ctx  = NULL
    };
    const httpd_uri_t uri_data = {
        .uri       = "/data",
        .method    = HTTP_GET,
        .handler   = handle_data,
        .user_ctx  = NULL
    };
    const httpd_uri_t uri_toggle = {
        .uri       = "/toggle",
        .method    = HTTP_GET,
        .handler   = handle_toggle,
        .user_ctx  = NULL
    };
    const httpd_uri_t uri_zero = {
        .uri       = "/zero",
        .method    = HTTP_GET,
        .handler   = handle_zero,
        .user_ctx  = NULL
    };
    const httpd_uri_t uri_set = {
        .uri       = "/set",
        .method    = HTTP_GET,
        .handler   = handle_set,
        .user_ctx  = NULL
    };
    const httpd_uri_t uri_export = {
        .uri       = "/export.txt",
        .method    = HTTP_GET,
        .handler   = handle_export_txt,
        .user_ctx  = NULL
    };
    const httpd_uri_t uri_ota = {
        .uri       = "/ota",
        .method    = HTTP_POST,
        .handler   = handle_ota_update,
        .user_ctx  = NULL
    };
    const httpd_uri_t uri_mode = {
        .uri       = "/mode",
        .method    = HTTP_GET,
        .handler   = handle_mode,
        .user_ctx  = NULL
    };
    const httpd_uri_t uri_manual = {
        .uri       = "/manual",
        .method    = HTTP_GET,
        .handler   = handle_manual,
        .user_ctx  = NULL
    };
    const httpd_uri_t uri_reset_enc = {
        .uri       = "/reset_enc",
        .method    = HTTP_GET,
        .handler   = handle_reset_enc,
        .user_ctx  = NULL
    };

    httpd_register_uri_handler(s_server, &uri_root);
    httpd_register_uri_handler(s_server, &uri_data);
    httpd_register_uri_handler(s_server, &uri_toggle);
    httpd_register_uri_handler(s_server, &uri_zero);
    httpd_register_uri_handler(s_server, &uri_set);
    httpd_register_uri_handler(s_server, &uri_export);
    httpd_register_uri_handler(s_server, &uri_ota);
    httpd_register_uri_handler(s_server, &uri_mode);
    httpd_register_uri_handler(s_server, &uri_manual);
    httpd_register_uri_handler(s_server, &uri_reset_enc);

    ESP_LOGI(TAG, "HTTP Web Server (ban Final kem Web OTA) da khoi dong tai http://192.168.4.1/");
    return ESP_OK;
}
