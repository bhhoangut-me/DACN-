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

    char buf[1100];
    snprintf(buf, sizeof(buf),
        "{\"run\":%s,\"time\":%.1f,\"stg\":%d,"
        "\"dist\":%.1f,\"pulses\":%ld,\"lcnt\":%d,"
        "\"ms\":%.3f,\"vcmd\":%.2f,\"mrpm\":%.0f,\"mref\":%.0f,\"cpwm\":%d,"
        "\"vstr\":%.2f,\"vr500\":%.2f,\"vr800\":%.2f,\"vend\":%.2f,"
        "\"sdeg\":%.1f,\"e2\":%.2f,\"e3d\":%.2f,"
        "\"k2\":%.6f,\"k3\":%.2f,\"mask\":%.0f,"
        "\"r5k2\":%.2f,\"r5k3\":%.2f,\"r8k2\":%.2f,\"r8k3\":%.2f,"
        "\"tof\":%u,\"obsthr\":%d,\"ohit\":%d,\"leftb\":%s,\"bmode\":%d,"
        "\"line\":[%d,%d,%d,%d,%d,%d,%d,%d]}",
        isRunning ? "true" : "false", elapsed, trackStage,
        distanceMm, total_p, logCount,
        actualSpeedMS, isRunning ? cmdSpeedMS : targetSpeedMS, motorRpm, motorRpmRef, currentPwm,
        targetSpeedMS, r500SpeedMS, r800SpeedMS, endSlowSpeedMS,
        isRunning ? currentServoDeg : preview_servo, e2_mm, e3_rad * (180.0f / M_PI_F),
        k2_lyapunov, k3_damping, maskForkDistMm,
        r500K2Boost, r500K3Gain, r800K2Boost, r800K3Gain,
        (unsigned int)currentDistMm, obsThresMm, obsHitCount,
        selectLeftBranch ? "true" : "false", (int)branchMode,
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
    state_task_lock();
    lyapunov_zero_center();
    state_task_unlock();
    return send_json_response(req);
}

static esp_err_t handle_branch(httpd_req_t *req)
{
    char query[64] = {0};
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        char param[16];
        if (httpd_query_key_value(query, "mode", param, sizeof(param)) == ESP_OK) {
            int mode = atoi(param);
            state_task_lock();
            obstacle_task_set_branch_mode(mode);
            state_task_unlock();
        }
    }
    return send_json_response(req);
}

static esp_err_t handle_set(httpd_req_t *req)
{
    char query[340] = {0};
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        char param[64];

        state_task_lock();
        if (httpd_query_key_value(query, "vstr", param, sizeof(param)) == ESP_OK) {
            targetSpeedMS = clamp_val(strtof(param, NULL), 0.30f, 2.60f);
        }
        if (httpd_query_key_value(query, "vr500", param, sizeof(param)) == ESP_OK) {
            r500SpeedMS = clamp_val(strtof(param, NULL), 0.30f, 1.60f);
        }
        if (httpd_query_key_value(query, "vr800", param, sizeof(param)) == ESP_OK) {
            r800SpeedMS = clamp_val(strtof(param, NULL), 0.30f, 1.60f);
        }
        if (httpd_query_key_value(query, "vend", param, sizeof(param)) == ESP_OK) {
            endSlowSpeedMS = clamp_val(strtof(param, NULL), 0.20f, 1.20f);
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
        if (httpd_query_key_value(query, "obsthr", param, sizeof(param)) == ESP_OK) {
            int th = atoi(param);
            if (th < 100)  th = 100;
            if (th > 2000) th = 2000;
            obsThresMm = th;
        }
        if (httpd_query_key_value(query, "bmode", param, sizeof(param)) == ESP_OK) {
            obstacle_task_set_branch_mode(atoi(param));
        }
        state_task_unlock();
    }

    return send_json_response(req);
}

static esp_err_t handle_export_txt(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=\"Du_lieu_thuc_nghiem_robot.txt\"");

    const char *mode_str = "AUTO_TOF";
    if (branchMode == BRANCH_MODE_FORCE_DOWN) mode_str = "EP_LINE_DUOI(PHAI)";
    else if (branchMode == BRANCH_MODE_FORCE_UP) mode_str = "EP_LINE_TREN(TRAI)";

    // Dòng 1: Ghi lại toàn bộ điều kiện đầu vào lúc thử nghiệm (kèm Chế độ nhánh)
    char cond_line[420];
    snprintf(cond_line, sizeof(cond_line),
             "# Dieu kien: V_thang=%.2fm/s | V_R500=%.2fm/s | V_R800=%.2fm/s | V_cuoi=%.2fm/s | PI(Kp=%.4f,Ki=%.4f) | k2=%.6f | k3=%.2f | R500(BoostK2=%.2f,GainK3=%.2f) | R800(BoostK2=%.2f,GainK3=%.2f) | CheDo=%s | VatCan=%dmm(Hit=%d->%s)\r\n",
             targetSpeedMS, r500SpeedMS, r800SpeedMS, endSlowSpeedMS,
             KP_MOTOR_DEFAULT, KI_MOTOR_DEFAULT,
             k2_lyapunov, k3_damping,
             r500K2Boost, r500K3Gain,
             r800K2Boost, r800K3Gain,
             mode_str,
             obsThresMm, obsHitCount,
             selectLeftBranch ? "LINE_TREN(TRAI)" : "LINE_DUOI(PHAI)");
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
    config.max_uri_handlers  = 12;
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
    const httpd_uri_t uri_branch = {
        .uri       = "/branch",
        .method    = HTTP_GET,
        .handler   = handle_branch,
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

    httpd_register_uri_handler(s_server, &uri_root);
    httpd_register_uri_handler(s_server, &uri_data);
    httpd_register_uri_handler(s_server, &uri_toggle);
    httpd_register_uri_handler(s_server, &uri_zero);
    httpd_register_uri_handler(s_server, &uri_branch);
    httpd_register_uri_handler(s_server, &uri_set);
    httpd_register_uri_handler(s_server, &uri_export);
    httpd_register_uri_handler(s_server, &uri_ota);

    ESP_LOGI(TAG, "HTTP Web Server (ban Final kem Chon Line & Web OTA) da khoi dong tai http://192.168.4.1/");
    return ESP_OK;
}
