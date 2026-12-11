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

static esp_err_t send_json_response(httpd_req_t *req)
{
    long  total_p       = jgb37_encoder_get_reliable_pulses();
    float preview_servo = clamp_f(SERVO_STRAIGHT_DEG - lyapunovCorrDeg,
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
        isRunning ? "true" : "false", isManualMode ? "true" : "false", state_task_get_elapsed_sec(), trackStage,
        distanceMm, total_p, logCount,
        actualSpeedMS, isRunning ? cmdSpeedMS : targetSpeedMS, motorRpm, motorRpmRef, currentPwm,
        targetSpeedMS, r500EntrySpeedMS, r500SpeedMS, r500ExitSpeedMS, r800SpeedMS, r800ExitSpeedMS, endSlowSpeedMS, endCrawlSpeedMS,
        straightAccelMS2, curveAccelMS2,
        (isRunning || isManualMode) ? currentServoDeg : preview_servo, e2_mm, e3_rad * RAD_TO_DEG_F,
        k2_lyapunov, k3_damping, maskForkDistMm,
        r500K2Boost, r500K3Gain, r800K2Boost, r800K3Gain,
        (unsigned int)currentDistMm, obsMinMm, obsThresMm, obsHitCount, selectLeftBranch ? "true" : "false",
        tofScanStartEnc, tofScanEndEnc,
        lineAdc[0], lineAdc[1], lineAdc[2], lineAdc[3], lineAdc[4], lineAdc[5], lineAdc[6], lineAdc[7]);

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t handle_root(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    return httpd_resp_send(req, dashboard_get_html(), HTTPD_RESP_USE_STRLEN);
}

static esp_err_t handle_data(httpd_req_t *req)      { return send_json_response(req); }
static esp_err_t handle_toggle(httpd_req_t *req)    { state_task_toggle_robot(); return send_json_response(req); }
static esp_err_t handle_zero(httpd_req_t *req)      { lyapunov_zero_center(); return send_json_response(req); }
static esp_err_t handle_reset_enc(httpd_req_t *req) { state_task_manual_reset_encoder(); return send_json_response(req); }

static esp_err_t handle_mode(httpd_req_t *req)
{
    char query[64] = {0}, param[16];
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
        httpd_query_key_value(query, "manual", param, sizeof(param)) == ESP_OK) {
        state_task_set_manual_mode(atoi(param) != 0);
    }
    return send_json_response(req);
}

static esp_err_t handle_manual(httpd_req_t *req)
{
    int   pwm        = manualPwmCmd;
    float deg        = manualServoDeg;
    bool  hard_brake = false;

    char query[128] = {0}, param[32];
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        if (httpd_query_key_value(query, "pwm",   param, sizeof(param)) == ESP_OK) pwm        = atoi(param);
        if (httpd_query_key_value(query, "deg",   param, sizeof(param)) == ESP_OK) deg        = strtof(param, NULL);
        if (httpd_query_key_value(query, "brake", param, sizeof(param)) == ESP_OK) hard_brake = (atoi(param) != 0);
    }
    state_task_manual_control(pwm, deg, hard_brake);

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, "{\"ok\":true}", HTTPD_RESP_USE_STRLEN);
}

static esp_err_t handle_set(httpd_req_t *req)
{
    static const struct { const char *key; float *var; float lo; float hi; } FLOAT_PARAMS[] = {
        {"vstr",   &targetSpeedMS,    0.30f, 2.60f},
        {"vr5in",  &r500EntrySpeedMS, 0.30f, 1.80f},
        {"vr500",  &r500SpeedMS,      0.30f, 1.80f},
        {"vr5out", &r500ExitSpeedMS,  0.30f, 2.20f},
        {"vr800",  &r800SpeedMS,      0.30f, 1.80f},
        {"vr8out", &r800ExitSpeedMS,  0.30f, 2.20f},
        {"vend",   &endSlowSpeedMS,   0.20f, 1.20f},
        {"vcrawl", &endCrawlSpeedMS,  0.15f, 0.80f},
        {"accstr", &straightAccelMS2, 0.30f, 8.00f},
        {"acccur", &curveAccelMS2,    0.15f, 4.00f},
        {"k3",     &k3_damping,       0.05f, 5.00f},
        {"r5k2",   &r500K2Boost,      0.00f, 4.00f},
        {"r5k3",   &r500K3Gain,       0.10f, 4.00f},
        {"r8k2",   &r800K2Boost,      0.00f, 4.00f},
        {"r8k3",   &r800K3Gain,       0.10f, 4.00f},
        {"mask",   &maskForkDistMm,   0.00f, 800.0f},
    };

    char query[512] = {0}, param[64];
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        for (size_t i = 0; i < sizeof(FLOAT_PARAMS) / sizeof(FLOAT_PARAMS[0]); i++) {
            if (httpd_query_key_value(query, FLOAT_PARAMS[i].key, param, sizeof(param)) == ESP_OK) {
                *FLOAT_PARAMS[i].var = clamp_f(strtof(param, NULL), FLOAT_PARAMS[i].lo, FLOAT_PARAMS[i].hi);
            }
        }
        if (httpd_query_key_value(query, "k2", param, sizeof(param)) == ESP_OK) {
            k2_lyapunov = strtof(param, NULL);
        }
        if (httpd_query_key_value(query, "obsmin", param, sizeof(param)) == ESP_OK) {
            obsMinMm = clamp_i(atoi(param), 50, 1500);
        }
        if (httpd_query_key_value(query, "obsthr", param, sizeof(param)) == ESP_OK) {
            obsThresMm = clamp_i(atoi(param), 100, 2000);
        }
        if (obsMinMm > obsThresMm) obsMinMm = obsThresMm;

        if (httpd_query_key_value(query, "tofs", param, sizeof(param)) == ESP_OK) {
            tofScanStartEnc = clamp_l(atol(param), 0L, ENC_R500_ENTRY);
        }
        if (httpd_query_key_value(query, "tofe", param, sizeof(param)) == ESP_OK) {
            tofScanEndEnc = clamp_l(atol(param), 0L, ENC_R500_ENTRY);
        }
        if (tofScanEndEnc < tofScanStartEnc) tofScanEndEnc = tofScanStartEnc;
    }

    return send_json_response(req);
}

static esp_err_t handle_export_txt(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=\"Du_lieu_thuc_nghiem_robot.txt\"");

    char cond_line[600];
    snprintf(cond_line, sizeof(cond_line),
             "# Dieu kien: V_thang=%.2fm/s | V_R500=%.2f/%.2f->%.2fm/s | V_R800=%.2f->%.2fm/s | V_cuoi=%.2f->%.2fm/s | Acc(Str=%.2f,Cur=%.2f) | PI(Kp=%.4f,Ki=%.4f) | k2=%.6f | k3=%.2f | R500(BoostK2=%.2f,GainK3=%.2f,SyncOff=%+ld) | R800(BoostK2=%.2f,GainK3=%.2f) | ToF_Win=%ld..%ld | VatCan=%d..%dmm(Hit=%d/%d->%s)\r\n",
             targetSpeedMS, r500EntrySpeedMS, r500SpeedMS, r500ExitSpeedMS, r800SpeedMS, r800ExitSpeedMS, endSlowSpeedMS, endCrawlSpeedMS,
             straightAccelMS2, curveAccelMS2, KP_MOTOR_DEFAULT, KI_MOTOR_DEFAULT,
             k2_lyapunov, k3_damping, r500K2Boost, r500K3Gain, r500EncOffset, r800K2Boost, r800K3Gain,
             tofScanStartEnc, tofScanEndEnc, obsMinMm, obsThresMm, obsHitCount, OBS_MIN_HITS,
             selectLeftBranch ? "TRAI" : "PHAI");
    httpd_resp_sendstr_chunk(req, cond_line);
    httpd_resp_sendstr_chunk(req, "Time_s\tEnc_x4\tSpeed_m_s\tM1\tM2\tM3\tM4\tM5\tM6\tM7\tM8\tServo_Deg\te2_mm\te3_rad\te3_deg\tDist_mm\r\n");

    char chunk[3600], line_buf[180];
    size_t chunk_len = 0;
    int total = logCount;

    for (int i = 0; i < total; i++) {
        const LogSample *s = &logBuffer[i];
        int n = snprintf(line_buf, sizeof(line_buf),
                         "%.3f\t%lu\t%.3f\t%u\t%u\t%u\t%u\t%u\t%u\t%u\t%u\t%.2f\t%.2f\t%.4f\t%.2f\t%u\r\n",
                         (float)s->time_ms / 1000.0f, (unsigned long)s->enc_raw_x4, s->speed_ms,
                         s->adc[0], s->adc[1], s->adc[2], s->adc[3], s->adc[4], s->adc[5], s->adc[6], s->adc[7],
                         s->servo_deg, s->e2_mm, s->e3_rad, s->e3_rad * RAD_TO_DEG_F, (unsigned int)s->dist_mm);

        if (n > 0 && chunk_len + (size_t)n < sizeof(chunk)) {
            memcpy(chunk + chunk_len, line_buf, (size_t)n);
            chunk_len += (size_t)n;
        }
        if ((i % 20 == 19) || (i == total - 1)) {
            chunk[chunk_len] = '\0';
            httpd_resp_sendstr_chunk(req, chunk);
            chunk_len = 0;
        }
    }
    return httpd_resp_sendstr_chunk(req, NULL);
}

static esp_err_t handle_ota_update(httpd_req_t *req)
{
    if (isManualMode) state_task_set_manual_mode(false);
    if (isRunning)    state_task_stop_robot(false);

    if (req->content_len <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "File OTA rong hoac khong hop le!");
        return ESP_FAIL;
    }

    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    if (!part) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                            "Bang phan vung chua ho tro OTA (can nap USB 1 lan voi partitions.csv)!");
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Bat dau OTA (%d bytes) -> '%s' @ 0x%lx", req->content_len, part->label, (unsigned long)part->address);

    isOtaInProgress = true;
    vTaskDelay(pdMS_TO_TICKS(40));

    esp_ota_handle_t handle = 0;
    char *buf               = NULL;
    const char *err_msg     = "Loi ghi Flash OTA!";

    if (esp_ota_begin(part, OTA_WITH_SEQUENTIAL_WRITES, &handle) != ESP_OK) {
        err_msg = "Loi khoi tao vung nho OTA!";
        goto ota_fail;
    }

    buf = (char *)malloc(2048);
    if (!buf) {
        err_msg = "Khong du RAM cho bo dem OTA!";
        goto ota_fail;
    }

    for (int rem = req->content_len, chunks = 0; rem > 0; ) {
        int rlen = httpd_req_recv(req, buf, (rem > 2048) ? 2048 : rem);
        if (rlen < 0) {
            if (rlen == HTTPD_SOCK_ERR_TIMEOUT) continue;
            err_msg = "Mat ket noi khi nhan file OTA!";
            goto ota_fail;
        }
        if (rlen == 0) break;

        if (esp_ota_write(handle, buf, (size_t)rlen) != ESP_OK) {
            err_msg = "File .bin khong hop le hoac loi ghi Flash!";
            goto ota_fail;
        }
        rem -= rlen;
        if ((++chunks & 0x07) == 0) vTaskDelay(1);
    }

    free(buf);
    buf = NULL;

    if (esp_ota_end(handle) != ESP_OK) {
        handle  = 0;
        err_msg = "Xac thuc Image OTA that bai!";
        goto ota_fail;
    }
    handle = 0;

    if (esp_ota_set_boot_partition(part) != ESP_OK) {
        err_msg = "Khong the chuyen phan vung Boot!";
        goto ota_fail;
    }

    ESP_LOGI(TAG, "Nap OTA thanh cong! Khoi dong lai ESP32...");
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_sendstr(req, "OK");
    vTaskDelay(pdMS_TO_TICKS(500));
    esp_restart();
    return ESP_OK;

ota_fail:
    if (buf)    free(buf);
    if (handle) esp_ota_abort(handle);
    isOtaInProgress = false;
    ESP_LOGE(TAG, "OTA loi: %s", err_msg);
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, err_msg);
    return ESP_FAIL;
}

esp_err_t web_server_init(void)
{
    esp_ota_mark_app_valid_cancel_rollback();

    httpd_config_t config    = HTTPD_DEFAULT_CONFIG();
    config.max_uri_handlers  = 14;
    config.stack_size        = 10240;
    config.recv_wait_timeout = 15;
    config.send_wait_timeout = 15;

    esp_err_t err = httpd_start(&s_server, &config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Khong the khoi dong HTTP Server: %d", err);
        return err;
    }

    static const httpd_uri_t ROUTES[] = {
        {"/",           HTTP_GET,  handle_root,       NULL},
        {"/data",       HTTP_GET,  handle_data,       NULL},
        {"/toggle",     HTTP_GET,  handle_toggle,     NULL},
        {"/zero",       HTTP_GET,  handle_zero,       NULL},
        {"/set",        HTTP_GET,  handle_set,        NULL},
        {"/export.txt", HTTP_GET,  handle_export_txt, NULL},
        {"/ota",        HTTP_POST, handle_ota_update, NULL},
        {"/mode",       HTTP_GET,  handle_mode,       NULL},
        {"/manual",     HTTP_GET,  handle_manual,     NULL},
        {"/reset_enc",  HTTP_GET,  handle_reset_enc,  NULL},
    };
    for (size_t i = 0; i < sizeof(ROUTES) / sizeof(ROUTES[0]); i++) {
        httpd_register_uri_handler(s_server, &ROUTES[i]);
    }

    ESP_LOGI(TAG, "HTTP Web Server + Web OTA san sang tai http://192.168.4.1/");
    return ESP_OK;
}
