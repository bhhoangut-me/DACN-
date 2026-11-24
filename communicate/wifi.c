#include "wifi.h"
#include "robot_config.h"

#include <string.h>
#include "nvs_flash.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_wifi.h"
#include "esp_log.h"

static const char *TAG = "WIFI_AP";

void wifi_init_softap(void)
{
    // 1. Khởi tạo bộ nhớ NVS cần thiết cho Wi-Fi driver của ESP-IDF
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // 2. Khởi tạo TCP/IP stack và Event Loop mặc định
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    // 3. Cấu hình thông số điểm phát Wi-Fi SoftAP
    wifi_config_t wifi_config = {
        .ap = {
            .ssid = WIFI_SSID_DEFAULT,
            .ssid_len = (uint8_t)strlen(WIFI_SSID_DEFAULT),
            .channel = 1,
            .password = WIFI_PASS_DEFAULT,
            .max_connection = WIFI_MAX_STA_CONN,
            .authmode = WIFI_AUTH_WPA_WPA2_PSK,
            .pmf_cfg = {
                .required = false,
            },
        },
    };

    if (strlen(WIFI_PASS_DEFAULT) == 0) {
        wifi_config.ap.authmode = WIFI_AUTH_OPEN;
    }

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "Da phat Wi-Fi SoftAP thanh cong. SSID: %s | PASS: %s | IP: 192.168.4.1",
             WIFI_SSID_DEFAULT, WIFI_PASS_DEFAULT);
}
