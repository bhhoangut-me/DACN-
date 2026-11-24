#ifndef WEB_SERVER_H
#define WEB_SERVER_H

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// Cờ báo hiệu đang nạp OTA để tạm dừng vòng lặp đọc ADC/điều khiển tránh xung đột Flash
extern volatile bool isOtaInProgress;

/**
 * @brief Khởi tạo HTTP Web Server của ESP-IDF trên cổng 80
 *        Đăng ký đầy đủ các route: /, /data, /toggle, /zero, /set, /export.txt, /ota
 */
esp_err_t web_server_init(void);

#ifdef __cplusplus
}
#endif

#endif // WEB_SERVER_H
