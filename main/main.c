#include "esp_log.h"
#include "pin_config.h"
#include "robot_config.h"
#include "jgb37_encoder.h"
#include "jgb37_motor.h"
#include "servo.h"
#include "tctr5000.h"
#include "vl53l0x.h"
#include "pid.h"
#include "lyapunov.h"
#include "wifi.h"
#include "web_server.h"
#include "obstacle_task.h"
#include "state_task.h"
#include "control_task.h"

static const char *TAG = "ROBOT_MAIN";

void app_main(void)
{
    ESP_LOGI(TAG, "=========================================================");
    ESP_LOGI(TAG, "  KHOI DONG HE THONG ROBOT DO LINE & TRANH VAT CAN DACN  ");
    ESP_LOGI(TAG, "=========================================================");

    // 1. Khởi tạo cấu hình thông số robot & chân cắm GPIO an toàn
    robot_config_init();
    pin_config_init();

    // 2. Khởi tạo các ngoại vi cơ cấu chấp hành & cảm biến (Drivers)
    jgb37_motor_init();
    servo_init();
    jgb37_encoder_init();
    tctr5000_init();

    // 3. Khởi tạo các bộ điều khiển (PID & Lyapunov)
    pid_init();
    lyapunov_init();

    // 4. Khởi tạo máy trạng thái & Mutex đồng bộ trước khi bật các Task và Web Server
    state_task_init();    // 50Hz  (20ms) trên Core 0 - Quản lý trạng thái, Mutex & bảo vệ thời gian
    obstacle_task_init(); // 50Hz  (20ms) trên Core 0 - Đọc VL53L0X & chọn nhánh
    control_task_init();  // 100Hz (10ms) trên Core 1 - Đọc TCRT5000, Encoder, Lyapunov & Ghi mẫu

    // 5. Khởi tạo giao tiếp Wi-Fi SoftAP & HTTP Web Server Dashboard
    wifi_init_softap();
    web_server_init();

    ESP_LOGI(TAG, "He thong da san sang! Truy cap http://192.168.4.1 de dieu khien.");
}
