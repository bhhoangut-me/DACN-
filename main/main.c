#include "esp_log.h"
#include "pin_config.h"
#include "robot_config.h"
#include "jgb37_encoder.h"
#include "jgb37_motor.h"
#include "servo.h"
#include "tctr5000.h"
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
    ESP_LOGI(TAG, "=== KHOI DONG ROBOT DO LINE & TRANH VAT CAN DACN ===");

    robot_config_init();
    pin_config_init();

    jgb37_motor_init();
    servo_init();
    jgb37_encoder_init();
    tctr5000_init();

    pid_reset();
    lyapunov_init();

    wifi_init_softap();
    web_server_init();

    obstacle_task_init(); // Core 0 - 50Hz ToF VL53L0X
    state_task_init();    // Core 0 - 50Hz Giám sát & Watchdog
    control_task_init();  // Core 1 - 100Hz Dò line & Lyapunov

    ESP_LOGI(TAG, "He thong san sang! Mo http://192.168.4.1 de dieu khien.");
}
