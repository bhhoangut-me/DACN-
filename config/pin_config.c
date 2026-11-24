#include "pin_config.h"
#include "robot_config.h"
#include "esp_log.h"

static const char *TAG = "PIN_CONFIG";

// Bảng ánh xạ kênh HEF4051B theo đúng thứ tự vật lý từ Mắt 1 (Trái) -> Mắt 8 (Phải)
const int MUX_CHANNELS[8] = {0, 4, 2, 6, 1, 5, 3, 7};

void pin_config_init(void)
{
    // 1. Khóa an toàn chân điều khiển động cơ ngay khi cấp nguồn
    gpio_config_t motor_io_conf = {
        .pin_bit_mask = (1ULL << PIN_PWM1) | (1ULL << PIN_PWM2),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&motor_io_conf);

    int safe_level = OPTO_INVERT_LOGIC ? 1 : 0;
    gpio_set_level(PIN_PWM1, safe_level);
    gpio_set_level(PIN_PWM2, safe_level);

    // 2. Cấu hình các chân chọn kênh Multiplexer HEF4051B (SS1, SS2, SS3)
    gpio_config_t mux_io_conf = {
        .pin_bit_mask = (1ULL << PIN_SS1) | (1ULL << PIN_SS2) | (1ULL << PIN_SS3),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&mux_io_conf);
    gpio_set_level(PIN_SS1, 0);
    gpio_set_level(PIN_SS2, 0);
    gpio_set_level(PIN_SS3, 0);

    ESP_LOGI(TAG, "Da khoi tao cau hinh chan GPIO thanh cong.");
}
