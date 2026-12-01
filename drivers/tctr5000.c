#include "tctr5000.h"
#include "pin_config.h"
#include "robot_config.h"

#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_rom_sys.h"
#include "esp_log.h"

#ifndef ADC_ATTEN_DB_12
#define ADC_ATTEN_DB_12 ADC_ATTEN_DB_11
#endif

static const char *TAG = "TCRT5000";

int   lineAdc[8]    = {0, 0, 0, 0, 0, 0, 0, 0};
float normSensor[8] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};

static adc_oneshot_unit_handle_t adc1_handle = NULL;

static inline int median3_i(int a, int b, int c)
{
    if (a > b) { int t = a; a = b; b = t; }
    if (b > c) { int t = b; b = c; c = t; }
    if (a > b) { int t = a; a = b; b = t; }
    return b;
}

void tctr5000_init(void)
{
    adc_oneshot_unit_init_cfg_t init_config1 = {
        .unit_id  = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config1, &adc1_handle));

    // GPIO 36 tương ứng với ADC_CHANNEL_0 của ADC1 trên ESP32
    adc_oneshot_chan_cfg_t config = {
        .bitwidth = ADC_BITWIDTH_12,
        .atten    = ADC_ATTEN_DB_12,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, ADC_CHANNEL_0, &config));

    ESP_LOGI(TAG, "Da khoi tao 8 mat TCRT5000 qua HEF4051B (ADC1_CH0 + Median-of-3, GPIO %d)", PIN_MUX_Z);
}

void tctr5000_read_all(void)
{
    for (int i = 0; i < 8; i++) {
        int ch = MUX_CHANNELS[i];
        gpio_set_level(PIN_SS1, (ch & 0x01) ? 1 : 0);
        gpio_set_level(PIN_SS2, (ch & 0x02) ? 1 : 0);
        gpio_set_level(PIN_SS3, (ch & 0x04) ? 1 : 0);

        // Chờ 20us để đầu ra Multiplexer HEF4051B ổn định hoàn toàn
        esp_rom_delay_us(20);

        int raw_val = 0;
        if (adc1_handle != NULL) {
            // Đọc bỏ 1 mẫu xả tụ S&H của kênh trước (chống xuyên nhiễu giữa các mắt)
            int dummy = 0;
            adc_oneshot_read(adc1_handle, ADC_CHANNEL_0, &dummy);

            // Lọc trung vị 3 mẫu (Median-of-3): triệt tiêu 100% gai nhiễu đơn lẻ
            int s0 = 0, s1 = 0, s2 = 0;
            adc_oneshot_read(adc1_handle, ADC_CHANNEL_0, &s0);
            adc_oneshot_read(adc1_handle, ADC_CHANNEL_0, &s1);
            adc_oneshot_read(adc1_handle, ADC_CHANNEL_0, &s2);
            raw_val = median3_i(s0, s1, s2);
        }
        lineAdc[i] = raw_val;

        float denom = (float)(ADC_MAX_CAL[i] - ADC_MIN_CAL[i]);
        float norm  = 0.0f;
        if (denom > 1.0f) {
            norm = 1000.0f * ((float)(lineAdc[i] - ADC_MIN_CAL[i])) / denom;
        }
        if (norm < 0.0f)    norm = 0.0f;
        if (norm > 1000.0f) norm = 1000.0f;

        normSensor[i] = norm;
    }
}

void tctr5000_analyze(int *out_max_raw_adc, int *out_high_count, int *out_center4_high_count)
{
    int max_raw_adc        = 0;
    int high_sensor_count  = 0;
    int center4_high_count = 0;

    for (int i = 0; i < 8; i++) {
        if (lineAdc[i] > max_raw_adc) {
            max_raw_adc = lineAdc[i];
        }
        if (normSensor[i] > FORK_HIGH_THRES) {
            high_sensor_count++;
            if (i >= 2 && i <= 5) {
                center4_high_count++;
            }
        }
    }

    if (out_max_raw_adc)        *out_max_raw_adc        = max_raw_adc;
    if (out_high_count)         *out_high_count         = high_sensor_count;
    if (out_center4_high_count) *out_center4_high_count = center4_high_count;
}
