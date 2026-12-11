#include "tctr5000.h"
#include "pin_config.h"
#include "robot_config.h"

#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_rom_sys.h"
#include "esp_log.h"

static const char *TAG = "TCRT5000";

int   lineAdc[8]    = {0};
float normSensor[8] = {0.0f};

static adc_oneshot_unit_handle_t s_adc1 = NULL;

static inline int median3_i(int a, int b, int c)
{
    if (a > b) { int t = a; a = b; b = t; }
    if (b > c) { int t = b; b = c; c = t; }
    if (a > b) { int t = a; a = b; b = t; }
    return b;
}

void tctr5000_init(void)
{
    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id  = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &s_adc1));

    adc_oneshot_chan_cfg_t ch_cfg = {
        .bitwidth = ADC_BITWIDTH_12,
        .atten    = ADC_ATTEN_DB_12,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc1, ADC_CHANNEL_0, &ch_cfg));

    ESP_LOGI(TAG, "Da khoi tao 8 mat TCRT5000 (ADC1_CH0 + Median-of-3, GPIO %d)", PIN_MUX_Z);
}

void tctr5000_read_all(void)
{
    for (int i = 0; i < 8; i++) {
        int ch = MUX_CHANNELS[i];
        gpio_set_level(PIN_SS1, (ch >> 0) & 1);
        gpio_set_level(PIN_SS2, (ch >> 1) & 1);
        gpio_set_level(PIN_SS3, (ch >> 2) & 1);
        esp_rom_delay_us(20); // Chờ ổn định đầu ra HEF4051B

        int raw = 0;
        if (s_adc1 != NULL) {
            int dummy = 0, s0 = 0, s1 = 0, s2 = 0;
            adc_oneshot_read(s_adc1, ADC_CHANNEL_0, &dummy); // Xả tụ S&H kênh trước
            adc_oneshot_read(s_adc1, ADC_CHANNEL_0, &s0);
            adc_oneshot_read(s_adc1, ADC_CHANNEL_0, &s1);
            adc_oneshot_read(s_adc1, ADC_CHANNEL_0, &s2);
            raw = median3_i(s0, s1, s2);
        }
        lineAdc[i] = raw;

        float denom   = (float)(ADC_MAX_CAL[i] - ADC_MIN_CAL[i]);
        float norm    = (denom > 1.0f) ? (1000.0f * (float)(raw - ADC_MIN_CAL[i]) / denom) : 0.0f;
        normSensor[i] = clamp_f(norm, 0.0f, 1000.0f);
    }
}

void tctr5000_analyze(int *out_max_raw_adc, int *out_high_count, int *out_center4_high_count)
{
    int max_raw = 0, high_cnt = 0, center4_cnt = 0;
    for (int i = 0; i < 8; i++) {
        if (lineAdc[i] > max_raw) max_raw = lineAdc[i];
        if (normSensor[i] > FORK_HIGH_THRES) {
            high_cnt++;
            if (i >= 2 && i <= 5) center4_cnt++;
        }
    }
    if (out_max_raw_adc)        *out_max_raw_adc        = max_raw;
    if (out_high_count)         *out_high_count         = high_cnt;
    if (out_center4_high_count) *out_center4_high_count = center4_cnt;
}
