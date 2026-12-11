#include "jgb37_encoder.h"
#include "pin_config.h"
#include "robot_config.h"

#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "driver/gpio.h"
#include "soc/gpio_reg.h"
#include "esp_attr.h"
#include "esp_log.h"

static const char *TAG = "JGB37_ENC";

volatile long encoderPulses    = 0;
volatile long currentRunPulses = 0;

float distanceMm     = 0.0f;
float motorRpm       = 0.0f;
float actualSpeedMmS = 0.0f;
float actualSpeedMS  = 0.0f;

static volatile long    s_abs_steps  = 0;
static volatile uint8_t s_prev_state = 0;
static long             s_last_pulses = 0;
static portMUX_TYPE     s_spinlock    = portMUX_INITIALIZER_UNLOCKED;

static const int8_t QUAD_TABLE[16] DRAM_ATTR = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};

static void IRAM_ATTR isr_encoder_x4(void *arg)
{
    (void)arg;
    uint32_t in1 = REG_READ(GPIO_IN1_REG);
    uint8_t cur  = (uint8_t)((((in1 >> (PIN_ENC_A - 32)) & 1U) << 1) |
                              ((in1 >> (PIN_ENC_B - 32)) & 1U));

    portENTER_CRITICAL_ISR(&s_spinlock);
    if (cur != s_prev_state) {
        encoderPulses += QUAD_TABLE[(s_prev_state << 2) | cur];
        s_abs_steps++;
        s_prev_state = cur;
    }
    portEXIT_CRITICAL_ISR(&s_spinlock);
}

void jgb37_encoder_init(void)
{
    gpio_config_t conf = {
        .pin_bit_mask = (1ULL << PIN_ENC_A) | (1ULL << PIN_ENC_B),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE, // GPIO 34, 35 chỉ input, có trở kéo lên ngoài
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_ANYEDGE
    };
    gpio_config(&conf);

    s_prev_state = (uint8_t)((gpio_get_level(PIN_ENC_A) << 1) | gpio_get_level(PIN_ENC_B));

    esp_err_t err = gpio_install_isr_service(ESP_INTR_FLAG_IRAM);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "Loi cai dat GPIO ISR service: %d", err);
    }
    gpio_isr_handler_add(PIN_ENC_A, isr_encoder_x4, NULL);
    gpio_isr_handler_add(PIN_ENC_B, isr_encoder_x4, NULL);

    ESP_LOGI(TAG, "Da khoi tao Encoder X4 tren GPIO %d, %d", PIN_ENC_A, PIN_ENC_B);
}

long jgb37_encoder_get_reliable_pulses(void)
{
    portENTER_CRITICAL(&s_spinlock);
    long signed_p = labs(encoderPulses);
    long abs_p    = s_abs_steps;
    portEXIT_CRITICAL(&s_spinlock);

    // Chỉ dùng abs_p khi đứt hẳn 1 pha A/B (signed_p ~ 0), tránh nhiễu EMI làm nhảy xung
    return (signed_p < 20L && abs_p > 60L) ? abs_p : signed_p;
}

void jgb37_encoder_reset_run(void)
{
    portENTER_CRITICAL(&s_spinlock);
    encoderPulses = 0;
    s_abs_steps   = 0;
    portEXIT_CRITICAL(&s_spinlock);

    s_last_pulses    = 0;
    currentRunPulses = 0;
    distanceMm       = 0.0f;
    actualSpeedMmS   = 0.0f;
    actualSpeedMS    = 0.0f;
    motorRpm         = 0.0f;
}

long jgb37_encoder_update(float dt)
{
    long cur_pulses  = jgb37_encoder_get_reliable_pulses();
    currentRunPulses = cur_pulses;

    mmPerPulse = WHEEL_CIRCUM_MM / pulsesPerWheelRev;
    distanceMm = (float)cur_pulses * mmPerPulse;

    long diff_pulses = labs(cur_pulses - s_last_pulses);
    s_last_pulses    = cur_pulses;

    if (dt > 0.0001f) {
        float raw_speed_mms = ((float)diff_pulses / pulsesPerWheelRev / dt) * WHEEL_CIRCUM_MM;
        actualSpeedMmS      = ALPHA_SPEED * raw_speed_mms + (1.0f - ALPHA_SPEED) * actualSpeedMmS;
        actualSpeedMS       = actualSpeedMmS / 1000.0f;
        motorRpm            = (actualSpeedMmS / WHEEL_CIRCUM_MM) * 60.0f * GEAR_RATIO_DIFF;
    }

    return cur_pulses;
}
