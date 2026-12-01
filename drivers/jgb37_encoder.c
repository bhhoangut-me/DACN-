#include "jgb37_encoder.h"
#include "pin_config.h"
#include "robot_config.h"

#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "soc/gpio_struct.h"
#include "soc/gpio_reg.h"
#include "esp_attr.h"
#include "esp_log.h"

static const char *TAG = "JGB37_ENC";

volatile long encoderPulses   = 0;
volatile long encoderAbsSteps = 0;
static volatile uint8_t prevEncState = 0;

static portMUX_TYPE encoder_spinlock = portMUX_INITIALIZER_UNLOCKED;

static const int8_t QUAD_TABLE[16] DRAM_ATTR = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};

long  lastEncoderPulses        = 0;
long  runStartPulses           = 0;
volatile long currentRunPulses = 0;

float distanceMm        = 0.0f;
float wheelRpm          = 0.0f;
float motorRpm          = 0.0f;
float actualSpeedMmS    = 0.0f;
float actualSpeedMS     = 0.0f;

static void IRAM_ATTR isr_encoder_x4(void *arg)
{
    (void)arg;
    uint32_t in1 = REG_READ(GPIO_IN1_REG);
    uint8_t a = (in1 >> (PIN_ENC_A - 32)) & 0x01;
    uint8_t b = (in1 >> (PIN_ENC_B - 32)) & 0x01;
    uint8_t curState = (uint8_t)((a << 1) | b);

    portENTER_CRITICAL_ISR(&encoder_spinlock);
    uint8_t idx = (uint8_t)((prevEncState << 2) | curState);
    int8_t dir = QUAD_TABLE[idx];

    if (dir != 0) {
        encoderPulses += dir;
        encoderAbsSteps++;
        prevEncState = curState;
    } else if (curState != prevEncState) {
        encoderAbsSteps++;
        prevEncState = curState;
    }
    portEXIT_CRITICAL_ISR(&encoder_spinlock);
}

void jgb37_encoder_init(void)
{
    gpio_config_t enc_io_conf = {
        .pin_bit_mask = (1ULL << PIN_ENC_A) | (1ULL << PIN_ENC_B),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE, // GPIO 34, 35 là input-only, có trở kéo lên ngoài trên mạch
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_ANYEDGE
    };
    gpio_config(&enc_io_conf);

    uint8_t a = (uint8_t)gpio_get_level(PIN_ENC_A);
    uint8_t b = (uint8_t)gpio_get_level(PIN_ENC_B);
    prevEncState = (uint8_t)((a << 1) | b);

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
    portENTER_CRITICAL(&encoder_spinlock);
    long signedP = labs(encoderPulses);
    long absP    = encoderAbsSteps;
    portEXIT_CRITICAL(&encoder_spinlock);

    // Chỉ chuyển sang dùng absP khi đứt 1 dây kênh A/B hoàn toàn (signedP gần bằng 0);
    // Tuyệt đối không nhảy sang absP giữa chừng để tránh nhiễu EMI làm nhảy cóc xung gây bo cua sớm!
    if (signedP < 20L && absP > 60L) {
        return absP;
    }
    return signedP;
}

void jgb37_encoder_reset_run(void)
{
    portENTER_CRITICAL(&encoder_spinlock);
    encoderPulses   = 0;
    encoderAbsSteps = 0;
    portEXIT_CRITICAL(&encoder_spinlock);

    runStartPulses    = 0;
    lastEncoderPulses = 0;
    currentRunPulses  = 0;

    distanceMm        = 0.0f;
    actualSpeedMmS    = 0.0f;
    actualSpeedMS     = 0.0f;
    wheelRpm          = 0.0f;
    motorRpm          = 0.0f;
}

long jgb37_encoder_update(float dt)
{
    long curPulses   = jgb37_encoder_get_reliable_pulses();
    long totalPulses = labs(curPulses - runStartPulses);
    currentRunPulses = totalPulses;

    mmPerPulse       = WHEEL_CIRCUM_MM / pulsesPerWheelRev;
    distanceMm       = (float)totalPulses * mmPerPulse;

    long diffPulses   = labs(curPulses - lastEncoderPulses);
    lastEncoderPulses = curPulses;

    if (dt > 0.0001f) {
        float rawWheelRps = ((float)diffPulses / pulsesPerWheelRev) / dt;
        float rawSpeedMmS = rawWheelRps * WHEEL_CIRCUM_MM;

        actualSpeedMmS    = ALPHA_SPEED * rawSpeedMmS + (1.0f - ALPHA_SPEED) * actualSpeedMmS;
        actualSpeedMS     = actualSpeedMmS / 1000.0f;
        wheelRpm          = (actualSpeedMmS / WHEEL_CIRCUM_MM) * 60.0f;
        motorRpm          = wheelRpm * GEAR_RATIO_DIFF;
    }

    return totalPulses;
}
