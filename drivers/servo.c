#include "servo.h"
#include "pin_config.h"
#include "robot_config.h"

#include <math.h>
#include "driver/ledc.h"
#include "esp_log.h"

static const char *TAG = "SERVO_DRV";

#define SERVO_LEDC_MODE    LEDC_LOW_SPEED_MODE
#define SERVO_LEDC_TIMER   LEDC_TIMER_1
#define SERVO_LEDC_CHANNEL LEDC_CHANNEL_2
#define SERVO_MAX_DUTY     (1U << 14)

float currentServoDeg = SERVO_STRAIGHT_DEG;

void servo_init(void)
{
    ledc_timer_config_t timer = {
        .speed_mode      = SERVO_LEDC_MODE,
        .duty_resolution = LEDC_TIMER_14_BIT,
        .timer_num       = SERVO_LEDC_TIMER,
        .freq_hz         = SERVO_PWM_FREQ,
        .clk_cfg         = LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer));

    ledc_channel_config_t ch = {
        .gpio_num   = PIN_SERVO,
        .speed_mode = SERVO_LEDC_MODE,
        .channel    = SERVO_LEDC_CHANNEL,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = SERVO_LEDC_TIMER,
        .duty       = 0,
        .hpoint     = 0
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch));

    servo_set_angle_float(SERVO_STRAIGHT_DEG);
    ESP_LOGI(TAG, "Da khoi tao Servo %dHz tren GPIO %d", SERVO_PWM_FREQ, PIN_SERVO);
}

void servo_set_angle_float(float degree)
{
    degree = clamp_f(degree, SERVO_STRAIGHT_DEG - servoMaxDelta, SERVO_STRAIGHT_DEG + servoMaxDelta);
    currentServoDeg = degree;

    int pulse_us = clamp_i((int)roundf(500.0f + (degree / 180.0f) * 2000.0f), 500, 2500);
    uint32_t duty = (uint32_t)roundf(((float)pulse_us * (float)SERVO_PWM_FREQ * (float)SERVO_MAX_DUTY) / 1000000.0f);
    if (duty >= SERVO_MAX_DUTY) duty = SERVO_MAX_DUTY - 1;

    ledc_set_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL, duty);
    ledc_update_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL);
}
