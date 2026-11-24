#include "servo.h"
#include "pin_config.h"
#include "robot_config.h"

#include <math.h>
#include "driver/ledc.h"
#include "esp_log.h"

static const char *TAG = "SERVO_DRV";

#define SERVO_LEDC_MODE     LEDC_LOW_SPEED_MODE
#define SERVO_LEDC_TIMER    LEDC_TIMER_1
#define SERVO_LEDC_CHANNEL  LEDC_CHANNEL_2
#define SERVO_LEDC_RES      LEDC_TIMER_14_BIT
#define SERVO_MAX_DUTY      (1U << 14)

float currentServoDeg = SERVO_STRAIGHT_DEG;

static void servo_write_microseconds(int pulse_us)
{
    if (pulse_us < 500)  pulse_us = 500;
    if (pulse_us > 2500) pulse_us = 2500;

    // Chu kỳ T(us) = 1,000,000 / SERVO_PWM_FREQ
    // duty = (pulse_us / T) * SERVO_MAX_DUTY
    float duty_f = ((float)pulse_us * (float)SERVO_PWM_FREQ * (float)SERVO_MAX_DUTY) / 1000000.0f;
    uint32_t duty = (uint32_t)roundf(duty_f);
    if (duty >= SERVO_MAX_DUTY) {
        duty = SERVO_MAX_DUTY - 1;
    }

    ledc_set_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL, duty);
    ledc_update_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL);
}

void servo_init(void)
{
    ledc_timer_config_t servo_timer = {
        .speed_mode      = SERVO_LEDC_MODE,
        .duty_resolution = SERVO_LEDC_RES,
        .timer_num       = SERVO_LEDC_TIMER,
        .freq_hz         = SERVO_PWM_FREQ,
        .clk_cfg         = LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK(ledc_timer_config(&servo_timer));

    ledc_channel_config_t servo_ch = {
        .gpio_num   = PIN_SERVO,
        .speed_mode = SERVO_LEDC_MODE,
        .channel    = SERVO_LEDC_CHANNEL,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = SERVO_LEDC_TIMER,
        .duty       = 0,
        .hpoint     = 0
    };
    ESP_ERROR_CHECK(ledc_channel_config(&servo_ch));

    servo_set_angle_float(SERVO_STRAIGHT_DEG);
    ESP_LOGI(TAG, "Da khoi tao Digital Servo %dHz tren GPIO %d", SERVO_PWM_FREQ, PIN_SERVO);
}

void servo_set_angle_float(float degree)
{
    float min_deg = SERVO_STRAIGHT_DEG - servoMaxDelta;
    float max_deg = SERVO_STRAIGHT_DEG + servoMaxDelta;

    if (degree < min_deg) degree = min_deg;
    if (degree > max_deg) degree = max_deg;

    currentServoDeg = degree;

    int pulse_us = (int)roundf(500.0f + (degree / 180.0f) * 2000.0f);
    servo_write_microseconds(pulse_us);
}

void servo_set_straight(void)
{
    servo_set_angle_float(SERVO_STRAIGHT_DEG);
}
