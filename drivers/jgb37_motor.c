#include "jgb37_motor.h"
#include "pin_config.h"
#include "robot_config.h"

#include "driver/ledc.h"
#include "esp_log.h"

static const char *TAG = "JGB37_MOTOR";

#define MOTOR_LEDC_MODE     LEDC_LOW_SPEED_MODE
#define MOTOR_LEDC_TIMER    LEDC_TIMER_0
#define MOTOR_LEDC_CH_PWM1  LEDC_CHANNEL_0
#define MOTOR_LEDC_CH_PWM2  LEDC_CHANNEL_1

int currentPwm = 0;

static void write_channel_pwm(ledc_channel_t ch, uint32_t duty)
{
    if (duty > 255) {
        duty = 255;
    }
    uint32_t out_duty = OPTO_INVERT_LOGIC ? (255U - duty) : duty;
    ledc_set_duty(MOTOR_LEDC_MODE, ch, out_duty);
    ledc_update_duty(MOTOR_LEDC_MODE, ch);
}

void jgb37_motor_init(void)
{
    ledc_timer_config_t ledc_timer = {
        .speed_mode       = MOTOR_LEDC_MODE,
        .duty_resolution  = LEDC_TIMER_8_BIT,
        .timer_num        = MOTOR_LEDC_TIMER,
        .freq_hz          = MOTOR_FREQ,
        .clk_cfg          = LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK(ledc_timer_config(&ledc_timer));

    uint32_t safe_duty = OPTO_INVERT_LOGIC ? 255U : 0U;

    ledc_channel_config_t ch1_conf = {
        .gpio_num       = PIN_PWM1,
        .speed_mode     = MOTOR_LEDC_MODE,
        .channel        = MOTOR_LEDC_CH_PWM1,
        .intr_type      = LEDC_INTR_DISABLE,
        .timer_sel      = MOTOR_LEDC_TIMER,
        .duty           = safe_duty,
        .hpoint         = 0
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch1_conf));

    ledc_channel_config_t ch2_conf = {
        .gpio_num       = PIN_PWM2,
        .speed_mode     = MOTOR_LEDC_MODE,
        .channel        = MOTOR_LEDC_CH_PWM2,
        .intr_type      = LEDC_INTR_DISABLE,
        .timer_sel      = MOTOR_LEDC_TIMER,
        .duty           = safe_duty,
        .hpoint         = 0
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch2_conf));

    jgb37_motor_set_pwm(0);
    ESP_LOGI(TAG, "Da khoi tao PWM 20kHz 8-bit cho dong co JGB37 tren GPIO %d, %d", PIN_PWM1, PIN_PWM2);
}

void jgb37_motor_set_pwm(int pwm)
{
    if (pwm > 255) pwm = 255;
    if (pwm < -255) pwm = -255;

    currentPwm = pwm;

    if (pwm > 0) {
        write_channel_pwm(MOTOR_LEDC_CH_PWM1, (uint32_t)pwm);
        write_channel_pwm(MOTOR_LEDC_CH_PWM2, 0);
    } else if (pwm < 0) {
        write_channel_pwm(MOTOR_LEDC_CH_PWM1, 0);
        write_channel_pwm(MOTOR_LEDC_CH_PWM2, (uint32_t)(-pwm));
    } else {
        write_channel_pwm(MOTOR_LEDC_CH_PWM1, 0);
        write_channel_pwm(MOTOR_LEDC_CH_PWM2, 0);
    }
}

void jgb37_motor_brake_hard(void)
{
    currentPwm = 0;
    write_channel_pwm(MOTOR_LEDC_CH_PWM1, 255);
    write_channel_pwm(MOTOR_LEDC_CH_PWM2, 255);
}
