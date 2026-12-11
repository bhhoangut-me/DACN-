#pragma once

#include <stdint.h>
#include "driver/gpio.h"

// Multiplexer HEF4051B & 8 mắt cảm biến line TCRT5000
#define PIN_SS1             GPIO_NUM_17
#define PIN_SS2             GPIO_NUM_18
#define PIN_SS3             GPIO_NUM_19
#define PIN_MUX_Z           GPIO_NUM_36   // ADC1_CHANNEL_0

// Encoder động cơ JGB37-3530 (Quadrature X4)
#define PIN_ENC_A           GPIO_NUM_34
#define PIN_ENC_B           GPIO_NUM_35

// Động cơ DC (DRV8871) & Servo lái (JX PDI-1181MG)
#define PIN_PWM1            GPIO_NUM_32
#define PIN_PWM2            GPIO_NUM_33
#define PIN_SERVO           GPIO_NUM_25

// I2C cảm biến laser VL53L0X
#define PIN_I2C_SDA         GPIO_NUM_16
#define PIN_I2C_SCL         GPIO_NUM_4
#define I2C_MASTER_PORT     0
#define I2C_MASTER_FREQ_HZ  400000

extern const int MUX_CHANNELS[8];

void pin_config_init(void);
