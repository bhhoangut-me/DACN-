#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#define VL53L0X_I2C_ADDR                    0x29
#define VL53L0X_REG_SYSRANGE_START          0x00
#define VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR  0x0B
#define VL53L0X_REG_RESULT_INTERRUPT_STATUS 0x13
#define VL53L0X_REG_RESULT_RANGE_STATUS     0x14
#define VL53L0X_REG_IDENTIFICATION_MODEL_ID 0xC0

typedef struct {
    uint16_t raw_mm;          // Khoảng cách thô từ chip (mm)
    uint16_t cal_mm;          // Khoảng cách sau bù TOF_OFFSET_MM (9999 nếu không hợp lệ)
    uint16_t signal_rate_raw; // Cường độ phản xạ 9.7 fixed-point MCPS (128 = 1.0 MCPS)
    uint8_t  status;          // Hardware range status (11=Valid, 6=Sigma, 9=Phase)
    bool     valid;
} vl53l0x_sample_t;

esp_err_t vl53l0x_init(void);
void      vl53l0x_flush_sample(void);
bool      vl53l0x_read_sample(vl53l0x_sample_t *out_sample);
