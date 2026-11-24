#ifndef PIN_CONFIG_H
#define PIN_CONFIG_H

#include <stdint.h>
#include "driver/gpio.h"

#ifdef __cplusplus
extern "C" {
#endif

// =========================================================================
// 1. CẤU HÌNH CHÂN MULTIPLEXER HEF4051B & 8 MẮT CẢM BIẾN LINE TCRT5000
// =========================================================================
#define PIN_SS1             GPIO_NUM_17
#define PIN_SS2             GPIO_NUM_18
#define PIN_SS3             GPIO_NUM_19
#define PIN_MUX_Z           GPIO_NUM_36   // ADC1_CHANNEL_0 (SENSOR_VP)

// =========================================================================
// 2. CẤU HÌNH CHÂN ENCODER ĐỘNG CƠ JGB37-3530 (QUADRATURE X4)
// =========================================================================
#define PIN_ENC_A           GPIO_NUM_34
#define PIN_ENC_B           GPIO_NUM_35

// =========================================================================
// 3. CẤU HÌNH CHÂN ĐỘNG CƠ DC (DRV8871) & SERVO LÁI (JX PDI-1181MG)
// =========================================================================
#define PIN_PWM1            GPIO_NUM_32
#define PIN_PWM2            GPIO_NUM_33
#define PIN_SERVO           GPIO_NUM_25

// =========================================================================
// 4. CẤU HÌNH CHÂN I2C CHO CẢM BIẾN VẬT CẢN LASER VL53L0X (SDA=16, SCL=4)
// =========================================================================
#define PIN_I2C_SDA         GPIO_NUM_16
#define PIN_I2C_SCL         GPIO_NUM_4
#define I2C_MASTER_PORT     0
#define I2C_MASTER_FREQ_HZ  400000

// =========================================================================
// 5. BẢNG ÁNH XẠ KÊNH MULTIPLEXER CHO 8 MẮT TCRT5000 (M1 -> M8)
// =========================================================================
extern const int MUX_CHANNELS[8];

/**
 * @brief Khởi tạo cấu hình GPIO mặc định ban đầu cho hệ thống
 */
void pin_config_init(void);

#ifdef __cplusplus
}
#endif

#endif // PIN_CONFIG_H
