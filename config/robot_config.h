#pragma once

#include <stdint.h>
#include <stdbool.h>

// 1. Wi-Fi & phần cứng cơ bản
#define WIFI_SSID_DEFAULT       "Robot_DACN_Test"
#define WIFI_PASS_DEFAULT       "12345678"
#define WIFI_MAX_STA_CONN       4

#define OPTO_INVERT_LOGIC       true    // Đảo logic PWM cho mạch Opto
#define SERVO_PWM_FREQ          300     // Digital Servo 300Hz
#define SERVO_STRAIGHT_DEG      90.0f   // Góc trung tâm đi thẳng
#define MOTOR_FREQ              20000   // PWM động cơ 20kHz

// 2. Thông số cơ khí & PI động cơ
#define WHEEL_CIRCUM_MM         251.3274f   // Chu vi bánh D = 80mm
#define GEAR_RATIO_DIFF         2.5f
#define PULSES_PER_WHEEL_REV    1000.0f     // 400 PPR (x4) * 2.5
#define L1_WHEELBASE_MM         225.0f      // Trục sau -> trục lái trước
#define L2_SENSOR_MM            110.0f      // Trục sau -> thanh cảm biến

#define KP_MOTOR_DEFAULT        0.2089f
#define KI_MOTOR_DEFAULT        1.4412f
#define ACCEL_RAMP_MS2          2.0f
#define CURVE_ACCEL_RAMP_MS2    0.75f

#ifndef M_PI_F
#define M_PI_F                  3.14159265358979323846f
#endif
#define RAD_TO_DEG_F            (180.0f / M_PI_F)

// 3. Mốc xung Encoder (x4) & khoảng cách phân đoạn sa bàn
#define ENC_TOF_SCAN_START      5500L
#define ENC_TOF_SCAN_END        7800L
#define ENC_SEAM_FILTER_START   8000L
#define ENC_R500_ENTRY          8700L
#define ENC_R500_DETECT_NOMINAL 9950L
#define ENC_R500_OFFSET_MIN     -400L
#define ENC_R500_OFFSET_MAX     850L
#define ENC_R500_ACCEL_START    15600L
#define ENC_R500_CORE_END       15850L
#define ENC_R500_EXIT           16450L
#define ENC_FORK_WIN_START      16600L
#define ENC_FORK_DETECT_NOMINAL 16900L
#define ENC_FORK_WIN_END        19600L
#define ENC_R800_ACCEL_START    21300L
#define ENC_R800_END            22700L
#define R800_END_AFTER_FORK_MM  1460.0f
#define ENC_FINAL_SLOWDOWN      24200L
#define ENC_FINAL_CRAWL         25000L
#define FINAL_SLOWDOWN_AFTER_FORK_MM 1800.0f
#define FINAL_CRAWL_AFTER_FORK_MM    2000.0f
#define ENC_INSTANT_STOP_ARM    25000L

// 4. Cảm biến line TCRT5000 & bộ lọc
#define NORM_NOISE_FLOOR        80.0f
#define FORK_HIGH_THRES         420.0f
#define RAW_LOST_THRES          280
#define ALPHA_DE2               0.40f
#define ALPHA_SPEED             0.30f

extern const float SENSOR_POS_MM[8];
extern const int   ADC_MIN_CAL[8];
extern const int   ADC_MAX_CAL[8];

// 5. Chu kỳ vòng lặp, bảo vệ mất line & ToF VL53L0X
#define LOST_LINE_FINISH_MS     150UL
#define LOST_LINE_EDGE_MS       950UL
#define CONTROL_LOOP_MS         10UL
#define STATE_LOOP_MS           20UL

#define TOF_OFFSET_MM           -56
#define OBS_MIN_MM_DEFAULT      320
#define OBS_MAX_MM_DEFAULT      750
#define OBS_MIN_HITS            2
#define OBS_MAX_JUMP_MM         120

// 6. Data Logger 100Hz
#define MAX_LOG_SAMPLES         1600

typedef struct __attribute__((packed)) {
    uint32_t time_ms;
    uint32_t enc_raw_x4;
    float    speed_ms;
    uint16_t adc[8];
    float    servo_deg;
    float    e2_mm;
    float    e3_rad;
    uint16_t dist_mm;
} LogSample;

extern LogSample logBuffer[MAX_LOG_SAMPLES];
extern int       logCount;

// 7. Thông số cấu hình động (chỉnh từ Web Dashboard)
extern float maxRunTimeSec;
extern float pulsesPerWheelRev;
extern float mmPerPulse;

extern float targetSpeedMS;
extern float r500EntrySpeedMS;
extern float r500SpeedMS;
extern float r500ExitSpeedMS;
extern float r800SpeedMS;
extern float r800ExitSpeedMS;
extern float endSlowSpeedMS;
extern float endCrawlSpeedMS;
extern float straightAccelMS2;
extern float curveAccelMS2;

extern float k2_lyapunov;
extern float k3_damping;
extern float servoMaxDelta;
extern float maskForkDistMm;

extern float r500K2Boost;
extern float r500K3Gain;
extern float r800K2Boost;
extern float r800K3Gain;

extern int   obsMinMm;
extern int   obsThresMm;
extern long  tofScanStartEnc;
extern long  tofScanEndEnc;
extern float E2_OFFSET;

// Hàm tiện ích dùng chung
static inline float clamp_f(float v, float lo, float hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static inline int clamp_i(int v, int lo, int hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static inline long clamp_l(long v, long lo, long hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

void robot_config_init(void);
void robot_config_clear_log(void);
void robot_config_record_sample(uint32_t elapsed_ms, uint32_t raw_pulses_up,
                                float speed_ms, const int line_adc[8],
                                float servo_deg, float e2_val, float e3_val,
                                uint16_t dist_mm);
