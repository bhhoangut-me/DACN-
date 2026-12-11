#include "robot_config.h"

// Tọa độ ngang 8 mắt TCRT5000 (mm) & hiệu chuẩn ADC nền trắng/vạch đen (h = 7mm)
const float SENSOR_POS_MM[8] = {-28.0f, -20.0f, -12.0f, -4.0f, 4.0f, 12.0f, 20.0f, 28.0f};
const int   ADC_MIN_CAL[8]   = {40, 33, 44, 41, 30, 37, 45, 48};
const int   ADC_MAX_CAL[8]   = {1837, 1324, 1801, 1750, 1472, 1522, 1870, 2191};

// Thông số vận tốc, gia tốc & điều khiển mặc định
float maxRunTimeSec     = 10.0f;
float pulsesPerWheelRev = PULSES_PER_WHEEL_REV;
float mmPerPulse        = WHEEL_CIRCUM_MM / PULSES_PER_WHEEL_REV;

float targetSpeedMS     = 2.00f;
float r500EntrySpeedMS  = 0.76f;
float r500SpeedMS       = 0.85f;
float r500ExitSpeedMS   = 1.20f;
float r800SpeedMS       = 0.85f;
float r800ExitSpeedMS   = 1.30f;
float endSlowSpeedMS    = 0.50f;
float endCrawlSpeedMS   = 0.26f;
float straightAccelMS2  = ACCEL_RAMP_MS2;
float curveAccelMS2     = CURVE_ACCEL_RAMP_MS2;

float k2_lyapunov       = 0.000075f;
float k3_damping        = 1.03f;
float servoMaxDelta     = 45.0f;
float maskForkDistMm    = 240.0f;

float r500K2Boost       = 1.70f;
float r500K3Gain        = 1.35f;
float r800K2Boost       = 1.00f;
float r800K3Gain        = 1.20f;

int   obsMinMm          = OBS_MIN_MM_DEFAULT;
int   obsThresMm        = OBS_MAX_MM_DEFAULT;
long  tofScanStartEnc   = ENC_TOF_SCAN_START;
long  tofScanEndEnc     = ENC_TOF_SCAN_END;
float E2_OFFSET         = 0.0f;

LogSample logBuffer[MAX_LOG_SAMPLES];
int       logCount = 0;

void robot_config_init(void)
{
    mmPerPulse = WHEEL_CIRCUM_MM / pulsesPerWheelRev;
    robot_config_clear_log();
}

void robot_config_clear_log(void)
{
    logCount = 0;
}

void robot_config_record_sample(uint32_t elapsed_ms, uint32_t raw_pulses_up,
                                float speed_ms, const int line_adc[8],
                                float servo_deg, float e2_val, float e3_val,
                                uint16_t dist_mm)
{
    if (logCount >= MAX_LOG_SAMPLES) {
        return;
    }

    LogSample *s  = &logBuffer[logCount++];
    s->time_ms    = elapsed_ms;
    s->enc_raw_x4 = raw_pulses_up;
    s->speed_ms   = speed_ms;
    for (int i = 0; i < 8; i++) {
        s->adc[i] = (uint16_t)line_adc[i];
    }
    s->servo_deg  = servo_deg;
    s->e2_mm      = e2_val;
    s->e3_rad     = e3_val;
    s->dist_mm    = dist_mm;
}
