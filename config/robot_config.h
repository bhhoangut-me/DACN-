#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// =========================================================================
// 1. CẤU HÌNH WI-FI & PHẦN CỨNG CƠ BẢN
// =========================================================================
#define WIFI_SSID_DEFAULT       "Robot_DACN_Test"
#define WIFI_PASS_DEFAULT       "12345678"
#define WIFI_MAX_STA_CONN       4

#define OPTO_INVERT_LOGIC       true    // Đảo logic PWM cho mạch cách ly quang Opto
#define SERVO_PWM_FREQ          300     // Tần số 300Hz cho Digital Servo JX PDI-1181MG
#define SERVO_STRAIGHT_DEG      90.0f   // Góc trung tâm đi thẳng cố định

#define MOTOR_FREQ              20000   // Tần số PWM động cơ 20kHz
#define MOTOR_RES_BITS          8       // Độ phân giải PWM 8-bit (0..255)

// =========================================================================
// 2. THÔNG SỐ HÌNH HỌC, ĐỘNG CƠ PI + FF & CƠ KHÍ ROBOT
// =========================================================================
#define WHEEL_DIAMETER_MM       80.0f       // Đường kính bánh xe D = 80mm
#define WHEEL_CIRCUM_MM         251.3274f   // Chu vi bánh xe = PI * 80mm
#define GEAR_RATIO_DIFF         2.5f        // Tỉ số truyền hộp vi sai
#define PULSES_PER_WHEEL_REV    1000.0f     // 400 PPR (x4) * 2.5 = 1000 xung/vòng bánh

#define L1_WHEELBASE_MM         225.0f      // Khoảng cách trục sau -> trục lái trước (l1)
#define L2_SENSOR_MM            110.0f      // Khoảng cách trục sau -> thanh cảm biến (l2)

#define KP_MOTOR_DEFAULT        0.2089f     // Hệ số tỉ lệ PI động cơ
#define KI_MOTOR_DEFAULT        1.4412f     // Hệ số tích phân PI động cơ
#define ACCEL_RAMP_MS2          2.0f        // Gia tốc tăng tốc mượt trên đường thẳng đầu (2.0 m/s^2)
#define STAGE4_ACCEL_RAMP_MS2   4.8f        // Gia tốc bứt tốc nhanh riêng cho đường thẳng cuối sau R800 (4.8 m/s^2)
#define CURVE_ACCEL_RAMP_MS2    0.75f       // Gia tốc tăng tốc êm trong cua (giữ tải bánh lái trước N2)

#ifndef M_PI_F
#define M_PI_F                  3.14159265358979323846f
#endif

// =========================================================================
// 3. MỐC XUNG ENCODER (ENC_X4) PHÂN ĐOẠN QUỸ ĐẠO SA BÀN (BẢN FINAL)
// =========================================================================
#define ENC_TOF_SCAN_START      5500L   // Bắt đầu bật cảm biến VL53L0X (~1380 mm - cửa sổ hẹp bám sát vùng vật cản)
#define ENC_TOF_SCAN_END        7800L   // Tắt cảm biến VL53L0X (~1960 mm - bao trọn vùng vật cản thật ~6500..7350)
#define ENC_SEAM_FILTER_START   8000L   // Bắt đầu vùng lọc nhiễu mối ghép bàn trước cua R500
#define ENC_R500_ENTRY          8700L   // Điểm bắt đầu giảm tốc sớm hơn ~7.5cm chuẩn bị vào cua phải R500 (giữ Peak < 20mm)
#define ENC_R500_DETECT_NOMINAL 9950L   // Mốc xung danh định khi bộ ước lượng độ cong chốt cua R500 (đồng bộ điểm 1)
#define ENC_R500_OFFSET_MIN     -400L   // Giới hạn bù âm tối đa nếu đặt xe nhích lên trước (~-10 cm)
#define ENC_R500_OFFSET_MAX     850L    // Giới hạn bù dương tối đa nếu đặt xe lùi sau / trượt bánh đề pa gắt (Acc=4.0 -> ~+750 xung)
#define ENC_R500_CORE_START     10000L  // Điểm bắt đầu khóa trần nhả lái giữ cung tròn R500
#define ENC_R500_ACCEL_START    15600L  // Chỉ cho phép tăng tốc ở 850 xung cuối cửa thoát R500 (tránh mất bám bánh trước trượt +18mm!)
#define ENC_R500_CORE_END       15850L  // Bắt đầu nhả dần bù nền R500 khớp điểm hết cua thực tế (~16100, tránh kéo lệch -24mm!)
#define ENC_R500_EXIT           16450L  // Nhả hoàn toàn R500 ra đoạn thẳng ngắn để thẳng xe về 0mm trước Ngã 3 (~17200)
#define ENC_FORK_WIN_START      16600L  // Mở cửa sổ Ngã 3 sau mối ghép bàn (~16100..16500), kết hợp xác nhận 2 khung hình liên tiếp!
#define ENC_FORK_DETECT_NOMINAL 16900L  // Mốc xung danh định thực đo khi chạm Ngã 3 (~16655..17092 -> đồng bộ điểm 2 chuẩn xác)
#define ENC_FORK_WIN_END        19600L  // Cửa sổ kết thúc nhận diện Ngã 3 (~4925 mm)
#define ENC_R800_ACCEL_START    21300L  // Dự phòng mốc tăng tốc thoát R800 theo enc_sync nếu không qua Ngã 3
#define ENC_R800_END                    22700L  // Dự phòng kết thúc R800 theo enc_sync (~16900 + 1460mm)
#define R800_END_AFTER_FORK_MM          1460.0f // Mốc thoát trọn R800 (gồm đoạn nhập thẳng) đo chính xác từ Ngã 3 (không lệ thuộc SyncOff)
#define ENC_FINAL_SLOWDOWN              24200L  // Dự phòng phanh giảm tốc theo enc_sync nếu không qua Ngã 3
#define ENC_FINAL_CRAWL                 25000L  // Dự phòng rà đích theo enc_sync
#define FINAL_SLOWDOWN_AFTER_FORK_MM    1800.0f // Mốc kích Đoạn 5 & nạp chốt dừng tức khắc (~56cm trước vạch đích thực tế ~2355..2380mm)
#define FINAL_CRAWL_AFTER_FORK_MM       2000.0f // 35..38cm cuối trước đích: rà ổn định <= endCrawlSpeedMS (0.26 m/s) dừng chết vạch đích
#define ENC_INSTANT_STOP_ARM            25000L  // Từ mốc này trở đi (hoặc trackStage==5), hễ 8 mắt toàn trắng là phanh dừng tức khắc

// =========================================================================
// 4. CHUẨN HÓA 8 MẮT TCRT5000 & LỌC TÍN HIỆU
// =========================================================================
#define NORM_NOISE_FLOOR        80.0f   // Ngưỡng cắt nhiễu nền trắng trên thang [0..1000]
#define FORK_HIGH_THRES         420.0f  // Ngưỡng xác nhận mắt cảm biến ở mức CAO (Đen) tại Ngã 3
#define RAW_LOST_THRES          280     // Ngưỡng ADC thô xác nhận 8 mắt toàn trắng

#define ALPHA_DE2               0.40f   // Hệ số lọc vận tốc ngang de2/dt
#define ALPHA_SPEED             0.30f   // Hệ số lọc thông thấp vận tốc xe

extern const float SENSOR_POS_MM[8];
extern const int   ADC_MIN_CAL[8];
extern const int   ADC_MAX_CAL[8];

// =========================================================================
// 5. THÔNG SỐ THỜI GIAN VÒNG LẶP, BẢO VỆ MẤT LINE & CẢM BIẾN VL53L0X
// =========================================================================
#define LOST_LINE_FINISH_MS     150UL   // Mất line trên đoạn thẳng đầu > 0.15s -> Dừng an toàn
#define LOST_LINE_EDGE_MS       950UL   // Cho phép 0.95s kéo lại line nếu cua gắt trượt qua mép
#define CONTROL_LOOP_MS         10UL    // Chu kỳ lấy mẫu & điều khiển 10ms (100Hz)
#define OBSTACLE_LOOP_MS        20UL    // Chu kỳ đọc cảm biến VL53L0X 20ms (50Hz)
#define STATE_LOOP_MS           20UL    // Chu kỳ cập nhật máy trạng thái 20ms (50Hz)

#define TOF_OFFSET_MM           -56     // Offset hiệu chuẩn tĩnh (-56mm theo mục 5.4.6 báo cáo)
#define OBS_MIN_MM_DEFAULT      320     // Cận dưới lọc nhiễu vật cản (loại bỏ giá trị rác gần như 219mm)
#define OBS_MAX_MM_DEFAULT      750     // Cận trên ngưỡng phát hiện vật cản nhánh gần (bao trọn cụm đo thực tế ~580..700mm)
#define OBS_MIN_HITS            2       // Yêu cầu >= 2 mẫu hợp lệ LIÊN TIẾP trong dải [min..max] để chống nhiễu 1 khung hình
#define OBS_MAX_JUMP_MM         120     // Độ nhảy tối đa cho phép giữa 2 mẫu liên tiếp trên vật cản thật (mm)

// =========================================================================
// 6. BỘ NHỚ GHI DỮ LIỆU THỰC NGHIỆM (DATA LOGGER 100Hz XUẤT FILE .TXT)
// =========================================================================
#define MAX_LOG_SAMPLES         1600    // Tối đa 1600 mẫu (16 giây ở tần số lấy mẫu 100Hz)

typedef struct __attribute__((packed)) {
    uint32_t time_ms;       // Thời gian lấy mẫu từ lúc START (ms)
    uint32_t enc_raw_x4;    // Xung encoder thô (x4, đếm lên từ 0)
    float    speed_ms;      // Tốc độ thực tế của xe tại thời điểm lấy mẫu (m/s)
    uint16_t adc[8];        // Trạng thái analog 8 mắt dò line (M1..M8)
    float    servo_deg;     // Góc xoay thực tế của Servo lúc đó (độ)
    float    e2_mm;         // Sai số lệch ngang e2 (mm)
    float    e3_rad;        // Sai số góc hướng e3 (rad)
    uint16_t dist_mm;       // Khoảng cách cảm biến (+56mm offset; 9999=Out of range; 0=Đã tắt)
} LogSample;

extern LogSample logBuffer[MAX_LOG_SAMPLES];
extern int       logCount;

// =========================================================================
// 7. CÁC BIẾN CẤU HÌNH ĐỘNG (CHỈNH TRỰC TIẾP TRÊN WEB DASHBOARD)
// =========================================================================
extern float maxRunTimeSec;     // Thời gian chạy tối đa bảo vệ xe (10.0 giây)
extern float pulsesPerWheelRev; // Số xung encoder trên 1 vòng bánh xe (1000.0f)
extern float mmPerPulse;        // Quãng đường đi được trên 1 xung encoder (mm)

// Các mức vận tốc xe (m/s) & gia tốc (m/s^2) theo phân đoạn sa bàn (Slow in, Fast out)
extern float targetSpeedMS;     // Vận tốc đường thẳng mục tiêu (2.10 m/s)
extern float r500EntrySpeedMS;  // Vận tốc riêng ~20cm cửa cua R500 (0.76 m/s - giữ Peak < 20mm)
extern float r500SpeedMS;       // Vận tốc giữa cua tròn R500 (0.85 m/s)
extern float r500ExitSpeedMS;   // Vận tốc tăng dần thoát cua R500 (1.20 m/s)
extern float r800SpeedMS;       // Vận tốc qua Ngã 3 & vào cua R800 (0.85 m/s)
extern float r800ExitSpeedMS;   // Vận tốc tăng dần thoát cua R800 (1.30 m/s)
extern float endSlowSpeedMS;    // Vận tốc đoạn cuối sau R800 (0.50 m/s)
extern float endCrawlSpeedMS;   // Vận tốc rà sát vạch đích ~25cm cuối (0.26 m/s)
extern float straightAccelMS2;  // Gia tốc tăng tốc trên đường thẳng (mặc định 2.00 m/s^2)
extern float curveAccelMS2;     // Gia tốc tăng tốc êm trong cua R500/R800 (mặc định 0.75 m/s^2)

// Bộ thông số Lyapunov cơ sở & Gain riêng cho R500, R800
extern float k2_lyapunov;       // Hệ số kéo tâm e2 cơ sở (0.000075)
extern float k3_damping;        // Hệ số giảm chấn hướng e3 cơ sở (1.03)
extern float servoMaxDelta;     // Giới hạn góc xoay Servo tối đa (+-45.0 độ: 45..135 độ)
extern float maskForkDistMm;    // Đoạn che mắt tại Ngã 3 (240 mm)

extern float r500K2Boost;       // Hệ số khuếch đại k2 tăng thêm trong cua R500 (1.70)
extern float r500K3Gain;        // Hệ số nhân giảm chấn k3 khi vào cua R500 (1.35)
extern float r800K2Boost;       // Hệ số khuếch đại k2 tăng thêm trong cua R800 (1.00)
extern float r800K3Gain;        // Hệ số nhân giảm chấn k3 trong cua R800 (1.20)

extern int   obsMinMm;          // Cận dưới khoảng cách vật cản hợp lệ (mặc định 320mm - lọc nhiễu gần)
extern int   obsThresMm;        // Cận trên khoảng cách vật cản hợp lệ (mặc định 680mm)
extern long  tofScanStartEnc;   // Mốc xung Encoder bắt đầu quét VL53L0X (mặc định 4500)
extern long  tofScanEndEnc;     // Mốc xung Encoder kết thúc quét VL53L0X (mặc định 7200)
extern float E2_OFFSET;         // Độ lệch bù tâm cảm biến line (mm)

/**
 * @brief Khởi tạo các thông số cấu hình mặc định (bản Final) và bộ đệm dữ liệu
 */
void robot_config_init(void);

/**
 * @brief Ghi 1 mẫu dữ liệu thực nghiệm (kèm cột Dist_mm) vào RAM (100Hz - mỗi 10ms)
 */
void robot_config_record_sample(uint32_t elapsed_ms, uint32_t raw_pulses_up,
                                float speed_ms, const int line_adc[8],
                                float servo_deg, float e2_val, float e3_val,
                                uint16_t dist_mm);

/**
 * @brief Xóa bộ đệm ghi dữ liệu khi bắt đầu lượt chạy mới
 */
void robot_config_clear_log(void);

#ifdef __cplusplus
}
#endif

#endif // ROBOT_CONFIG_H
