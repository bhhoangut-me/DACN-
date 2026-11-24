#include "vl53l0x.h"
#include "pin_config.h"
#include "robot_config.h"

#include "driver/i2c.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "VL53L0X";

// =========================================================================
// ĐỊA CHỈ THANH GHI CHUẨN CỦA CẢM BIẾN ST VL53L0X
// =========================================================================
#define REG_SYSRANGE_START                              0x00
#define REG_SYSTEM_SEQUENCE_CONFIG                      0x01
#define REG_SYSTEM_INTERRUPT_CONFIG_GPIO                0x0A
#define REG_SYSTEM_INTERRUPT_CLEAR                      0x0B
#define REG_RESULT_INTERRUPT_STATUS                     0x13
#define REG_RESULT_RANGE_STATUS                         0x14
#define REG_FINAL_RANGE_CONFIG_MIN_COUNT_RATE_RTN_LIMIT 0x44
#define REG_MSRC_CONFIG_TIMEOUT_MACROP                  0x46
#define REG_PRE_RANGE_CONFIG_VCSEL_PERIOD               0x50
#define REG_PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI          0x51
#define REG_MSRC_CONFIG_CONTROL                         0x60
#define REG_FINAL_RANGE_CONFIG_VCSEL_PERIOD             0x70
#define REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI        0x71
#define REG_GPIO_HV_MUX_ACTIVE_HIGH                     0x84
#define REG_VHV_CONFIG_PAD_SCL_SDA__EXTSUP_HV           0x89
#define REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0            0xB0
#define REG_GLOBAL_CONFIG_REF_EN_START_SELECT           0xB6
#define REG_IDENTIFICATION_MODEL_ID                     0xC0

#define IO_TIMEOUT_MS   50

static bool    s_sensor_online = false;
static uint8_t s_stop_variable = 0;

// =========================================================================
// CÁC HÀM ĐỌC / GHI I2C CƠ SỞ
// =========================================================================
static esp_err_t write_reg(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = {reg, val};
    return i2c_master_write_to_device(I2C_MASTER_PORT, VL53L0X_I2C_ADDR,
                                      buf, sizeof(buf), pdMS_TO_TICKS(IO_TIMEOUT_MS));
}

static esp_err_t write_reg16(uint8_t reg, uint16_t val)
{
    uint8_t buf[3] = {reg, (uint8_t)((val >> 8) & 0xFF), (uint8_t)(val & 0xFF)};
    return i2c_master_write_to_device(I2C_MASTER_PORT, VL53L0X_I2C_ADDR,
                                      buf, sizeof(buf), pdMS_TO_TICKS(IO_TIMEOUT_MS));
}

static esp_err_t write_multi(uint8_t reg, const uint8_t *src, size_t len)
{
    uint8_t buf[16];
    if (len + 1 > sizeof(buf)) {
        return ESP_ERR_INVALID_SIZE;
    }
    buf[0] = reg;
    for (size_t i = 0; i < len; i++) {
        buf[i + 1] = src[i];
    }
    return i2c_master_write_to_device(I2C_MASTER_PORT, VL53L0X_I2C_ADDR,
                                      buf, len + 1, pdMS_TO_TICKS(IO_TIMEOUT_MS));
}

static esp_err_t read_reg(uint8_t reg, uint8_t *val)
{
    return i2c_master_write_read_device(I2C_MASTER_PORT, VL53L0X_I2C_ADDR,
                                        &reg, 1, val, 1, pdMS_TO_TICKS(IO_TIMEOUT_MS));
}

static esp_err_t read_reg16(uint8_t reg, uint16_t *val)
{
    uint8_t buf[2] = {0};
    esp_err_t err = i2c_master_write_read_device(I2C_MASTER_PORT, VL53L0X_I2C_ADDR,
                                                 &reg, 1, buf, 2, pdMS_TO_TICKS(IO_TIMEOUT_MS));
    if (err == ESP_OK) {
        *val = ((uint16_t)buf[0] << 8) | buf[1];
    }
    return err;
}

static esp_err_t read_multi(uint8_t reg, uint8_t *dst, size_t len)
{
    return i2c_master_write_read_device(I2C_MASTER_PORT, VL53L0X_I2C_ADDR,
                                        &reg, 1, dst, len, pdMS_TO_TICKS(IO_TIMEOUT_MS));
}

// =========================================================================
// HÀM TÍNH TOÁN TIMING BUDGET CHUẨN ST/POLOLU (20,000 us = 50Hz HIGH-SPEED)
// =========================================================================
typedef struct {
    bool tcc;
    bool msrc;
    bool dss;
    bool pre_range;
    bool final_range;
} SeqStepEnables;

typedef struct {
    uint16_t pre_range_vcsel_period_pclks;
    uint16_t final_range_vcsel_period_pclks;
    uint16_t msrc_dss_tcc_mclks;
    uint16_t pre_range_mclks;
    uint16_t final_range_mclks;
    uint32_t msrc_dss_tcc_us;
    uint32_t pre_range_us;
    uint32_t final_range_us;
} SeqStepTimeouts;

static inline uint32_t calc_macro_period(uint8_t vcsel_period_pclks)
{
    return ((((uint32_t)2304 * (vcsel_period_pclks) * 1655) + 500) / 1000);
}

static uint16_t decode_timeout(uint16_t reg_val)
{
    return (uint16_t)(((uint32_t)(reg_val & 0x00FF) << ((reg_val & 0xFF00) >> 8)) + 1);
}

static uint16_t encode_timeout(uint32_t timeout_mclks)
{
    uint32_t ls_byte = 0;
    uint16_t ms_byte = 0;

    if (timeout_mclks > 0) {
        ls_byte = timeout_mclks - 1;
        while ((ls_byte & 0xFFFFFF00UL) > 0) {
            ls_byte >>= 1;
            ms_byte++;
        }
        return (uint16_t)((ms_byte << 8) | (ls_byte & 0xFF));
    }
    return 0;
}

static uint32_t timeout_mclks_to_us(uint16_t timeout_period_mclks, uint8_t vcsel_period_pclks)
{
    uint32_t macro_period_ns = calc_macro_period(vcsel_period_pclks);
    return ((timeout_period_mclks * macro_period_ns) + 500) / 1000;
}

static uint32_t timeout_us_to_mclks(uint32_t timeout_period_us, uint8_t vcsel_period_pclks)
{
    uint32_t macro_period_ns = calc_macro_period(vcsel_period_pclks);
    return (((timeout_period_us * 1000) + (macro_period_ns / 2)) / macro_period_ns);
}

static void get_sequence_step_enables(SeqStepEnables *enables)
{
    uint8_t seq_cfg = 0;
    read_reg(REG_SYSTEM_SEQUENCE_CONFIG, &seq_cfg);

    enables->tcc         = (seq_cfg >> 4) & 0x01;
    enables->dss         = (seq_cfg >> 3) & 0x01;
    enables->msrc        = (seq_cfg >> 2) & 0x01;
    enables->pre_range   = (seq_cfg >> 6) & 0x01;
    enables->final_range = (seq_cfg >> 7) & 0x01;
}

static void get_sequence_step_timeouts(const SeqStepEnables *enables, SeqStepTimeouts *timeouts)
{
    uint8_t reg8 = 0;
    uint16_t reg16 = 0;

    read_reg(REG_PRE_RANGE_CONFIG_VCSEL_PERIOD, &reg8);
    timeouts->pre_range_vcsel_period_pclks = (uint16_t)((reg8 + 1) << 1);

    read_reg(REG_MSRC_CONFIG_TIMEOUT_MACROP, &reg8);
    timeouts->msrc_dss_tcc_mclks = (uint16_t)(reg8 + 1);
    timeouts->msrc_dss_tcc_us    = timeout_mclks_to_us(timeouts->msrc_dss_tcc_mclks,
                                                       (uint8_t)timeouts->pre_range_vcsel_period_pclks);

    read_reg16(REG_PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI, &reg16);
    timeouts->pre_range_mclks = decode_timeout(reg16);
    timeouts->pre_range_us    = timeout_mclks_to_us(timeouts->pre_range_mclks,
                                                    (uint8_t)timeouts->pre_range_vcsel_period_pclks);

    read_reg(REG_FINAL_RANGE_CONFIG_VCSEL_PERIOD, &reg8);
    timeouts->final_range_vcsel_period_pclks = (uint16_t)((reg8 + 1) << 1);

    read_reg16(REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI, &reg16);
    timeouts->final_range_mclks = decode_timeout(reg16);

    if (enables->pre_range) {
        timeouts->final_range_mclks -= timeouts->pre_range_mclks;
    }

    timeouts->final_range_us = timeout_mclks_to_us(timeouts->final_range_mclks,
                                                   (uint8_t)timeouts->final_range_vcsel_period_pclks);
}

static bool set_measurement_timing_budget(uint32_t budget_us)
{
    const uint16_t start_overhead       = 1910;
    const uint16_t end_overhead         = 960;
    const uint16_t msrc_overhead        = 660;
    const uint16_t tcc_overhead         = 590;
    const uint16_t dss_overhead         = 690;
    const uint16_t pre_range_overhead   = 660;
    const uint16_t final_range_overhead = 550;

    if (budget_us < 20000U) {
        return false;
    }

    SeqStepEnables enables;
    SeqStepTimeouts timeouts;
    get_sequence_step_enables(&enables);
    get_sequence_step_timeouts(&enables, &timeouts);

    uint32_t used_budget_us = start_overhead + end_overhead;

    if (enables.tcc) {
        used_budget_us += (timeouts.msrc_dss_tcc_us + tcc_overhead);
    }
    if (enables.dss) {
        used_budget_us += 2 * (timeouts.msrc_dss_tcc_us + dss_overhead);
    } else if (enables.msrc) {
        used_budget_us += (timeouts.msrc_dss_tcc_us + msrc_overhead);
    }
    if (enables.pre_range) {
        used_budget_us += (timeouts.pre_range_us + pre_range_overhead);
    }
    if (enables.final_range) {
        used_budget_us += final_range_overhead;
        if (used_budget_us > budget_us) {
            return false;
        }

        uint32_t final_range_timeout_us = budget_us - used_budget_us;
        uint32_t final_range_timeout_mclks =
            timeout_us_to_mclks(final_range_timeout_us, (uint8_t)timeouts.final_range_vcsel_period_pclks);

        if (enables.pre_range) {
            final_range_timeout_mclks += timeouts.pre_range_mclks;
        }

        write_reg16(REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI, encode_timeout(final_range_timeout_mclks));
    }
    return true;
}

// =========================================================================
// HIỆU CHUẨN NỘI BỘ: SPAD INFO, DEFAULT TUNING & VHV/PHASE REF CALIBRATION
// =========================================================================
static bool get_spad_info(uint8_t *count, bool *type_is_aperture)
{
    uint8_t tmp = 0;

    write_reg(0x80, 0x01);
    write_reg(0xFF, 0x01);
    write_reg(0x00, 0x00);

    write_reg(0xFF, 0x06);
    read_reg(0x83, &tmp);
    write_reg(0x83, tmp | 0x04);
    write_reg(0xFF, 0x07);
    write_reg(0x81, 0x01);

    write_reg(0x80, 0x01);
    write_reg(0x94, 0x6B);
    write_reg(0x83, 0x00);

    int timeout = 100;
    while (timeout-- > 0) {
        read_reg(0x83, &tmp);
        if (tmp != 0x00) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    if (timeout <= 0) {
        return false;
    }

    write_reg(0x83, 0x01);
    read_reg(0x92, &tmp);

    *count            = tmp & 0x7F;
    *type_is_aperture = ((tmp >> 7) & 0x01) != 0;

    write_reg(0x81, 0x00);
    write_reg(0xFF, 0x06);
    read_reg(0x83, &tmp);
    write_reg(0x83, tmp & (uint8_t)(~0x04));
    write_reg(0xFF, 0x01);
    write_reg(0x00, 0x01);
    write_reg(0xFF, 0x00);
    write_reg(0x80, 0x00);

    return true;
}

static bool perform_single_ref_calibration(uint8_t vhv_init_byte)
{
    write_reg(REG_SYSRANGE_START, (uint8_t)(0x01 | vhv_init_byte));

    uint8_t int_status = 0;
    int timeout = 100;
    while (timeout-- > 0) {
        read_reg(REG_RESULT_INTERRUPT_STATUS, &int_status);
        if ((int_status & 0x07) != 0) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    if (timeout <= 0) {
        return false;
    }

    write_reg(REG_SYSTEM_INTERRUPT_CLEAR, 0x01);
    write_reg(REG_SYSRANGE_START, 0x00);
    return true;
}

static void load_default_tuning_settings(void)
{
    static const uint8_t tuning_pairs[][2] = {
        {0xFF, 0x01}, {0x00, 0x00}, {0xFF, 0x00}, {0x09, 0x00}, {0x10, 0x00},
        {0x11, 0x00}, {0x24, 0x01}, {0x25, 0xFF}, {0x75, 0x00}, {0xFF, 0x01},
        {0x4E, 0x2C}, {0x48, 0x00}, {0x30, 0x20}, {0xFF, 0x00}, {0x30, 0x09},
        {0x54, 0x00}, {0x31, 0x04}, {0x32, 0x03}, {0x40, 0x83}, {0x46, 0x25},
        {0x60, 0x00}, {0x27, 0x00}, {0x50, 0x06}, {0x51, 0x00}, {0x52, 0x96},
        {0x56, 0x08}, {0x57, 0x30}, {0x61, 0x00}, {0x62, 0x00}, {0x64, 0x00},
        {0x65, 0x00}, {0x66, 0xA0}, {0xFF, 0x01}, {0x22, 0x32}, {0x47, 0x14},
        {0x49, 0xFF}, {0x4A, 0x00}, {0xFF, 0x00}, {0x7A, 0x0A}, {0x7B, 0x00},
        {0x78, 0x21}, {0xFF, 0x01}, {0x23, 0x34}, {0x42, 0x00}, {0x44, 0xFF},
        {0x45, 0x26}, {0x46, 0x05}, {0x40, 0x40}, {0x0E, 0x06}, {0x20, 0x1A},
        {0x43, 0x40}, {0xFF, 0x00}, {0x34, 0x03}, {0x35, 0x44}, {0xFF, 0x01},
        {0x31, 0x04}, {0x4B, 0x09}, {0x4C, 0x05}, {0x4D, 0x04}, {0xFF, 0x00},
        {0x44, 0x00}, {0x45, 0x20}, {0x47, 0x08}, {0x48, 0x28}, {0x67, 0x00},
        {0x70, 0x04}, {0x71, 0x01}, {0x72, 0xFE}, {0x76, 0x00}, {0x77, 0x00},
        {0xFF, 0x01}, {0x0D, 0x01}, {0xFF, 0x00}, {0x80, 0x01}, {0x01, 0xF8},
        {0xFF, 0x01}, {0x8E, 0x01}, {0x00, 0x01}, {0xFF, 0x00}, {0x80, 0x00}
    };

    size_t count = sizeof(tuning_pairs) / sizeof(tuning_pairs[0]);
    for (size_t i = 0; i < count; i++) {
        write_reg(tuning_pairs[i][0], tuning_pairs[i][1]);
    }
}

static void start_continuous_back_to_back(void)
{
    write_reg(0x80, 0x01);
    write_reg(0xFF, 0x01);
    write_reg(0x00, 0x00);
    write_reg(0x91, s_stop_variable);
    write_reg(0x00, 0x01);
    write_reg(0xFF, 0x00);
    write_reg(0x80, 0x00);

    // Chế độ đo liên tục Back-to-Back (50Hz với timing budget 20ms)
    write_reg(REG_SYSRANGE_START, 0x02);
}

// =========================================================================
// API CÔNG KHAI
// =========================================================================
esp_err_t vl53l0x_init(void)
{
    i2c_config_t conf = {
        .mode             = I2C_MODE_MASTER,
        .sda_io_num       = PIN_I2C_SDA,
        .scl_io_num       = PIN_I2C_SCL,
        .sda_pullup_en    = GPIO_PULLUP_ENABLE,
        .scl_pullup_en    = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
    };

    esp_err_t err = i2c_param_config(I2C_MASTER_PORT, &conf);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Loi cau hinh tham so I2C: %d", err);
        return err;
    }

    err = i2c_driver_install(I2C_MASTER_PORT, conf.mode, 0, 0, 0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "Loi cai dat I2C driver: %d", err);
        return err;
    }

    // 1. Kiểm tra Model ID của VL53L0X (chuẩn = 0xEE)
    uint8_t model_id = 0;
    err = read_reg(REG_IDENTIFICATION_MODEL_ID, &model_id);
    if (err != ESP_OK || model_id != 0xEE) {
        s_sensor_online = false;
        ESP_LOGW(TAG, "VL53L0X NOT FOUND tren SDA=%d, SCL=%d! Mac dinh re phai.",
                 PIN_I2C_SDA, PIN_I2C_SCL);
        return ESP_FAIL;
    }

    // 2. Data Init: bật chế độ I/O 2.8V & đọc stop_variable
    uint8_t tmp = 0;
    read_reg(REG_VHV_CONFIG_PAD_SCL_SDA__EXTSUP_HV, &tmp);
    write_reg(REG_VHV_CONFIG_PAD_SCL_SDA__EXTSUP_HV, tmp | 0x01);

    write_reg(0x88, 0x00); // I2C Standard Mode
    write_reg(0x80, 0x01);
    write_reg(0xFF, 0x01);
    write_reg(0x00, 0x00);
    read_reg(0x91, &s_stop_variable);
    write_reg(0x00, 0x01);
    write_reg(0xFF, 0x00);
    write_reg(0x80, 0x00);

    // Tắt kiểm tra giới hạn SIGNAL_RATE_MSRC & SIGNAL_RATE_PRE_RANGE
    read_reg(REG_MSRC_CONFIG_CONTROL, &tmp);
    write_reg(REG_MSRC_CONFIG_CONTROL, tmp | 0x12);

    // Đặt ngưỡng giới hạn cường độ tín hiệu về 0.25 MCPS (Q9.7: 0.25 * 128 = 32)
    write_reg16(REG_FINAL_RANGE_CONFIG_MIN_COUNT_RATE_RTN_LIMIT, 32);
    write_reg(REG_SYSTEM_SEQUENCE_CONFIG, 0xFF);

    // 3. Static Init: Đọc và cấu hình bản đồ SPAD chuẩn nhà sản xuất ST
    uint8_t spad_count = 0;
    bool spad_type_is_aperture = false;
    if (!get_spad_info(&spad_count, &spad_type_is_aperture)) {
        s_sensor_online = false;
        ESP_LOGE(TAG, "Loi doc SPAD info tu VL53L0X!");
        return ESP_FAIL;
    }

    uint8_t ref_spad_map[6] = {0};
    read_multi(REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0, ref_spad_map, 6);

    write_reg(0xFF, 0x01);
    write_reg(0x4F, 0x00);
    write_reg(0x4E, 0x2C);
    write_reg(0xFF, 0x00);
    write_reg(REG_GLOBAL_CONFIG_REF_EN_START_SELECT, 0xB4);

    uint8_t first_spad_to_enable = spad_type_is_aperture ? 12 : 0;
    uint8_t spads_enabled = 0;
    for (uint8_t i = 0; i < 48; i++) {
        if (i < first_spad_to_enable || spads_enabled == spad_count) {
            ref_spad_map[i / 8] &= (uint8_t)(~(1U << (i % 8)));
        } else if ((ref_spad_map[i / 8] >> (i % 8)) & 0x01) {
            spads_enabled++;
        }
    }
    write_multi(REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0, ref_spad_map, 6);

    // 4. Nạp bảng thanh ghi Tuning mặc định của ST
    load_default_tuning_settings();

    // 5. Cấu hình chân ngắt New Sample Ready (active low)
    write_reg(REG_SYSTEM_INTERRUPT_CONFIG_GPIO, 0x04);
    read_reg(REG_GPIO_HV_MUX_ACTIVE_HIGH, &tmp);
    write_reg(REG_GPIO_HV_MUX_ACTIVE_HIGH, tmp & (uint8_t)(~0x10));
    write_reg(REG_SYSTEM_INTERRUPT_CLEAR, 0x01);

    // 6. Tắt TCC & MSRC (chỉ giữ DSS + PRE_RANGE + FINAL_RANGE = 0xE8) để tối ưu tốc độ 50Hz
    write_reg(REG_SYSTEM_SEQUENCE_CONFIG, 0xE8);

    // 7. Cài đặt Timing Budget 20,000 us (20ms -> 50Hz High-Speed Mode)
    if (!set_measurement_timing_budget(VL53L0X_HIGH_SPEED_BUDGET_US)) {
        ESP_LOGW(TAG, "Khong the dat Timing Budget 20ms, dung gia tri mac dinh.");
    }

    // 8. Hiệu chuẩn nhiệt độ VHV và pha (Reference Calibration)
    write_reg(REG_SYSTEM_SEQUENCE_CONFIG, 0x01);
    if (!perform_single_ref_calibration(0x40)) {
        s_sensor_online = false;
        ESP_LOGE(TAG, "Loi hieu chuan VHV tren VL53L0X!");
        return ESP_FAIL;
    }

    write_reg(REG_SYSTEM_SEQUENCE_CONFIG, 0x02);
    if (!perform_single_ref_calibration(0x00)) {
        s_sensor_online = false;
        ESP_LOGE(TAG, "Loi hieu chuan Phase tren VL53L0X!");
        return ESP_FAIL;
    }

    // Khôi phục lại cấu hình Sequence 0xE8 & kích hoạt đo liên tục 50Hz
    write_reg(REG_SYSTEM_SEQUENCE_CONFIG, 0xE8);
    start_continuous_back_to_back();

    s_sensor_online = true;
    ESP_LOGI(TAG, "VL53L0X READY (Full ST Init + SPAD/VHV/Phase Cal + 50Hz 20ms High-Speed on SDA=%d, SCL=%d)",
             PIN_I2C_SDA, PIN_I2C_SCL);
    return ESP_OK;
}

bool vl53l0x_is_online(void)
{
    return s_sensor_online;
}

bool vl53l0x_read_distance_mm(uint16_t *out_distance_mm)
{
    if (!s_sensor_online || out_distance_mm == NULL) {
        if (out_distance_mm != NULL) {
            *out_distance_mm = 9999;
        }
        return false;
    }

    // Chờ cờ New Sample Ready (tối đa 45ms để bao phủ cả trường hợp dao động nhẹ)
    uint8_t int_status = 0;
    int timeout = 45;
    while (timeout-- > 0) {
        if (read_reg(REG_RESULT_INTERRUPT_STATUS, &int_status) != ESP_OK) {
            *out_distance_mm = 9999;
            return false;
        }
        if ((int_status & 0x07) != 0) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    if (timeout <= 0) {
        *out_distance_mm = 9999;
        return false;
    }

    uint8_t buf[12] = {0};
    if (read_multi(REG_RESULT_RANGE_STATUS, buf, sizeof(buf)) != ESP_OK) {
        *out_distance_mm = 9999;
        return false;
    }

    // Xóa cờ ngắt để chu kỳ 20ms kế tiếp chạy ngay lập tức
    write_reg(REG_SYSTEM_INTERRUPT_CLEAR, 0x01);

    uint8_t device_status     = (buf[0] & 0x78) >> 3;
    uint16_t signal_rate_mcps = ((uint16_t)buf[6] << 8) | buf[7];
    uint16_t raw_mm           = ((uint16_t)buf[10] << 8) | buf[11];

    // Chỉ chấp nhận mẫu đo có trạng thái phần cứng chuẩn Range Valid (device_status == 11, tức RangeStatus == 0)
    // Loại bỏ hoàn toàn Sigma Fail (5, 7), Phase Fail (6, 9), Signal Fail (4) gây nhiễu sượt mặt sàn,
    // đồng thời yêu cầu cường độ tín hiệu phản xạ >= 38 (~0.30 MCPS trong định dạng Q9.7)
    bool status_ok = (device_status == 11) && (signal_rate_mcps >= 38);

    if (status_ok && raw_mm > 15 && raw_mm < 8000) {
        *out_distance_mm = (uint16_t)(raw_mm + TOF_OFFSET_MM); // Cộng offset +56mm
        return true;
    }

    *out_distance_mm = 9999;
    return false;
}
