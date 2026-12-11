#include "vl53l0x.h"
#include "pin_config.h"
#include "robot_config.h"

#include <string.h>
#include "driver/i2c.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "VL53L0X";
static bool    s_online        = false;
static uint8_t s_stop_variable = 0;

// Ngưỡng cường độ phản xạ (9.7 MCPS: 128 = 1.0 MCPS) & Timing Budget 50Hz (20ms)
#define VL53L0X_MIN_SIGNAL_RATE_RAW    16     // ~0.125 MCPS cho status == 11
#define VL53L0X_SIGMA_FAIL_MIN_SIG_RAW 26     // ~0.203 MCPS cho mép trụ status == 6
#define VL53L0X_PRE_RANGE_SHORT_MCLKS  64UL   // Rút PRE_RANGE -> tăng gấp 2.54x photon FINAL_RANGE
#define VL53L0X_TIMING_BUDGET_US       20000UL
#define I2C_TIMEOUT_TICKS              pdMS_TO_TICKS(20)

// --- Giao tiếp thanh ghi I2C ---
static esp_err_t write_reg(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = {reg, val};
    return i2c_master_write_to_device(I2C_MASTER_PORT, VL53L0X_I2C_ADDR, buf, 2, I2C_TIMEOUT_TICKS);
}

static esp_err_t write_reg16(uint8_t reg, uint16_t val)
{
    uint8_t buf[3] = {reg, (uint8_t)(val >> 8), (uint8_t)(val & 0xFF)};
    return i2c_master_write_to_device(I2C_MASTER_PORT, VL53L0X_I2C_ADDR, buf, 3, I2C_TIMEOUT_TICKS);
}

static esp_err_t write_multi(uint8_t reg, const uint8_t *data, size_t len)
{
    if (len > 16) return ESP_ERR_INVALID_SIZE;
    uint8_t buf[17];
    buf[0] = reg;
    memcpy(&buf[1], data, len);
    return i2c_master_write_to_device(I2C_MASTER_PORT, VL53L0X_I2C_ADDR, buf, len + 1, I2C_TIMEOUT_TICKS);
}

static esp_err_t read_multi(uint8_t reg, uint8_t *data, size_t len)
{
    return i2c_master_write_read_device(I2C_MASTER_PORT, VL53L0X_I2C_ADDR, &reg, 1, data, len, I2C_TIMEOUT_TICKS);
}

static esp_err_t read_reg(uint8_t reg, uint8_t *val)   { return read_multi(reg, val, 1); }

static esp_err_t read_reg16(uint8_t reg, uint16_t *val)
{
    uint8_t buf[2] = {0};
    esp_err_t err = read_multi(reg, buf, 2);
    if (err == ESP_OK) *val = ((uint16_t)buf[0] << 8) | buf[1];
    return err;
}

static void write_pairs(const uint8_t pairs[][2], size_t count)
{
    for (size_t i = 0; i < count; i++) {
        write_reg(pairs[i][0], pairs[i][1]);
    }
}

// --- Toán học Timing Budget chuẩn ST / Pololu ---
static uint32_t macro_period_ns(uint8_t vcsel_pclks)
{
    return ((((uint32_t)2304 * vcsel_pclks * 1655) + 500) / 1000);
}

static uint16_t decode_timeout(uint16_t reg_val)
{
    return (uint16_t)(((uint16_t)(reg_val & 0x00FF) << ((reg_val & 0xFF00) >> 8)) + 1);
}

static uint16_t encode_timeout(uint32_t mclks)
{
    if (mclks == 0) return 0;
    uint32_t ls = mclks - 1;
    uint16_t ms = 0;
    while ((ls & 0xFFFFFF00UL) > 0) {
        ls >>= 1;
        ms++;
    }
    return (uint16_t)((ms << 8) | (ls & 0xFF));
}

static uint32_t mclks_to_us(uint16_t mclks, uint8_t vcsel_pclks)
{
    return ((mclks * macro_period_ns(vcsel_pclks)) + 500) / 1000;
}

static uint32_t us_to_mclks(uint32_t us, uint8_t vcsel_pclks)
{
    uint32_t mp = macro_period_ns(vcsel_pclks);
    return (((us * 1000) + (mp / 2)) / mp);
}

// --- Hiệu chuẩn SPAD, Tuning mặc định, VHV/Phase & Timing Budget ---
static bool get_spad_info(uint8_t *count, bool *is_aperture)
{
    uint8_t tmp = 0, ready = 0;
    static const uint8_t prep1[][2] = {{0x80, 0x01}, {0xFF, 0x01}, {0x00, 0x00}, {0xFF, 0x06}};
    static const uint8_t prep2[][2] = {{0xFF, 0x07}, {0x81, 0x01}, {0x80, 0x01}, {0x94, 0x6B}, {0x83, 0x00}};
    static const uint8_t done1[][2] = {{0x81, 0x00}, {0xFF, 0x06}};
    static const uint8_t done2[][2] = {{0xFF, 0x01}, {0x00, 0x01}, {0xFF, 0x00}, {0x80, 0x00}};

    write_pairs(prep1, 4);
    read_reg(0x83, &tmp);
    write_reg(0x83, tmp | 0x04);
    write_pairs(prep2, 5);

    for (int t = 0; t < 100 && ready == 0; t++) {
        if (read_reg(0x83, &ready) != ESP_OK) return false;
        if (ready == 0) vTaskDelay(pdMS_TO_TICKS(1));
    }
    if (ready == 0) return false;

    write_reg(0x83, 0x01);
    if (read_reg(0x92, &tmp) != ESP_OK) return false;

    *count       = tmp & 0x7F;
    *is_aperture = ((tmp >> 7) & 0x01) != 0;

    write_pairs(done1, 2);
    read_reg(0x83, &tmp);
    write_reg(0x83, tmp & (uint8_t)(~0x04));
    write_pairs(done2, 4);
    return true;
}

static void load_default_tuning(void)
{
    static const uint8_t tuning[][2] = {
        {0xFF,0x01}, {0x00,0x00}, {0xFF,0x00}, {0x09,0x00}, {0x10,0x00}, {0x11,0x00},
        {0x24,0x01}, {0x25,0xFF}, {0x75,0x00}, {0xFF,0x01}, {0x4E,0x2C}, {0x48,0x00},
        {0x30,0x20}, {0xFF,0x00}, {0x30,0x09}, {0x54,0x00}, {0x31,0x04}, {0x32,0x03},
        {0x40,0x83}, {0x46,0x25}, {0x60,0x00}, {0x27,0x00}, {0x50,0x06}, {0x51,0x00},
        {0x52,0x96}, {0x56,0x08}, {0x57,0x30}, {0x61,0x00}, {0x62,0x00}, {0x64,0x00},
        {0x65,0x00}, {0x66,0xA0}, {0xFF,0x01}, {0x22,0x32}, {0x47,0x14}, {0x49,0xFF},
        {0x4A,0x00}, {0xFF,0x00}, {0x7A,0x0A}, {0x7B,0x00}, {0x78,0x21}, {0xFF,0x01},
        {0x23,0x34}, {0x42,0x00}, {0x44,0xFF}, {0x45,0x26}, {0x46,0x05}, {0x40,0x40},
        {0x0E,0x06}, {0x20,0x1A}, {0x43,0x40}, {0xFF,0x00}, {0x34,0x03}, {0x35,0x44},
        {0xFF,0x01}, {0x31,0x04}, {0x4B,0x09}, {0x4C,0x05}, {0x4D,0x04}, {0xFF,0x00},
        {0x44,0x00}, {0x45,0x20}, {0x47,0x08}, {0x48,0x28}, {0x67,0x00}, {0x70,0x04},
        {0x71,0x01}, {0x72,0xFE}, {0x76,0x00}, {0x77,0x00}, {0xFF,0x01}, {0x0D,0x01},
        {0xFF,0x00}, {0x80,0x01}, {0x01,0xF8}, {0xFF,0x01}, {0x8E,0x01}, {0x00,0x01},
        {0xFF,0x00}, {0x80,0x00}
    };
    write_pairs(tuning, sizeof(tuning) / sizeof(tuning[0]));
}

static bool perform_single_ref_cal(uint8_t vhv_init_byte)
{
    write_reg(VL53L0X_REG_SYSRANGE_START, (uint8_t)(0x01 | vhv_init_byte));
    uint8_t status = 0;
    for (int t = 0; t < 200 && (status & 0x07) == 0; t++) {
        if (read_reg(VL53L0X_REG_RESULT_INTERRUPT_STATUS, &status) != ESP_OK) return false;
        if ((status & 0x07) == 0) vTaskDelay(pdMS_TO_TICKS(1));
    }
    if ((status & 0x07) == 0) return false;
    write_reg(VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR, 0x01);
    write_reg(VL53L0X_REG_SYSRANGE_START, 0x00);
    return true;
}

static bool set_timing_budget_us(uint32_t budget_us, uint32_t *out_final_us)
{
    if (budget_us < 20000UL) budget_us = 20000UL;

    uint8_t  seq = 0, pre_v = 0, fin_v = 0, msrc_reg = 0;
    uint16_t pre_to = 0;
    if (read_reg(0x01, &seq) != ESP_OK || read_reg(0x50, &pre_v) != ESP_OK ||
        read_reg(0x70, &fin_v) != ESP_OK || read_reg(0x46, &msrc_reg) != ESP_OK ||
        read_reg16(0x51, &pre_to) != ESP_OK) {
        return false;
    }

    uint8_t  pre_pclks = (uint8_t)((pre_v + 1) << 1);
    uint8_t  fin_pclks = (uint8_t)((fin_v + 1) << 1);
    uint32_t msrc_us   = mclks_to_us((uint16_t)(msrc_reg + 1), pre_pclks);
    uint16_t pre_mclks = decode_timeout(pre_to);
    uint32_t pre_us    = mclks_to_us(pre_mclks, pre_pclks);

    uint32_t used = 1320UL + 960UL;
    if ((seq >> 4) & 1)      used += msrc_us + 590UL;
    if ((seq >> 3) & 1)      used += 2UL * (msrc_us + 690UL);
    else if ((seq >> 2) & 1) used += msrc_us + 660UL;
    if ((seq >> 6) & 1)      used += pre_us + 660UL;

    if ((seq >> 7) & 1) {
        used += 550UL;
        if (used > budget_us) return false;
        uint32_t final_us = budget_us - used;
        if (out_final_us) *out_final_us = final_us;

        uint32_t final_mclks = us_to_mclks(final_us, fin_pclks);
        if ((seq >> 6) & 1) final_mclks += pre_mclks;
        if (write_reg16(0x71, encode_timeout(final_mclks)) != ESP_OK) return false;
    }
    return true;
}

static void start_continuous(void)
{
    const uint8_t seq[][2] = {
        {0x80, 0x01}, {0xFF, 0x01}, {0x00, 0x00}, {0x91, s_stop_variable},
        {0x00, 0x01}, {0xFF, 0x00}, {0x80, 0x00},
        {VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR, 0x01},
        {VL53L0X_REG_SYSRANGE_START, 0x02}
    };
    write_pairs(seq, sizeof(seq) / sizeof(seq[0]));
}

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
    if (err != ESP_OK) return err;

    err = i2c_driver_install(I2C_MASTER_PORT, conf.mode, 0, 0, 0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return err;

    // 1. Kiểm tra Model ID (0xEE)
    uint8_t model_id = 0;
    if (read_reg(VL53L0X_REG_IDENTIFICATION_MODEL_ID, &model_id) != ESP_OK || model_id != 0xEE) {
        s_online = false;
        ESP_LOGW(TAG, "VL53L0X NOT FOUND (SDA=%d, SCL=%d)! Mac dinh re phai.", PIN_I2C_SDA, PIN_I2C_SCL);
        return ESP_FAIL;
    }

    // 2. DataInit chuẩn ST: bật I/O 2.8V & đọc stop_variable
    uint8_t reg_val = 0;
    read_reg(0x89, &reg_val);
    write_reg(0x89, reg_val | 0x01);

    static const uint8_t init_pre[][2]  = {{0x88, 0x00}, {0x80, 0x01}, {0xFF, 0x01}, {0x00, 0x00}};
    static const uint8_t init_post[][2] = {{0x00, 0x01}, {0xFF, 0x00}, {0x80, 0x00}, {0x01, 0xFF}};
    write_pairs(init_pre, 4);
    read_reg(0x91, &s_stop_variable);
    write_pairs(init_post, 4);

    // 3. Reference SPAD Calibration
    uint8_t spad_count = 0;
    bool    spad_ap    = false;
    if (get_spad_info(&spad_count, &spad_ap)) {
        uint8_t ref_map[6] = {0};
        if (read_multi(0xB0, ref_map, sizeof(ref_map)) == ESP_OK) {
            static const uint8_t spad_cfg[][2] = {
                {0xFF, 0x01}, {0x4F, 0x00}, {0x4E, 0x2C}, {0xFF, 0x00}, {0xB6, 0xB4}
            };
            write_pairs(spad_cfg, 5);

            uint8_t first = spad_ap ? 12 : 0, enabled = 0;
            for (uint8_t i = 0; i < 48; i++) {
                if (i < first || enabled == spad_count) {
                    ref_map[i / 8] &= (uint8_t)(~(1U << (i % 8)));
                } else if ((ref_map[i / 8] >> (i % 8)) & 1U) {
                    enabled++;
                }
            }
            write_multi(0xB0, ref_map, sizeof(ref_map));
        }
    }

    // 4. Default Tuning & cấu hình ngắt New Sample Ready (active-low)
    load_default_tuning();
    write_reg(0x0A, 0x04);
    read_reg(0x84, &reg_val);
    write_reg(0x84, reg_val & (uint8_t)(~0x10));
    write_reg(VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR, 0x01);

    // 5. Hiệu chuẩn VHV & Phase
    write_reg(0x01, 0x01);
    bool vhv_ok = perform_single_ref_cal(0x40);
    write_reg(0x01, 0x02);
    bool phase_ok = perform_single_ref_cal(0x00);

    // 6. Ngưỡng tín hiệu (0.125 MCPS) & tối ưu Short-Range 50Hz (20ms)
    read_reg(0x60, &reg_val);
    write_reg(0x60, reg_val | 0x12);
    write_reg16(0x44, VL53L0X_MIN_SIGNAL_RATE_RAW);

    write_reg(0x01, 0xE8);
    write_reg16(0x51, encode_timeout(VL53L0X_PRE_RANGE_SHORT_MCLKS));
    uint32_t final_us = 0;
    set_timing_budget_us(VL53L0X_TIMING_BUDGET_US, &final_us);

    start_continuous();
    s_online = true;
    ESP_LOGI(TAG, "VL53L0X READY (50Hz, Final=%luus, SPAD=%u/%s, VHV=%s, Phase=%s)",
             (unsigned long)final_us, spad_count, spad_ap ? "Ap" : "NonAp",
             vhv_ok ? "OK" : "FAIL", phase_ok ? "OK" : "FAIL");
    return ESP_OK;
}

void vl53l0x_flush_sample(void)
{
    if (s_online) write_reg(VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR, 0x01);
}

bool vl53l0x_read_sample(vl53l0x_sample_t *out)
{
    if (!out) return false;
    memset(out, 0, sizeof(*out));
    out->cal_mm = 9999;
    if (!s_online) return false;

    // Chờ cờ mẫu mới tối đa 45ms; timeout thì kích lại chế độ đo liên tục
    uint8_t int_status = 0;
    bool ready = false;
    for (int t = 0; t < 45; t++) {
        if (read_reg(VL53L0X_REG_RESULT_INTERRUPT_STATUS, &int_status) != ESP_OK) return false;
        if ((int_status & 0x07) != 0) { ready = true; break; }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    if (!ready) {
        start_continuous();
        return false;
    }

    uint8_t buf[12] = {0};
    if (read_multi(VL53L0X_REG_RESULT_RANGE_STATUS, buf, sizeof(buf)) != ESP_OK) return false;
    write_reg(VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR, 0x01);

    out->status          = (buf[0] & 0x78) >> 3;
    out->signal_rate_raw = ((uint16_t)buf[6] << 8) | buf[7];
    out->raw_mm          = ((uint16_t)buf[10] << 8) | buf[11];

    // Chấp nhận status 11 (>=0.125 MCPS) hoặc mép trụ status 6 (>=0.203 MCPS), loại bỏ status 9
    bool valid_clean = (out->status == 11) && (out->signal_rate_raw >= VL53L0X_MIN_SIGNAL_RATE_RAW);
    bool valid_edge  = (out->status == 6)  && (out->signal_rate_raw >= VL53L0X_SIGMA_FAIL_MIN_SIG_RAW);

    if ((valid_clean || valid_edge) && out->raw_mm > 60 && out->raw_mm < 1200) {
        int32_t cal = (int32_t)out->raw_mm + (int32_t)TOF_OFFSET_MM;
        out->cal_mm = (uint16_t)((cal < 0) ? 0 : cal);
        out->valid  = true;
    }
    return true;
}
