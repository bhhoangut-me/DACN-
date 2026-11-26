#include "vl53l0x.h"
#include "pin_config.h"
#include "robot_config.h"

#include <string.h>
#include "driver/i2c.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "VL53L0X";
static bool s_sensor_online = false;
static uint8_t s_stop_variable = 0;

// Ngưỡng cường độ tín hiệu phản xạ (định dạng 9.7 fixed-point MCPS: 128 = 1.00 MCPS)
// - Phần cứng đặt 16 (~0.125 MCPS) để không đánh rớt trụ tròn D=50mm khi xe chạy 2.1 m/s hơi lệch e2 = +-5mm
// - Trạng thái chuẩn Range Valid (status == 11): >= 16 (~0.125 MCPS)
// - Trạng thái mép trụ Sigma Fail (status == 6): >= 26 (~0.203 MCPS)
// - Trạng thái Phase/Wrap-around Fail (status == 9 -> rác ~219mm): LUÔN LOẠI BỎ!
#define VL53L0X_MIN_SIGNAL_RATE_RAW         16
#define VL53L0X_SIGMA_FAIL_MIN_SIG_RAW      26

// Tối ưu Short-Range High-Speed 50Hz (20ms):
// Rút PRE_RANGE từ 151 mclks (8.06ms - cho 2m) xuống 64 mclks (3.42ms - dư sức cho < 1.2m)
// -> Giải phóng thêm 4.64ms cho FINAL_RANGE (tăng từ 3.01ms lên 7.66ms = GẤP 2.54 LẦN PHOTON) trong đúng 20ms!
#define VL53L0X_PRE_RANGE_SHORT_MCLKS       64UL
#define VL53L0X_TIMING_BUDGET_US            20000UL  // 20ms (50Hz thật, không cần giảm tốc xe)

static esp_err_t vl53l0x_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t write_buf[2] = {reg, val};
    return i2c_master_write_to_device(I2C_MASTER_PORT, VL53L0X_I2C_ADDR,
                                      write_buf, sizeof(write_buf),
                                      pdMS_TO_TICKS(20));
}

static esp_err_t vl53l0x_write_reg16(uint8_t reg, uint16_t val)
{
    uint8_t write_buf[3] = {reg, (uint8_t)(val >> 8), (uint8_t)(val & 0xFF)};
    return i2c_master_write_to_device(I2C_MASTER_PORT, VL53L0X_I2C_ADDR,
                                      write_buf, sizeof(write_buf),
                                      pdMS_TO_TICKS(20));
}

static esp_err_t vl53l0x_write_multi(uint8_t reg, const uint8_t *buf, size_t len)
{
    if (len > 16) {
        return ESP_ERR_INVALID_SIZE;
    }
    uint8_t write_buf[17];
    write_buf[0] = reg;
    memcpy(&write_buf[1], buf, len);
    return i2c_master_write_to_device(I2C_MASTER_PORT, VL53L0X_I2C_ADDR,
                                      write_buf, len + 1,
                                      pdMS_TO_TICKS(20));
}

static esp_err_t vl53l0x_read_reg(uint8_t reg, uint8_t *val)
{
    return i2c_master_write_read_device(I2C_MASTER_PORT, VL53L0X_I2C_ADDR,
                                        &reg, 1, val, 1,
                                        pdMS_TO_TICKS(20));
}

static esp_err_t vl53l0x_read_reg16(uint8_t reg, uint16_t *val)
{
    uint8_t buf[2] = {0};
    esp_err_t err = i2c_master_write_read_device(I2C_MASTER_PORT, VL53L0X_I2C_ADDR,
                                                 &reg, 1, buf, 2,
                                                 pdMS_TO_TICKS(20));
    if (err == ESP_OK) {
        *val = ((uint16_t)buf[0] << 8) | buf[1];
    }
    return err;
}

static esp_err_t vl53l0x_read_multi(uint8_t reg, uint8_t *buf, size_t len)
{
    return i2c_master_write_read_device(I2C_MASTER_PORT, VL53L0X_I2C_ADDR,
                                        &reg, 1, buf, len,
                                        pdMS_TO_TICKS(20));
}

// =========================================================================
// CÁC HÀM TOÁN HỌC TIMING BUDGET & HIỆU CHUẨN CHUẨN ST / POLOLU VL53L0X
// =========================================================================
static uint32_t vl53l0x_calc_macro_period_ns(uint8_t vcsel_period_pclks)
{
    return ((((uint32_t)2304 * vcsel_period_pclks * 1655) + 500) / 1000);
}

static uint16_t vl53l0x_decode_timeout(uint16_t reg_val)
{
    return (uint16_t)(((uint16_t)(reg_val & 0x00FF) << (uint16_t)((reg_val & 0xFF00) >> 8)) + 1);
}

static uint16_t vl53l0x_encode_timeout(uint32_t timeout_mclks)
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

static uint32_t vl53l0x_timeout_mclks_to_us(uint16_t timeout_period_mclks, uint8_t vcsel_period_pclks)
{
    uint32_t macro_period_ns = vl53l0x_calc_macro_period_ns(vcsel_period_pclks);
    return ((timeout_period_mclks * macro_period_ns) + 500) / 1000;
}

static uint32_t vl53l0x_timeout_us_to_mclks(uint32_t timeout_period_us, uint8_t vcsel_period_pclks)
{
    uint32_t macro_period_ns = vl53l0x_calc_macro_period_ns(vcsel_period_pclks);
    return (((timeout_period_us * 1000) + (macro_period_ns / 2)) / macro_period_ns);
}

static bool vl53l0x_get_spad_info(uint8_t *count, bool *type_is_aperture)
{
    uint8_t tmp = 0;

    vl53l0x_write_reg(0x80, 0x01);
    vl53l0x_write_reg(0xFF, 0x01);
    vl53l0x_write_reg(0x00, 0x00);

    vl53l0x_write_reg(0xFF, 0x06);
    vl53l0x_read_reg(0x83, &tmp);
    vl53l0x_write_reg(0x83, tmp | 0x04);
    vl53l0x_write_reg(0xFF, 0x07);
    vl53l0x_write_reg(0x81, 0x01);

    vl53l0x_write_reg(0x80, 0x01);

    vl53l0x_write_reg(0x94, 0x6B);
    vl53l0x_write_reg(0x83, 0x00);

    int timeout = 100;
    uint8_t ready = 0;
    while (timeout-- > 0) {
        if (vl53l0x_read_reg(0x83, &ready) != ESP_OK) {
            return false;
        }
        if (ready != 0x00) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    if (ready == 0x00) {
        return false;
    }

    vl53l0x_write_reg(0x83, 0x01);
    if (vl53l0x_read_reg(0x92, &tmp) != ESP_OK) {
        return false;
    }

    *count = tmp & 0x7F;
    *type_is_aperture = ((tmp >> 7) & 0x01) != 0;

    vl53l0x_write_reg(0x81, 0x00);
    vl53l0x_write_reg(0xFF, 0x06);
    vl53l0x_read_reg(0x83, &tmp);
    vl53l0x_write_reg(0x83, tmp & (uint8_t)(~0x04));
    vl53l0x_write_reg(0xFF, 0x01);
    vl53l0x_write_reg(0x00, 0x01);

    vl53l0x_write_reg(0xFF, 0x00);
    vl53l0x_write_reg(0x80, 0x00);

    return true;
}

// Bảng thanh ghi Default Tuning chính thức từ STMicroelectronics (vl53l0x_tuning.h / Pololu)
static void vl53l0x_load_default_tuning(void)
{
    static const uint8_t tuning[][2] = {
        {0xFF, 0x01}, {0x00, 0x00},
        {0xFF, 0x00}, {0x09, 0x00}, {0x10, 0x00}, {0x11, 0x00},
        {0x24, 0x01}, {0x25, 0xFF}, {0x75, 0x00},
        {0xFF, 0x01}, {0x4E, 0x2C}, {0x48, 0x00}, {0x30, 0x20},
        {0xFF, 0x00}, {0x30, 0x09}, {0x54, 0x00}, {0x31, 0x04},
        {0x32, 0x03}, {0x40, 0x83}, {0x46, 0x25}, {0x60, 0x00},
        {0x27, 0x00}, {0x50, 0x06}, {0x51, 0x00}, {0x52, 0x96},
        {0x56, 0x08}, {0x57, 0x30}, {0x61, 0x00}, {0x62, 0x00},
        {0x64, 0x00}, {0x65, 0x00}, {0x66, 0xA0},
        {0xFF, 0x01}, {0x22, 0x32}, {0x47, 0x14}, {0x49, 0xFF}, {0x4A, 0x00},
        {0xFF, 0x00}, {0x7A, 0x0A}, {0x7B, 0x00}, {0x78, 0x21},
        {0xFF, 0x01}, {0x23, 0x34}, {0x42, 0x00}, {0x44, 0xFF},
        {0x45, 0x26}, {0x46, 0x05}, {0x40, 0x40}, {0x0E, 0x06},
        {0x20, 0x1A}, {0x43, 0x40},
        {0xFF, 0x00}, {0x34, 0x03}, {0x35, 0x44},
        {0xFF, 0x01}, {0x31, 0x04}, {0x4B, 0x09}, {0x4C, 0x05}, {0x4D, 0x04},
        {0xFF, 0x00}, {0x44, 0x00}, {0x45, 0x20}, {0x47, 0x08},
        {0x48, 0x28}, {0x67, 0x00}, {0x70, 0x04}, {0x71, 0x01},
        {0x72, 0xFE}, {0x76, 0x00}, {0x77, 0x00},
        {0xFF, 0x01}, {0x0D, 0x01},
        {0xFF, 0x00}, {0x80, 0x01}, {0x01, 0xF8},
        {0xFF, 0x01}, {0x8E, 0x01}, {0x00, 0x01},
        {0xFF, 0x00}, {0x80, 0x00}
    };

    for (size_t i = 0; i < sizeof(tuning) / sizeof(tuning[0]); i++) {
        vl53l0x_write_reg(tuning[i][0], tuning[i][1]);
    }
}

static bool vl53l0x_perform_single_ref_cal(uint8_t vhv_init_byte)
{
    vl53l0x_write_reg(VL53L0X_REG_SYSRANGE_START, (uint8_t)(0x01 | vhv_init_byte));

    int timeout = 200;
    uint8_t int_status = 0;
    while (timeout-- > 0) {
        if (vl53l0x_read_reg(VL53L0X_REG_RESULT_INTERRUPT_STATUS, &int_status) != ESP_OK) {
            return false;
        }
        if ((int_status & 0x07) != 0) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    if ((int_status & 0x07) == 0) {
        return false;
    }

    vl53l0x_write_reg(VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR, 0x01);
    vl53l0x_write_reg(VL53L0X_REG_SYSRANGE_START, 0x00);
    return true;
}

static bool vl53l0x_set_timing_budget_us(uint32_t budget_us, uint32_t *out_final_us)
{
    if (budget_us < 20000UL) {
        budget_us = 20000UL;
    }

    uint8_t seq_cfg = 0;
    uint8_t pre_vcsel_reg = 0;
    uint8_t final_vcsel_reg = 0;
    uint8_t msrc_reg = 0;
    uint16_t pre_timeout_reg = 0;

    if (vl53l0x_read_reg(0x01, &seq_cfg) != ESP_OK ||
        vl53l0x_read_reg(0x50, &pre_vcsel_reg) != ESP_OK ||
        vl53l0x_read_reg(0x70, &final_vcsel_reg) != ESP_OK ||
        vl53l0x_read_reg(0x46, &msrc_reg) != ESP_OK ||
        vl53l0x_read_reg16(0x51, &pre_timeout_reg) != ESP_OK) {
        return false;
    }

    bool tcc         = (seq_cfg >> 4) & 0x01;
    bool dss         = (seq_cfg >> 3) & 0x01;
    bool msrc        = (seq_cfg >> 2) & 0x01;
    bool pre_range   = (seq_cfg >> 6) & 0x01;
    bool final_range = (seq_cfg >> 7) & 0x01;

    uint8_t  pre_vcsel_pclks   = (uint8_t)((pre_vcsel_reg + 1) << 1);
    uint8_t  final_vcsel_pclks = (uint8_t)((final_vcsel_reg + 1) << 1);
    uint16_t msrc_mclks        = (uint16_t)(msrc_reg + 1);
    uint32_t msrc_us           = vl53l0x_timeout_mclks_to_us(msrc_mclks, pre_vcsel_pclks);
    uint16_t pre_range_mclks   = vl53l0x_decode_timeout(pre_timeout_reg);
    uint32_t pre_range_us      = vl53l0x_timeout_mclks_to_us(pre_range_mclks, pre_vcsel_pclks);

    uint32_t used_budget_us = 1320UL + 960UL; // StartOverhead + EndOverhead
    if (tcc) {
        used_budget_us += (msrc_us + 590UL);
    }
    if (dss) {
        used_budget_us += 2UL * (msrc_us + 690UL);
    } else if (msrc) {
        used_budget_us += (msrc_us + 660UL);
    }
    if (pre_range) {
        used_budget_us += (pre_range_us + 660UL);
    }
    if (final_range) {
        used_budget_us += 550UL; // FinalRangeOverhead
        if (used_budget_us > budget_us) {
            return false;
        }
        uint32_t final_range_timeout_us = budget_us - used_budget_us;
        if (out_final_us != NULL) {
            *out_final_us = final_range_timeout_us;
        }
        uint32_t final_range_mclks = vl53l0x_timeout_us_to_mclks(final_range_timeout_us, final_vcsel_pclks);
        if (pre_range) {
            final_range_mclks += pre_range_mclks;
        }
        uint16_t encoded = vl53l0x_encode_timeout(final_range_mclks);
        if (vl53l0x_write_reg16(0x71, encoded) != ESP_OK) {
            return false;
        }
    }
    return true;
}

static void vl53l0x_start_continuous(void)
{
    vl53l0x_write_reg(0x80, 0x01);
    vl53l0x_write_reg(0xFF, 0x01);
    vl53l0x_write_reg(0x00, 0x00);
    vl53l0x_write_reg(0x91, s_stop_variable);
    vl53l0x_write_reg(0x00, 0x01);
    vl53l0x_write_reg(0xFF, 0x00);
    vl53l0x_write_reg(0x80, 0x00);

    // Xóa cờ ngắt tồn dư và khởi chạy đo liên tục Back-to-Back (0x02)
    vl53l0x_write_reg(VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR, 0x01);
    vl53l0x_write_reg(VL53L0X_REG_SYSRANGE_START, 0x02);
}

esp_err_t vl53l0x_init(void)
{
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = PIN_I2C_SDA,
        .scl_io_num = PIN_I2C_SCL,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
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

    // 1. Kiểm tra Model ID của VL53L0X (mặc định là 0xEE)
    uint8_t model_id = 0;
    err = vl53l0x_read_reg(VL53L0X_REG_IDENTIFICATION_MODEL_ID, &model_id);
    if (err != ESP_OK || model_id != 0xEE) {
        s_sensor_online = false;
        ESP_LOGW(TAG, "VL53L0X NOT FOUND tren SDA=%d, SCL=%d! Mac dinh re phai.",
                 PIN_I2C_SDA, PIN_I2C_SCL);
        return ESP_FAIL;
    }

    // 2. DataInit chuẩn ST: bật I/O 2.8V, chế độ I2C chuẩn, đọc stop_variable
    uint8_t reg_val = 0;
    vl53l0x_read_reg(0x89, &reg_val);
    vl53l0x_write_reg(0x89, reg_val | 0x01);

    vl53l0x_write_reg(0x88, 0x00);
    vl53l0x_write_reg(0x80, 0x01);
    vl53l0x_write_reg(0xFF, 0x01);
    vl53l0x_write_reg(0x00, 0x00);
    vl53l0x_read_reg(0x91, &s_stop_variable);
    vl53l0x_write_reg(0x00, 0x01);
    vl53l0x_write_reg(0xFF, 0x00);
    vl53l0x_write_reg(0x80, 0x00);

    vl53l0x_write_reg(0x01, 0xFF); // SYSTEM_SEQUENCE_CONFIG

    // 3. StaticInit chuẩn ST: nạp bản đồ SPAD chuẩn nhà máy (Reference SPAD Calibration)
    uint8_t spad_count = 0;
    bool spad_is_aperture = false;
    if (vl53l0x_get_spad_info(&spad_count, &spad_is_aperture)) {
        uint8_t ref_spad_map[6] = {0};
        if (vl53l0x_read_multi(0xB0, ref_spad_map, sizeof(ref_spad_map)) == ESP_OK) {
            vl53l0x_write_reg(0xFF, 0x01);
            vl53l0x_write_reg(0x4F, 0x00);
            vl53l0x_write_reg(0x4E, 0x2C);
            vl53l0x_write_reg(0xFF, 0x00);
            vl53l0x_write_reg(0xB6, 0xB4);

            uint8_t first_spad = spad_is_aperture ? 12 : 0;
            uint8_t enabled = 0;
            for (uint8_t i = 0; i < 48; i++) {
                if (i < first_spad || enabled == spad_count) {
                    ref_spad_map[i / 8] &= (uint8_t)(~(1U << (i % 8)));
                } else if ((ref_spad_map[i / 8] >> (i % 8)) & 0x01) {
                    enabled++;
                }
            }
            vl53l0x_write_multi(0xB0, ref_spad_map, sizeof(ref_spad_map));
        }
    } else {
        ESP_LOGW(TAG, "Khong doc duoc SPAD NVM, tiep tuc voi cau hinh mac dinh.");
    }

    // 4. Nạp bảng Default Tuning Settings 80 thanh ghi của ST
    vl53l0x_load_default_tuning();

    // 5. Cấu hình ngắt New Sample Ready (active-low)
    vl53l0x_write_reg(0x0A, 0x04);
    vl53l0x_read_reg(0x84, &reg_val);
    vl53l0x_write_reg(0x84, reg_val & (uint8_t)(~0x10));
    vl53l0x_write_reg(VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR, 0x01);

    // 6. Hiệu chuẩn VHV & Phase theo đúng chuẩn mặc định của ST trước khi nén timing budget
    vl53l0x_write_reg(0x01, 0x01);
    bool vhv_ok = vl53l0x_perform_single_ref_cal(0x40);
    vl53l0x_write_reg(0x01, 0x02);
    bool phase_ok = vl53l0x_perform_single_ref_cal(0x00);

    // 7. Tắt kiểm tra MSRC & PRE_RANGE limit, đặt Signal Rate Limit phần cứng = 0.125 MCPS
    //    (đặt SAU tuning để không bị ghi đè)
    vl53l0x_read_reg(0x60, &reg_val);
    vl53l0x_write_reg(0x60, reg_val | 0x12);
    vl53l0x_write_reg16(0x44, VL53L0X_MIN_SIGNAL_RATE_RAW);

    // 8. Tối ưu Short-Range High-Speed 50Hz (20ms):
    //    - Bật DSS + PRE_RANGE + FINAL_RANGE (0xE8)
    //    - Rút PRE_RANGE từ 151 -> 64 mclks (3.42ms) để tăng thời gian tích phân laser FINAL_RANGE lên ~7.66ms (gấp 2.54x!)
    vl53l0x_write_reg(0x01, 0xE8);
    vl53l0x_write_reg16(0x51, vl53l0x_encode_timeout(VL53L0X_PRE_RANGE_SHORT_MCLKS));

    uint32_t final_us = 0;
    if (!vl53l0x_set_timing_budget_us(VL53L0X_TIMING_BUDGET_US, &final_us)) {
        ESP_LOGW(TAG, "Khong cai duoc Timing Budget 20ms, giu gia tri mac dinh.");
    }

    // 9. Khởi động chế độ đo liên tục Back-to-Back 50Hz
    vl53l0x_start_continuous();

    s_sensor_online = true;
    ESP_LOGI(TAG, "VL53L0X READY (Short-Range 50Hz/20ms, FinalInt=%luus, SPAD=%u/%s, VHV=%s, Phase=%s, SigMin=%.3f MCPS)",
             (unsigned long)final_us, spad_count, spad_is_aperture ? "Ap" : "NonAp",
             vhv_ok ? "OK" : "FAIL", phase_ok ? "OK" : "FAIL",
             (float)VL53L0X_MIN_SIGNAL_RATE_RAW / 128.0f);
    return ESP_OK;
}

bool vl53l0x_is_online(void)
{
    return s_sensor_online;
}

void vl53l0x_flush_sample(void)
{
    if (!s_sensor_online) {
        return;
    }
    vl53l0x_write_reg(VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR, 0x01);
}

bool vl53l0x_read_sample(vl53l0x_sample_t *out_sample)
{
    if (out_sample == NULL) {
        return false;
    }
    memset(out_sample, 0, sizeof(*out_sample));
    out_sample->cal_mm = 9999;

    if (!s_sensor_online) {
        return false;
    }

    // Chờ NGHIÊM NGẶT cờ mẫu mới (chu kỳ thực tế ~20ms ở chế độ 50Hz, timeout an toàn 45ms)
    uint8_t int_status = 0;
    bool sample_ready = false;
    for (int wait_ms = 0; wait_ms < 45; wait_ms++) {
        if (vl53l0x_read_reg(VL53L0X_REG_RESULT_INTERRUPT_STATUS, &int_status) != ESP_OK) {
            return false;
        }
        if ((int_status & 0x07) != 0) {
            sample_ready = true;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    // KHÔNG BAO GIỜ đọc thanh ghi cũ khi timeout -> tự kích lại chế độ đo liên tục
    if (!sample_ready) {
        vl53l0x_start_continuous();
        return false;
    }

    uint8_t buf[12] = {0};
    if (vl53l0x_read_multi(VL53L0X_REG_RESULT_RANGE_STATUS, buf, sizeof(buf)) != ESP_OK) {
        return false;
    }

    // Xóa cờ ngắt ngay để đón khung hình tiếp theo sau 20ms
    vl53l0x_write_reg(VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR, 0x01);

    uint8_t  device_range_status = (buf[0] & 0x78) >> 3;
    uint16_t signal_rate_raw     = ((uint16_t)buf[6] << 8) | buf[7];
    uint16_t raw_mm              = ((uint16_t)buf[10] << 8) | buf[11];

    out_sample->raw_mm          = raw_mm;
    out_sample->signal_rate_raw = signal_rate_raw;
    out_sample->status          = device_range_status;

    // Lọc phần cứng:
    // - status == 11 (Range Valid) với signal >= 0.125 MCPS
    // - status == 6  (Sigma Fail mép trụ D=50mm) với signal >= 0.203 MCPS
    // - status == 9  (Phase/Wrap-around Fail hay tạo rác 219mm) & các lỗi khác -> LOẠI BỎ!
    bool valid_clean = (device_range_status == 11) && (signal_rate_raw >= VL53L0X_MIN_SIGNAL_RATE_RAW);
    bool valid_edge  = (device_range_status == 6)  && (signal_rate_raw >= VL53L0X_SIGMA_FAIL_MIN_SIG_RAW);

    if ((valid_clean || valid_edge) && raw_mm > 60 && raw_mm < 1200) {
        int32_t cal_mm = (int32_t)raw_mm + (int32_t)TOF_OFFSET_MM;
        if (cal_mm < 0) {
            cal_mm = 0;
        }
        out_sample->cal_mm = (uint16_t)cal_mm;
        out_sample->valid  = true;
    } else {
        out_sample->cal_mm = 9999;
        out_sample->valid  = false;
    }

    return true;
}

bool vl53l0x_read_distance_mm(uint16_t *out_distance_mm)
{
    vl53l0x_sample_t sample;
    if (!vl53l0x_read_sample(&sample)) {
        if (out_distance_mm != NULL) {
            *out_distance_mm = 9999;
        }
        return false;
    }
    if (out_distance_mm != NULL) {
        *out_distance_mm = sample.cal_mm;
    }
    return sample.valid;
}
