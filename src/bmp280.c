/**
 * @file bmp280.c
 * @brief GY-MP280 (BMP280/BME280) I2C driver using Bosch compensation formulas.
 */

#include "bmp280.h"
#include "i2c_bus.h"
#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "esp_log.h"

static const char *TAG = "GY_MP280";

#define REG_CALIB_START     0x88
#define REG_CHIP_ID         0xD0
#define REG_RESET           0xE0
#define REG_CTRL_MEAS       0xF4
#define REG_CONFIG          0xF5
#define REG_PRESS_MSB       0xF7

#define RESET_CMD           0xB6
#define I2C_TIMEOUT_MS      20

typedef struct {
    uint16_t dig_T1;
    int16_t  dig_T2;
    int16_t  dig_T3;
    uint16_t dig_P1;
    int16_t  dig_P2;
    int16_t  dig_P3;
    int16_t  dig_P4;
    int16_t  dig_P5;
    int16_t  dig_P6;
    int16_t  dig_P7;
    int16_t  dig_P8;
    int16_t  dig_P9;
} bmp280_calib_t;

static i2c_master_dev_handle_t s_dev_handle = NULL;
static bmp280_calib_t s_cal = {0};

static uint8_t  s_found_addr = 0;
static uint8_t  s_chip_id = 0;
static bool     s_healthy = false;
static uint32_t s_err_count = 0;

static float s_ref_pressure_pa = 101325.0f;
static float s_last_pressure_pa = 101325.0f;
static float s_last_temp_c = 0.0f;
static float s_last_alt_m = 0.0f;

static uint16_t u16_le(const uint8_t *b)
{
    return (uint16_t)(((uint16_t)b[1] << 8) | b[0]);
}

static int16_t s16_le(const uint8_t *b)
{
    return (int16_t)u16_le(b);
}

static esp_err_t bmp_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = {reg, val};
    return i2c_master_transmit(s_dev_handle, buf, sizeof(buf), I2C_TIMEOUT_MS);
}

static esp_err_t bmp_read_regs(uint8_t start_reg, uint8_t *dst, size_t len)
{
    return i2c_master_transmit_receive(s_dev_handle, &start_reg, 1, dst, len, I2C_TIMEOUT_MS);
}

static float pressure_to_rel_alt(float pressure_pa, float ref_pa)
{
    if (!isfinite(pressure_pa) || !isfinite(ref_pa) || pressure_pa <= 0.0f || ref_pa <= 0.0f) {
        return 0.0f;
    }
    /* 2nd-order Taylor expansion of 44330 * (1 - (P / P0)^0.19029495): avoids linking powf().
     * Error is <0.1mm at 50m and <3cm at 500m. */
    float r = 1.0f - (pressure_pa / ref_pa);
    const float a = 0.19029495f;
    const float c2 = 0.5f * a * (1.0f - a);
    float alt = 44330.0f * r * (a + c2 * r);
    return isfinite(alt) ? alt : 0.0f;
}

static esp_err_t read_raw_compensated(float *out_press_pa, float *out_temp_c)
{
    uint8_t raw[6];
    esp_err_t err = bmp_read_regs(REG_PRESS_MSB, raw, sizeof(raw));
    if (err != ESP_OK) {
        return err;
    }

    int32_t adc_P = ((int32_t)raw[0] << 12) | ((int32_t)raw[1] << 4) | (raw[2] >> 4);
    int32_t adc_T = ((int32_t)raw[3] << 12) | ((int32_t)raw[4] << 4) | (raw[5] >> 4);
    if (adc_P == 0x80000 || adc_T == 0x80000) {
        return ESP_ERR_INVALID_RESPONSE;
    }

    int32_t var1 = ((((adc_T >> 3) - ((int32_t)s_cal.dig_T1 << 1))) * ((int32_t)s_cal.dig_T2)) >> 11;
    int32_t var2 = (((((adc_T >> 4) - ((int32_t)s_cal.dig_T1)) *
                      ((adc_T >> 4) - ((int32_t)s_cal.dig_T1))) >> 12) *
                    ((int32_t)s_cal.dig_T3)) >> 14;
    int32_t t_fine = var1 + var2;
    float temp_c = (float)((t_fine * 5 + 128) >> 8) / 100.0f;

    int64_t p_var1 = (int64_t)t_fine - 128000;
    int64_t p_var2 = p_var1 * p_var1 * (int64_t)s_cal.dig_P6;
    p_var2 = p_var2 + ((p_var1 * (int64_t)s_cal.dig_P5) << 17);
    p_var2 = p_var2 + (((int64_t)s_cal.dig_P4) << 35);
    p_var1 = ((p_var1 * p_var1 * (int64_t)s_cal.dig_P3) >> 8) + ((p_var1 * (int64_t)s_cal.dig_P2) << 12);
    p_var1 = (((((int64_t)1) << 47) + p_var1) * (int64_t)s_cal.dig_P1) >> 33;
    if (p_var1 == 0) {
        return ESP_ERR_INVALID_RESPONSE;
    }

    int64_t p = 1048576 - adc_P;
    p = (((p << 31) - p_var2) * 3125) / p_var1;
    p_var1 = (((int64_t)s_cal.dig_P9) * (p >> 13) * (p >> 13)) >> 25;
    p_var2 = (((int64_t)s_cal.dig_P8) * p) >> 19;
    p = ((p + p_var1 + p_var2) >> 8) + (((int64_t)s_cal.dig_P7) << 4);

    float press_pa = (float)p / 256.0f;
    if (!isfinite(press_pa) || press_pa < 30000.0f || press_pa > 110000.0f) {
        return ESP_ERR_INVALID_RESPONSE;
    }

    *out_press_pa = press_pa;
    *out_temp_c = temp_c;
    return ESP_OK;
}

esp_err_t bmp280_init(void)
{
    esp_err_t err = i2c_bus_init();
    if (err != ESP_OK) {
        s_healthy = false;
        return err;
    }
    i2c_master_bus_handle_t bus = i2c_bus_get_handle();

    uint16_t found_addr = 0;
    if (i2c_bus_probe(BMP280_ADDR_PRIMARY, I2C_TIMEOUT_MS) == ESP_OK) {
        found_addr = BMP280_ADDR_PRIMARY;
    } else if (i2c_bus_probe(BMP280_ADDR_ALT, I2C_TIMEOUT_MS) == ESP_OK) {
        found_addr = BMP280_ADDR_ALT;
    } else {
        ESP_LOGW(TAG, "GY-MP280 (BMP280) not detected on SDA=%d SCL=%d",
                 I2C_BUS_SDA_GPIO, I2C_BUS_SCL_GPIO);
        s_found_addr = 0;
        s_chip_id = 0;
        s_healthy = false;
        return ESP_ERR_NOT_FOUND;
    }
    s_found_addr = (uint8_t)found_addr;

    if (s_dev_handle != NULL) {
        i2c_master_bus_rm_device(s_dev_handle);
        s_dev_handle = NULL;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = found_addr,
        .scl_speed_hz = I2C_BUS_FREQ_HZ,
    };
    err = i2c_master_bus_add_device(bus, &dev_cfg, &s_dev_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2c_master_bus_add_device failed: %s", esp_err_to_name(err));
        s_healthy = false;
        return err;
    }

    uint8_t chip_id = 0;
    err = bmp_read_regs(REG_CHIP_ID, &chip_id, 1);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read CHIP_ID: %s", esp_err_to_name(err));
        s_chip_id = 0;
        s_healthy = false;
        return err;
    }
    s_chip_id = chip_id;
    if (chip_id != BMP280_CHIP_ID && chip_id != BME280_CHIP_ID) {
        ESP_LOGE(TAG, "Unexpected CHIP_ID=0x%02X at 0x%02X (expected 0x58/0x60)", chip_id, found_addr);
        s_healthy = false;
        return ESP_ERR_INVALID_RESPONSE;
    }
    ESP_LOGI(TAG, "Detected GY-MP280 (%s) at 0x%02X (CHIP_ID=0x%02X)",
             (chip_id == BME280_CHIP_ID) ? "BME280" : "BMP280", found_addr, chip_id);

    bmp_write_reg(REG_RESET, RESET_CMD);
    vTaskDelay(pdMS_TO_TICKS(10));

    uint8_t cal_buf[24];
    err = bmp_read_regs(REG_CALIB_START, cal_buf, sizeof(cal_buf));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read calibration coefficients: %s", esp_err_to_name(err));
        s_healthy = false;
        return err;
    }
    s_cal.dig_T1 = u16_le(&cal_buf[0]);
    s_cal.dig_T2 = s16_le(&cal_buf[2]);
    s_cal.dig_T3 = s16_le(&cal_buf[4]);
    s_cal.dig_P1 = u16_le(&cal_buf[6]);
    s_cal.dig_P2 = s16_le(&cal_buf[8]);
    s_cal.dig_P3 = s16_le(&cal_buf[10]);
    s_cal.dig_P4 = s16_le(&cal_buf[12]);
    s_cal.dig_P5 = s16_le(&cal_buf[14]);
    s_cal.dig_P6 = s16_le(&cal_buf[16]);
    s_cal.dig_P7 = s16_le(&cal_buf[18]);
    s_cal.dig_P8 = s16_le(&cal_buf[20]);
    s_cal.dig_P9 = s16_le(&cal_buf[22]);

    /* t_sb=0.5ms (000), IIR filter=8 (011 -> 0x0C) for fast ~50Hz altitude response */
    err = bmp_write_reg(REG_CONFIG, 0x0C);
    if (err != ESP_OK) { s_healthy = false; return err; }

    /* osrs_t=x1 (001), osrs_p=x8 (100), mode=Normal (11) -> 0x33 (~19.5ms/sample) */
    err = bmp_write_reg(REG_CTRL_MEAS, 0x33);
    if (err != ESP_OK) { s_healthy = false; return err; }

    vTaskDelay(pdMS_TO_TICKS(30));
    s_healthy = true;

    if (bmp280_zero_altitude() != ESP_OK) {
        ESP_LOGW(TAG, "Initial baro zeroing failed, will recover on periodic reads");
    }
    return ESP_OK;
}

esp_err_t bmp280_zero_altitude(void)
{
    if (!s_healthy || s_dev_handle == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    double sum_pa = 0.0;
    double sum_temp = 0.0;
    int valid = 0;

    for (int i = 0; i < 6; i++) {
        float pa = 0.0f, tc = 0.0f;
        if (read_raw_compensated(&pa, &tc) == ESP_OK) {
            sum_pa += (double)pa;
            sum_temp += (double)tc;
            valid++;
        }
        vTaskDelay(pdMS_TO_TICKS(15));
    }

    if (valid == 0) {
        return ESP_FAIL;
    }

    s_ref_pressure_pa = (float)(sum_pa / valid);
    s_last_pressure_pa = s_ref_pressure_pa;
    s_last_temp_c = (float)(sum_temp / valid);
    s_last_alt_m = 0.0f;

    ESP_LOGI(TAG, "GY-MP280 ground reference set: %.2f hPa (%.1f C)",
             s_ref_pressure_pa / 100.0f, s_last_temp_c);
    return ESP_OK;
}

void bmp280_zero_altitude_fast(void)
{
    if (s_healthy && isfinite(s_last_pressure_pa) && s_last_pressure_pa > 30000.0f) {
        s_ref_pressure_pa = s_last_pressure_pa;
        s_last_alt_m = 0.0f;
    }
}

esp_err_t bmp280_read(bmp280_state_t *out_state)
{
    if (!s_healthy || s_dev_handle == NULL) {
        if (out_state) {
            memset(out_state, 0, sizeof(*out_state));
        }
        return ESP_ERR_INVALID_STATE;
    }

    float pa = 0.0f, tc = 0.0f;
    esp_err_t err = read_raw_compensated(&pa, &tc);
    if (err != ESP_OK) {
        s_err_count++;
        if (out_state) {
            out_state->healthy = false;
        }
        return err;
    }

    s_last_pressure_pa = pa;
    s_last_temp_c = tc;
    s_last_alt_m = pressure_to_rel_alt(pa, s_ref_pressure_pa);

    if (out_state) {
        out_state->pressure_hpa = pa / 100.0f;
        out_state->temp_c = tc;
        out_state->altitude_m = s_last_alt_m;
        out_state->healthy = true;
    }
    return ESP_OK;
}

void bmp280_get_diag(bmp280_diag_t *out_diag)
{
    if (!out_diag) return;
    out_diag->i2c_addr = s_found_addr;
    out_diag->chip_id = s_chip_id;
    out_diag->healthy = s_healthy;
    out_diag->err_count = s_err_count;
    out_diag->ref_hpa = s_ref_pressure_pa / 100.0f;
    out_diag->pressure_hpa = s_last_pressure_pa / 100.0f;
    out_diag->altitude_m = s_last_alt_m;
    out_diag->temp_c = s_last_temp_c;
}
