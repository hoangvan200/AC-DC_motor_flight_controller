/**
 * @file battery_adc.c
 * @brief ESP32-C3 ADC1 oneshot battery voltage monitor on GPIO 0 with 47K/47K divider.
 */

#include "battery_adc.h"
#include <math.h>
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_log.h"

static const char *TAG = "BAT_ADC";

#define BATTERY_ADC_UNIT        ADC_UNIT_1
#define BATTERY_ADC_CHANNEL     ADC_CHANNEL_0   /* GPIO 0 on ESP32-C3 */
#define BATTERY_ADC_ATTEN       ADC_ATTEN_DB_12 /* Full-scale covers 2.10V (4.20V / 2) cleanly */
#define BATTERY_AVG_SAMPLES     4
#define BATTERY_EMA_ALPHA       0.5f

static adc_oneshot_unit_handle_t s_adc_handle = NULL;
static adc_cali_handle_t s_cali_handle = NULL;
static bool s_calibrated = false;
static bool s_has_sample = false;
static float s_vbat_filtered = 0.0f;

static bool init_calibration(adc_unit_t unit, adc_channel_t chan, adc_atten_t atten, adc_cali_handle_t *out_handle)
{
    adc_cali_handle_t handle = NULL;
    esp_err_t ret = ESP_FAIL;

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id = unit,
        .chan = chan,
        .atten = atten,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ret = adc_cali_create_scheme_curve_fitting(&cali_cfg, &handle);
    if (ret == ESP_OK) {
        *out_handle = handle;
        ESP_LOGI(TAG, "ADC1 calibration enabled (curve fitting)");
        return true;
    }
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    adc_cali_line_fitting_config_t cali_cfg = {
        .unit_id = unit,
        .atten = atten,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ret = adc_cali_create_scheme_line_fitting(&cali_cfg, &handle);
    if (ret == ESP_OK) {
        *out_handle = handle;
        ESP_LOGI(TAG, "ADC1 calibration enabled (line fitting)");
        return true;
    }
#endif

    ESP_LOGW(TAG, "ADC1 eFuse calibration unavailable (err=%s), using nominal scaling", esp_err_to_name(ret));
    return false;
}

esp_err_t battery_adc_init(void)
{
    if (s_adc_handle != NULL) {
        return ESP_OK;
    }

    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = BATTERY_ADC_UNIT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    esp_err_t err = adc_oneshot_new_unit(&unit_cfg, &s_adc_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "adc_oneshot_new_unit failed: %s", esp_err_to_name(err));
        s_adc_handle = NULL;
        return err;
    }

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = BATTERY_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    err = adc_oneshot_config_channel(s_adc_handle, BATTERY_ADC_CHANNEL, &chan_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "adc_oneshot_config_channel failed: %s", esp_err_to_name(err));
        adc_oneshot_del_unit(s_adc_handle);
        s_adc_handle = NULL;
        return err;
    }

    s_calibrated = init_calibration(BATTERY_ADC_UNIT, BATTERY_ADC_CHANNEL, BATTERY_ADC_ATTEN, &s_cali_handle);
    s_has_sample = false;
    s_vbat_filtered = 0.0f;

    ESP_LOGI(TAG, "Battery ADC initialized on GPIO %d (ADC1_CH0, divider=%.1fx)",
             BATTERY_ADC_GPIO, BATTERY_DIVIDER_RATIO);
    return ESP_OK;
}

esp_err_t battery_adc_read(float *out_vbat_v, int *out_pin_mv)
{
    if (s_adc_handle == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    int sum_raw = 0;
    int valid = 0;
    for (int i = 0; i < BATTERY_AVG_SAMPLES; i++) {
        int raw = 0;
        if (adc_oneshot_read(s_adc_handle, BATTERY_ADC_CHANNEL, &raw) == ESP_OK) {
            sum_raw += raw;
            valid++;
        }
    }
    if (valid == 0) {
        return ESP_FAIL;
    }

    int avg_raw = sum_raw / valid;
    int pin_mv = 0;
    if (s_calibrated && s_cali_handle != NULL) {
        if (adc_cali_raw_to_voltage(s_cali_handle, avg_raw, &pin_mv) != ESP_OK) {
            pin_mv = (int)(((float)avg_raw * 2500.0f) / 4095.0f + 0.5f);
        }
    } else {
        pin_mv = (int)(((float)avg_raw * 2500.0f) / 4095.0f + 0.5f);
    }

    float vbat = ((float)pin_mv / 1000.0f) * BATTERY_DIVIDER_RATIO;
    if (!isfinite(vbat) || vbat <= 0.0f) {
        vbat = 0.0f;
    } else {
        vbat += BATTERY_OFFSET_VOLTS;
    }

    if (!s_has_sample) {
        s_vbat_filtered = vbat;
        s_has_sample = true;
    } else {
        s_vbat_filtered = ((1.0f - BATTERY_EMA_ALPHA) * s_vbat_filtered) + (BATTERY_EMA_ALPHA * vbat);
    }

    if (out_vbat_v) {
        *out_vbat_v = s_vbat_filtered;
    }
    if (out_pin_mv) {
        *out_pin_mv = pin_mv;
    }
    return ESP_OK;
}
