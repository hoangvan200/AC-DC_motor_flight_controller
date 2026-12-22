/**
 * @file battery_adc.h
 * @brief 1S LiPo battery voltage ADC reader on GPIO 0 (ADC1_CH0) via 47K/47K divider.
 */

#pragma once

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BATTERY_ADC_GPIO        0
#define BATTERY_DIVIDER_RATIO   2.0f    /* 47K / 47K resistor divider (4.20V -> 2.10V at GPIO 0) */
#define BATTERY_OFFSET_VOLTS    0.025f  /* Measured ADC offset vs multimeter (+0.02V to +0.03V) */
#define BATTERY_FULL_VOLTS      4.20f

/**
 * @brief Initialize ADC1 channel 0 (GPIO 0) and optional calibration scheme.
 */
esp_err_t battery_adc_init(void);

/**
 * @brief Read averaged and smoothed 1S LiPo voltage in volts.
 * @param out_vbat_v Optional filtered battery voltage in volts.
 * @param out_pin_mv Optional measured divider pin voltage in millivolts.
 * @return ESP_OK on success.
 */
esp_err_t battery_adc_read(float *out_vbat_v, int *out_pin_mv);

#ifdef __cplusplus
}
#endif
