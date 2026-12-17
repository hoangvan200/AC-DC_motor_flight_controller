/**
 * @file bmp280.h
 * @brief GY-MP280 (BMP280/BME280) barometric pressure and relative altitude driver over shared I2C bus.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BMP280_ADDR_PRIMARY     0x76
#define BMP280_ADDR_ALT         0x77
#define BMP280_CHIP_ID          0x58
#define BME280_CHIP_ID          0x60

typedef struct {
    float pressure_hpa;   /**< Compensated atmospheric pressure in hPa (mbar) */
    float temp_c;         /**< Sensor temperature in Celsius */
    float altitude_m;     /**< Relative altitude in meters above zeroed ground pressure */
    bool  healthy;        /**< True when sensor initialized and reading cleanly */
} bmp280_state_t;

typedef struct {
    uint8_t  i2c_addr;    /**< Detected 7-bit I2C address (0x76/0x77, or 0 if not found) */
    uint8_t  chip_id;     /**< Chip ID read from 0xD0 (0x58 for BMP280, 0x60 for BME280) */
    bool     healthy;     /**< True when sensor is active and responding */
    uint32_t err_count;   /**< Cumulative I2C read error count */
    float    ref_hpa;     /**< Ground reference pressure in hPa */
    float    pressure_hpa;/**< Latest compensated pressure in hPa */
    float    altitude_m;  /**< Latest relative altitude in meters */
    float    temp_c;      /**< Latest temperature in Celsius */
} bmp280_diag_t;

/**
 * @brief Probe and initialize GY-MP280 (BMP280) on the shared I2C bus.
 */
esp_err_t bmp280_init(void);

/**
 * @brief Read pressure, temperature, and relative altitude from GY-MP280.
 */
esp_err_t bmp280_read(bmp280_state_t *out_state);

/**
 * @brief Zero relative altitude to current barometric pressure (blocks ~60ms for clean baseline).
 */
esp_err_t bmp280_zero_altitude(void);

/**
 * @brief Set ground reference pressure directly to latest smoothed reading without blocking.
 */
void bmp280_zero_altitude_fast(void);

/**
 * @brief Snapshot cached GY-MP280 diagnostic details without touching the I2C bus.
 */
void bmp280_get_diag(bmp280_diag_t *out_diag);

#ifdef __cplusplus
}
#endif
