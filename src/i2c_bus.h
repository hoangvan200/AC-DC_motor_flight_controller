/**
 * @file i2c_bus.h
 * @brief Shared I2C master bus manager for ESP32-C3 SuperMini Plus (SDA=GPIO7, SCL=GPIO6).
 */

#pragma once

#include <stdint.h>
#include "esp_err.h"
#include "driver/i2c_master.h"

#ifdef __cplusplus
extern "C" {
#endif

#define I2C_BUS_PORT            I2C_NUM_0
#define I2C_BUS_SCL_GPIO        6
#define I2C_BUS_SDA_GPIO        7
#define I2C_BUS_FREQ_HZ         400000

/**
 * @brief Initialize the shared I2C master bus if not already created.
 */
esp_err_t i2c_bus_init(void);

/**
 * @brief Get the shared I2C master bus handle (initializes if needed).
 */
i2c_master_bus_handle_t i2c_bus_get_handle(void);

/**
 * @brief Probe a 7-bit I2C device address on the shared bus.
 */
esp_err_t i2c_bus_probe(uint16_t addr, int timeout_ms);

/**
 * @brief Reset the shared I2C master bus after a lockup or timeout.
 */
esp_err_t i2c_bus_reset(void);

/**
 * @brief Read live SDA GPIO pad level (0 or 1).
 */
int i2c_bus_get_sda_level(void);

/**
 * @brief Read live SCL GPIO pad level (0 or 1).
 */
int i2c_bus_get_scl_level(void);

#ifdef __cplusplus
}
#endif
