/**
 * @file mpu6050.h
 * @brief MPU-6050 6-axis IMU driver using ESP-IDF v6 i2c_master API.
 * @details Drone ENU coordinate convention (looking from top):
 *          +X = Right, +Y = Forward, +Z = Up.
 *          +Roll = right wing down, +Pitch = nose up, +Yaw_CW = nose right.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MPU6050_I2C_SDA_GPIO        21
#define MPU6050_I2C_SCL_GPIO        22
#define MPU6050_I2C_FREQ_HZ         400000
#define MPU6050_ADDR_PRIMARY        0x68
#define MPU6050_ADDR_ALT            0x69
#define MPU6050_DEFAULT_YAW_DEG     180  /* Verified on frame: 180 deg alignment maps Left->M1+M4, Front->M1+M2 */

typedef struct {
    float roll_deg;        /**< Filtered roll angle in degrees (+ = right wing down) */
    float pitch_deg;       /**< Filtered pitch angle in degrees (+ = nose up) */
    float roll_rate_dps;   /**< Gyro roll rate in deg/s */
    float pitch_rate_dps;  /**< Gyro pitch rate in deg/s */
    float yaw_rate_cw_dps; /**< Gyro yaw rate clockwise in deg/s (+ = nose right) */
    float temp_c;          /**< Die temperature in Celsius */
    bool  healthy;         /**< True when sensor initialized and reading cleanly */
    bool  calibrated;      /**< True after startup gyro calibration */
} mpu6050_state_t;

/**
 * @brief Initialize I2C master bus and configure MPU-6050 registers.
 * @return ESP_OK on success, error code if sensor not detected or NACKed.
 */
esp_err_t mpu6050_init(void);

/**
 * @brief Set sensor-to-drone horizontal yaw mounting offset (0, 90, 180, or 270 deg CCW).
 */
void mpu6050_set_yaw_deg(int yaw_deg);

/**
 * @brief Get current sensor-to-drone horizontal yaw mounting offset in degrees.
 */
int mpu6050_get_yaw_deg(void);

/**
 * @brief Calibrate stationary gyro biases (blocks ~0.9s).
 * @return ESP_OK on success.
 */
esp_err_t mpu6050_calibrate(void);

/**
 * @brief Sample MPU-6050 and update complementary-filtered attitude.
 * @param dt_sec Time step in seconds since previous call.
 * @param out_state Pointer to output state struct.
 * @return ESP_OK on successful I2C burst read.
 */
esp_err_t mpu6050_update(float dt_sec, mpu6050_state_t *out_state);

/**
 * @brief Reset the underlying I2C master bus after a lockup or timeout.
 */
esp_err_t mpu6050_reset_bus(void);

#ifdef __cplusplus
}
#endif
