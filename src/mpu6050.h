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

#include "i2c_bus.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MPU6050_I2C_SDA_GPIO        I2C_BUS_SDA_GPIO
#define MPU6050_I2C_SCL_GPIO        I2C_BUS_SCL_GPIO
#define MPU6050_I2C_FREQ_HZ         I2C_BUS_FREQ_HZ
#define MPU6050_ADDR_PRIMARY        0x68
#define MPU6050_ADDR_ALT            0x69
#define MPU6050_DEFAULT_YAW_DEG     180  /* 45-deg frame mount: Nose=1:30, pins on Right(4:30), VCC at Rear(7:30) -> 180 deg aligns +X_d/+Y_d */

typedef enum {
    MPU6050_MOUNT_NORMAL = 0,     /**< Chip facing up (standard ENU +Z up) */
    MPU6050_MOUNT_FLIP_180 = 1,   /**< Chip facing down (180-deg roll flip: -X, +Y, -Z) */
    MPU6050_MOUNT_INV_PITCH = 2,  /**< Face-up mount with Pitch axis inverted (-Y, -gx) */
    MPU6050_MOUNT_INV_ROLL = 3,   /**< Face-up mount with Roll axis inverted (-X, -gy) */
} mpu6050_mount_mode_t;

typedef struct {
    float roll_deg;        /**< Filtered roll angle in degrees (+ = right wing down) */
    float pitch_deg;       /**< Filtered pitch angle in degrees (+ = nose up) */
    float roll_rate_dps;   /**< Gyro roll rate in deg/s */
    float pitch_rate_dps;  /**< Gyro pitch rate in deg/s */
    float yaw_rate_cw_dps; /**< Gyro yaw rate clockwise in deg/s (+ = nose right) */
    float ax_g;            /**< Drone-frame X acceleration in g (+ = right) */
    float ay_g;            /**< Drone-frame Y acceleration in g (+ = forward) */
    float az_g;            /**< Drone-frame Z acceleration in g (+ = up) */
    float temp_c;          /**< Die temperature in Celsius */
    bool  healthy;         /**< True when sensor initialized and reading cleanly */
    bool  calibrated;      /**< True after startup gyro calibration */
} mpu6050_state_t;

typedef struct {
    uint8_t i2c_addr;      /**< Detected 7-bit I2C address (0x68/0x69, or 0 if not found) */
    uint8_t who_am_i;      /**< WHO_AM_I register value read during init */
    bool  healthy;         /**< True when sensor initialized and reading cleanly */
    bool  calibrated;      /**< True after startup/manual gyro calibration */
    uint32_t err_count;    /**< Cumulative I2C read error count */
    int   yaw_align_deg;   /**< Horizontal mounting rotation (0, 90, 180, -180, 270) */
    int   mount_mode;      /**< Mounting mode (mpu6050_mount_mode_t: 0..3) */
    float az_g;            /**< Latest transformed vertical Z acceleration (g) */
    float bias_gx;         /**< Calibrated X gyro bias (deg/s) */
    float bias_gy;         /**< Calibrated Y gyro bias (deg/s) */
    float bias_gz;         /**< Calibrated Z gyro bias (deg/s) */
    int   sda_level;       /**< Live SDA pad logic level (0 or 1) */
    int   scl_level;       /**< Live SCL pad logic level (0 or 1) */
} mpu6050_diag_t;

/**
 * @brief Initialize I2C master bus and configure MPU-6050 registers.
 * @return ESP_OK on success, error code if sensor not detected or NACKed.
 */
esp_err_t mpu6050_init(void);

/**
 * @brief Set sensor-to-drone horizontal yaw mounting offset (0, 90, 180, -180, or 270 deg CCW).
 */
void mpu6050_set_yaw_deg(int yaw_deg);

/**
 * @brief Get current sensor-to-drone horizontal yaw mounting offset in degrees.
 */
int mpu6050_get_yaw_deg(void);

/**
 * @brief Set sensor mounting mode (Normal, Upside-Down 180, Invert Pitch, Invert Roll).
 */
void mpu6050_set_mount(int mount_mode);

/**
 * @brief Get current sensor mounting mode.
 */
int mpu6050_get_mount(void);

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

/**
 * @brief Snapshot cached MPU-6050 and I2C GPIO diagnostic details without touching I2C bus.
 */
void mpu6050_get_diag(mpu6050_diag_t *out_diag);

#ifdef __cplusplus
}
#endif
