/**
 * @file motor_driver.h
 * @brief 4-channel inverted LEDC PWM driver for Coreless 8520 motors via AOD403 P-MOSFETs.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MOTOR_COUNT             4

/* Quad-X Props-In GPIO assignments on ESP32-C3 SuperMini Plus (safe PWM GPIOs, avoiding strapping 2/8/9 & I2C 6/7) */
#define MOTOR_M1_FL_GPIO        3    /* Front-Left  (CW)  */
#define MOTOR_M2_FR_GPIO        4    /* Front-Right (CCW) */
#define MOTOR_M3_RR_GPIO        5    /* Rear-Right  (CW)  */
#define MOTOR_M4_RL_GPIO        10   /* Rear-Left   (CCW) */

#define MOTOR_PWM_FREQ_HZ       15000

typedef struct {
    bool initialized;
    int gpio[MOTOR_COUNT];
    uint32_t hw_duty[MOTOR_COUNT];
    int pad_level[MOTOR_COUNT];
} motor_diag_t;

/**
 * @brief Check that all 4 GPIOs are allowed ESP32-C3 motor pins and mutually distinct.
 */
bool motor_driver_is_valid_gpio_set(const int gpios[MOTOR_COUNT]);

/**
 * @brief Initialize all 4 motor PWM channels in OFF state (Gate HIGH).
 */
esp_err_t motor_driver_init(void);

/**
 * @brief Initialize all 4 motor PWM channels with explicit GPIO mapping (OFF state).
 */
esp_err_t motor_driver_init_pins(const int gpios[MOTOR_COUNT]);

/**
 * @brief Safely reconfigure motor PWM GPIO mapping while stopped.
 */
esp_err_t motor_driver_set_gpios(const int gpios[MOTOR_COUNT]);

/**
 * @brief Set individual motor duties (0.0% to 100.0%).
 */
void motor_driver_set_all(const float speeds_pct[MOTOR_COUNT]);

/**
 * @brief Immediately cut all 4 motors to 0% (Gate HIGH -> AOD403 OFF).
 */
void motor_driver_stop_all(void);

/**
 * @brief Snapshot hardware LEDC duty ticks and live GPIO pad logic levels.
 */
void motor_driver_get_diag(motor_diag_t *out_diag);

#ifdef __cplusplus
}
#endif
