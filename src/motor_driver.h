/**
 * @file motor_driver.h
 * @brief 4-channel inverted LEDC PWM driver for Coreless 8520 motors via AOD403 P-MOSFETs.
 */

#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MOTOR_COUNT             4

/* Quad-X GPIO assignments on DOIT ESP32 DEVKIT V1 */
#define MOTOR_M1_FL_GPIO        4    /* Front-Left  (CW)  */
#define MOTOR_M2_FR_GPIO        16   /* Front-Right (CCW) */
#define MOTOR_M3_RR_GPIO        17   /* Rear-Right  (CW)  */
#define MOTOR_M4_RL_GPIO        18   /* Rear-Left   (CCW) */

#define MOTOR_PWM_FREQ_HZ       15000

/**
 * @brief Initialize all 4 motor PWM channels in OFF state (Gate HIGH).
 */
esp_err_t motor_driver_init(void);

/**
 * @brief Set individual motor duties (0.0% to 100.0%).
 */
void motor_driver_set_all(const float speeds_pct[MOTOR_COUNT]);

/**
 * @brief Immediately cut all 4 motors to 0% (Gate HIGH -> AOD403 OFF).
 */
void motor_driver_stop_all(void);

#ifdef __cplusplus
}
#endif
