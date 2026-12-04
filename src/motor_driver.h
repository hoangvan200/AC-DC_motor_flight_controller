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

/* Quad-X Props-In GPIO assignments on DOIT ESP32 DEVKIT V1 (Nose at 1:30 between old M3/M4) */
#define MOTOR_M1_FL_GPIO        18   /* Front-Left  (CW)  - physical 12h arm (old M4 wire) */
#define MOTOR_M2_FR_GPIO        17   /* Front-Right (CCW) - physical 03h arm (old M3 wire) */
#define MOTOR_M3_RR_GPIO        16   /* Rear-Right  (CW)  - physical 06h arm (old M2 wire) */
#define MOTOR_M4_RL_GPIO        4    /* Rear-Left   (CCW) - physical 09h arm (old M1 wire) */

#define MOTOR_PWM_FREQ_HZ       15000

typedef struct {
    bool initialized;
    int gpio[MOTOR_COUNT];
    uint32_t hw_duty[MOTOR_COUNT];
    int pad_level[MOTOR_COUNT];
} motor_diag_t;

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

/**
 * @brief Snapshot hardware LEDC duty ticks and live GPIO pad logic levels.
 */
void motor_driver_get_diag(motor_diag_t *out_diag);

#ifdef __cplusplus
}
#endif
