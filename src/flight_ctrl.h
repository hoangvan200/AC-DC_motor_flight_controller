/**
 * @file flight_ctrl.h
 * @brief 200Hz Quad-X PID attitude controller, GY-MP280 altitude hold, auto-takeoff, NVS persistence, and failsafes.
 */

#pragma once

#include <stdbool.h>
#include "esp_err.h"
#include "mpu6050.h"
#include "bmp280.h"
#include "motor_driver.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FLIGHT_LOOP_HZ          200
#define FLIGHT_TILT_CUTOFF_DEG  55.0f
#define FLIGHT_WATCHDOG_MS      800
#define FLIGHT_DEFAULT_MAX_PCT  70.0f
#define FLIGHT_TEST_MAX_PCT     40.0f
#define FLIGHT_MAX_ROLL_PITCH   20.0f
#define FLIGHT_MAX_YAW_DPS      90.0f
#define FLIGHT_TAKEOFF_ALT_M    0.50f

typedef enum {
    FLIGHT_FS_NONE = 0,
    FLIGHT_FS_WDT_LAND,
    FLIGHT_FS_TILT_CUT,
    FLIGHT_FS_IMU_CUT,
    FLIGHT_FS_BARO_LAND,
    FLIGHT_FS_ESTOP,
} flight_fs_reason_t;

typedef enum {
    FLIGHT_ALT_MANUAL = 0,
    FLIGHT_ALT_HOLD,
    FLIGHT_ALT_TAKEOFF_SPINUP,
    FLIGHT_ALT_TAKEOFF_CLIMB,
    FLIGHT_ALT_LANDING,
} flight_alt_mode_t;

typedef struct {
    float kp_rp;        /**< Roll/Pitch proportional gain (% per deg) */
    float ki_rp;        /**< Roll/Pitch integral gain (% per deg*s) */
    float kd_rp;        /**< Roll/Pitch derivative gain (% per deg/s) */
    float kp_yaw;       /**< Yaw rate proportional gain (% per deg/s) */
    float max_throttle; /**< Collective throttle ceiling (%) */
} flight_pid_cfg_t;

typedef struct {
    float roll_deg;     /**< Roll trim offset in degrees (-10..+10) */
    float pitch_deg;    /**< Pitch trim offset in degrees (-10..+10) */
    float yaw_dps;      /**< Yaw rate trim offset in deg/s (-30..+30) */
    float expo;         /**< Stick center expo factor (0.0..0.7) */
    int   imu_yaw_deg;  /**< Sensor horizontal mounting rotation (0, 90, 180, -180, 270 deg CCW) */
    int   imu_mount;    /**< Sensor mount mode (0=normal, 1=flip 180, 2=inv pitch, 3=inv roll) */
} flight_trim_cfg_t;

typedef struct {
    float kp_alt;        /**< Altitude hold proportional gain (% per meter) */
    float ki_alt;        /**< Altitude hold integral gain (% per meter*s) */
    float kd_alt;        /**< Vertical velocity damping gain (% per m/s) */
    float hover_thr_pct; /**< Estimated hover throttle baseline (%) */
    float takeoff_alt_m; /**< Auto-takeoff target altitude in meters (default 0.50m) */
} flight_alt_cfg_t;

typedef struct {
    int   gpio[MOTOR_COUNT];       /**< Motor PWM GPIO mapping (default: 3, 4, 5, 10) */
    float multiplier[MOTOR_COUNT]; /**< Per-motor output multiplier (0.50..1.50, default: 1.00) */
} flight_motor_cfg_t;

typedef struct {
    bool armed;
    bool dev_mode;
    bool imu_ok;
    bool imu_calibrated;
    bool imu_calibrating;
    bool baro_ok;
    bool vbat_ok;
    bool failsafe_tripped;
    bool failsafe_landing;
    flight_fs_reason_t fs_reason;
    flight_alt_mode_t alt_mode;
    float throttle_target;
    float throttle_ramped;
    float target_roll_deg;
    float target_pitch_deg;
    float target_yaw_dps;
    float roll_deg;
    float pitch_deg;
    float yaw_rate_dps;
    float imu_temp_c;
    float vbat_v;
    float pressure_hpa;
    float baro_temp_c;
    float baro_alt_m;
    float alt_m;
    float target_alt_m;
    float vz_mps;
    float motor_out[MOTOR_COUNT];
    float test_motor[MOTOR_COUNT];
    flight_pid_cfg_t pid;
    flight_trim_cfg_t trim;
    flight_alt_cfg_t alt_cfg;
    flight_motor_cfg_t motor_cfg;
} flight_telemetry_t;

typedef struct {
    flight_telemetry_t telem;
    mpu6050_diag_t imu;
    bmp280_diag_t baro;
    motor_diag_t motor;
    bool nvs_saved;
    int64_t uptime_ms;
} flight_diag_t;

/**
 * @brief Initialize NVS flight config, IMU, GY-MP280 barometer, motors, and start 200Hz loop task.
 */
esp_err_t flight_ctrl_init(void);

/**
 * @brief Arm or disarm flight stabilization.
 */
bool flight_ctrl_set_armed(bool arm);

/**
 * @brief Enable or disable DEV tilt-response mode (disarmed & calibrated IMU required).
 */
bool flight_ctrl_set_dev_mode(bool enable);

/**
 * @brief Enable or disable GY-MP280 Altitude/Position Hold mode.
 */
bool flight_ctrl_set_pos_hold(bool enable);

/**
 * @brief Start 1-tap auto-takeoff to configured height (~50cm), then transition to Position Hold.
 */
bool flight_ctrl_start_auto_takeoff(void);

/**
 * @brief Start controlled barometric auto-landing and disarm upon descent.
 */
bool flight_ctrl_start_auto_land(void);

/**
 * @brief Zero GY-MP280 relative altitude baseline (disarmed & non-DEV only).
 */
bool flight_ctrl_zero_baro(void);

/**
 * @brief Emergency stop: immediately disarm/exit DEV/HOLD, clear test outputs, and cut all motors.
 */
void flight_ctrl_emergency_stop(void);

/**
 * @brief Immediately initiate soft-land (if airborne) or disarm/exit DEV on link loss.
 */
void flight_ctrl_trigger_link_failsafe(void);

/**
 * @brief Set flight control setpoints selectively (masked, no double-expo) and refresh watchdog.
 */
void flight_ctrl_set_controls_masked(bool has_thr, float throttle_pct,
                                     bool has_roll, float roll_deg,
                                     bool has_pitch, float pitch_deg,
                                     bool has_yaw, float yaw_dps);

/**
 * @brief Refresh client heartbeat without changing setpoints.
 */
void flight_ctrl_feed_watchdog(void);

/**
 * @brief Update PID gains + safety ceiling and persist to NVS (disarmed & non-DEV only).
 */
bool flight_ctrl_set_pid(const flight_pid_cfg_t *cfg);

/**
 * @brief Update flight trims + stick expo + IMU yaw alignment and persist to NVS.
 */
bool flight_ctrl_set_trim(const flight_trim_cfg_t *cfg);

/**
 * @brief Update altitude hold PID gains, hover throttle, and takeoff height and persist to NVS.
 */
bool flight_ctrl_set_alt_cfg(const flight_alt_cfg_t *cfg);

/**
 * @brief Set individual motor test duty (disarmed, non-DEV, not calibrating only).
 */
bool flight_ctrl_set_motor_test(int motor_idx, float speed_pct);

/**
 * @brief Save and apply motor GPIO mapping and output multipliers (disarmed & non-DEV only).
 */
bool flight_ctrl_set_motor_cfg(const flight_motor_cfg_t *cfg);

/**
 * @brief Request IMU gyro calibration (only allowed while disarmed, non-DEV, not calibrating).
 */
bool flight_ctrl_calibrate_imu(void);

/**
 * @brief Snapshot current flight telemetry safely.
 */
void flight_ctrl_get_telemetry(flight_telemetry_t *out);

/**
 * @brief Convert failsafe reason enum to short ASCII identifier.
 */
const char *flight_ctrl_fs_reason_str(flight_fs_reason_t reason);

/**
 * @brief Convert altitude mode enum to short ASCII identifier.
 */
const char *flight_ctrl_alt_mode_str(flight_alt_mode_t mode);

/**
 * @brief Request an explicit I2C bus reset + MPU-6050 & GY-MP280 re-probe (disarmed & non-DEV only).
 */
bool flight_ctrl_request_imu_probe(void);

/**
 * @brief Trigger a brief 250ms 12% pulse on one motor (disarmed & non-DEV only).
 */
bool flight_ctrl_pulse_motor(int motor_idx);

/**
 * @brief Snapshot combined flight, IMU, GY-MP280, motor, and GPIO hardware diagnostics.
 */
void flight_ctrl_get_diag(flight_diag_t *out_diag);

#ifdef __cplusplus
}
#endif
