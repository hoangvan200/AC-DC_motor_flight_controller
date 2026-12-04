/**
 * @file flight_ctrl.c
 * @brief 200Hz Quad-X attitude PID stabilization, NVS persistence, DEV tilt mode, and failsafes.
 */

#include "flight_ctrl.h"
#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "nvs.h"

static const char *TAG = "FLIGHT_CTRL";

#define LOOP_PERIOD_MS              (1000 / FLIGHT_LOOP_HZ)
#define THROTTLE_RAMP_STEP_PCT      0.4f   /* 0.4% per 5ms = 80%/sec soft-start ramp */
#define LANDING_RAMP_STEP_PCT       0.09f  /* 0.09% per 5ms = 18%/sec controlled descent */
#define FLIGHT_IDLE_MIN_PCT         2.0f   /* Below 2%, motors stay 0% */
#define FLIGHT_PID_ACTIVE_PCT       6.0f   /* Above 6%, PID + mixer engage */
#define PID_INT_LIMIT               12.0f
#define PID_CORR_LIMIT              25.0f

#define DEV_TILT_DEADBAND_DEG       3.5f
#define DEV_START_DUTY_PCT          10.0f
#define DEV_GAIN_PCT_PER_DEG        1.25f
#define DEV_MAX_DUTY_PCT            40.0f
#define DEV_FLIP_CUTOFF_DEG         65.0f

#define NVS_CFG_NAMESPACE           "quad_cfg"
#define NVS_CFG_KEY                 "cfg_v2"
#define NVS_CFG_MAGIC               0x51554144UL
#define NVS_CFG_VERSION             2U

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t reserved;
    flight_pid_cfg_t pid;
    flight_trim_cfg_t trim;
} flight_nvs_blob_t;

static SemaphoreHandle_t s_lock = NULL;
static volatile bool s_calib_requested = false;
static volatile bool s_probe_requested = false;
static bool s_nvs_saved = false;
static int s_pulse_motor = -1;
static int64_t s_pulse_until_us = 0;
static int64_t s_last_heartbeat_us = 0;

/* Store un-expo'd raw stick inputs so partial control packets never double-expo */
static float s_raw_roll_deg = 0.0f;
static float s_raw_pitch_deg = 0.0f;
static float s_raw_yaw_dps = 0.0f;

static flight_telemetry_t s_state = {
    .armed = false,
    .dev_mode = false,
    .imu_ok = false,
    .imu_calibrated = false,
    .imu_calibrating = false,
    .failsafe_tripped = false,
    .failsafe_landing = false,
    .fs_reason = FLIGHT_FS_NONE,
    .throttle_target = 0.0f,
    .throttle_ramped = 0.0f,
    .target_roll_deg = 0.0f,
    .target_pitch_deg = 0.0f,
    .target_yaw_dps = 0.0f,
    .pid = {
        .kp_rp = 0.65f,
        .ki_rp = 0.08f,
        .kd_rp = 0.14f,
        .kp_yaw = 0.25f,
        .max_throttle = FLIGHT_DEFAULT_MAX_PCT,
    },
    .trim = {
        .roll_deg = 0.0f,
        .pitch_deg = 0.0f,
        .yaw_dps = 0.0f,
        .expo = 0.30f,
        .imu_yaw_deg = MPU6050_DEFAULT_YAW_DEG,
    },
};

static float clampf(float v, float lo, float hi)
{
    if (!isfinite(v)) return lo;
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static int sanitize_yaw_align(int deg)
{
    int m = ((deg % 360) + 360) % 360;
    if (m < 45 || m >= 315) return 0;
    if (m < 135) return 90;
    if (m < 225) return 180;
    return 270;
}

static float apply_expo(float val, float max_abs, float expo)
{
    if (max_abs <= 0.0f) return 0.0f;
    float norm = clampf(val / max_abs, -1.0f, 1.0f);
    float e = clampf(expo, 0.0f, 0.7f);
    float curved = ((1.0f - e) * norm) + (e * norm * norm * norm);
    return curved * max_abs;
}

static void sanitize_pid_cfg(flight_pid_cfg_t *pid)
{
    pid->kp_rp = clampf(pid->kp_rp, 0.0f, 5.0f);
    pid->ki_rp = clampf(pid->ki_rp, 0.0f, 2.0f);
    pid->kd_rp = clampf(pid->kd_rp, 0.0f, 2.0f);
    pid->kp_yaw = clampf(pid->kp_yaw, 0.0f, 3.0f);
    pid->max_throttle = clampf(pid->max_throttle, 20.0f, 100.0f);
}

static void sanitize_trim_cfg(flight_trim_cfg_t *trim)
{
    trim->roll_deg = clampf(trim->roll_deg, -10.0f, 10.0f);
    trim->pitch_deg = clampf(trim->pitch_deg, -10.0f, 10.0f);
    trim->yaw_dps = clampf(trim->yaw_dps, -30.0f, 30.0f);
    trim->expo = clampf(trim->expo, 0.0f, 0.7f);
    trim->imu_yaw_deg = sanitize_yaw_align(trim->imu_yaw_deg);
}

static void load_cfg_from_nvs(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_CFG_NAMESPACE, NVS_READONLY, &h);
    if (err != ESP_OK) {
        ESP_LOGI(TAG, "No saved NVS config yet, using defaults (imu_yaw=%d)", s_state.trim.imu_yaw_deg);
        mpu6050_set_yaw_deg(s_state.trim.imu_yaw_deg);
        return;
    }

    flight_nvs_blob_t blob = {0};
    size_t len = sizeof(blob);
    err = nvs_get_blob(h, NVS_CFG_KEY, &blob, &len);
    nvs_close(h);

    if (err == ESP_OK && len == sizeof(blob) &&
        blob.magic == NVS_CFG_MAGIC && blob.version == NVS_CFG_VERSION) {
        sanitize_pid_cfg(&blob.pid);
        sanitize_trim_cfg(&blob.trim);
        s_state.pid = blob.pid;
        s_state.trim = blob.trim;
        s_nvs_saved = true;
        mpu6050_set_yaw_deg(s_state.trim.imu_yaw_deg);
        ESP_LOGI(TAG, "Loaded PID/Trim from NVS (kp=%.2f cap=%.0f%% imu_yaw=%d)",
                 s_state.pid.kp_rp, s_state.pid.max_throttle, s_state.trim.imu_yaw_deg);
    } else {
        mpu6050_set_yaw_deg(s_state.trim.imu_yaw_deg);
        ESP_LOGW(TAG, "NVS config invalid or stale, keeping defaults");
    }
}

static void save_cfg_to_nvs(const flight_pid_cfg_t *pid, const flight_trim_cfg_t *trim)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_CFG_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to open NVS for write: %s", esp_err_to_name(err));
        return;
    }

    flight_nvs_blob_t blob = {
        .magic = NVS_CFG_MAGIC,
        .version = NVS_CFG_VERSION,
        .reserved = 0,
        .pid = *pid,
        .trim = *trim,
    };
    err = nvs_set_blob(h, NVS_CFG_KEY, &blob, sizeof(blob));
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to commit NVS config: %s", esp_err_to_name(err));
    } else {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_nvs_saved = true;
        xSemaphoreGive(s_lock);
    }
}

static void reset_flight_setpoints_locked(void)
{
    s_raw_roll_deg = 0.0f;
    s_raw_pitch_deg = 0.0f;
    s_raw_yaw_dps = 0.0f;
    s_state.throttle_target = 0.0f;
    s_state.throttle_ramped = 0.0f;
    s_state.target_roll_deg = 0.0f;
    s_state.target_pitch_deg = 0.0f;
    s_state.target_yaw_dps = 0.0f;
}

static void enter_link_failsafe_locked(void)
{
    if (s_state.dev_mode) {
        s_state.dev_mode = false;
        s_state.failsafe_tripped = true;
        s_state.fs_reason = FLIGHT_FS_WDT_LAND;
        reset_flight_setpoints_locked();
        ESP_LOGW(TAG, "DEV MODE: Link lost -> motors stopped");
        return;
    }

    s_state.failsafe_tripped = true;
    s_state.fs_reason = FLIGHT_FS_WDT_LAND;
    s_raw_roll_deg = 0.0f;
    s_raw_pitch_deg = 0.0f;
    s_raw_yaw_dps = 0.0f;
    s_state.target_roll_deg = 0.0f;
    s_state.target_pitch_deg = 0.0f;
    s_state.target_yaw_dps = 0.0f;
    s_state.throttle_target = 0.0f;

    if (s_state.throttle_ramped >= FLIGHT_PID_ACTIVE_PCT) {
        s_state.failsafe_landing = true;
        ESP_LOGW(TAG, "LINK FAILSAFE: Soft auto-land initiated from thr=%.1f%%", s_state.throttle_ramped);
    } else {
        s_state.failsafe_landing = false;
        s_state.armed = false;
        reset_flight_setpoints_locked();
        ESP_LOGW(TAG, "LINK FAILSAFE: Ground idle disarm");
    }
}

static void compute_dev_tilt_outputs(float roll_deg, float pitch_deg, float out[MOTOR_COUNT])
{
    /* ENU frame: down_front > 0 when nose tilts down, down_right > 0 when right wing tilts down */
    float down_front = -pitch_deg;
    float down_right =  roll_deg;
    const float k = 0.70710678f;

    float arm_tilt[MOTOR_COUNT] = {
        k * ( down_front - down_right), /* M1 FL (10:30 flight, 12h diagram / GPIO 18) */
        k * ( down_front + down_right), /* M2 FR (01:30 flight, 03h diagram / GPIO 17) */
        k * (-down_front + down_right), /* M3 RR (04:30 flight, 06h diagram / GPIO 16) */
        k * (-down_front - down_right), /* M4 RL (07:30 flight, 09h diagram / GPIO 4)  */
    };

    for (int i = 0; i < MOTOR_COUNT; i++) {
        if (arm_tilt[i] > DEV_TILT_DEADBAND_DEG) {
            float duty = DEV_START_DUTY_PCT + (arm_tilt[i] - DEV_TILT_DEADBAND_DEG) * DEV_GAIN_PCT_PER_DEG;
            out[i] = clampf(duty, 0.0f, DEV_MAX_DUTY_PCT);
        } else {
            out[i] = 0.0f;
        }
    }
}

static void flight_task(void *arg)
{
    (void)arg;
    float roll_int = 0.0f;
    float pitch_int = 0.0f;
    float last_roll_rate = 0.0f;
    float last_pitch_rate = 0.0f;
    int imu_err_streak = 0;
    int64_t prev_us = esp_timer_get_time();
    int64_t last_reinit_us = 0;

    TickType_t last_wake = xTaskGetTickCount();
    TickType_t period_ticks = pdMS_TO_TICKS(LOOP_PERIOD_MS);
    if (period_ticks == 0) {
        period_ticks = 1;
    }

    while (1) {
        bool do_cal = false;
        bool do_probe = false;
        xSemaphoreTake(s_lock, portMAX_DELAY);
        if (s_calib_requested) {
            if (!s_state.armed && !s_state.dev_mode) {
                do_cal = true;
                s_state.imu_calibrating = true;
                s_state.imu_calibrated = false;
                s_pulse_motor = -1;
                s_pulse_until_us = 0;
                memset(s_state.test_motor, 0, sizeof(s_state.test_motor));
                memset(s_state.motor_out, 0, sizeof(s_state.motor_out));
                motor_driver_stop_all();
            }
            s_calib_requested = false;
        } else if (s_probe_requested) {
            if (!s_state.armed && !s_state.dev_mode && !s_state.imu_calibrating) {
                do_probe = true;
                s_pulse_motor = -1;
                s_pulse_until_us = 0;
                memset(s_state.test_motor, 0, sizeof(s_state.test_motor));
                memset(s_state.motor_out, 0, sizeof(s_state.motor_out));
                motor_driver_stop_all();
            }
            s_probe_requested = false;
        }
        xSemaphoreGive(s_lock);

        if (do_cal) {
            esp_err_t cal_err = mpu6050_calibrate();
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_state.imu_calibrated = (cal_err == ESP_OK);
            s_state.imu_calibrating = false;
            xSemaphoreGive(s_lock);
            prev_us = esp_timer_get_time();
            last_wake = xTaskGetTickCount();
        } else if (do_probe) {
            mpu6050_reset_bus();
            esp_err_t probe_err = mpu6050_init();
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_state.imu_ok = (probe_err == ESP_OK);
            if (!s_state.imu_ok) {
                s_state.imu_calibrated = false;
            }
            xSemaphoreGive(s_lock);
            imu_err_streak = 0;
            prev_us = esp_timer_get_time();
            last_wake = xTaskGetTickCount();
        }

        int64_t now_us = esp_timer_get_time();
        float dt = (float)(now_us - prev_us) / 1000000.0f;
        prev_us = now_us;

        mpu6050_state_t imu = {0};
        esp_err_t imu_err = mpu6050_update(dt, &imu);

        bool need_bus_reset = false;
        bool need_reinit = false;

        xSemaphoreTake(s_lock, portMAX_DELAY);

        if (imu_err == ESP_OK && imu.healthy) {
            imu_err_streak = 0;
            s_state.imu_ok = true;
            s_state.imu_calibrated = imu.calibrated;
            s_state.roll_deg = imu.roll_deg;
            s_state.pitch_deg = imu.pitch_deg;
            s_state.yaw_rate_dps = imu.yaw_rate_cw_dps;
            s_state.imu_temp_c = imu.temp_c;
            last_roll_rate = imu.roll_rate_dps;
            last_pitch_rate = imu.pitch_rate_dps;
        } else {
            imu_err_streak++;
            if (imu_err_streak == 5) {
                need_bus_reset = true;
            }
            if (imu_err_streak >= 10) {
                s_state.imu_ok = false;
            }
            if (!s_state.armed && !s_state.dev_mode && !s_state.imu_ok &&
                (now_us - last_reinit_us) > 2000000LL) {
                last_reinit_us = now_us;
                need_reinit = true;
            }
        }

        /* Safety interlocks while armed */
        if (s_state.armed) {
            bool tilt_trip = (fabsf(s_state.roll_deg) > FLIGHT_TILT_CUTOFF_DEG) ||
                             (fabsf(s_state.pitch_deg) > FLIGHT_TILT_CUTOFF_DEG);
            bool imu_trip = !s_state.imu_ok;
            bool wdt_trip = ((now_us - s_last_heartbeat_us) > ((int64_t)FLIGHT_WATCHDOG_MS * 1000LL));

            if (tilt_trip || imu_trip) {
                ESP_LOGW(TAG, "HARD CUT DISARM (tilt=%d imu=%d)", tilt_trip, imu_trip);
                s_state.armed = false;
                s_state.failsafe_landing = false;
                s_state.failsafe_tripped = true;
                s_state.fs_reason = tilt_trip ? FLIGHT_FS_TILT_CUT : FLIGHT_FS_IMU_CUT;
                reset_flight_setpoints_locked();
            } else if (wdt_trip && !s_state.failsafe_landing) {
                enter_link_failsafe_locked();
            }
        } else if (s_state.dev_mode) {
            bool flip_trip = (fabsf(s_state.roll_deg) > DEV_FLIP_CUTOFF_DEG) ||
                             (fabsf(s_state.pitch_deg) > DEV_FLIP_CUTOFF_DEG);
            bool imu_trip = !s_state.imu_ok;
            bool wdt_trip = ((now_us - s_last_heartbeat_us) > ((int64_t)FLIGHT_WATCHDOG_MS * 1000LL));

            if (flip_trip || imu_trip || wdt_trip) {
                ESP_LOGW(TAG, "DEV MODE CUT (flip=%d imu=%d wdt=%d)", flip_trip, imu_trip, wdt_trip);
                s_state.dev_mode = false;
                s_state.failsafe_tripped = true;
                s_state.fs_reason = imu_trip ? FLIGHT_FS_IMU_CUT :
                                    (flip_trip ? FLIGHT_FS_TILT_CUT : FLIGHT_FS_WDT_LAND);
                reset_flight_setpoints_locked();
            }
        }

        float out[MOTOR_COUNT] = {0.0f, 0.0f, 0.0f, 0.0f};

        if (s_state.armed) {
            if (s_state.failsafe_landing) {
                s_state.target_roll_deg = 0.0f;
                s_state.target_pitch_deg = 0.0f;
                s_state.target_yaw_dps = 0.0f;
                s_state.throttle_ramped = clampf(s_state.throttle_ramped - LANDING_RAMP_STEP_PCT, 0.0f, 100.0f);
                if (s_state.throttle_ramped < FLIGHT_PID_ACTIVE_PCT) {
                    ESP_LOGI(TAG, "Soft auto-land complete -> disarmed");
                    s_state.armed = false;
                    s_state.failsafe_landing = false;
                    reset_flight_setpoints_locked();
                }
            } else {
                float cap_thr = clampf(s_state.throttle_target, 0.0f, s_state.pid.max_throttle);

                /* Slew-rate soft-start limiter on collective throttle */
                if (s_state.throttle_ramped < cap_thr) {
                    s_state.throttle_ramped = clampf(s_state.throttle_ramped + THROTTLE_RAMP_STEP_PCT, 0.0f, cap_thr);
                } else if (s_state.throttle_ramped > cap_thr) {
                    s_state.throttle_ramped = clampf(s_state.throttle_ramped - (THROTTLE_RAMP_STEP_PCT * 2.0f), cap_thr, 100.0f);
                }
            }

            if (s_state.armed) {
                if (s_state.throttle_ramped < FLIGHT_IDLE_MIN_PCT) {
                    roll_int = 0.0f;
                    pitch_int = 0.0f;
                } else if (s_state.throttle_ramped < FLIGHT_PID_ACTIVE_PCT) {
                    /* Ground idle band: spin evenly without PID correction or windup */
                    roll_int = 0.0f;
                    pitch_int = 0.0f;
                    for (int i = 0; i < MOTOR_COUNT; i++) {
                        out[i] = s_state.throttle_ramped;
                    }
                } else {
                    float sp_roll = clampf(s_state.target_roll_deg + s_state.trim.roll_deg, -25.0f, 25.0f);
                    float sp_pitch = clampf(s_state.target_pitch_deg + s_state.trim.pitch_deg, -25.0f, 25.0f);
                    float sp_yaw = clampf(s_state.target_yaw_dps + s_state.trim.yaw_dps, -110.0f, 110.0f);

                    float err_roll = sp_roll - s_state.roll_deg;
                    float err_pitch = sp_pitch - s_state.pitch_deg;
                    float err_yaw = sp_yaw - s_state.yaw_rate_dps;

                    float dt_pid = clampf(dt, 0.001f, 0.05f);
                    roll_int = clampf(roll_int + err_roll * dt_pid, -PID_INT_LIMIT, PID_INT_LIMIT);
                    pitch_int = clampf(pitch_int + err_pitch * dt_pid, -PID_INT_LIMIT, PID_INT_LIMIT);

                    float roll_corr = (s_state.pid.kp_rp * err_roll) +
                                      (s_state.pid.ki_rp * roll_int) -
                                      (s_state.pid.kd_rp * last_roll_rate);

                    float pitch_corr = (s_state.pid.kp_rp * err_pitch) +
                                       (s_state.pid.ki_rp * pitch_int) -
                                       (s_state.pid.kd_rp * last_pitch_rate);

                    float yaw_corr = s_state.pid.kp_yaw * err_yaw;

                    roll_corr = clampf(roll_corr, -PID_CORR_LIMIT, PID_CORR_LIMIT);
                    pitch_corr = clampf(pitch_corr, -PID_CORR_LIMIT, PID_CORR_LIMIT);
                    yaw_corr = clampf(yaw_corr, -PID_CORR_LIMIT, PID_CORR_LIMIT);

                    float thr = s_state.throttle_ramped;
                    /* Quad-X Props-In mixer: M1(FL,CW), M2(FR,CCW), M3(RR,CW), M4(RL,CCW) */
                    out[0] = clampf(thr + pitch_corr + roll_corr - yaw_corr, 0.0f, 100.0f);
                    out[1] = clampf(thr + pitch_corr - roll_corr + yaw_corr, 0.0f, 100.0f);
                    out[2] = clampf(thr - pitch_corr - roll_corr - yaw_corr, 0.0f, 100.0f);
                    out[3] = clampf(thr - pitch_corr + roll_corr + yaw_corr, 0.0f, 100.0f);
                }
            }
        } else if (s_state.dev_mode) {
            roll_int = 0.0f;
            pitch_int = 0.0f;
            s_state.throttle_ramped = 0.0f;
            compute_dev_tilt_outputs(s_state.roll_deg, s_state.pitch_deg, out);
        } else {
            roll_int = 0.0f;
            pitch_int = 0.0f;
            s_state.throttle_ramped = 0.0f;
            s_state.failsafe_landing = false;
            if (s_pulse_motor >= 0 && s_pulse_motor < MOTOR_COUNT) {
                if (now_us < s_pulse_until_us) {
                    out[s_pulse_motor] = 12.0f;
                } else {
                    s_pulse_motor = -1;
                    s_pulse_until_us = 0;
                }
            } else {
                for (int i = 0; i < MOTOR_COUNT; i++) {
                    out[i] = clampf(s_state.test_motor[i], 0.0f, FLIGHT_TEST_MAX_PCT);
                }
            }
        }

        memcpy(s_state.motor_out, out, sizeof(out));
        /* Update PWM inside s_lock so E-STOP cannot be overwritten by a stale motor_out */
        motor_driver_set_all(out);
        xSemaphoreGive(s_lock);

        /* Run slow I2C bus recovery outside s_lock so /stop and telemetry are never blocked */
        if (need_reinit) {
            mpu6050_reset_bus();
            if (mpu6050_init() == ESP_OK) {
                xSemaphoreTake(s_lock, portMAX_DELAY);
                s_state.imu_ok = true;
                xSemaphoreGive(s_lock);
                imu_err_streak = 0;
            }
            prev_us = esp_timer_get_time();
            last_wake = xTaskGetTickCount();
        } else if (need_bus_reset) {
            mpu6050_reset_bus();
        }

        vTaskDelayUntil(&last_wake, period_ticks);
    }
}

esp_err_t flight_ctrl_init(void)
{
    s_lock = xSemaphoreCreateMutex();
    if (s_lock == NULL) {
        return ESP_ERR_NO_MEM;
    }

    load_cfg_from_nvs();
    ESP_ERROR_CHECK(motor_driver_init());

    esp_err_t imu_err = mpu6050_init();
    if (imu_err == ESP_OK) {
        s_state.imu_ok = true;
        if (mpu6050_calibrate() == ESP_OK) {
            s_state.imu_calibrated = true;
        }
    } else {
        ESP_LOGW(TAG, "Starting in degraded mode: MPU-6050 unavailable (arming blocked)");
    }

    s_last_heartbeat_us = esp_timer_get_time();
    xTaskCreatePinnedToCore(flight_task, "flight_200hz", 4096, NULL, 6, NULL, 1);
    return ESP_OK;
}

bool flight_ctrl_set_armed(bool arm)
{
    bool result = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (!arm) {
        if (!s_state.failsafe_landing) {
            s_state.armed = false;
            reset_flight_setpoints_locked();
            motor_driver_stop_all();
            result = true;
        } else {
            ESP_LOGW(TAG, "Disarm blocked during soft auto-land (use E-STOP for immediate cut)");
            result = false;
        }
    } else {
        if (!s_state.armed && !s_state.dev_mode && !s_state.failsafe_landing &&
            !s_state.imu_calibrating && s_state.imu_ok && s_state.imu_calibrated &&
            s_state.throttle_target <= 5.0f &&
            fabsf(s_state.roll_deg) < 25.0f && fabsf(s_state.pitch_deg) < 25.0f) {
            memset(s_state.test_motor, 0, sizeof(s_state.test_motor));
            s_pulse_motor = -1;
            s_pulse_until_us = 0;
            reset_flight_setpoints_locked();
            s_state.failsafe_tripped = false;
            s_state.failsafe_landing = false;
            s_state.fs_reason = FLIGHT_FS_NONE;
            s_state.armed = true;
            s_last_heartbeat_us = esp_timer_get_time();
            result = true;
        } else {
            ESP_LOGW(TAG, "Arm rejected (armed=%d dev=%d fsl=%d caling=%d imu=%d cal=%d thr=%.1f roll=%.1f pitch=%.1f)",
                     s_state.armed, s_state.dev_mode, s_state.failsafe_landing, s_state.imu_calibrating,
                     s_state.imu_ok, s_state.imu_calibrated,
                     s_state.throttle_target, s_state.roll_deg, s_state.pitch_deg);
            result = false;
        }
    }
    xSemaphoreGive(s_lock);
    return result;
}

bool flight_ctrl_set_dev_mode(bool enable)
{
    bool result = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (!enable) {
        s_state.dev_mode = false;
        memset(s_state.motor_out, 0, sizeof(s_state.motor_out));
        motor_driver_stop_all();
        result = true;
    } else {
        if (!s_state.armed && !s_state.failsafe_landing && !s_state.imu_calibrating &&
            s_state.imu_ok && s_state.imu_calibrated) {
            memset(s_state.test_motor, 0, sizeof(s_state.test_motor));
            s_pulse_motor = -1;
            s_pulse_until_us = 0;
            reset_flight_setpoints_locked();
            s_state.failsafe_tripped = false;
            s_state.fs_reason = FLIGHT_FS_NONE;
            s_state.dev_mode = true;
            s_last_heartbeat_us = esp_timer_get_time();
            result = true;
            ESP_LOGI(TAG, "DEV MODE enabled (tilt motor response active, max %.0f%%)", DEV_MAX_DUTY_PCT);
        } else {
            ESP_LOGW(TAG, "DEV MODE rejected (armed=%d fsl=%d caling=%d imu=%d cal=%d)",
                     s_state.armed, s_state.failsafe_landing, s_state.imu_calibrating,
                     s_state.imu_ok, s_state.imu_calibrated);
            result = false;
        }
    }
    xSemaphoreGive(s_lock);
    return result;
}

void flight_ctrl_emergency_stop(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool was_active = (s_state.armed || s_state.dev_mode);
    s_state.armed = false;
    s_state.dev_mode = false;
    s_state.failsafe_landing = false;
    if (was_active) {
        s_state.failsafe_tripped = true;
        s_state.fs_reason = FLIGHT_FS_ESTOP;
    }
    reset_flight_setpoints_locked();
    s_pulse_motor = -1;
    s_pulse_until_us = 0;
    memset(s_state.test_motor, 0, sizeof(s_state.test_motor));
    memset(s_state.motor_out, 0, sizeof(s_state.motor_out));
    motor_driver_stop_all();
    xSemaphoreGive(s_lock);
}

void flight_ctrl_trigger_link_failsafe(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if ((s_state.armed || s_state.dev_mode) && !s_state.failsafe_landing) {
        enter_link_failsafe_locked();
    }
    xSemaphoreGive(s_lock);
}

void flight_ctrl_set_controls_masked(bool has_thr, float throttle_pct,
                                     bool has_roll, float roll_deg,
                                     bool has_pitch, float pitch_deg,
                                     bool has_yaw, float yaw_dps)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_state.armed && !s_state.failsafe_landing) {
        float expo = s_state.trim.expo;
        if (has_thr) {
            s_state.throttle_target = clampf(throttle_pct, 0.0f, 100.0f);
        }
        if (has_roll) {
            s_raw_roll_deg = clampf(roll_deg, -FLIGHT_MAX_ROLL_PITCH, FLIGHT_MAX_ROLL_PITCH);
            s_state.target_roll_deg = apply_expo(s_raw_roll_deg, FLIGHT_MAX_ROLL_PITCH, expo);
        }
        if (has_pitch) {
            s_raw_pitch_deg = clampf(pitch_deg, -FLIGHT_MAX_ROLL_PITCH, FLIGHT_MAX_ROLL_PITCH);
            s_state.target_pitch_deg = apply_expo(s_raw_pitch_deg, FLIGHT_MAX_ROLL_PITCH, expo);
        }
        if (has_yaw) {
            s_raw_yaw_dps = clampf(yaw_dps, -FLIGHT_MAX_YAW_DPS, FLIGHT_MAX_YAW_DPS);
            s_state.target_yaw_dps = apply_expo(s_raw_yaw_dps, FLIGHT_MAX_YAW_DPS, expo);
        }
    } else if (!s_state.armed && has_thr) {
        /* Track pre-arm slider position only so arm safety threshold reflects live UI throttle */
        s_state.throttle_target = clampf(throttle_pct, 0.0f, 100.0f);
    }
    s_last_heartbeat_us = esp_timer_get_time();
    xSemaphoreGive(s_lock);
}

void flight_ctrl_feed_watchdog(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_last_heartbeat_us = esp_timer_get_time();
    xSemaphoreGive(s_lock);
}

bool flight_ctrl_set_pid(const flight_pid_cfg_t *cfg)
{
    if (!cfg) return false;
    flight_pid_cfg_t pid_copy = *cfg;
    flight_trim_cfg_t trim_copy;
    sanitize_pid_cfg(&pid_copy);

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_state.armed || s_state.dev_mode) {
        xSemaphoreGive(s_lock);
        return false;
    }
    s_state.pid = pid_copy;
    trim_copy = s_state.trim;
    xSemaphoreGive(s_lock);

    save_cfg_to_nvs(&pid_copy, &trim_copy);
    return true;
}

bool flight_ctrl_set_trim(const flight_trim_cfg_t *cfg)
{
    if (!cfg) return false;
    flight_trim_cfg_t trim_copy = *cfg;
    flight_pid_cfg_t pid_copy;
    sanitize_trim_cfg(&trim_copy);

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_state.armed || s_state.dev_mode) {
        xSemaphoreGive(s_lock);
        return false;
    }
    s_state.trim = trim_copy;
    pid_copy = s_state.pid;
    xSemaphoreGive(s_lock);

    mpu6050_set_yaw_deg(trim_copy.imu_yaw_deg);
    save_cfg_to_nvs(&pid_copy, &trim_copy);
    return true;
}

bool flight_ctrl_set_motor_test(int motor_idx, float speed_pct)
{
    if (motor_idx < 0 || motor_idx >= MOTOR_COUNT) return false;
    bool ok = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (!s_state.armed && !s_state.dev_mode && !s_state.imu_calibrating) {
        s_state.test_motor[motor_idx] = clampf(speed_pct, 0.0f, FLIGHT_TEST_MAX_PCT);
        ok = true;
    }
    xSemaphoreGive(s_lock);
    return ok;
}

bool flight_ctrl_calibrate_imu(void)
{
    bool ok = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (!s_state.armed && !s_state.dev_mode && !s_state.imu_calibrating && s_state.imu_ok) {
        s_calib_requested = true;
        ok = true;
    }
    xSemaphoreGive(s_lock);
    return ok;
}

bool flight_ctrl_request_imu_probe(void)
{
    bool ok = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (!s_state.armed && !s_state.dev_mode && !s_state.failsafe_landing && !s_state.imu_calibrating) {
        s_probe_requested = true;
        ok = true;
    }
    xSemaphoreGive(s_lock);
    return ok;
}

bool flight_ctrl_pulse_motor(int motor_idx)
{
    if (motor_idx < 0 || motor_idx >= MOTOR_COUNT) return false;
    bool ok = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (!s_state.armed && !s_state.dev_mode && !s_state.failsafe_landing && !s_state.imu_calibrating) {
        memset(s_state.test_motor, 0, sizeof(s_state.test_motor));
        s_pulse_motor = motor_idx;
        s_pulse_until_us = esp_timer_get_time() + 250000LL;
        ok = true;
    }
    xSemaphoreGive(s_lock);
    return ok;
}

void flight_ctrl_get_telemetry(flight_telemetry_t *out)
{
    if (!out) return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    memcpy(out, &s_state, sizeof(*out));
    xSemaphoreGive(s_lock);
}

void flight_ctrl_get_diag(flight_diag_t *out_diag)
{
    if (!out_diag) return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    memcpy(&out_diag->telem, &s_state, sizeof(out_diag->telem));
    out_diag->nvs_saved = s_nvs_saved;
    xSemaphoreGive(s_lock);

    mpu6050_get_diag(&out_diag->imu);
    motor_driver_get_diag(&out_diag->motor);
    out_diag->uptime_ms = esp_timer_get_time() / 1000LL;
}

const char *flight_ctrl_fs_reason_str(flight_fs_reason_t reason)
{
    switch (reason) {
        case FLIGHT_FS_WDT_LAND: return "wdt_land";
        case FLIGHT_FS_TILT_CUT: return "tilt_cut";
        case FLIGHT_FS_IMU_CUT:  return "imu_cut";
        case FLIGHT_FS_ESTOP:    return "estop";
        case FLIGHT_FS_NONE:
        default:                 return "none";
    }
}
