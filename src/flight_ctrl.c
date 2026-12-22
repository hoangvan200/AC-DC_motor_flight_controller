/**
 * @file flight_ctrl.c
 * @brief 200Hz Quad-X attitude PID, GY-MP280 altitude hold, 50cm auto-takeoff, NVS persistence, and failsafes.
 */

#include "flight_ctrl.h"
#include "battery_adc.h"
#include "i2c_bus.h"
#include <math.h>
#include <stdatomic.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "nvs.h"

static const char *TAG = "FLIGHT_CTRL";

#define LOOP_PERIOD_MS              (1000 / FLIGHT_LOOP_HZ)
#define BARO_SAMPLE_DIVIDER         4      /* 200Hz / 4 = 50Hz GY-MP280 polling */
#define VBAT_POLL_PERIOD_MS         1000   /* 1Hz low-priority battery voltage polling */
#define THROTTLE_RAMP_STEP_PCT      0.4f   /* 0.4% per 5ms = 80%/sec soft-start ramp */
#define LANDING_RAMP_STEP_PCT       0.09f  /* 0.09% per 5ms = 18%/sec controlled descent */
#define FLIGHT_IDLE_MIN_PCT         2.0f   /* Below 2%, motors stay 0% */
#define FLIGHT_PID_ACTIVE_PCT       6.0f   /* Above 6%, PID + mixer engage */
#define PID_INT_LIMIT               12.0f
#define PID_CORR_LIMIT              30.0f

#define ALT_INT_LIMIT_PCT           18.0f
#define ALT_CORR_LIMIT_PCT          22.0f
#define ALT_MIN_HOLD_THR_PCT        12.0f
#define TAKEOFF_SPINUP_US           400000LL
#define TAKEOFF_SPINUP_THR_PCT      16.0f
#define TAKEOFF_CLIMB_RATE_MPS      0.35f
#define TAKEOFF_CLIMB_TIMEOUT_US    8000000LL
#define TAKEOFF_DONE_TOL_M          0.05f
#define LAND_DESCENT_RATE_MPS       0.25f

#define DEV_TILT_DEADBAND_DEG       1.8f
#define DEV_START_DUTY_PCT          12.0f
#define DEV_GAIN_PCT_PER_DEG        2.20f
#define DEV_LEAD_SEC                0.04f
#define DEV_SIDE_CUT_RATIO          0.65f
#define DEV_SIDE_FULL_RATIO         0.85f
#define DEV_MAX_DUTY_PCT            40.0f
#define DEV_FLIP_CUTOFF_DEG         65.0f

#define NVS_CFG_NAMESPACE           "quad_cfg"
#define NVS_CFG_KEY_V2              "cfg_v2"
#define NVS_CFG_KEY_V3              "cfg_v3"
#define NVS_CFG_KEY_V4              "cfg_v4"
#define NVS_CFG_KEY_V5              "cfg_v5"
#define NVS_CFG_MAGIC               0x51554144UL
#define NVS_CFG_VERSION_V2          2U
#define NVS_CFG_VERSION_V3          3U
#define NVS_CFG_VERSION_V4          4U
#define NVS_CFG_VERSION_V5          5U

typedef struct {
    float roll_deg;
    float pitch_deg;
    float yaw_dps;
    float expo;
    int   imu_yaw_deg;
} flight_trim_legacy_t;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t reserved;
    flight_pid_cfg_t pid;
    flight_trim_legacy_t trim;
} flight_nvs_blob_v2_t;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t reserved;
    flight_pid_cfg_t pid;
    flight_trim_legacy_t trim;
    flight_alt_cfg_t alt_cfg;
} flight_nvs_blob_v3_t;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t reserved;
    flight_pid_cfg_t pid;
    flight_trim_cfg_t trim;
    flight_alt_cfg_t alt_cfg;
} flight_nvs_blob_v4_t;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t reserved;
    flight_pid_cfg_t pid;
    flight_trim_cfg_t trim;
    flight_alt_cfg_t alt_cfg;
    flight_motor_cfg_t motor_cfg;
} flight_nvs_blob_v5_t;

static SemaphoreHandle_t s_lock = NULL;
static volatile bool s_calib_requested = false;
static volatile bool s_probe_requested = false;
static volatile bool s_baro_zero_requested = false;
static volatile bool s_yaw_align_pending = false;
static volatile int s_pending_yaw_deg = MPU6050_DEFAULT_YAW_DEG;
static volatile bool s_mount_pending = false;
static volatile int s_pending_mount = MPU6050_MOUNT_NORMAL;
static atomic_bool s_vbat_ok = ATOMIC_VAR_INIT(false);
static atomic_int s_vbat_mv = ATOMIC_VAR_INIT(0);
static bool s_nvs_saved = false;
static int s_pulse_motor = -1;
static int64_t s_pulse_until_us = 0;
static int64_t s_last_heartbeat_us = 0;

/* Store un-expo'd raw stick inputs so partial control packets never double-expo */
static float s_raw_roll_deg = 0.0f;
static float s_raw_pitch_deg = 0.0f;
static float s_raw_yaw_dps = 0.0f;

/* Vertical complementary estimator and altitude PID state (accessed in flight_task or under s_lock) */
static float s_est_alt_m = 0.0f;
static float s_est_vz_mps = 0.0f;
static float s_az_bias_mps2 = 0.0f;
static float s_alt_int_pct = 0.0f;
static float s_hold_base_thr_pct = 45.0f;
static float s_takeoff_ramp_alt_m = 0.0f;
static int64_t s_takeoff_start_us = 0;
static int64_t s_land_start_us = 0;
static int64_t s_land_touchdown_us = 0;
static bool s_reset_alt_estimator = false;

static flight_telemetry_t s_state = {
    .armed = false,
    .dev_mode = false,
    .imu_ok = false,
    .imu_calibrated = false,
    .imu_calibrating = false,
    .baro_ok = false,
    .failsafe_tripped = false,
    .failsafe_landing = false,
    .fs_reason = FLIGHT_FS_NONE,
    .alt_mode = FLIGHT_ALT_MANUAL,
    .throttle_target = 0.0f,
    .throttle_ramped = 0.0f,
    .target_roll_deg = 0.0f,
    .target_pitch_deg = 0.0f,
    .target_yaw_dps = 0.0f,
    .pressure_hpa = 1013.25f,
    .target_alt_m = FLIGHT_TAKEOFF_ALT_M,
    .pid = {
        .kp_rp = 0.85f,
        .ki_rp = 0.10f,
        .kd_rp = 0.18f,
        .kp_yaw = 0.30f,
        .max_throttle = FLIGHT_DEFAULT_MAX_PCT,
    },
    .trim = {
        .roll_deg = 0.0f,
        .pitch_deg = 0.0f,
        .yaw_dps = 0.0f,
        .expo = 0.30f,
        .imu_yaw_deg = MPU6050_DEFAULT_YAW_DEG,
        .imu_mount = MPU6050_MOUNT_NORMAL,
    },
    .alt_cfg = {
        .kp_alt = 18.0f,
        .ki_alt = 6.0f,
        .kd_alt = 12.0f,
        .hover_thr_pct = 45.0f,
        .takeoff_alt_m = FLIGHT_TAKEOFF_ALT_M,
    },
    .motor_cfg = {
        .gpio = {MOTOR_M1_FL_GPIO, MOTOR_M2_FR_GPIO, MOTOR_M3_RR_GPIO, MOTOR_M4_RL_GPIO},
        .multiplier = {1.00f, 1.00f, 1.00f, 1.00f},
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
    if (deg == -180) return -180;
    int m = ((deg % 360) + 360) % 360;
    if (m < 45 || m >= 315) return 0;
    if (m < 135) return 90;
    if (m < 225) return 180;
    return 270;
}

static int sanitize_imu_mount(int mode)
{
    if (mode >= MPU6050_MOUNT_NORMAL && mode <= MPU6050_MOUNT_INV_ROLL) {
        return mode;
    }
    return MPU6050_MOUNT_NORMAL;
}

static void apply_legacy_trim(flight_trim_cfg_t *dst, const flight_trim_legacy_t *src)
{
    dst->roll_deg = src->roll_deg;
    dst->pitch_deg = src->pitch_deg;
    dst->yaw_dps = src->yaw_dps;
    dst->expo = src->expo;
    dst->imu_yaw_deg = src->imu_yaw_deg;
    dst->imu_mount = MPU6050_MOUNT_NORMAL;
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
    trim->imu_mount = sanitize_imu_mount(trim->imu_mount);
}

static void sanitize_alt_cfg(flight_alt_cfg_t *alt_cfg)
{
    alt_cfg->kp_alt = clampf(alt_cfg->kp_alt, 0.0f, 80.0f);
    alt_cfg->ki_alt = clampf(alt_cfg->ki_alt, 0.0f, 40.0f);
    alt_cfg->kd_alt = clampf(alt_cfg->kd_alt, 0.0f, 50.0f);
    alt_cfg->hover_thr_pct = clampf(alt_cfg->hover_thr_pct, 20.0f, 80.0f);
    alt_cfg->takeoff_alt_m = clampf(alt_cfg->takeoff_alt_m, 0.20f, 3.00f);
}

static void sanitize_motor_cfg(flight_motor_cfg_t *mot_cfg)
{
    const int defaults[MOTOR_COUNT] = {
        MOTOR_M1_FL_GPIO,
        MOTOR_M2_FR_GPIO,
        MOTOR_M3_RR_GPIO,
        MOTOR_M4_RL_GPIO,
    };
    if (!motor_driver_is_valid_gpio_set(mot_cfg->gpio)) {
        memcpy(mot_cfg->gpio, defaults, sizeof(defaults));
    }
    for (int i = 0; i < MOTOR_COUNT; i++) {
        if (!isfinite(mot_cfg->multiplier[i]) || mot_cfg->multiplier[i] <= 0.0f) {
            mot_cfg->multiplier[i] = 1.00f;
        } else {
            mot_cfg->multiplier[i] = clampf(mot_cfg->multiplier[i], 0.50f, 1.50f);
        }
    }
}

static void load_cfg_from_nvs(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_CFG_NAMESPACE, NVS_READONLY, &h);
    if (err != ESP_OK) {
        ESP_LOGI(TAG, "No saved NVS config yet, using defaults (imu_yaw=%d mount=%d)",
                 s_state.trim.imu_yaw_deg, s_state.trim.imu_mount);
        mpu6050_set_yaw_deg(s_state.trim.imu_yaw_deg);
        mpu6050_set_mount(s_state.trim.imu_mount);
        return;
    }

    flight_nvs_blob_v5_t blob5 = {0};
    size_t len5 = sizeof(blob5);
    err = nvs_get_blob(h, NVS_CFG_KEY_V5, &blob5, &len5);
    if (err == ESP_OK && len5 == sizeof(blob5) &&
        blob5.magic == NVS_CFG_MAGIC && blob5.version == NVS_CFG_VERSION_V5) {
        nvs_close(h);
        sanitize_pid_cfg(&blob5.pid);
        sanitize_trim_cfg(&blob5.trim);
        sanitize_alt_cfg(&blob5.alt_cfg);
        sanitize_motor_cfg(&blob5.motor_cfg);
        s_state.pid = blob5.pid;
        s_state.trim = blob5.trim;
        s_state.alt_cfg = blob5.alt_cfg;
        s_state.motor_cfg = blob5.motor_cfg;
        s_state.target_alt_m = s_state.alt_cfg.takeoff_alt_m;
        s_nvs_saved = true;
        mpu6050_set_yaw_deg(s_state.trim.imu_yaw_deg);
        mpu6050_set_mount(s_state.trim.imu_mount);
        ESP_LOGI(TAG, "Loaded v5 config from NVS (gpio=[%d,%d,%d,%d])",
                 s_state.motor_cfg.gpio[0], s_state.motor_cfg.gpio[1],
                 s_state.motor_cfg.gpio[2], s_state.motor_cfg.gpio[3]);
        return;
    }

    flight_nvs_blob_v4_t blob4 = {0};
    size_t len4 = sizeof(blob4);
    err = nvs_get_blob(h, NVS_CFG_KEY_V4, &blob4, &len4);
    if (err == ESP_OK && len4 == sizeof(blob4) &&
        blob4.magic == NVS_CFG_MAGIC && blob4.version == NVS_CFG_VERSION_V4) {
        nvs_close(h);
        sanitize_pid_cfg(&blob4.pid);
        sanitize_trim_cfg(&blob4.trim);
        sanitize_alt_cfg(&blob4.alt_cfg);
        s_state.pid = blob4.pid;
        s_state.trim = blob4.trim;
        s_state.alt_cfg = blob4.alt_cfg;
        s_state.target_alt_m = s_state.alt_cfg.takeoff_alt_m;
        s_nvs_saved = true;
        mpu6050_set_yaw_deg(s_state.trim.imu_yaw_deg);
        mpu6050_set_mount(s_state.trim.imu_mount);
        ESP_LOGI(TAG, "Loaded v4 config from NVS (kp=%.2f cap=%.0f%% yaw=%d mount=%d)",
                 s_state.pid.kp_rp, s_state.pid.max_throttle,
                 s_state.trim.imu_yaw_deg, s_state.trim.imu_mount);
        return;
    }

    flight_nvs_blob_v3_t blob3 = {0};
    size_t len3 = sizeof(blob3);
    err = nvs_get_blob(h, NVS_CFG_KEY_V3, &blob3, &len3);
    if (err == ESP_OK && len3 == sizeof(blob3) &&
        blob3.magic == NVS_CFG_MAGIC && blob3.version == NVS_CFG_VERSION_V3) {
        nvs_close(h);
        flight_trim_cfg_t migrated_trim = {0};
        apply_legacy_trim(&migrated_trim, &blob3.trim);
        sanitize_pid_cfg(&blob3.pid);
        sanitize_trim_cfg(&migrated_trim);
        sanitize_alt_cfg(&blob3.alt_cfg);
        s_state.pid = blob3.pid;
        s_state.trim = migrated_trim;
        s_state.alt_cfg = blob3.alt_cfg;
        s_state.target_alt_m = s_state.alt_cfg.takeoff_alt_m;
        s_nvs_saved = true;
        mpu6050_set_yaw_deg(s_state.trim.imu_yaw_deg);
        mpu6050_set_mount(s_state.trim.imu_mount);
        ESP_LOGI(TAG, "Migrated v3 config from NVS (kp=%.2f cap=%.0f%% hover=%.0f%% tkof=%.2fm)",
                 s_state.pid.kp_rp, s_state.pid.max_throttle,
                 s_state.alt_cfg.hover_thr_pct, s_state.alt_cfg.takeoff_alt_m);
        return;
    }

    flight_nvs_blob_v2_t blob2 = {0};
    size_t len2 = sizeof(blob2);
    err = nvs_get_blob(h, NVS_CFG_KEY_V2, &blob2, &len2);
    nvs_close(h);

    if (err == ESP_OK && len2 == sizeof(blob2) &&
        blob2.magic == NVS_CFG_MAGIC && blob2.version == NVS_CFG_VERSION_V2) {
        flight_trim_cfg_t migrated_trim = {0};
        apply_legacy_trim(&migrated_trim, &blob2.trim);
        sanitize_pid_cfg(&blob2.pid);
        sanitize_trim_cfg(&migrated_trim);
        s_state.pid = blob2.pid;
        s_state.trim = migrated_trim;
        s_nvs_saved = true;
        mpu6050_set_yaw_deg(s_state.trim.imu_yaw_deg);
        mpu6050_set_mount(s_state.trim.imu_mount);
        ESP_LOGI(TAG, "Migrated v2 PID/Trim from NVS (kp=%.2f cap=%.0f%%)",
                 s_state.pid.kp_rp, s_state.pid.max_throttle);
    } else {
        mpu6050_set_yaw_deg(s_state.trim.imu_yaw_deg);
        mpu6050_set_mount(s_state.trim.imu_mount);
        ESP_LOGW(TAG, "NVS config invalid or stale, keeping defaults");
    }
}

static void save_cfg_to_nvs(const flight_pid_cfg_t *pid,
                            const flight_trim_cfg_t *trim,
                            const flight_alt_cfg_t *alt_cfg,
                            const flight_motor_cfg_t *motor_cfg)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_CFG_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to open NVS for write: %s", esp_err_to_name(err));
        return;
    }

    flight_nvs_blob_v5_t blob = {
        .magic = NVS_CFG_MAGIC,
        .version = NVS_CFG_VERSION_V5,
        .reserved = 0,
        .pid = *pid,
        .trim = *trim,
        .alt_cfg = *alt_cfg,
        .motor_cfg = *motor_cfg,
    };
    err = nvs_set_blob(h, NVS_CFG_KEY_V5, &blob, sizeof(blob));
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
    s_alt_int_pct = 0.0f;
    s_state.alt_mode = FLIGHT_ALT_MANUAL;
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
    s_state.alt_mode = FLIGHT_ALT_MANUAL;
    s_alt_int_pct = 0.0f;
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

static void compute_dev_tilt_outputs(float roll_deg, float pitch_deg,
                                     float roll_rate_dps, float pitch_rate_dps,
                                     float out[MOTOR_COUNT])
{
    /* ENU frame: down_front > 0 when nose tilts down, down_right > 0 when right wing tilts down */
    float down_front = -pitch_deg;
    float down_right =  roll_deg;
    float rate_down_front = -pitch_rate_dps;
    float rate_down_right =  roll_rate_dps;
    const float k = 0.70710678f;

    float arm_tilt[MOTOR_COUNT] = {
        k * ( down_front - down_right), /* M1 FL */
        k * ( down_front + down_right), /* M2 FR */
        k * (-down_front + down_right), /* M3 RR */
        k * (-down_front - down_right), /* M4 RL */
    };

    float arm_rate[MOTOR_COUNT] = {
        k * ( rate_down_front - rate_down_right),
        k * ( rate_down_front + rate_down_right),
        k * (-rate_down_front + rate_down_right),
        k * (-rate_down_front - rate_down_right),
    };

    float arm_eff[MOTOR_COUNT];
    float max_eff = 0.0f;
    for (int i = 0; i < MOTOR_COUNT; i++) {
        float lead = clampf(arm_rate[i] * DEV_LEAD_SEC, -8.0f, 12.0f);
        arm_eff[i] = arm_tilt[i] + lead;
        if (arm_eff[i] > max_eff) {
            max_eff = arm_eff[i];
        }
    }

    if (max_eff <= DEV_TILT_DEADBAND_DEG) {
        for (int i = 0; i < MOTOR_COUNT; i++) {
            out[i] = 0.0f;
        }
        return;
    }

    for (int i = 0; i < MOTOR_COUNT; i++) {
        if (arm_eff[i] > DEV_TILT_DEADBAND_DEG) {
            /* Isolate the dominant corner across diagonal tilts; keep both active for pure side tilts. */
            float ratio = arm_eff[i] / max_eff;
            float weight = 0.0f;
            if (ratio >= DEV_SIDE_FULL_RATIO) {
                weight = 1.0f;
            } else if (ratio > DEV_SIDE_CUT_RATIO) {
                weight = (ratio - DEV_SIDE_CUT_RATIO) / (DEV_SIDE_FULL_RATIO - DEV_SIDE_CUT_RATIO);
            }
            if (weight > 0.0f) {
                float duty = DEV_START_DUTY_PCT + (arm_eff[i] - DEV_TILT_DEADBAND_DEG) * DEV_GAIN_PCT_PER_DEG;
                out[i] = clampf(duty * weight, 0.0f, DEV_MAX_DUTY_PCT);
            } else {
                out[i] = 0.0f;
            }
        } else {
            out[i] = 0.0f;
        }
    }
}

static float compute_alt_hold_throttle(float target_alt_m, float dt_sec, float max_thr_pct)
{
    float alt_err = clampf(target_alt_m - s_est_alt_m, -2.5f, 2.5f);
    s_alt_int_pct = clampf(s_alt_int_pct + (s_state.alt_cfg.ki_alt * alt_err * dt_sec),
                           -ALT_INT_LIMIT_PCT, ALT_INT_LIMIT_PCT);

    float corr = (s_state.alt_cfg.kp_alt * alt_err) +
                 s_alt_int_pct -
                 (s_state.alt_cfg.kd_alt * s_est_vz_mps);
    corr = clampf(corr, -ALT_CORR_LIMIT_PCT, ALT_CORR_LIMIT_PCT);

    float cmd = s_hold_base_thr_pct + corr;
    return clampf(cmd, ALT_MIN_HOLD_THR_PCT, max_thr_pct);
}

static void flight_task(void *arg)
{
    (void)arg;
    float roll_int = 0.0f;
    float pitch_int = 0.0f;
    float last_roll_rate = 0.0f;
    float last_pitch_rate = 0.0f;
    int imu_err_streak = 0;
    int baro_err_streak = 0;
    int baro_tick = 0;
    int64_t prev_us = esp_timer_get_time();
    int64_t last_imu_reinit_us = 0;
    int64_t last_baro_reinit_us = 0;

    TickType_t last_wake = xTaskGetTickCount();
    TickType_t period_ticks = pdMS_TO_TICKS(LOOP_PERIOD_MS);
    if (period_ticks == 0) {
        period_ticks = 1;
    }

    while (1) {
        bool do_cal = false;
        bool do_probe = false;
        bool do_baro_zero = false;
        bool do_yaw_align = false;
        int yaw_align_val = MPU6050_DEFAULT_YAW_DEG;
        bool do_mount_align = false;
        int mount_align_val = MPU6050_MOUNT_NORMAL;
        xSemaphoreTake(s_lock, portMAX_DELAY);
        if (s_yaw_align_pending) {
            do_yaw_align = true;
            yaw_align_val = s_pending_yaw_deg;
            s_yaw_align_pending = false;
        }
        if (s_mount_pending) {
            do_mount_align = true;
            mount_align_val = s_pending_mount;
            s_mount_pending = false;
        }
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
        } else if (s_baro_zero_requested) {
            if (!s_state.armed && !s_state.dev_mode && !s_state.imu_calibrating) {
                do_baro_zero = true;
            }
            s_baro_zero_requested = false;
        }
        xSemaphoreGive(s_lock);

        if (do_yaw_align) {
            mpu6050_set_yaw_deg(yaw_align_val);
        }
        if (do_mount_align) {
            mpu6050_set_mount(mount_align_val);
        }

        if (do_cal) {
            esp_err_t cal_err = mpu6050_calibrate();
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_state.imu_calibrated = (cal_err == ESP_OK);
            s_state.imu_calibrating = false;
            xSemaphoreGive(s_lock);
            prev_us = esp_timer_get_time();
            last_wake = xTaskGetTickCount();
        } else if (do_probe) {
            i2c_bus_reset();
            esp_err_t probe_imu = mpu6050_init();
            esp_err_t probe_baro = bmp280_init();
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_state.imu_ok = (probe_imu == ESP_OK);
            if (!s_state.imu_ok) {
                s_state.imu_calibrated = false;
            }
            s_state.baro_ok = (probe_baro == ESP_OK);
            if (s_state.baro_ok) {
                s_reset_alt_estimator = true;
            }
            xSemaphoreGive(s_lock);
            imu_err_streak = 0;
            baro_err_streak = 0;
            prev_us = esp_timer_get_time();
            last_wake = xTaskGetTickCount();
        } else if (do_baro_zero) {
            if (bmp280_zero_altitude() == ESP_OK) {
                xSemaphoreTake(s_lock, portMAX_DELAY);
                s_reset_alt_estimator = true;
                s_state.baro_alt_m = 0.0f;
                s_state.alt_m = 0.0f;
                s_state.vz_mps = 0.0f;
                xSemaphoreGive(s_lock);
            }
            prev_us = esp_timer_get_time();
            last_wake = xTaskGetTickCount();
        }

        int64_t now_us = esp_timer_get_time();
        float dt = (float)(now_us - prev_us) / 1000000.0f;
        prev_us = now_us;
        float dt_loop = clampf(dt, 0.001f, 0.05f);

        mpu6050_state_t imu = {0};
        esp_err_t imu_err = mpu6050_update(dt_loop, &imu);

        bool sample_baro = false;
        bmp280_state_t baro = {0};
        esp_err_t baro_err = ESP_OK;
        if (++baro_tick >= BARO_SAMPLE_DIVIDER) {
            baro_tick = 0;
            sample_baro = true;
            baro_err = bmp280_read(&baro);
        }

        bool need_bus_reset = false;
        bool need_imu_reinit = false;
        bool need_baro_reinit = false;

        xSemaphoreTake(s_lock, portMAX_DELAY);

        if (s_reset_alt_estimator) {
            s_est_alt_m = 0.0f;
            s_est_vz_mps = 0.0f;
            s_az_bias_mps2 = 0.0f;
            s_reset_alt_estimator = false;
        }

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
                (now_us - last_imu_reinit_us) > 2000000LL) {
                last_imu_reinit_us = now_us;
                need_imu_reinit = true;
            }
        }

        if (sample_baro) {
            if (baro_err == ESP_OK && baro.healthy) {
                baro_err_streak = 0;
                s_state.baro_ok = true;
                s_state.pressure_hpa = baro.pressure_hpa;
                s_state.baro_temp_c = baro.temp_c;
                s_state.baro_alt_m = baro.altitude_m;
            } else {
                baro_err_streak++;
                if (baro_err_streak >= 6) {
                    s_state.baro_ok = false;
                }
                if (!s_state.armed && !s_state.dev_mode && !s_state.baro_ok &&
                    (now_us - last_baro_reinit_us) > 3000000LL) {
                    last_baro_reinit_us = now_us;
                    need_baro_reinit = true;
                }
            }
        }

        /* 3-state vertical altitude + velocity complementary observer (200Hz IMU Z + 50Hz GY-MP280) */
        if (imu_err == ESP_OK && imu.healthy) {
            const float deg2rad = 0.0174532925f;
            float r = s_state.roll_deg * deg2rad;
            float p = s_state.pitch_deg * deg2rad;
            float sr = sinf(r), cr = cosf(r);
            float sp = sinf(p), cp = cosf(p);
            float az_world_g = (-imu.ax_g * sr * cp) + (imu.ay_g * sp) + (imu.az_g * cr * cp);
            float az_lin = clampf((az_world_g - 1.0f) * 9.80665f, -15.0f, 15.0f);
            float az_corr = az_lin - s_az_bias_mps2;

            if (s_state.baro_ok) {
                float alt_err = s_state.baro_alt_m - s_est_alt_m;
                s_est_vz_mps = clampf(s_est_vz_mps + (az_corr + 2.0f * alt_err) * dt_loop, -5.0f, 5.0f);
                s_est_alt_m  = clampf(s_est_alt_m  + (s_est_vz_mps + 2.5f * alt_err) * dt_loop, -50.0f, 500.0f);
                s_az_bias_mps2 = clampf(s_az_bias_mps2 - (0.25f * alt_err * dt_loop), -2.5f, 2.5f);
            } else {
                s_est_vz_mps *= 0.98f;
            }
        }
        s_state.alt_m = s_est_alt_m;
        s_state.vz_mps = s_est_vz_mps;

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
            } else if (!s_state.baro_ok && s_state.alt_mode != FLIGHT_ALT_MANUAL && !s_state.failsafe_landing) {
                ESP_LOGW(TAG, "GY-MP280 fault during autonomous mode -> soft auto-land");
                s_state.alt_mode = FLIGHT_ALT_MANUAL;
                s_state.failsafe_tripped = true;
                s_state.failsafe_landing = true;
                s_state.fs_reason = FLIGHT_FS_BARO_LAND;
                s_state.target_roll_deg = 0.0f;
                s_state.target_pitch_deg = 0.0f;
                s_state.target_yaw_dps = 0.0f;
                s_state.throttle_target = 0.0f;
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
                s_state.alt_mode = FLIGHT_ALT_MANUAL;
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
                float desired_thr = clampf(s_state.throttle_target, 0.0f, s_state.pid.max_throttle);

                if (s_state.alt_mode == FLIGHT_ALT_TAKEOFF_SPINUP) {
                    desired_thr = clampf(TAKEOFF_SPINUP_THR_PCT, 0.0f, s_state.pid.max_throttle);
                    if ((now_us - s_takeoff_start_us) >= TAKEOFF_SPINUP_US) {
                        s_state.alt_mode = FLIGHT_ALT_TAKEOFF_CLIMB;
                        s_takeoff_ramp_alt_m = fmaxf(s_est_alt_m, 0.0f);
                        s_alt_int_pct = 0.0f;
                        s_hold_base_thr_pct = clampf(s_state.alt_cfg.hover_thr_pct, 20.0f, s_state.pid.max_throttle - 5.0f);
                        ESP_LOGI(TAG, "Auto-takeoff climb phase -> target %.2fm", s_state.target_alt_m);
                    }
                } else if (s_state.alt_mode == FLIGHT_ALT_TAKEOFF_CLIMB) {
                    s_takeoff_ramp_alt_m = fminf(s_state.target_alt_m,
                                                 s_takeoff_ramp_alt_m + TAKEOFF_CLIMB_RATE_MPS * dt_loop);
                    desired_thr = compute_alt_hold_throttle(s_takeoff_ramp_alt_m, dt_loop, s_state.pid.max_throttle);

                    if (s_est_alt_m >= (s_state.target_alt_m - TAKEOFF_DONE_TOL_M)) {
                        s_state.alt_mode = FLIGHT_ALT_HOLD;
                        /* Carry integral into steady hover baseline for bumpless transition */
                        s_hold_base_thr_pct = clampf(s_hold_base_thr_pct + s_alt_int_pct, 20.0f, s_state.pid.max_throttle);
                        s_alt_int_pct = 0.0f;
                        ESP_LOGI(TAG, "Auto-takeoff reached %.2fm -> POS HOLD active (hover=%.1f%%)",
                                 s_est_alt_m, s_hold_base_thr_pct);
                    } else if ((now_us - s_takeoff_start_us) >= TAKEOFF_CLIMB_TIMEOUT_US) {
                        s_state.alt_mode = FLIGHT_ALT_HOLD;
                        ESP_LOGW(TAG, "Auto-takeoff climb timeout at %.2fm -> switching to POS HOLD", s_est_alt_m);
                    }
                } else if (s_state.alt_mode == FLIGHT_ALT_HOLD) {
                    desired_thr = compute_alt_hold_throttle(s_state.target_alt_m, dt_loop, s_state.pid.max_throttle);
                } else if (s_state.alt_mode == FLIGHT_ALT_LANDING) {
                    s_state.target_alt_m = fmaxf(-0.20f, s_state.target_alt_m - LAND_DESCENT_RATE_MPS * dt_loop);
                    desired_thr = compute_alt_hold_throttle(s_state.target_alt_m, dt_loop, s_state.pid.max_throttle);

                    bool near_ground = (s_est_alt_m <= 0.05f && fabsf(s_est_vz_mps) < 0.10f) ||
                                       (desired_thr <= (ALT_MIN_HOLD_THR_PCT + 1.0f));
                    if (near_ground) {
                        if (s_land_touchdown_us == 0) {
                            s_land_touchdown_us = now_us;
                        }
                    } else {
                        s_land_touchdown_us = 0;
                    }

                    bool touchdown_done = (s_land_touchdown_us != 0 && (now_us - s_land_touchdown_us) >= 800000LL);
                    bool land_timeout = ((now_us - s_land_start_us) >= 15000000LL);
                    if (touchdown_done || land_timeout || s_state.throttle_ramped < FLIGHT_PID_ACTIVE_PCT) {
                        ESP_LOGI(TAG, "Auto-land complete (alt=%.2fm timeout=%d) -> disarmed",
                                 s_est_alt_m, land_timeout);
                        s_state.armed = false;
                        reset_flight_setpoints_locked();
                    }
                }

                if (s_state.armed) {
                    /* Slew-rate soft-start limiter on collective throttle */
                    if (s_state.throttle_ramped < desired_thr) {
                        s_state.throttle_ramped = clampf(s_state.throttle_ramped + THROTTLE_RAMP_STEP_PCT, 0.0f, desired_thr);
                    } else if (s_state.throttle_ramped > desired_thr) {
                        s_state.throttle_ramped = clampf(s_state.throttle_ramped - (THROTTLE_RAMP_STEP_PCT * 2.0f), desired_thr, 100.0f);
                    }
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

                    roll_int = clampf(roll_int + err_roll * dt_loop, -PID_INT_LIMIT, PID_INT_LIMIT);
                    pitch_int = clampf(pitch_int + err_pitch * dt_loop, -PID_INT_LIMIT, PID_INT_LIMIT);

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
            s_state.alt_mode = FLIGHT_ALT_MANUAL;
            compute_dev_tilt_outputs(s_state.roll_deg, s_state.pitch_deg,
                                     last_roll_rate, last_pitch_rate, out);
        } else {
            roll_int = 0.0f;
            pitch_int = 0.0f;
            s_state.throttle_ramped = 0.0f;
            s_state.failsafe_landing = false;
            s_state.alt_mode = FLIGHT_ALT_MANUAL;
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

        float out_cap = s_state.armed ? 100.0f : (s_state.dev_mode ? DEV_MAX_DUTY_PCT : FLIGHT_TEST_MAX_PCT);
        for (int i = 0; i < MOTOR_COUNT; i++) {
            out[i] = clampf(out[i] * s_state.motor_cfg.multiplier[i], 0.0f, out_cap);
        }
        memcpy(s_state.motor_out, out, sizeof(out));
        /* Update PWM inside s_lock so E-STOP cannot be overwritten by a stale motor_out */
        motor_driver_set_all(out);
        xSemaphoreGive(s_lock);

        /* Run slow I2C bus recovery outside s_lock so /stop and telemetry are never blocked */
        if (need_imu_reinit) {
            i2c_bus_reset();
            if (mpu6050_init() == ESP_OK) {
                xSemaphoreTake(s_lock, portMAX_DELAY);
                s_state.imu_ok = true;
                xSemaphoreGive(s_lock);
                imu_err_streak = 0;
            }
            if (bmp280_init() == ESP_OK) {
                xSemaphoreTake(s_lock, portMAX_DELAY);
                s_state.baro_ok = true;
                s_reset_alt_estimator = true;
                xSemaphoreGive(s_lock);
                baro_err_streak = 0;
            }
            prev_us = esp_timer_get_time();
            last_wake = xTaskGetTickCount();
        } else if (need_baro_reinit) {
            if (bmp280_init() == ESP_OK) {
                xSemaphoreTake(s_lock, portMAX_DELAY);
                s_state.baro_ok = true;
                s_reset_alt_estimator = true;
                xSemaphoreGive(s_lock);
                baro_err_streak = 0;
            }
            prev_us = esp_timer_get_time();
            last_wake = xTaskGetTickCount();
        } else if (need_bus_reset) {
            i2c_bus_reset();
        }

        vTaskDelayUntil(&last_wake, period_ticks);
    }
}

static void vbat_task(void *arg)
{
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period_ticks = pdMS_TO_TICKS(VBAT_POLL_PERIOD_MS);

    while (1) {
        float vbat_v = 0.0f;
        if (battery_adc_read(&vbat_v, NULL) == ESP_OK) {
            int mv = (int)lrintf(vbat_v * 1000.0f);
            atomic_store(&s_vbat_mv, mv);
            atomic_store(&s_vbat_ok, true);
        } else {
            atomic_store(&s_vbat_ok, false);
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
    ESP_ERROR_CHECK(motor_driver_init_pins(s_state.motor_cfg.gpio));
    ESP_ERROR_CHECK(i2c_bus_init());

    esp_err_t imu_err = mpu6050_init();
    if (imu_err == ESP_OK) {
        s_state.imu_ok = true;
        if (mpu6050_calibrate() == ESP_OK) {
            s_state.imu_calibrated = true;
        }
    } else {
        ESP_LOGW(TAG, "Starting in degraded mode: MPU-6050 unavailable (arming blocked)");
    }

    if (bmp280_init() == ESP_OK) {
        s_state.baro_ok = true;
    } else {
        ESP_LOGW(TAG, "GY-MP280 unavailable at boot (ALT HOLD / AUTO TAKEOFF blocked until detected)");
    }

    if (battery_adc_init() == ESP_OK) {
        float initial_vbat = 0.0f;
        if (battery_adc_read(&initial_vbat, NULL) == ESP_OK) {
            atomic_store(&s_vbat_mv, (int)lrintf(initial_vbat * 1000.0f));
            atomic_store(&s_vbat_ok, true);
        }
        /* Low priority (1 << flight_200hz priority 6) & lock-free atomics: zero impact on MOSFET PWM loop */
        xTaskCreatePinnedToCore(vbat_task, "vbat_1hz", 2048, NULL, 1, NULL, 0);
    }

    s_last_heartbeat_us = esp_timer_get_time();
    /* ESP32-C3 is single-core (Core 0) */
    xTaskCreatePinnedToCore(flight_task, "flight_200hz", 4096, NULL, 6, NULL, 0);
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
            if (s_state.baro_ok) {
                bmp280_zero_altitude_fast();
                s_reset_alt_estimator = true;
            }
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

bool flight_ctrl_set_pos_hold(bool enable)
{
    bool result = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (!enable) {
        if (s_state.alt_mode != FLIGHT_ALT_MANUAL) {
            s_state.alt_mode = FLIGHT_ALT_MANUAL;
            s_alt_int_pct = 0.0f;
            if (s_state.armed && !s_state.failsafe_landing) {
                s_state.throttle_target = s_state.throttle_ramped;
            }
            ESP_LOGI(TAG, "POS HOLD disabled -> manual throttle (%.1f%%)", s_state.throttle_target);
        }
        result = true;
    } else {
        if (s_state.armed && !s_state.dev_mode && !s_state.failsafe_landing &&
            s_state.imu_ok && s_state.baro_ok) {
            s_alt_int_pct = 0.0f;
            s_state.target_alt_m = clampf(s_est_alt_m, -10.0f, 50.0f);
            if (s_state.throttle_ramped >= 15.0f) {
                s_hold_base_thr_pct = clampf(s_state.throttle_ramped, 15.0f, s_state.pid.max_throttle);
            } else {
                s_hold_base_thr_pct = clampf(s_state.alt_cfg.hover_thr_pct, 20.0f, s_state.pid.max_throttle);
            }
            s_state.alt_mode = FLIGHT_ALT_HOLD;
            s_last_heartbeat_us = esp_timer_get_time();
            result = true;
            ESP_LOGI(TAG, "POS HOLD enabled at alt=%.2fm (base_thr=%.1f%%)",
                     s_state.target_alt_m, s_hold_base_thr_pct);
        } else {
            ESP_LOGW(TAG, "POS HOLD rejected (armed=%d dev=%d fsl=%d imu=%d baro=%d)",
                     s_state.armed, s_state.dev_mode, s_state.failsafe_landing,
                     s_state.imu_ok, s_state.baro_ok);
            result = false;
        }
    }
    xSemaphoreGive(s_lock);
    return result;
}

bool flight_ctrl_start_auto_takeoff(void)
{
    bool result = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool can_arm_or_armed = (s_state.armed && s_state.alt_mode == FLIGHT_ALT_MANUAL &&
                             s_state.throttle_ramped < FLIGHT_PID_ACTIVE_PCT) ||
                            (!s_state.armed && !s_state.dev_mode && !s_state.failsafe_landing &&
                             !s_state.imu_calibrating && s_state.imu_ok && s_state.imu_calibrated &&
                             s_state.throttle_target <= 5.0f &&
                             fabsf(s_state.roll_deg) < 25.0f && fabsf(s_state.pitch_deg) < 25.0f);

    if (can_arm_or_armed && !s_state.dev_mode && !s_state.failsafe_landing &&
        s_state.imu_ok && s_state.imu_calibrated && s_state.baro_ok &&
        s_state.alt_mode != FLIGHT_ALT_TAKEOFF_SPINUP &&
        s_state.alt_mode != FLIGHT_ALT_TAKEOFF_CLIMB) {
        if (!s_state.armed) {
            memset(s_state.test_motor, 0, sizeof(s_state.test_motor));
            s_pulse_motor = -1;
            s_pulse_until_us = 0;
            reset_flight_setpoints_locked();
            s_state.failsafe_tripped = false;
            s_state.failsafe_landing = false;
            s_state.fs_reason = FLIGHT_FS_NONE;
            s_state.armed = true;
        }
        bmp280_zero_altitude_fast();
        s_est_alt_m = 0.0f;
        s_est_vz_mps = 0.0f;
        s_az_bias_mps2 = 0.0f;
        s_reset_alt_estimator = false;

        s_alt_int_pct = 0.0f;
        s_takeoff_ramp_alt_m = 0.0f;
        s_state.target_alt_m = clampf(s_state.alt_cfg.takeoff_alt_m, 0.20f, 3.00f);
        s_hold_base_thr_pct = clampf(s_state.alt_cfg.hover_thr_pct, 20.0f, s_state.pid.max_throttle);
        s_takeoff_start_us = esp_timer_get_time();
        s_state.alt_mode = FLIGHT_ALT_TAKEOFF_SPINUP;
        s_last_heartbeat_us = s_takeoff_start_us;
        result = true;
        ESP_LOGI(TAG, "AUTO TAKEOFF initiated -> target %.2fm (50cm class)", s_state.target_alt_m);
    } else {
        ESP_LOGW(TAG, "AUTO TAKEOFF rejected (armed=%d dev=%d imu=%d cal=%d baro=%d thr=%.1f)",
                 s_state.armed, s_state.dev_mode, s_state.imu_ok, s_state.imu_calibrated,
                 s_state.baro_ok, s_state.throttle_target);
        result = false;
    }
    xSemaphoreGive(s_lock);
    return result;
}

bool flight_ctrl_start_auto_land(void)
{
    bool result = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_state.armed && !s_state.failsafe_landing) {
        s_alt_int_pct = 0.0f;
        s_state.target_alt_m = s_est_alt_m;
        if (s_state.throttle_ramped >= 15.0f) {
            s_hold_base_thr_pct = s_state.throttle_ramped;
        }
        if (s_state.baro_ok) {
            s_land_start_us = esp_timer_get_time();
            s_land_touchdown_us = 0;
            s_state.alt_mode = FLIGHT_ALT_LANDING;
        } else {
            s_state.failsafe_landing = true;
            s_state.alt_mode = FLIGHT_ALT_MANUAL;
        }
        s_last_heartbeat_us = esp_timer_get_time();
        result = true;
        ESP_LOGI(TAG, "AUTO LAND initiated from alt=%.2fm thr=%.1f%%", s_est_alt_m, s_state.throttle_ramped);
    }
    xSemaphoreGive(s_lock);
    return result;
}

bool flight_ctrl_zero_baro(void)
{
    bool ok = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (!s_state.armed && !s_state.dev_mode && !s_state.imu_calibrating && s_state.baro_ok) {
        s_baro_zero_requested = true;
        ok = true;
    }
    xSemaphoreGive(s_lock);
    return ok;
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
        if (has_thr && s_state.alt_mode == FLIGHT_ALT_MANUAL) {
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
    flight_alt_cfg_t alt_copy;
    flight_motor_cfg_t mot_copy;
    sanitize_pid_cfg(&pid_copy);

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_state.armed || s_state.dev_mode) {
        xSemaphoreGive(s_lock);
        return false;
    }
    s_state.pid = pid_copy;
    trim_copy = s_state.trim;
    alt_copy = s_state.alt_cfg;
    mot_copy = s_state.motor_cfg;
    xSemaphoreGive(s_lock);

    save_cfg_to_nvs(&pid_copy, &trim_copy, &alt_copy, &mot_copy);
    return true;
}

bool flight_ctrl_set_trim(const flight_trim_cfg_t *cfg)
{
    if (!cfg) return false;
    flight_trim_cfg_t trim_copy = *cfg;
    flight_pid_cfg_t pid_copy;
    flight_alt_cfg_t alt_copy;
    flight_motor_cfg_t mot_copy;
    sanitize_trim_cfg(&trim_copy);

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_state.armed || s_state.dev_mode) {
        xSemaphoreGive(s_lock);
        return false;
    }
    s_state.trim = trim_copy;
    s_pending_yaw_deg = trim_copy.imu_yaw_deg;
    s_yaw_align_pending = true;
    s_pending_mount = trim_copy.imu_mount;
    s_mount_pending = true;
    pid_copy = s_state.pid;
    alt_copy = s_state.alt_cfg;
    mot_copy = s_state.motor_cfg;
    xSemaphoreGive(s_lock);

    save_cfg_to_nvs(&pid_copy, &trim_copy, &alt_copy, &mot_copy);
    return true;
}

bool flight_ctrl_set_alt_cfg(const flight_alt_cfg_t *cfg)
{
    if (!cfg) return false;
    flight_alt_cfg_t alt_copy = *cfg;
    flight_pid_cfg_t pid_copy;
    flight_trim_cfg_t trim_copy;
    flight_motor_cfg_t mot_copy;
    sanitize_alt_cfg(&alt_copy);

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_state.armed || s_state.dev_mode) {
        xSemaphoreGive(s_lock);
        return false;
    }
    s_state.alt_cfg = alt_copy;
    s_state.target_alt_m = alt_copy.takeoff_alt_m;
    pid_copy = s_state.pid;
    trim_copy = s_state.trim;
    mot_copy = s_state.motor_cfg;
    xSemaphoreGive(s_lock);

    save_cfg_to_nvs(&pid_copy, &trim_copy, &alt_copy, &mot_copy);
    return true;
}

bool flight_ctrl_set_motor_cfg(const flight_motor_cfg_t *cfg)
{
    if (!cfg) return false;
    flight_motor_cfg_t mot_copy = *cfg;
    if (!motor_driver_is_valid_gpio_set(mot_copy.gpio)) {
        ESP_LOGW(TAG, "Rejected invalid motor GPIO set [%d,%d,%d,%d]",
                 mot_copy.gpio[0], mot_copy.gpio[1], mot_copy.gpio[2], mot_copy.gpio[3]);
        return false;
    }
    sanitize_motor_cfg(&mot_copy);

    flight_pid_cfg_t pid_copy;
    flight_trim_cfg_t trim_copy;
    flight_alt_cfg_t alt_copy;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_state.armed || s_state.dev_mode) {
        xSemaphoreGive(s_lock);
        return false;
    }
    bool gpio_changed = (memcmp(s_state.motor_cfg.gpio, mot_copy.gpio, sizeof(mot_copy.gpio)) != 0);
    if (gpio_changed) {
        memset(s_state.test_motor, 0, sizeof(s_state.test_motor));
        memset(s_state.motor_out, 0, sizeof(s_state.motor_out));
        s_pulse_motor = -1;
        s_pulse_until_us = 0;
        if (motor_driver_set_gpios(mot_copy.gpio) != ESP_OK) {
            xSemaphoreGive(s_lock);
            return false;
        }
    }
    s_state.motor_cfg = mot_copy;
    pid_copy = s_state.pid;
    trim_copy = s_state.trim;
    alt_copy = s_state.alt_cfg;
    xSemaphoreGive(s_lock);

    save_cfg_to_nvs(&pid_copy, &trim_copy, &alt_copy, &mot_copy);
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
    out->vbat_ok = atomic_load(&s_vbat_ok);
    out->vbat_v = (float)atomic_load(&s_vbat_mv) / 1000.0f;
}

void flight_ctrl_get_diag(flight_diag_t *out_diag)
{
    if (!out_diag) return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    memcpy(&out_diag->telem, &s_state, sizeof(out_diag->telem));
    out_diag->nvs_saved = s_nvs_saved;
    xSemaphoreGive(s_lock);
    out_diag->telem.vbat_ok = atomic_load(&s_vbat_ok);
    out_diag->telem.vbat_v = (float)atomic_load(&s_vbat_mv) / 1000.0f;

    mpu6050_get_diag(&out_diag->imu);
    bmp280_get_diag(&out_diag->baro);
    motor_driver_get_diag(&out_diag->motor);
    out_diag->imu.healthy = out_diag->telem.imu_ok;
    out_diag->baro.healthy = out_diag->telem.baro_ok;
    out_diag->uptime_ms = esp_timer_get_time() / 1000LL;
}

const char *flight_ctrl_fs_reason_str(flight_fs_reason_t reason)
{
    switch (reason) {
        case FLIGHT_FS_WDT_LAND:  return "link_lost";
        case FLIGHT_FS_TILT_CUT:  return "tilt_cut";
        case FLIGHT_FS_IMU_CUT:   return "imu_err";
        case FLIGHT_FS_BARO_LAND: return "baro_err";
        case FLIGHT_FS_ESTOP:     return "estop";
        case FLIGHT_FS_NONE:
        default:                  return "";
    }
}

const char *flight_ctrl_alt_mode_str(flight_alt_mode_t mode)
{
    switch (mode) {
        case FLIGHT_ALT_HOLD:           return "HOLD";
        case FLIGHT_ALT_TAKEOFF_SPINUP: return "SPINUP";
        case FLIGHT_ALT_TAKEOFF_CLIMB:  return "TAKEOFF";
        case FLIGHT_ALT_LANDING:        return "LAND";
        case FLIGHT_ALT_MANUAL:
        default:                        return "MANUAL";
    }
}
