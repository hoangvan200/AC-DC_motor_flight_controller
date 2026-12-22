/**
 * @file mpu6050.c
 * @brief MPU-6050 I2C master driver, gyro calibration, mounting rotation, and complementary filter.
 * @details Drone ENU convention (+X Right, +Y Forward, +Z Up):
 *          - Roll (+ right wing down): gyro +Y_d, accel atan2(-ax_d, sqrt(ay_d^2 + az_d^2))
 *          - Pitch (+ nose up):        gyro +X_d, accel atan2(ay_d, sqrt(ax_d^2 + az_d^2))
 *          - Yaw CW (+ nose right):    gyro -Z_d
 */

#include "mpu6050.h"
#include "i2c_bus.h"
#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "esp_log.h"

static const char *TAG = "MPU6050";

#define REG_SMPLRT_DIV      0x19
#define REG_CONFIG          0x1A
#define REG_GYRO_CONFIG     0x1B
#define REG_ACCEL_CONFIG    0x1C
#define REG_ACCEL_XOUT_H    0x3B
#define REG_PWR_MGMT_1      0x6B
#define REG_WHO_AM_I        0x75

#define ACCEL_LSB_PER_G     4096.0f   /* +/- 8g full scale */
#define GYRO_LSB_PER_DPS    65.5f     /* +/- 500 deg/s full scale */
#define RAD_TO_DEG          57.2957795f
#define I2C_TIMEOUT_MS      20
#define CAL_MAX_GYRO_SPREAD 15.0f     /* Reject calibration if gyro spread > 15 deg/s */

static i2c_master_dev_handle_t s_dev_handle = NULL;

static float s_gx_bias = 0.0f;
static float s_gy_bias = 0.0f;
static float s_gz_bias = 0.0f;
static float s_roll_deg = 0.0f;
static float s_pitch_deg = 0.0f;
static bool  s_healthy = false;
static bool  s_calibrated = false;
static int   s_yaw_offset_deg = MPU6050_DEFAULT_YAW_DEG;
static int   s_mount_mode = MPU6050_MOUNT_NORMAL;
static float s_last_az_g = 0.0f;
static uint8_t  s_found_addr = 0;
static uint8_t  s_who_am_i = 0;
static uint32_t s_err_count = 0;

static int normalize_yaw_deg(int yaw_deg)
{
    if (yaw_deg == -180) return -180;
    int m = ((yaw_deg % 360) + 360) % 360;
    if (m < 45 || m >= 315) return 0;
    if (m < 135) return 90;
    if (m < 225) return 180;
    return 270;
}

static int sanitize_mount_mode(int mode)
{
    if (mode >= MPU6050_MOUNT_NORMAL && mode <= MPU6050_MOUNT_INV_ROLL) {
        return mode;
    }
    return MPU6050_MOUNT_NORMAL;
}

static void rotate_xy_by_yaw(float sx, float sy, float *dx, float *dy)
{
    switch (s_yaw_offset_deg) {
        case 90:   *dx = -sy; *dy =  sx; break;
        case 180:
        case -180: *dx = -sx; *dy = -sy; break;
        case 270:  *dx =  sy; *dy = -sx; break;
        case 0:
        default:   *dx =  sx; *dy =  sy; break;
    }
}

static void transform_accel_to_drone(float sx, float sy, float sz, float *dx, float *dy, float *dz)
{
    if (s_mount_mode == MPU6050_MOUNT_FLIP_180) {
        sx = -sx;
        sz = -sz;
    }
    rotate_xy_by_yaw(sx, sy, dx, dy);
    if (s_mount_mode == MPU6050_MOUNT_INV_PITCH) {
        *dy = -(*dy);
    } else if (s_mount_mode == MPU6050_MOUNT_INV_ROLL) {
        *dx = -(*dx);
    }
    *dz = sz;
}

static void transform_gyro_to_drone(float sgx, float sgy, float sgz, float *gx, float *gy, float *gz)
{
    if (s_mount_mode == MPU6050_MOUNT_FLIP_180) {
        sgx = -sgx;
        sgz = -sgz;
    }
    rotate_xy_by_yaw(sgx, sgy, gx, gy);
    if (s_mount_mode == MPU6050_MOUNT_INV_PITCH) {
        *gx = -(*gx);
    } else if (s_mount_mode == MPU6050_MOUNT_INV_ROLL) {
        *gy = -(*gy);
    }
    *gz = sgz;
}

static esp_err_t mpu_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = {reg, val};
    return i2c_master_transmit(s_dev_handle, buf, sizeof(buf), I2C_TIMEOUT_MS);
}

static esp_err_t mpu_read_regs(uint8_t start_reg, uint8_t *dst, size_t len)
{
    return i2c_master_transmit_receive(s_dev_handle, &start_reg, 1, dst, len, I2C_TIMEOUT_MS);
}

static void seed_attitude_from_accel(void)
{
    if (!s_dev_handle) return;
    uint8_t raw[6];
    if (mpu_read_regs(REG_ACCEL_XOUT_H, raw, sizeof(raw)) != ESP_OK) {
        return;
    }
    int16_t ax_r = (int16_t)((raw[0] << 8) | raw[1]);
    int16_t ay_r = (int16_t)((raw[2] << 8) | raw[3]);
    int16_t az_r = (int16_t)((raw[4] << 8) | raw[5]);

    float sx = (float)ax_r / ACCEL_LSB_PER_G;
    float sy = (float)ay_r / ACCEL_LSB_PER_G;
    float sz = (float)az_r / ACCEL_LSB_PER_G;
    float ax = 0.0f, ay = 0.0f, az = 0.0f;
    transform_accel_to_drone(sx, sy, sz, &ax, &ay, &az);
    s_last_az_g = az;
    float mag_sq = ax * ax + ay * ay + az * az;

    if (mag_sq > 0.49f && mag_sq < 1.69f) {
        s_roll_deg  = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
        s_pitch_deg = atan2f(ay,  sqrtf(ax * ax + az * az)) * RAD_TO_DEG;
    }
}

void mpu6050_set_yaw_deg(int yaw_deg)
{
    int norm = normalize_yaw_deg(yaw_deg);
    if (norm != s_yaw_offset_deg) {
        s_yaw_offset_deg = norm;
        seed_attitude_from_accel();
        ESP_LOGI(TAG, "IMU yaw alignment set to %d deg CCW", s_yaw_offset_deg);
    }
}

int mpu6050_get_yaw_deg(void)
{
    return s_yaw_offset_deg;
}

void mpu6050_set_mount(int mount_mode)
{
    int clean = sanitize_mount_mode(mount_mode);
    if (clean != s_mount_mode) {
        s_mount_mode = clean;
        seed_attitude_from_accel();
        ESP_LOGI(TAG, "IMU mount mode set to %d", s_mount_mode);
    }
}

int mpu6050_get_mount(void)
{
    return s_mount_mode;
}

esp_err_t mpu6050_reset_bus(void)
{
    return i2c_bus_reset();
}

esp_err_t mpu6050_init(void)
{
    esp_err_t err = i2c_bus_init();
    if (err != ESP_OK) {
        s_healthy = false;
        return err;
    }
    i2c_master_bus_handle_t bus = i2c_bus_get_handle();

    uint16_t found_addr = 0;
    if (i2c_bus_probe(MPU6050_ADDR_PRIMARY, I2C_TIMEOUT_MS) == ESP_OK) {
        found_addr = MPU6050_ADDR_PRIMARY;
    } else if (i2c_bus_probe(MPU6050_ADDR_ALT, I2C_TIMEOUT_MS) == ESP_OK) {
        found_addr = MPU6050_ADDR_ALT;
    } else {
        ESP_LOGD(TAG, "MPU-6050 not detected on SDA=%d SCL=%d", MPU6050_I2C_SDA_GPIO, MPU6050_I2C_SCL_GPIO);
        s_found_addr = 0;
        s_who_am_i = 0;
        s_healthy = false;
        return ESP_ERR_NOT_FOUND;
    }
    s_found_addr = (uint8_t)found_addr;

    if (s_dev_handle != NULL) {
        i2c_master_bus_rm_device(s_dev_handle);
        s_dev_handle = NULL;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = found_addr,
        .scl_speed_hz = MPU6050_I2C_FREQ_HZ,
    };
    err = i2c_master_bus_add_device(bus, &dev_cfg, &s_dev_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2c_master_bus_add_device failed: %s", esp_err_to_name(err));
        s_healthy = false;
        return err;
    }

    uint8_t who_am_i = 0;
    err = mpu_read_regs(REG_WHO_AM_I, &who_am_i, 1);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read WHO_AM_I: %s", esp_err_to_name(err));
        s_who_am_i = 0;
        s_healthy = false;
        return err;
    }
    s_who_am_i = who_am_i;
    if (who_am_i == 0x00 || who_am_i == 0xFF) {
        ESP_LOGE(TAG, "Invalid WHO_AM_I=0x%02X at 0x%02X", who_am_i, found_addr);
        s_healthy = false;
        return ESP_ERR_INVALID_RESPONSE;
    }
    if (who_am_i != 0x68 && who_am_i != 0x69) {
        ESP_LOGW(TAG, "Non-standard IMU WHO_AM_I=0x%02X at 0x%02X (expected 0x68/0x69)", who_am_i, found_addr);
    } else {
        ESP_LOGI(TAG, "Detected MPU-6050 at 0x%02X (WHO_AM_I=0x%02X)", found_addr, who_am_i);
    }

    /* Wake device with PLL X-axis gyro clock reference */
    err = mpu_write_reg(REG_PWR_MGMT_1, 0x01);
    if (err != ESP_OK) { s_healthy = false; return err; }
    vTaskDelay(pdMS_TO_TICKS(50));

    /* DLPF ~94Hz accel / 98Hz gyro (~2.8ms delay) for faster tilt response while filtering brushed vibration */
    err = mpu_write_reg(REG_CONFIG, 0x02);
    if (err != ESP_OK) { s_healthy = false; return err; }

    /* Sample rate = 1kHz / (1 + 4) = 200Hz */
    err = mpu_write_reg(REG_SMPLRT_DIV, 0x04);
    if (err != ESP_OK) { s_healthy = false; return err; }

    /* Gyro +/- 500 deg/s */
    err = mpu_write_reg(REG_GYRO_CONFIG, 0x08);
    if (err != ESP_OK) { s_healthy = false; return err; }

    /* Accel +/- 8g */
    err = mpu_write_reg(REG_ACCEL_CONFIG, 0x10);
    if (err != ESP_OK) { s_healthy = false; return err; }

    seed_attitude_from_accel();
    s_healthy = true;
    return ESP_OK;
}

esp_err_t mpu6050_calibrate(void)
{
    if (!s_healthy || s_dev_handle == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    const int samples = 300;
    double sum_gx = 0.0, sum_gy = 0.0, sum_gz = 0.0;
    double sum_roll = 0.0, sum_pitch = 0.0;
    float min_gx = 1e6f, max_gx = -1e6f;
    float min_gy = 1e6f, max_gy = -1e6f;
    float min_gz = 1e6f, max_gz = -1e6f;
    int valid = 0;

    ESP_LOGI(TAG, "Calibrating MPU-6050 gyro biases (yaw_align=%d deg)...", s_yaw_offset_deg);
    for (int i = 0; i < samples; i++) {
        uint8_t raw[14];
        if (mpu_read_regs(REG_ACCEL_XOUT_H, raw, sizeof(raw)) == ESP_OK) {
            int16_t ax_r = (int16_t)((raw[0] << 8) | raw[1]);
            int16_t ay_r = (int16_t)((raw[2] << 8) | raw[3]);
            int16_t az_r = (int16_t)((raw[4] << 8) | raw[5]);
            int16_t gx_r = (int16_t)((raw[8] << 8) | raw[9]);
            int16_t gy_r = (int16_t)((raw[10] << 8) | raw[11]);
            int16_t gz_r = (int16_t)((raw[12] << 8) | raw[13]);

            float sx = (float)ax_r / ACCEL_LSB_PER_G;
            float sy = (float)ay_r / ACCEL_LSB_PER_G;
            float sz = (float)az_r / ACCEL_LSB_PER_G;
            float ax = 0.0f, ay = 0.0f, az = 0.0f;
            transform_accel_to_drone(sx, sy, sz, &ax, &ay, &az);

            float gx = (float)gx_r / GYRO_LSB_PER_DPS;
            float gy = (float)gy_r / GYRO_LSB_PER_DPS;
            float gz = (float)gz_r / GYRO_LSB_PER_DPS;

            if (gx < min_gx) min_gx = gx;
            if (gx > max_gx) max_gx = gx;
            if (gy < min_gy) min_gy = gy;
            if (gy > max_gy) max_gy = gy;
            if (gz < min_gz) min_gz = gz;
            if (gz > max_gz) max_gz = gz;

            sum_gx += (double)gx;
            sum_gy += (double)gy;
            sum_gz += (double)gz;
            /* ENU: +roll = right wing down (-ax), +pitch = nose up (+ay) */
            sum_roll  += (double)(atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG);
            sum_pitch += (double)(atan2f(ay,  sqrtf(ax * ax + az * az)) * RAD_TO_DEG);
            valid++;
        }
        vTaskDelay(pdMS_TO_TICKS(3));
    }

    if (valid < 200) {
        ESP_LOGE(TAG, "Calibration failed (valid samples=%d)", valid);
        s_calibrated = false;
        return ESP_FAIL;
    }

    float spread_x = max_gx - min_gx;
    float spread_y = max_gy - min_gy;
    float spread_z = max_gz - min_gz;
    if (spread_x > CAL_MAX_GYRO_SPREAD || spread_y > CAL_MAX_GYRO_SPREAD || spread_z > CAL_MAX_GYRO_SPREAD) {
        ESP_LOGW(TAG, "Calibration rejected: motion detected (spread=%.1f, %.1f, %.1f dps)",
                 spread_x, spread_y, spread_z);
        s_calibrated = false;
        return ESP_ERR_INVALID_STATE;
    }

    s_gx_bias = (float)(sum_gx / valid);
    s_gy_bias = (float)(sum_gy / valid);
    s_gz_bias = (float)(sum_gz / valid);
    s_roll_deg = (float)(sum_roll / valid);
    s_pitch_deg = (float)(sum_pitch / valid);
    s_calibrated = true;

    ESP_LOGI(TAG, "Calibration complete: bias=(%.2f, %.2f, %.2f) dps, angle=(%.1f, %.1f) deg",
             s_gx_bias, s_gy_bias, s_gz_bias, s_roll_deg, s_pitch_deg);
    return ESP_OK;
}

esp_err_t mpu6050_update(float dt_sec, mpu6050_state_t *out_state)
{
    if (!s_healthy || s_dev_handle == NULL) {
        if (out_state) {
            memset(out_state, 0, sizeof(*out_state));
        }
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t raw[14];
    esp_err_t err = mpu_read_regs(REG_ACCEL_XOUT_H, raw, sizeof(raw));
    if (err != ESP_OK) {
        s_err_count++;
        if (out_state) {
            out_state->healthy = false;
        }
        return err;
    }

    int16_t ax_r   = (int16_t)((raw[0] << 8) | raw[1]);
    int16_t ay_r   = (int16_t)((raw[2] << 8) | raw[3]);
    int16_t az_r   = (int16_t)((raw[4] << 8) | raw[5]);
    int16_t temp_r = (int16_t)((raw[6] << 8) | raw[7]);
    int16_t gx_r   = (int16_t)((raw[8] << 8) | raw[9]);
    int16_t gy_r   = (int16_t)((raw[10] << 8) | raw[11]);
    int16_t gz_r   = (int16_t)((raw[12] << 8) | raw[13]);

    float sx = (float)ax_r / ACCEL_LSB_PER_G;
    float sy = (float)ay_r / ACCEL_LSB_PER_G;
    float sz = (float)az_r / ACCEL_LSB_PER_G;

    float sgx = ((float)gx_r / GYRO_LSB_PER_DPS) - s_gx_bias;
    float sgy = ((float)gy_r / GYRO_LSB_PER_DPS) - s_gy_bias;
    float sgz = ((float)gz_r / GYRO_LSB_PER_DPS) - s_gz_bias;

    float ax = 0.0f, ay = 0.0f, az = 0.0f;
    float gx = 0.0f, gy = 0.0f, gz = 0.0f;
    transform_accel_to_drone(sx, sy, sz, &ax, &ay, &az);
    transform_gyro_to_drone(sgx, sgy, sgz, &gx, &gy, &gz);
    s_last_az_g = az;

    if (!isfinite(dt_sec) || dt_sec <= 0.0f || dt_sec > 0.1f) {
        dt_sec = 0.005f;
    }

    /* ENU right-hand rule: +gy = roll right around +Y(fwd), +gx = nose up around +X(right), -gz = yaw CW */
    s_roll_deg  += gy * dt_sec;
    s_pitch_deg += gx * dt_sec;

    /* Apply accelerometer correction only when total acceleration is near 1g */
    float acc_mag_sq = ax * ax + ay * ay + az * az;
    if (acc_mag_sq > 0.49f && acc_mag_sq < 1.69f) {
        float acc_roll  = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
        float acc_pitch = atan2f(ay,  sqrtf(ax * ax + az * az)) * RAD_TO_DEG;
        s_roll_deg  = 0.98f * s_roll_deg  + 0.02f * acc_roll;
        s_pitch_deg = 0.98f * s_pitch_deg + 0.02f * acc_pitch;
    }

    if (!isfinite(s_roll_deg))  s_roll_deg = 0.0f;
    if (!isfinite(s_pitch_deg)) s_pitch_deg = 0.0f;

    if (out_state) {
        out_state->roll_deg        = s_roll_deg;
        out_state->pitch_deg       = s_pitch_deg;
        out_state->roll_rate_dps   = gy;
        out_state->pitch_rate_dps  = gx;
        out_state->yaw_rate_cw_dps = -gz;
        out_state->ax_g            = ax;
        out_state->ay_g            = ay;
        out_state->az_g            = az;
        out_state->temp_c          = ((float)temp_r / 340.0f) + 36.53f;
        out_state->healthy         = true;
        out_state->calibrated      = s_calibrated;
    }
    return ESP_OK;
}

void mpu6050_get_diag(mpu6050_diag_t *out_diag)
{
    if (!out_diag) return;
    out_diag->i2c_addr      = s_found_addr;
    out_diag->who_am_i      = s_who_am_i;
    out_diag->healthy       = s_healthy;
    out_diag->calibrated    = s_calibrated;
    out_diag->err_count     = s_err_count;
    out_diag->yaw_align_deg = s_yaw_offset_deg;
    out_diag->mount_mode    = s_mount_mode;
    out_diag->az_g          = s_last_az_g;
    out_diag->bias_gx       = s_gx_bias;
    out_diag->bias_gy       = s_gy_bias;
    out_diag->bias_gz       = s_gz_bias;
    out_diag->sda_level     = i2c_bus_get_sda_level();
    out_diag->scl_level     = i2c_bus_get_scl_level();
}
