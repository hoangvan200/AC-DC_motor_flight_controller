/**
 * @file motor_driver.c
 * @brief 4-channel inverted 15kHz 10-bit LEDC PWM driver for AOD403 P-MOSFETs.
 */

#include "motor_driver.h"
#include <math.h>
#include "driver/ledc.h"
#include "driver/gpio.h"
#include "esp_log.h"

static const char *TAG = "MOTOR_DRV";
static bool s_initialized = false;

#define LEDC_MODE           LEDC_LOW_SPEED_MODE
#define LEDC_TIMER          LEDC_TIMER_0
#define LEDC_RES            LEDC_TIMER_10_BIT
#define LEDC_FULL_OFF_DUTY  (1U << LEDC_RES) /* 1024 = 100% HIGH -> P-MOSFET strictly OFF */

static int s_motor_gpios[MOTOR_COUNT] = {
    MOTOR_M1_FL_GPIO,
    MOTOR_M2_FR_GPIO,
    MOTOR_M3_RR_GPIO,
    MOTOR_M4_RL_GPIO,
};

static const ledc_channel_t s_ledc_channels[MOTOR_COUNT] = {
    LEDC_CHANNEL_0,
    LEDC_CHANNEL_1,
    LEDC_CHANNEL_2,
    LEDC_CHANNEL_3,
};

static bool is_allowed_motor_gpio(int gpio)
{
    /* Exclude flash (12-17), USB (18-19), I2C (6-7), VBAT ADC (0), and strapping (2,8,9). */
    switch (gpio) {
        case 1:
        case 3:
        case 4:
        case 5:
        case 10:
        case 20:
        case 21:
            return true;
        default:
            return false;
    }
}

bool motor_driver_is_valid_gpio_set(const int gpios[MOTOR_COUNT])
{
    if (!gpios) return false;
    for (int i = 0; i < MOTOR_COUNT; i++) {
        if (!is_allowed_motor_gpio(gpios[i])) {
            return false;
        }
        for (int j = i + 1; j < MOTOR_COUNT; j++) {
            if (gpios[i] == gpios[j]) {
                return false;
            }
        }
    }
    return true;
}

static void prepare_and_bind_channels(const int gpios[MOTOR_COUNT])
{
    for (int i = 0; i < MOTOR_COUNT; i++) {
        /* Enable pull-up and pre-latch output HIGH without reserving plain GPIO output
         * so ledc_channel_config() takes clean ownership without conflict warnings. */
        gpio_pullup_en(gpios[i]);
        gpio_pulldown_dis(gpios[i]);
        gpio_set_level(gpios[i], 1);
    }

    for (int i = 0; i < MOTOR_COUNT; i++) {
        ledc_channel_config_t ch_cfg = {
            .speed_mode = LEDC_MODE,
            .channel = s_ledc_channels[i],
            .timer_sel = LEDC_TIMER,
            .gpio_num = gpios[i],
            .duty = LEDC_FULL_OFF_DUTY,
            .hpoint = 0,
        };
        ESP_ERROR_CHECK(ledc_channel_config(&ch_cfg));
        /* Keep IO_MUX input path enabled so gpio_get_level() reads actual pad voltage */
        gpio_input_enable(gpios[i]);
        s_motor_gpios[i] = gpios[i];
    }
}

static uint32_t speed_to_inverted_duty(float speed_pct)
{
    /* Guard NaN/Inf and <= 0% to full OFF */
    if (!isfinite(speed_pct) || !(speed_pct > 0.0f)) {
        return LEDC_FULL_OFF_DUTY;
    }
    if (speed_pct >= 100.0f) {
        return 0U; /* Gate LOW -> P-MOSFET fully ON */
    }
    uint32_t on_ticks = (uint32_t)((speed_pct * (float)LEDC_FULL_OFF_DUTY) / 100.0f + 0.5f);
    if (on_ticks > LEDC_FULL_OFF_DUTY) {
        on_ticks = LEDC_FULL_OFF_DUTY;
    }
    return LEDC_FULL_OFF_DUTY - on_ticks;
}

esp_err_t motor_driver_init(void)
{
    return motor_driver_init_pins(s_motor_gpios);
}

esp_err_t motor_driver_init_pins(const int gpios[MOTOR_COUNT])
{
    const int defaults[MOTOR_COUNT] = {
        MOTOR_M1_FL_GPIO,
        MOTOR_M2_FR_GPIO,
        MOTOR_M3_RR_GPIO,
        MOTOR_M4_RL_GPIO,
    };
    const int *target = motor_driver_is_valid_gpio_set(gpios) ? gpios : defaults;

    ledc_timer_config_t timer_cfg = {
        .speed_mode = LEDC_MODE,
        .timer_num = LEDC_TIMER,
        .duty_resolution = LEDC_RES,
        .freq_hz = MOTOR_PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    prepare_and_bind_channels(target);

    s_initialized = true;
    ESP_LOGI(TAG, "Initialized 4x 15kHz inverted LEDC channels on GPIO [%d, %d, %d, %d]",
             s_motor_gpios[0], s_motor_gpios[1], s_motor_gpios[2], s_motor_gpios[3]);
    return ESP_OK;
}

esp_err_t motor_driver_set_gpios(const int gpios[MOTOR_COUNT])
{
    if (!motor_driver_is_valid_gpio_set(gpios)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_initialized) {
        return motor_driver_init_pins(gpios);
    }

    motor_driver_stop_all();

    for (int i = 0; i < MOTOR_COUNT; i++) {
        int old_gpio = s_motor_gpios[i];
        bool still_used = false;
        for (int j = 0; j < MOTOR_COUNT; j++) {
            if (gpios[j] == old_gpio) {
                still_used = true;
                break;
            }
        }
        if (!still_used) {
            gpio_reset_pin(old_gpio);
            gpio_pullup_en(old_gpio);
        }
    }

    prepare_and_bind_channels(gpios);
    ESP_LOGW(TAG, "Reconfigured motor GPIOs to [%d, %d, %d, %d]",
             s_motor_gpios[0], s_motor_gpios[1], s_motor_gpios[2], s_motor_gpios[3]);
    return ESP_OK;
}

void motor_driver_set_all(const float speeds_pct[MOTOR_COUNT])
{
    if (!s_initialized || !speeds_pct) return;
    for (int i = 0; i < MOTOR_COUNT; i++) {
        uint32_t duty = speed_to_inverted_duty(speeds_pct[i]);
        ledc_set_duty(LEDC_MODE, s_ledc_channels[i], duty);
        ledc_update_duty(LEDC_MODE, s_ledc_channels[i]);
    }
}

void motor_driver_stop_all(void)
{
    if (!s_initialized) return;
    for (int i = 0; i < MOTOR_COUNT; i++) {
        ledc_set_duty(LEDC_MODE, s_ledc_channels[i], LEDC_FULL_OFF_DUTY);
        ledc_update_duty(LEDC_MODE, s_ledc_channels[i]);
    }
}

void motor_driver_get_diag(motor_diag_t *out_diag)
{
    if (!out_diag) return;
    out_diag->initialized = s_initialized;
    for (int i = 0; i < MOTOR_COUNT; i++) {
        out_diag->gpio[i] = s_motor_gpios[i];
        out_diag->hw_duty[i] = s_initialized ? ledc_get_duty(LEDC_MODE, s_ledc_channels[i]) : 0U;
        out_diag->pad_level[i] = gpio_get_level(s_motor_gpios[i]);
    }
}
