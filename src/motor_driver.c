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

static const int s_motor_gpios[MOTOR_COUNT] = {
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
    for (int i = 0; i < MOTOR_COUNT; i++) {
        /* Enable pull-up and pre-latch output HIGH without reserving plain GPIO output
         * so ledc_channel_config() takes clean ownership without conflict warnings. */
        gpio_pullup_en(s_motor_gpios[i]);
        gpio_pulldown_dis(s_motor_gpios[i]);
        gpio_set_level(s_motor_gpios[i], 1);
    }

    ledc_timer_config_t timer_cfg = {
        .speed_mode = LEDC_MODE,
        .timer_num = LEDC_TIMER,
        .duty_resolution = LEDC_RES,
        .freq_hz = MOTOR_PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    for (int i = 0; i < MOTOR_COUNT; i++) {
        ledc_channel_config_t ch_cfg = {
            .speed_mode = LEDC_MODE,
            .channel = s_ledc_channels[i],
            .timer_sel = LEDC_TIMER,
            .gpio_num = s_motor_gpios[i],
            .duty = LEDC_FULL_OFF_DUTY,
            .hpoint = 0,
        };
        ESP_ERROR_CHECK(ledc_channel_config(&ch_cfg));
        /* Keep IO_MUX input path enabled so gpio_get_level() reads actual pad voltage */
        gpio_input_enable(s_motor_gpios[i]);
    }

    esp_err_t fade_err = ledc_fade_func_install(0);
    if (fade_err != ESP_OK && fade_err != ESP_ERR_INVALID_STATE) {
        ESP_ERROR_CHECK(fade_err);
    }

    s_initialized = true;
    ESP_LOGI(TAG, "Initialized 4x 15kHz inverted LEDC channels on GPIO [%d, %d, %d, %d]",
             s_motor_gpios[0], s_motor_gpios[1], s_motor_gpios[2], s_motor_gpios[3]);
    return ESP_OK;
}

void motor_driver_set_all(const float speeds_pct[MOTOR_COUNT])
{
    if (!s_initialized || !speeds_pct) return;
    for (int i = 0; i < MOTOR_COUNT; i++) {
        uint32_t duty = speed_to_inverted_duty(speeds_pct[i]);
        ledc_set_duty_and_update(LEDC_MODE, s_ledc_channels[i], duty, 0);
    }
}

void motor_driver_stop_all(void)
{
    if (!s_initialized) return;
    for (int i = 0; i < MOTOR_COUNT; i++) {
        ledc_set_duty_and_update(LEDC_MODE, s_ledc_channels[i], LEDC_FULL_OFF_DUTY, 0);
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
