/**
 * @file i2c_bus.c
 * @brief Shared I2C master bus implementation for MPU-6050 and GY-MP280 (BMP280).
 */

#include "i2c_bus.h"
#include "driver/gpio.h"
#include "esp_log.h"

static const char *TAG = "I2C_BUS";
static i2c_master_bus_handle_t s_bus_handle = NULL;

esp_err_t i2c_bus_init(void)
{
    if (s_bus_handle != NULL) {
        return ESP_OK;
    }

    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_BUS_PORT,
        .sda_io_num = I2C_BUS_SDA_GPIO,
        .scl_io_num = I2C_BUS_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_bus_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2c_new_master_bus(SDA=%d, SCL=%d) failed: %s",
                 I2C_BUS_SDA_GPIO, I2C_BUS_SCL_GPIO, esp_err_to_name(err));
        s_bus_handle = NULL;
        return err;
    }

    ESP_LOGI(TAG, "Shared I2C bus initialized (SDA=GPIO%d, SCL=GPIO%d, %d Hz)",
             I2C_BUS_SDA_GPIO, I2C_BUS_SCL_GPIO, I2C_BUS_FREQ_HZ);
    return ESP_OK;
}

i2c_master_bus_handle_t i2c_bus_get_handle(void)
{
    if (s_bus_handle == NULL) {
        i2c_bus_init();
    }
    return s_bus_handle;
}

esp_err_t i2c_bus_probe(uint16_t addr, int timeout_ms)
{
    i2c_master_bus_handle_t bus = i2c_bus_get_handle();
    if (!bus) {
        return ESP_ERR_INVALID_STATE;
    }
    return i2c_master_probe(bus, addr, timeout_ms);
}

esp_err_t i2c_bus_reset(void)
{
    if (s_bus_handle == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    return i2c_master_bus_reset(s_bus_handle);
}

int i2c_bus_get_sda_level(void)
{
    return gpio_get_level(I2C_BUS_SDA_GPIO);
}

int i2c_bus_get_scl_level(void)
{
    return gpio_get_level(I2C_BUS_SCL_GPIO);
}
