# ESP-IDF main component registration for project_d (ESP32-C3 SuperMini Plus)

FILE(GLOB_RECURSE app_sources ${CMAKE_SOURCE_DIR}/src/*.c)

idf_component_register(
    SRCS ${app_sources}
    INCLUDE_DIRS "."
    REQUIRES
        esp_driver_ledc
        esp_driver_gpio
        esp_driver_i2c
        esp_adc
        esp_timer
        esp_wifi
        esp_event
        nvs_flash
        esp_netif
        esp_http_server
)
