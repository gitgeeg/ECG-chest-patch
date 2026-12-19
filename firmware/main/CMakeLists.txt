idf_component_register(
    SRCS "main.c" "power_shutdown.c" "board_selftest.c" "stream_clock.c" "ads_control.c" "ads1292r_driver.c" "ble_link.c" "battery_adc.c"
         "bmi270_driver.c" "bmi270_sensorapi/bmi2.c" "bmi270_sensorapi/bmi270.c"
    INCLUDE_DIRS "." "bmi270_sensorapi"
    REQUIRES esp_driver_i2c esp_driver_spi esp_driver_gpio esp_timer bt nvs_flash esp_adc esp_hw_support
)
