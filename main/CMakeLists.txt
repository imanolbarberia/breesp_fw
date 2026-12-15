idf_component_register(SRCS "main.c" "cc1101.c" "fan.c" "zigbee_fan.c"
                    INCLUDE_DIRS "."
                    PRIV_REQUIRES esp_driver_gpio esp_driver_rmt esp_driver_spi nvs_flash)
