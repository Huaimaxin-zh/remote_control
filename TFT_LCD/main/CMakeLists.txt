idf_component_register(SRCS "main.c" "touch.c"
                       PRIV_REQUIRES esp_driver_gpio esp_driver_spi esp_driver_i2c)
