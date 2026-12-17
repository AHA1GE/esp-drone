idf_component_register(SRCS "mpu6500_spi.c"
                       INCLUDE_DIRS "include"
                       PRIV_REQUIRES deck esp_driver_spi esp_driver_gpio config)
