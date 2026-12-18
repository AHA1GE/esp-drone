idf_component_register(SRCS "flight_mode.c"
                       INCLUDE_DIRS "include"
                       REQUIRES crazyflie pmw3901 vl53l1 esp_timer wifi flashlog)
