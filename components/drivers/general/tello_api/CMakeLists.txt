idf_component_register(SRCS "tello_api.c"
                       INCLUDE_DIRS "include"
                       REQUIRES flight_mode crazyflie lwip esp_netif esp_hw_support)
