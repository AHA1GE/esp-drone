idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS "." 
                       PRIV_REQUIRES flashlog flight_mode web_ui tello_api nvs_flash esp_system platform config crazyflie
                       LDFRAGMENTS linker_fragment.lf)
