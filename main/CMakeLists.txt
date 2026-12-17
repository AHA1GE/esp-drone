idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES flashlog nvs_flash esp_system platform config crazyflie
                       LDFRAGMENTS linker_fragment.lf)