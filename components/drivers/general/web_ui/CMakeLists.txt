idf_component_register(SRCS "web_ui.c"
                       INCLUDE_DIRS "include"
                       REQUIRES flight_mode esp_http_server esp_netif
                       EMBED_TXTFILES "www/index.html")
