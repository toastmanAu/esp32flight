idf_component_register(
    SRCS "main.c" "board.c" "net.c" "flights.c" "ui.c"
         "../../main/geo_math.c" "../../main/font_pl_14.c" "../../main/font_pl_16.c"
         "../../main/font_pl_20.c"
    INCLUDE_DIRS "." "../../main"
    REQUIRES driver esp_lcd esp_timer esp_wifi esp_netif esp_event nvs_flash
             esp_http_client esp_http_server esp-tls mbedtls json lwip)
target_compile_options(${COMPONENT_LIB} PRIVATE -DLV_LVGL_H_INCLUDE_SIMPLE)
