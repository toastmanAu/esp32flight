idf_component_register(
    SRCS "main.c" "board.c" "net.c" "flights.c" "map.c" "ui.c"
         "../../main/geo_math.c" "../../main/trips.c" "../../main/font_pl_14.c" "../../main/font_pl_16.c"
         "../../main/font_pl_20.c" "../../main/font_pl_10.c"
    INCLUDE_DIRS "." "../../main"
    REQUIRES driver esp_lcd esp_timer esp_wifi esp_netif esp_event nvs_flash esp_partition esp_rom
             esp_http_client esp_http_server esp-tls mbedtls json lwip)
target_compile_options(${COMPONENT_LIB} PRIVATE -DLV_LVGL_H_INCLUDE_SIMPLE)
# built for some of the big boards only, unless told otherwise
set_source_files_properties("../../main/font_pl_10.c" PROPERTIES
    COMPILE_DEFINITIONS CONFIG_CANFLIGHT_BOARD_TDISPLAY_LONG=1)
set_source_files_properties("../../main/trips.c" PROPERTIES COMPILE_DEFINITIONS ESP32FLIGHT_MINI=1)
