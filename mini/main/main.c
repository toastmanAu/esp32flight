#include "app.h"

#include <stdio.h>
#include <string.h>
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_netif_sntp.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

static const char *TAG = "main";

/* BOOT: short press = next view, 5 s = forget the Wi-Fi and set up again */
static void button_task(void *arg)
{
    int held = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(20));
        if (board_button()) {
            if (++held == 250) {
                board_lock(-1);
                ui_message("Wi-Fi reset", "Restarting setup");
                board_unlock();
                config_forget_wifi();
                vTaskDelay(pdMS_TO_TICKS(1000));
                esp_restart();
            }
        } else {
            if (held >= 2 && held < 100 && board_lock(500)) {
                ui_next_view(1);
                board_unlock();
            }
            held = 0;
        }
    }
}

static void message(const char *title, const char *text)
{
    board_lock(-1);
    ui_message(title, text);
    board_unlock();
}

static void data_task(void *arg)
{
    float lat = g_cfg.lat, lon = g_cfg.lon;
    int off = 0;
    for (;;) {
        float la, lo;
        bool ok = flights_locate(&la, &lo, &off);
        if (ok && !g_cfg.fixed_loc) {
            lat = la;
            lon = lo;
        }
        if (ok || g_cfg.fixed_loc) {
            break;
        }
        message("Location", "Not found, retrying");
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
    static flight_t list[MAX_FLIGHTS];
    static route_t route;
    board_lock(-1);
    ui_set_home(lat, lon, off);
    ui_message(NULL, NULL);
    board_unlock();

    int64_t next = 0, route_retry = 0, last_ok = INT64_MIN / 2;
    int64_t map_next = 0;
    int map_wait_s = 600;
    const void *map = g_cfg.map ? map_ready(lat, lon) : NULL;
    board_lock(-1);
    ui_set_map(map);
    board_unlock();
    for (;;) {
        int64_t now = esp_timer_get_time();
        flight_t sel;
        if (now >= next) {
            int n = flights_fetch(lat, lon, g_cfg.radius_km, list, MAX_FLIGHTS);
            board_lock(-1);
            if (n >= 0) {
                last_ok = esp_timer_get_time();
                ui_set_flights(list, n, last_ok);
            }
            /* the stand-in source answers only every 3 minutes */
            ui_set_status(!net_connected() ? "offline" :
                          esp_timer_get_time() - last_ok > 200 * 1000000LL ? "no data" : NULL);
            board_unlock();
            next = esp_timer_get_time() + (n >= 0 ? 10 : 20) * 1000000LL;
            ESP_LOGI(TAG, "heap free %u, lowest %u, largest block %u",
                     (unsigned)esp_get_free_heap_size(), (unsigned)esp_get_minimum_free_heap_size(),
                     (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
        }
        /* after the first traffic; on trouble ever more rarely */
        if (g_cfg.map && map == NULL && net_connected() && esp_timer_get_time() >= map_next) {
            if (map_build(lat, lon)) {
                map = map_ready(lat, lon);
                board_lock(-1);
                ui_set_map(map);
                board_unlock();
            }
            map_next = esp_timer_get_time() + map_wait_s * 1000000LL;
            map_wait_s = map_wait_s < 20000 ? map_wait_s * 2 : map_wait_s;
        }
        board_lock(-1);
        bool have = ui_selected(&sel);
        board_unlock();
        if (have && strcmp(sel.callsign, route.callsign) != 0 && now >= route_retry) {
            route_t r;
            if (flights_route(&sel, &r)) {
                route = r;
                board_lock(-1);
                ui_set_route(&route);
                board_unlock();
            } else {
                route_retry = esp_timer_get_time() + 15 * 1000000LL;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

void app_main(void)
{
    if (nvs_flash_init() != ESP_OK) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }
    config_load();
    board_init();
    xTaskCreate(button_task, "button", 3072, NULL, 4, NULL);
    if (g_cfg.ssid[0] == '\0') {
        net_portal();
    }
    message("Connecting", g_cfg.ssid);
    while (!net_connect(30000)) {
        /* keep trying: the router may just be slower to boot than we are */
        message("No Wi-Fi", "Still trying.\nHold BOOT 5 s\nto set up again");
        if (net_connected()) {
            break;
        }
    }
    char ip[20];
    net_ip(ip, sizeof(ip));
    ESP_LOGI(TAG, "online, settings at http://%s/", ip);
    message("Settings at", ip);
    const esp_sntp_config_t sc = ESP_NETIF_SNTP_DEFAULT_CONFIG("pool.ntp.org");
    esp_netif_sntp_init(&sc);
    net_web_start();
    vTaskDelay(pdMS_TO_TICKS(3000));
    xTaskCreate(data_task, "data", 8192, NULL, 2, NULL);
}
