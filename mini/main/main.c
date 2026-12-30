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
#include "trips.h"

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

/* ---------- saved flights ---------- */

static volatile bool s_home_known;
static volatile int s_home_off;

bool trips_port_tracked(const char *id)
{
    return strcmp(g_cfg.follow, id) == 0;
}

void trips_port_track(const char *id)
{
    board_lock(-1);
    ui_follow(id != NULL ? id : "");
    board_unlock();
}

void trips_port_started(const char *id)
{
}

bool trips_port_home_offset(int *off_s)
{
    *off_s = s_home_off;
    return s_home_known;
}

void trips_port_clock(char *out, size_t n, int hour, int min)
{
    snprintf(out, n, "%02d:%02d", hour, min);
}

/* callsign, route and departure time zone, for one of them */
static void trips_lookup(void)
{
    trip_t t;
    if (!trips_next_lookup(&t)) {
        return;
    }
    flight_t f = { 0 };
    route_t r;
    int off = 0;
    strlcpy(f.callsign, t.id, sizeof(f.callsign));
    flights_radio_callsign(f.callsign, sizeof(f.callsign));
    strlcpy(t.id, f.callsign, sizeof(t.id));
    if (flights_route(&f, &r) && r.valid) {
        strlcpy(t.from, r.from, sizeof(t.from));
        strlcpy(t.to, r.to, sizeof(t.to));
        t.has_from = true;
        t.from_lat = r.from_lat;
        t.from_lon = r.from_lon;
        t.off_ok = flights_utc_offset(r.from_lat, r.from_lon, &off);
        t.off_s = off;
    }
    trips_looked(&t);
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
    if (g_cfg.fixed_loc) {
        /* the internet address may belong to another time zone */
        for (int i = 0; i < 3 && !flights_utc_offset(lat, lon, &off); i++) {
            vTaskDelay(pdMS_TO_TICKS(2000));
        }
    }
    static flight_t list[MAX_FLIGHTS + 1], fol;     /* fol: the followed one, out of range */
    int64_t fol_ok = INT64_MIN / 2, fol_next = 0;
    static route_t route;
    s_home_off = off;
    s_home_known = true;
    board_lock(-1);
    ui_set_home(lat, lon, off);
    ui_message(NULL, NULL);
    board_unlock();

    int64_t next = 0, route_retry = 0, last_ok = INT64_MIN / 2;
    int64_t map_next = 0;
    int map_wait_s = 600;
    char alt_who[sizeof(g_cfg.follow)] = "";
    char fol_who[sizeof(g_cfg.follow)] = "", rmap_who[sizeof(g_cfg.follow)] = "";
    const void *rmap = NULL;
    int64_t rmap_next = 0;
    int rmap_wait_s = 600;
    const void *map = g_cfg.map ? map_ready(lat, lon) : NULL;
    board_lock(-1);
    ui_set_map(map);
    board_unlock();
    int changes = 0;
    int64_t asked = 0;
    int last_alt = 0;             /* of the followed one; 0: not seen in the air */
    for (;;) {
        int64_t now = esp_timer_get_time();
        flight_t sel;
        board_lock(-1);
        int ch = ui_follow_changes();
        char want[sizeof(g_cfg.follow)];
        strlcpy(want, g_cfg.follow, sizeof(want));
        board_unlock();
        if (ch != changes) {          /* another flight, or the same afresh */
            changes = ch;
            char cs[sizeof(want)];
            strlcpy(cs, want, sizeof(cs));
            flights_radio_callsign(cs, sizeof(cs));
            if (strcmp(cs, want) != 0) {
                trips_rename(want, cs);
                board_lock(-1);
                if (ui_follow_changes() == ch) {
                    ui_follow(cs);
                }
                board_unlock();
                continue;
            }
            last_alt = strcmp(alt_who, want) == 0 ? last_alt : 0;
            strlcpy(alt_who, want, sizeof(alt_who));
            fol_who[0] = fol.callsign[0] = route.callsign[0] = rmap_who[0] = '\0';
            route_retry = 0;
            next = asked + 1500000;       /* now, but one request a second */
        }
        if (now >= next) {
            trips_tick();
            trips_lookup();
            board_lock(-1);
            bool due = ui_follow_changes() != changes;
            board_unlock();
            if (due) {
                continue;             /* one of them starts or ends now */
            }
            asked = now;
            int n = flights_fetch(lat, lon, g_cfg.radius_km, list, MAX_FLIGHTS);
            int total = n;
            char who[sizeof(g_cfg.follow)];
            board_lock(-1);
            strlcpy(who, g_cfg.follow, sizeof(who));
            board_unlock();
            const flight_t *seen = NULL;     /* the followed one, just now */
            bool lost = false;
            for (int i = 0; i < n; i++) {
                if (who[0] && strcmp(list[i].callsign, who) == 0) {
                    list[i].other_day = trips_other_day(who, list[i].lat, list[i].lon);
                    seen = list[i].other_day ? NULL : &list[i];
                    who[0] = '\0';           /* right here */
                }
            }
            if (n >= 0 && who[0]) {
                if (strcmp(fol.callsign, who) != 0) {
                    fol_ok = INT64_MIN / 2;
                    if (strcmp(fol_who, who) != 0) {
                        fol_next = 0;
                        strlcpy(fol_who, who, sizeof(fol_who));
                    }
                }
                if (esp_timer_get_time() >= fol_next) {
                    vTaskDelay(pdMS_TO_TICKS(1100));   /* one request a second */
                    flight_t f;
                    int got = flights_find(who, lat, lon, &f);
                    if (got > 0 && !f.ground && trips_other_day(who, f.lat, f.lon)) {
                        got = 0;
                    }
                    if (got > 0) {
                        fol = f;
                        fol.extra = true;
                        strlcpy(fol.callsign, who, sizeof(fol.callsign));
                        fol_ok = esp_timer_get_time();
                        seen = &fol;
                    } else if (got == 0) {
                        lost = true;
                        fol_next = esp_timer_get_time() + 60 * 1000000LL;
                    }
                }
                /* a missed answer or two does not matter */
                if (esp_timer_get_time() - fol_ok < 60 * 1000000LL) {
                    list[total++] = fol;
                    lost = false;
                }
            }
            if (seen != NULL && !seen->ground) {
                last_alt = seen->alt_ft;
                trips_seen(seen->callsign, true, false);
            } else if (seen != NULL || (lost && last_alt > 0 && last_alt < 2500)) {
                trips_seen(seen != NULL ? seen->callsign : who, false, true);    /* down */
            }
            board_lock(-1);
            if (n >= 0) {
                last_ok = esp_timer_get_time();
                ui_set_flights(list, total, last_ok);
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
        /* the route map: for the followed flight only, others change too often */
        route_t fr;
        board_lock(-1);
        bool known = ui_followed_route(&fr);
        board_unlock();
        if (g_cfg.map && known && strcmp(rmap_who, fr.callsign) != 0) {
            strlcpy(rmap_who, fr.callsign, sizeof(rmap_who));
            rmap = route_map_ready(&fr);
            rmap_next = 0;
            rmap_wait_s = 600;
            board_lock(-1);
            ui_set_route_map(rmap, rmap_who);
            board_unlock();
        }
        if (g_cfg.map && known && rmap == NULL && net_connected() && esp_timer_get_time() >= rmap_next) {
            if (route_map_build(&fr)) {
                rmap = route_map_ready(&fr);
                board_lock(-1);
                ui_set_route_map(rmap, rmap_who);
                board_unlock();
            }
            rmap_next = esp_timer_get_time() + rmap_wait_s * 1000000LL;
            rmap_wait_s = rmap_wait_s < 20000 ? rmap_wait_s * 2 : rmap_wait_s;
        }
        board_lock(-1);
        bool have = ui_selected(&sel);
        if (!have && g_cfg.follow[0] && !known) {
            /* not in sight, but where it is going can be looked up */
            memset(&sel, 0, sizeof(sel));
            strlcpy(sel.callsign, g_cfg.follow, sizeof(sel.callsign));
            have = true;
        }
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
    trips_init();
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
