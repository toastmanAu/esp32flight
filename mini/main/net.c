/* Settings, Wi-Fi, and the phone setup page */
#include "app.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_random.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include "nvs.h"
#include "trips.h"

static const char *TAG = "net";
config_t g_cfg;
static EventGroupHandle_t s_ev;
static esp_netif_t *s_sta;
static bool s_want_sta, s_portal;
static char s_found[12][33];      /* networks for the setup page */

/* ---------- settings ---------- */

void config_load(void)
{
    g_cfg = (config_t){ .radius_km = 60, .map = MAP_DARK };
    nvs_handle_t h;
    if (nvs_open("mini", NVS_READONLY, &h) == ESP_OK) {
        config_t c = g_cfg;
        size_t n = sizeof(c);
        if (nvs_get_blob(h, "cfg", &c, &n) == ESP_OK && n >= offsetof(config_t, map)) {
            g_cfg = c;
        }
        nvs_close(h);
    }
}

void config_save(void)
{
    nvs_handle_t h;
    ESP_ERROR_CHECK(nvs_open("mini", NVS_READWRITE, &h));
    nvs_set_blob(h, "cfg", &g_cfg, sizeof(g_cfg));
    nvs_commit(h);
    nvs_close(h);
}

void config_forget_wifi(void)
{
    g_cfg.ssid[0] = g_cfg.pass[0] = '\0';
    config_save();
}

/* ---------- Wi-Fi ---------- */

static void on_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        xEventGroupClearBits(s_ev, 1);
        ESP_LOGW(TAG, "disconnected, reason %d", ((wifi_event_sta_disconnected_t *)data)->reason);
        if (s_want_sta) {
            vTaskDelay(pdMS_TO_TICKS(500));
            esp_wifi_connect();
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        xEventGroupSetBits(s_ev, 1);
    }
}

static void wifi_init(void)
{
    if (s_ev != NULL) {
        return;
    }
    s_ev = xEventGroupCreate();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    s_sta = esp_netif_create_default_wifi_sta();
    const wifi_init_config_t ic = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&ic));
    esp_wifi_set_storage(WIFI_STORAGE_RAM);
    esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_event, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_event, NULL);
}

bool net_connect(int timeout_ms)
{
    wifi_init();
    wifi_config_t wc = { 0 };
    memcpy(wc.sta.ssid, g_cfg.ssid, strnlen(g_cfg.ssid, 32));
    memcpy(wc.sta.password, g_cfg.pass, strnlen(g_cfg.pass, 64));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wc));
    ESP_ERROR_CHECK(esp_wifi_start());
    s_want_sta = true;
    esp_wifi_connect();
    return xEventGroupWaitBits(s_ev, 1, false, true, pdMS_TO_TICKS(timeout_ms)) & 1;
}

bool net_connected(void)
{
    return s_ev != NULL && (xEventGroupGetBits(s_ev) & 1);
}

void net_ip(char *out, size_t n)
{
    esp_netif_ip_info_t ip = { 0 };
    esp_netif_get_ip_info(s_sta, &ip);
    snprintf(out, n, IPSTR, IP2STR(&ip.ip));
}

/* ---------- web page ---------- */

/* HTML-escaped copy, for attribute values */
static const char *esc(const char *s, char *out, size_t n)
{
    size_t k = 0;
    for (; *s && k + 7 < n; s++) {
        if (strchr("<>&\"'", *s)) {
            k += snprintf(out + k, n - k, "&#%d;", *s);
        } else {
            out[k++] = *s;
        }
    }
    out[k] = '\0';
    return out;
}

static esp_err_t page_get(httpd_req_t *r)
{
    char b[640], e[200];
    httpd_resp_set_type(r, "text/html; charset=utf-8");
    httpd_resp_sendstr_chunk(r,
        "<!doctype html><meta name=viewport content='width=device-width'><title>Flight radar</title>"
        "<style>body{font:17px system-ui;max-width:26em;margin:auto;padding:1em;background:#0b0f1a;color:#eee}"
        "input,select,button{font:inherit;width:100%;box-sizing:border-box;padding:.6em;margin:.3em 0 1em;"
        "border-radius:8px;border:1px solid #456;background:#161c2c;color:#eee}button{background:#4a9eff;color:#000}"
        "small{color:#9ab}.two{display:flex;gap:1em}#st{padding:.8em;border-radius:8px;background:#161c2c}"
        ".two button+button{background:#456;color:#eee}</style>");
    if (!s_portal) {
        char st[200];
        const char *cs = g_cfg.follow[0] ? g_cfg.follow : g_cfg.last;
        httpd_resp_sendstr_chunk(r,
            "<h2>Flight tracker</h2><p id=st>");
        board_lock(-1);
        ui_follow_status(st, sizeof(st));
        board_unlock();
        httpd_resp_sendstr_chunk(r, st);
        snprintf(b, sizeof(b),
            "</p><form method=post action=/track><label>Flight <small>(such as CX174 or CPA174)</small>"
            "<input name=cs maxlength=9 autocapitalize=characters value='%s'></label><div class=two>"
            "<button name=do value=track>%s</button><button name=do value=stop>Stop</button></div></form>"
            "<script>setInterval(()=>fetch('/track').then(r=>r.text()).then(t=>st.textContent=t),4000)</script>",
            cs, cs[0] ? "Track / reload" : "Track");
        httpd_resp_sendstr_chunk(r, b);
        httpd_resp_sendstr_chunk(r, "<h2>Saved flights</h2>");
        trip_t t[TRIPS_MAX];
        int n = trips_list(t);
        for (int i = 0; i < n; i++) {
            char when[24];
            trips_when(&t[i], when, sizeof(when));
            snprintf(b, sizeof(b),
                "<form method=post action=/trips><b>%s</b> %s%s%s <small>%s</small><div class=two>"
                "<button name=track value=%u>Track now</button><button name=del value=%u>Delete</button></div></form>",
                t[i].id, t[i].from, t[i].from[0] ? "-" : "", t[i].to, when, t[i].uid, t[i].uid);
            httpd_resp_sendstr_chunk(r, b);
        }
        httpd_resp_sendstr_chunk(r,
            "<form method=post action=/trips><label>Flight<input name=add maxlength=9 required "
            "autocapitalize=characters placeholder=CX174></label><div class=two><label>Departure date"
            "<input name=date type=date></label><label>Time<input name=time type=time></label></div>"
            "<button>Save flight</button></form><small>Up to 6. With a date, the flight is tracked by itself on "
            "that day, from an hour before departure until half an hour after landing. Date and time as on the "
            "ticket, local at the airport it leaves from. The time may be left out, but it keeps the same flight "
            "of the day before apart. Without a date it is only a shortcut.</small>");
    }
    httpd_resp_sendstr_chunk(r,
        "<h2>Flight radar setup</h2><form method=post action=/save>"
        "<label>Wi-Fi network (2.4 GHz)<input name=ssid list=n maxlength=32 required value='");
    /* never send an empty chunk: that ends the page */
    snprintf(b, sizeof(b), "%s'></label><datalist id=n>", esc(g_cfg.ssid, e, sizeof(e)));
    httpd_resp_sendstr_chunk(r, b);
    for (int i = 0; i < 12 && s_found[i][0]; i++) {
        snprintf(b, sizeof(b), "<option value='%s'>", esc(s_found[i], e, sizeof(e)));
        httpd_resp_sendstr_chunk(r, b);
    }
    snprintf(b, sizeof(b),
        "</datalist><label>Password<input name=pass type=password maxlength=64 placeholder='%s'></label>"
        "<label>Radar range, km<input name=radius type=number min=10 max=250 value=%d></label>"
        "<label>Units<select name=metric><option value=0>feet, knots<option value=1%s>metres, km/h</select></label>"
        "<label>Map<select name=map><option value=1>dark<option value=2%s>light<option value=0%s>off</select></label>",
        g_cfg.ssid[0] ? "unchanged" : "", g_cfg.radius_km, g_cfg.metric ? " selected" : "",
        g_cfg.map == MAP_LIGHT ? " selected" : "", g_cfg.map == MAP_OFF ? " selected" : "");
    httpd_resp_sendstr_chunk(r, b);
    char la[16] = "", lo[16] = "";
    if (g_cfg.fixed_loc) {
        snprintf(la, sizeof(la), "%.4f", g_cfg.lat);
        snprintf(lo, sizeof(lo), "%.4f", g_cfg.lon);
    }
    snprintf(b, sizeof(b),
        "<label>Latitude <small>(empty: found from your internet address)</small>"
        "<input name=lat inputmode=text value='%s'></label><label>Longitude<input name=lon value='%s'></label>"
        "<button>Save and restart</button></form><small>Flight data: <a href=https://adsb.fi>adsb.fi</a>, "
        "<a href=https://adsb.lol>adsb.lol</a><br>Map: &copy; "
        "<a href=https://www.openstreetmap.org/copyright>OpenStreetMap contributors</a></small>", la, lo);
    httpd_resp_sendstr_chunk(r, b);
    return httpd_resp_sendstr_chunk(r, NULL);
}

/* one x-www-form-urlencoded field, decoded */
static bool field(const char *body, const char *key, char *out, size_t n)
{
    size_t kl = strlen(key), k = 0;
    const char *p = body;
    while (p != NULL && !(strncmp(p, key, kl) == 0 && p[kl] == '=')) {
        p = strchr(p, '&');
        p = p ? p + 1 : NULL;
    }
    out[0] = '\0';
    if (p == NULL) {
        return false;
    }
    for (p += kl + 1; *p && *p != '&' && k + 1 < n; p++) {
        if (*p == '%' && p[1] && p[2]) {
            char hx[3] = { p[1], p[2], 0 };
            out[k++] = (char)strtol(hx, NULL, 16);
            p += 2;
        } else {
            out[k++] = *p == '+' ? ' ' : *p;
        }
    }
    out[k] = '\0';
    return true;
}

static void restart_task(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(1200));
    esp_restart();
}

static esp_err_t track_get(httpd_req_t *r)
{
    char st[200];
    board_lock(-1);
    ui_follow_status(st, sizeof(st));
    board_unlock();
    httpd_resp_set_type(r, "text/plain; charset=utf-8");
    return httpd_resp_sendstr(r, st);
}

static bool receive(httpd_req_t *r, char *body, size_t cap)
{
    int len = 0;
    if (r->content_len >= cap) {
        httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "too long");
        return false;
    }
    while (len < (int)r->content_len) {
        int n = httpd_req_recv(r, body + len, r->content_len - len);
        if (n <= 0) {
            return false;
        }
        len += n;
    }
    body[len] = '\0';
    return true;
}

/* letters and digits only: it goes into a URL */
static void flight_field(const char *body, const char *key, char cs[sizeof(g_cfg.follow)])
{
    char v[24];
    size_t k = 0;
    field(body, key, v, sizeof(v));
    for (const char *q = v; *q && k + 1 < sizeof(g_cfg.follow); q++) {
        if (isalnum((unsigned char)*q)) {
            cs[k++] = toupper((unsigned char)*q);
        }
    }
    cs[k] = '\0';
}

static esp_err_t trips_post(httpd_req_t *r)
{
    char body[120], v[24], w[24], cs[12];
    if (!receive(r, body, sizeof(body))) {
        return ESP_FAIL;
    }
    const char *err = NULL;
    if (field(body, "track", v, sizeof(v))) {
        trips_track((uint16_t)atoi(v), cs, sizeof(cs));
    } else if (field(body, "del", v, sizeof(v))) {
        trips_delete((uint16_t)atoi(v));
    } else {
        flight_field(body, "add", cs);
        field(body, "date", v, sizeof(v));
        field(body, "time", w, sizeof(w));
        err = trips_add(cs, v, w);
    }
    if (err != NULL) {
        char b[200];
        snprintf(b, sizeof(b), "<meta name=viewport content='width=device-width'>"
                 "<body style='font:20px system-ui;padding:2em'>%s<p><a href=/>Back</a>", err);
        httpd_resp_set_status(r, "400 Bad Request");
        httpd_resp_set_type(r, "text/html");
        return httpd_resp_sendstr(r, b);
    }
    httpd_resp_set_status(r, "303 See Other");
    httpd_resp_set_hdr(r, "Location", "/");
    return httpd_resp_send(r, NULL, 0);
}

static esp_err_t track_post(httpd_req_t *r)
{
    char body[80], v[24], cs[sizeof(g_cfg.follow)];
    if (!receive(r, body, sizeof(body))) {
        return ESP_FAIL;
    }
    flight_field(body, "cs", cs);
    field(body, "do", v, sizeof(v));
    board_lock(-1);
    ui_follow(strcmp(v, "stop") == 0 ? "" : cs);
    board_unlock();
    httpd_resp_set_status(r, "303 See Other");
    httpd_resp_set_hdr(r, "Location", "/");
    return httpd_resp_send(r, NULL, 0);
}

static esp_err_t save_post(httpd_req_t *r)
{
    char body[700];
    int len = 0;
    if (r->content_len >= sizeof(body)) {
        return httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "too long");
    }
    while (len < (int)r->content_len) {
        int n = httpd_req_recv(r, body + len, r->content_len - len);
        if (n <= 0) {
            return ESP_FAIL;
        }
        len += n;
    }
    body[len] = '\0';

    config_t c = g_cfg;
    char v[72], w[24];
    if (!field(body, "ssid", v, sizeof(v)) || v[0] == '\0') {
        return httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "network name missing");
    }
    bool same = strcmp(v, c.ssid) == 0;
    strlcpy(c.ssid, v, sizeof(c.ssid));
    field(body, "pass", v, sizeof(v));
    if (v[0] != '\0' || !same) {   /* empty for the same network: keep */
        strlcpy(c.pass, v, sizeof(c.pass));
    }
    if (field(body, "radius", v, sizeof(v))) {
        int km = atoi(v);
        c.radius_km = km < 10 ? 10 : km > 250 ? 250 : km;
    }
    field(body, "metric", v, sizeof(v));
    c.metric = v[0] == '1';
    if (field(body, "map", v, sizeof(v))) {
        c.map = v[0] == '2' ? MAP_LIGHT : v[0] == '0' ? MAP_OFF : MAP_DARK;
    }
    field(body, "lat", v, sizeof(v));
    field(body, "lon", w, sizeof(w));
    c.lat = strtof(v, NULL);
    c.lon = strtof(w, NULL);
    c.fixed_loc = v[0] && w[0] && c.lat >= -90 && c.lat <= 90 && c.lon >= -180 && c.lon <= 180;
    g_cfg = c;
    config_save();
    httpd_resp_set_type(r, "text/html");
    httpd_resp_sendstr(r, "<meta name=viewport content='width=device-width'>"
                          "<body style='font:20px system-ui;padding:2em'>Saved. The radar is restarting.");
    xTaskCreate(restart_task, "restart", 2048, NULL, 5, NULL);
    return ESP_OK;
}

/* phones probe a known page after joining; a redirect opens the setup */
static esp_err_t redirect(httpd_req_t *r, httpd_err_code_t err)
{
    httpd_resp_set_status(r, "302 Found");
    httpd_resp_set_hdr(r, "Location", s_portal ? "http://192.168.4.1/" : "/");
    return httpd_resp_send(r, NULL, 0);
}

void net_web_start(void)
{
    httpd_config_t hc = HTTPD_DEFAULT_CONFIG();
    hc.stack_size = 6144;
    hc.max_open_sockets = 3;
    hc.lru_purge_enable = true;
    httpd_handle_t s;
    if (httpd_start(&s, &hc) != ESP_OK) {
        ESP_LOGE(TAG, "web server failed");
        return;
    }
    const httpd_uri_t g = { .uri = "/", .method = HTTP_GET, .handler = page_get };
    const httpd_uri_t p = { .uri = "/save", .method = HTTP_POST, .handler = save_post };
    httpd_register_uri_handler(s, &g);
    httpd_register_uri_handler(s, &p);
    if (!s_portal) {
        const httpd_uri_t tg = { .uri = "/track", .method = HTTP_GET, .handler = track_get };
        const httpd_uri_t tp = { .uri = "/track", .method = HTTP_POST, .handler = track_post };
        httpd_register_uri_handler(s, &tg);
        httpd_register_uri_handler(s, &tp);
        const httpd_uri_t fp = { .uri = "/trips", .method = HTTP_POST, .handler = trips_post };
        httpd_register_uri_handler(s, &fp);
    }
    httpd_register_err_handler(s, HTTPD_404_NOT_FOUND, redirect);
}

/* Answers every DNS question with our own address */
static void dns_task(void *arg)
{
    int s = socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons(53) };
    bind(s, (struct sockaddr *)&a, sizeof(a));
    for (;;) {
        uint8_t q[300];
        struct sockaddr_in from;
        socklen_t fl = sizeof(from);
        int n = recvfrom(s, q, sizeof(q) - 16, 0, (struct sockaddr *)&from, &fl);
        if (n < 17 || (q[2] & 0x80)) {
            continue;
        }
        int e = 12;
        while (e < n && q[e] != 0) {
            e += q[e] + 1;
        }
        e += 5;                          /* end of the first question */
        if (e > n) {
            continue;
        }
        bool is_a = q[e - 3] == 1;
        const uint8_t ans[16] = { 0xC0, 12, 0, 1, 0, 1, 0, 0, 0, 30, 0, 4, 192, 168, 4, 1 };
        q[2] = 0x84;
        q[3] = 0;
        memset(q + 6, 0, 6);
        q[7] = is_a;
        if (is_a) {
            memcpy(q + e, ans, sizeof(ans));
            e += sizeof(ans);
        }
        sendto(s, q, e, 0, (struct sockaddr *)&from, fl);
    }
}

/* Before the access point is up: a scan leaves its channel for seconds,
 * which cuts off any phone that is connected. */
static void scan_networks(void)
{
    uint16_t n = 20;
    wifi_ap_record_t *ap = calloc(n, sizeof(*ap));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    if (ap != NULL && esp_wifi_scan_start(NULL, true) == ESP_OK &&
        esp_wifi_scan_get_ap_records(&n, ap) == ESP_OK) {
        int k = 0;
        for (int i = 0; i < n && k < 12; i++) {
            bool dup = ap[i].ssid[0] == '\0';
            for (int m = 0; m < k; m++) {
                dup |= strcmp(s_found[m], (char *)ap[i].ssid) == 0;
            }
            if (!dup) {
                strlcpy(s_found[k++], (char *)ap[i].ssid, sizeof(s_found[0]));
            }
        }
        ESP_LOGI(TAG, "%d networks found", k);
    }
    free(ap);
    esp_wifi_stop();
}

void net_portal(void)
{
    wifi_init();
    s_want_sta = false;
    s_portal = true;
    esp_wifi_stop();
    scan_networks();
    esp_netif_create_default_wifi_ap();
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);
    /* the home network password travels over this link: encrypt it. The
     * key is new each time and only ever shown on the display. */
    wifi_config_t wc = { .ap = { .max_connection = 2, .authmode = WIFI_AUTH_WPA2_PSK } };
    char pass[9];
    wc.ap.ssid_len = snprintf((char *)wc.ap.ssid, sizeof(wc.ap.ssid), "Radar-%02X%02X", mac[4], mac[5]);
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    snprintf(pass, sizeof(pass), "%08lu", (unsigned long)(esp_random() % 100000000));
    strlcpy((char *)wc.ap.password, pass, sizeof(wc.ap.password));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wc));
    ESP_ERROR_CHECK(esp_wifi_start());
    net_web_start();
    xTaskCreate(dns_task, "dns", 3072, NULL, 4, NULL);
    board_lock(-1);
    ui_portal((char *)wc.ap.ssid, pass);
    board_unlock();
    ESP_LOGI(TAG, "setup network %s is up", wc.ap.ssid);
    for (;;) {
        vTaskDelay(portMAX_DELAY);
    }
}
