/* Network data. The traffic answer can be hundreds of KB, far more than
 * the C3 has: it is parsed one aircraft at a time as it streams in. */
#include "app.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "cJSON.h"
#include "esp_crt_bundle.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "geo_math.h"

static const char *TAG = "flights";

/* HTTP status, or -1 when the transfer failed or broke off. With keep the
 * connection stays open for the next call: a TLS handshake takes the C3
 * several seconds. */
int http_stream(const char *url, chunk_fn fn, void *ctx, void **keep)
{
    const esp_http_client_config_t c = {
        .url = url, .timeout_ms = 10000, .buffer_size = 1024,
        .crt_bundle_attach = esp_crt_bundle_attach, .keep_alive_enable = true,
        .user_agent = "esp32flight-mini/0.1 (+https://github.com/theqkash/esp32flight)",
    };
    esp_http_client_handle_t h = keep != NULL ? *keep : NULL;
    bool reused = h != NULL;
    int status = -1;
    for (;;) {
        if (h == NULL && (h = esp_http_client_init(&c)) == NULL) {
            return -1;
        }
        if (reused) {
            esp_http_client_set_url(h, url);
        }
        if (esp_http_client_open(h, 0) == ESP_OK && esp_http_client_fetch_headers(h) >= 0 &&
            esp_http_client_get_status_code(h) > 0) {
            break;
        }
        esp_http_client_cleanup(h);
        h = NULL;
        if (!reused) {
            goto out;
        }
        reused = false;   /* the server had closed it: once more, afresh */
    }
    char b[512];
    int n;
    while ((n = esp_http_client_read(h, b, sizeof(b))) > 0) {
        fn(b, n, ctx);
    }
    if (n == 0 && esp_http_client_is_complete_data_received(h)) {
        status = esp_http_client_get_status_code(h);
    }
    if (keep == NULL || status != 200) {
        esp_http_client_cleanup(h);
        h = NULL;
    }
out:
    if (keep != NULL) {
        *keep = h;
    }
    return status;
}

void http_close(void **keep)
{
    if (*keep != NULL) {
        esp_http_client_cleanup(*keep);
        *keep = NULL;
    }
}

typedef struct { char *p; int len, cap; } buf_t;

static void to_buf(const char *d, int n, void *ctx)
{
    buf_t *b = ctx;
    n = n < b->cap - 1 - b->len ? n : b->cap - 1 - b->len;
    memcpy(b->p + b->len, d, n);
    b->len += n;
    b->p[b->len] = '\0';
}

static cJSON *get_json(const char *url, int cap, int *status)
{
    buf_t b = { .p = malloc(cap), .cap = cap };
    if (b.p == NULL) {
        *status = -1;
        return NULL;
    }
    b.p[0] = '\0';
    *status = http_stream(url, to_buf, &b, NULL);
    cJSON *j = *status == 200 ? cJSON_Parse(b.p) : NULL;
    free(b.p);
    return j;
}

static double num(const cJSON *o, const char *k, double def)
{
    const cJSON *j = cJSON_GetObjectItem(o, k);
    return cJSON_IsNumber(j) ? j->valuedouble : def;
}

static void str(const cJSON *o, const char *k, char *out, size_t n)
{
    const cJSON *j = cJSON_GetObjectItem(o, k);
    strlcpy(out, cJSON_IsString(j) ? j->valuestring : "", n);
    for (int i = (int)strlen(out) - 1; i >= 0 && out[i] == ' '; i--) {
        out[i] = '\0';
    }
}

bool flights_locate(float *lat, float *lon, int *off)
{
    int st;
    cJSON *j = get_json("http://ip-api.com/json/?fields=status,lat,lon,offset", 512, &st);
    char ok[12] = "";
    if (j != NULL) {
        str(j, "status", ok, sizeof(ok));
        *lat = num(j, "lat", 0);
        *lon = num(j, "lon", 0);
        *off = num(j, "offset", 0);
        cJSON_Delete(j);
    }
    return strcmp(ok, "success") == 0;
}

bool flights_utc_offset(float lat, float lon, int *off)
{
    char url[128];
    snprintf(url, sizeof(url), "https://api.open-meteo.com/v1/forecast?latitude=%.2f&longitude=%.2f"
             "&timezone=auto&forecast_days=1", lat, lon);
    int st;
    cJSON *j = get_json(url, 1024, &st);
    const cJSON *o = cJSON_GetObjectItem(j, "utc_offset_seconds");
    bool ok = cJSON_IsNumber(o);
    if (ok) {
        *off = o->valueint;
    }
    cJSON_Delete(j);
    ESP_LOGI(TAG, "local time: http %d, UTC%+d min", st, *off / 60);
    return ok;
}

typedef struct {
    flight_t *out;
    int max, n, seen;
    float lat, lon;
    int depth, len;
    bool ground;                 /* wanted too */
    bool in_str, esc, too_long;
    char obj[1800];
} parser_t;

static void add_aircraft(parser_t *p)
{
    cJSON *j = cJSON_Parse(p->obj);
    if (j == NULL) {
        return;
    }
    const cJSON *alt = cJSON_GetObjectItem(j, "alt_baro");
    bool ground = p->ground && cJSON_IsString(alt);
    if ((cJSON_IsNumber(alt) || ground) && cJSON_GetObjectItem(j, "lat") && cJSON_GetObjectItem(j, "lon")) {
        flight_t f = { 0 };
        f.lat = num(j, "lat", 0);
        f.lon = num(j, "lon", 0);
        f.alt_ft = ground ? 0 : alt->valuedouble;
        f.ground = ground;
        f.dist_km = geo_haversine_km(p->lat, p->lon, f.lat, f.lon);
        p->seen++;
        int at = p->n;
        while (at > 0 && p->out[at - 1].dist_km > f.dist_km) {
            at--;
        }
        if (at < p->max) {
            char cat[4];
            str(j, "hex", f.hex, sizeof(f.hex));
            str(j, "flight", f.callsign, sizeof(f.callsign));
            str(j, "r", f.reg, sizeof(f.reg));
            str(j, "t", f.type, sizeof(f.type));
            str(j, "category", cat, sizeof(cat));
            if (f.callsign[0] == '\0') {
                strlcpy(f.callsign, f.reg[0] ? f.reg : f.hex, sizeof(f.callsign));
            }
            f.gs_kts = num(j, "gs", 0);
            f.track_deg = num(j, "track", 0);
            f.vrate_fpm = num(j, "baro_rate", num(j, "geom_rate", 0));
            f.dir_deg = geo_bearing_deg(p->lat, p->lon, f.lat, f.lon);
            f.heli = strcmp(cat, "A7") == 0;
            f.military = (int)num(j, "dbFlags", 0) & 1;
            f.fix_us = esp_timer_get_time() - (int64_t)(num(j, "seen_pos", 0) * 1e6);
            if (p->n < p->max) {
                p->n++;
            }
            memmove(&p->out[at + 1], &p->out[at], sizeof(f) * (p->n - 1 - at));
            p->out[at] = f;
        }
    }
    cJSON_Delete(j);
}

static void parse_chunk(const char *d, int n, void *ctx)
{
    parser_t *p = ctx;
    for (int i = 0; i < n; i++) {
        char c = d[i];
        if (!p->in_str && c == '{' && ++p->depth == 2) {
            p->len = 0;
            p->too_long = false;
        }
        if (p->depth >= 2) {
            if (p->len < (int)sizeof(p->obj) - 1) {
                p->obj[p->len++] = c;
            } else {
                p->too_long = true;
            }
        }
        if (p->in_str) {
            if (p->esc) {
                p->esc = false;
            } else if (c == '\\') {
                p->esc = true;
            } else if (c == '"') {
                p->in_str = false;
            }
        } else if (c == '"') {
            p->in_str = true;
        } else if (c == '}' && p->depth-- == 2 && !p->too_long) {
            p->obj[p->len] = '\0';
            add_aircraft(p);
        }
    }
}

static void *s_fi;                /* open connection to adsb.fi */
static int64_t s_due[2];          /* when a source may be asked again */

/* adsb.fi takes a request a second. adsb.lol gives 500 a day per address,
 * so it only stands in, and no more than every 3 minutes. A source that
 * refuses us is left alone for a while. */
int flights_fetch(float lat, float lon, int radius_km, flight_t *out, int max)
{
    static const struct { const char *url; int every_s; } src[] = {
        { "https://opendata.adsb.fi/api/v3/lat/%.3f/lon/%.3f/dist/%d", 0 },
        { "https://api.adsb.lol/v2/point/%.3f/%.3f/%d", 180 },
    };
    static int refused[2];
    parser_t *p = malloc(sizeof(*p));
    if (p == NULL) {
        return -1;
    }
    int res = -1;
    for (int t = 0; t < 2 && res < 0; t++) {
        int64_t t0 = esp_timer_get_time();
        if (t0 < s_due[t]) {
            continue;
        }
        memset(p, 0, sizeof(*p));
        p->out = out;
        p->max = max;
        p->lat = lat;
        p->lon = lon;
        char url[96];
        snprintf(url, sizeof(url), src[t].url, lat, lon, (int)ceilf(radius_km / 1.852f));
        int st = http_stream(url, parse_chunk, p, t == 0 ? &s_fi : NULL);
        ESP_LOGI(TAG, "source %d: http %d, %d airborne, %d ms", t, st, p->seen,
                 (int)((esp_timer_get_time() - t0) / 1000));
        int wait_s = src[t].every_s;
        if (st == 200 && p->depth == 0) {
            res = p->n;
            refused[t] = 0;
        } else if (st >= 400 && st < 500) {
            /* one minute at first: it may only have been a busy second */
            wait_s = refused[t] < 4 ? 60 << refused[t] : 900;
            refused[t]++;
        }
        s_due[t] = t0 + wait_s * 1000000LL;
    }
    free(p);
    return res;
}

int flights_find(const char *callsign, float lat, float lon, flight_t *out)
{
    if (esp_timer_get_time() < s_due[0]) {
        return -1;
    }
    parser_t *p = calloc(1, sizeof(*p));
    if (p == NULL) {
        return -1;
    }
    p->out = out;
    p->max = 1;
    p->lat = lat;
    p->lon = lon;
    p->ground = true;
    char url[80];
    snprintf(url, sizeof(url), "https://opendata.adsb.fi/api/v2/callsign/%s", callsign);
    int st = http_stream(url, parse_chunk, p, &s_fi);
    int res = st == 404 ? 0 : st == 200 && p->depth == 0 ? p->n : -1;
    free(p);
    ESP_LOGI(TAG, "following %s: http %d, %s", callsign, st, res > 0 ? "found" : "not in sight");
    return res;
}

void flights_radio_callsign(char *cs, size_t n)
{
    if (strlen(cs) < 3 || !isdigit((unsigned char)cs[2])) {
        return;                   /* the short form has two characters, then the number */
    }
    char url[80], icao[10] = "";
    snprintf(url, sizeof(url), "https://api.adsbdb.com/v0/callsign/%.9s", cs);
    int st;
    cJSON *j = get_json(url, 3072, &st);
    const cJSON *fr = cJSON_GetObjectItem(cJSON_GetObjectItem(j, "response"), "flightroute");
    if (fr != NULL) {
        str(fr, "callsign_icao", icao, sizeof(icao));
    }
    cJSON_Delete(j);
    for (const char *c = icao; *c; c++) {
        if (!isalnum((unsigned char)*c)) {
            return;
        }
    }
    if (icao[0]) {
        ESP_LOGI(TAG, "%s is %s", cs, icao);
        strlcpy(cs, icao, n);
    }
}

/* f->fix_us 0: where the aircraft is, is not known */
bool flights_route(const flight_t *f, route_t *r)
{
    memset(r, 0, sizeof(*r));
    strlcpy(r->callsign, f->callsign, sizeof(r->callsign));
    /* airline style only (QFA12): registrations have no route */
    const char *c = f->callsign;
    if (!isalpha((int)c[0]) || !isalpha((int)c[1]) || !isalpha((int)c[2]) || !isdigit((int)c[3]) || f->heli) {
        return true;
    }
    for (const char *q = c; *q; q++) {
        if (!isalnum((int)*q)) {
            return true;   /* goes into the URL */
        }
    }
    char url[80];
    snprintf(url, sizeof(url), "https://api.adsbdb.com/v0/callsign/%s", c);
    int st;
    cJSON *j = get_json(url, 3072, &st);
    const cJSON *fr = cJSON_GetObjectItem(cJSON_GetObjectItem(j, "response"), "flightroute");
    const cJSON *o = cJSON_GetObjectItem(fr, "origin"), *d = cJSON_GetObjectItem(fr, "destination");
    if (o != NULL && d != NULL) {
        str(cJSON_GetObjectItem(fr, "airline"), "name", r->airline, sizeof(r->airline));
        str(o, "iata_code", r->from, sizeof(r->from));
        str(d, "iata_code", r->to, sizeof(r->to));
        str(o, "municipality", r->from_city, sizeof(r->from_city));
        str(d, "municipality", r->to_city, sizeof(r->to_city));
        r->from_lat = num(o, "latitude", 0);
        r->from_lon = num(o, "longitude", 0);
        r->to_lat = num(d, "latitude", 0);
        r->to_lon = num(d, "longitude", 0);
        /* callsigns get reused: drop a route this aircraft cannot be on */
        r->valid = f->fix_us == 0 || geo_route_plausible_dir(r->from_lat, r->from_lon, r->to_lat, r->to_lon,
                                           f->lat, f->lon, f->track_deg, f->gs_kts, f->vrate_fpm);
    }
    cJSON_Delete(j);
    ESP_LOGI(TAG, "route %s: http %d %s-%s%s", c, st, r->from, r->to, r->valid ? "" : " (none)");
    return st == 200 || st == 404;
}
