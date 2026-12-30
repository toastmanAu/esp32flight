#pragma once
/* esp32flight mini: Sunton ESP32-2424S012 (ESP32-C3, round 240x240) */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define MAX_FLIGHTS 24
#define R_MAX    104          /* pixels from centre to the range ring */
#define MAP_PX   240

typedef struct {
    char  hex[8], callsign[10], reg[12], type[8];
    float lat, lon;
    int   alt_ft, vrate_fpm;
    float gs_kts, track_deg;
    float dist_km, dir_deg;
    bool  military, heli;
    bool  ground, extra;         /* only the followed one; extra: not in range */
    bool  other_day;             /* its number is followed, but another day's flight */
    int64_t fix_us;              /* when the position was valid */
} flight_t;

typedef struct {
    char  callsign[10];          /* the flight this answer belongs to */
    bool  valid;
    char  airline[32];
    char  from[5], to[5], from_city[28], to_city[28];
    float from_lat, from_lon, to_lat, to_lon;
} route_t;

typedef struct {
    char  ssid[33], pass[65];
    int   radius_km;
    bool  metric;                /* m, km/h instead of ft, kt */
    bool  fixed_loc;
    float lat, lon;
    int   map;                   /* MAP_*; since 0.2 */
    char  follow[10];            /* callsign, or empty */
    char  last[10];              /* the last one followed, to pick it up again */
} config_t;

enum { MAP_OFF, MAP_DARK, MAP_LIGHT };

extern config_t g_cfg;

/* board.c */
void board_init(void);
bool board_lock(int timeout_ms);
void board_unlock(void);
bool board_button(void);         /* BOOT, true while held */

/* net.c */
void config_load(void);
void config_save(void);
void config_forget_wifi(void);
bool net_connect(int timeout_ms);
bool net_connected(void);
void net_ip(char *out, size_t n);
void net_portal(void);           /* setup access point; never returns */
void net_web_start(void);        /* settings page on the home network */

/* flights.c; all blocking */
typedef void (*chunk_fn)(const char *d, int n, void *ctx);
/* HTTP status, or -1. *keep holds the open connection between calls */
int  http_stream(const char *url, chunk_fn fn, void *ctx, void **keep);
void http_close(void **keep);
bool flights_locate(float *lat, float *lon, int *utc_offset_s);
/* the local time there; false: not found */
bool flights_utc_offset(float lat, float lon, int *utc_offset_s);
int  flights_fetch(float lat, float lon, int radius_km, flight_t *out, int max);
/* one flight, wherever it is: 1 found, 0 not in sight, -1 no answer */
/* CX174 to CPA174, where the route service knows it */
void flights_radio_callsign(char *cs, size_t n);
int  flights_find(const char *callsign, float lat, float lon, flight_t *out);
/* false on a transport problem (try again), true with r->valid otherwise */
bool flights_route(const flight_t *f, route_t *r);

/* map.c */
const void *map_ready(float lat, float lon);              /* the stored picture, or NULL */
bool map_build(float lat, float lon);                     /* blocking; map_ready's is gone meanwhile */

/* the same for a route, which is seen whole; it has a picture of its own */
typedef struct { double cx, cy, world; } route_view_t;    /* centre, 0..1; pixels round the world */
void route_view(const route_t *r, route_view_t *v);
void route_xy(const route_view_t *v, double lat, double lon, int *x, int *y);
const void *route_map_ready(const route_t *r);
bool route_map_build(const route_t *r);

/* ui.c; call with the board lock held */
enum { VIEW_RADAR, VIEW_DETAIL, VIEW_ROUTE, VIEW_FLIGHTS, VIEW_CLOCK, VIEW_COUNT };
void ui_init(void);
void ui_message(const char *title, const char *text);    /* NULL: back to views */
void ui_portal(const char *ssid, const char *pass);
void ui_set_home(float lat, float lon, int utc_offset_s);
void ui_set_flights(const flight_t *f, int n, int64_t now_us);
void ui_set_map(const void *px);                          /* NULL: none */
void ui_set_route(const route_t *r);
/* callsign, or "" to stop; the same one again looks it up afresh */
void ui_follow(const char *callsign);
int  ui_follow_changes(void);                             /* counts the calls of ui_follow */
void ui_follow_status(char *out, size_t n);               /* a sentence for the settings page */
bool ui_followed_route(route_t *out);                     /* false: none known */
void ui_set_route_map(const void *px, const char *callsign);
void ui_set_status(const char *problem);                  /* NULL: all well */
void ui_next_view(int dir);
bool ui_selected(flight_t *out);
