/*
 * Main screens for bar displays (LilyGO T-Display-S3-Long, 640x180).
 *
 * Implements the ui.h interface in place of ui.c: the 800x480 layout has no
 * readable projection onto a 180 px tall strip, so this board gets its own
 * composition. Data, settings screen, route map and photo overlay are the
 * shared modules.
 *
 *   dashboard  | radar 180x180 | selected flight | clock, status, list |
 *   wide map   full-width radar map; also the idle screensaver
 *   stats      session counters, hourly chart, top airlines
 *
 * Swipe sideways (or BOOT button) steps through the views, a tap on the
 * radar opens the wide map, on the flight its route map, on the logo its
 * photo. Holding a flight tracks it: it stays selected, wherever it goes,
 * until the web panel or the settings screen stop that.
 */
#include "sdkconfig.h"
#if CONFIG_CANFLIGHT_BOARD_TDISPLAY_LONG

#include "ui.h"

#include <assert.h>
#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "lvgl.h"

#include "airlines.h"
#include "airports.h"
#include "clock_fmt.h"
#include "dailystats.h"
#include "faflight.h"
#include "flags.h"
#include "flight_data.h"
#include "flight_task.h"
#include "trips.h"
#include "fonts.h"
#include "geo_math.h"
#include "lang.h"
#include "logos.h"
#include "lvgl_port.h"
#include "metar.h"
#include "regcountry.h"
#include "routes.h"
#include "runways.h"
#include "settings.h"
#include "theme.h"
#include "tilemap.h"
#include "trails.h"
#include "tz.h"
#include "ui_map.h"
#include "ui_photo.h"
#include "ui_settings.h"
#include "units.h"
#include "waveshare_rgb_lcd_port.h"

static const char *TAG = "ui";

LV_IMG_DECLARE(img_plane);
LV_IMG_DECLARE(img_heli);
LV_IMG_DECLARE(img_mil_heli);
LV_IMG_DECLARE(img_small);
LV_IMG_DECLARE(img_mil);
LV_IMG_DECLARE(img_glider);
LV_IMG_DECLARE(img_balloon);
LV_IMG_DECLARE(img_drone);

#define COL_BG        (app_theme()->bg)
#define COL_PANEL     (app_theme()->panel)
#define COL_ROW       (app_theme()->row)
#define COL_ROW_SEL   (app_theme()->row_sel)
#define COL_ACCENT    (app_theme()->accent)
#define COL_TEXT      (app_theme()->text)
#define COL_DIM       (app_theme()->dim)
#define COL_SEL_PLANE lv_color_hex(0xff4d2e)
#define COL_WARN      lv_color_hex(0xffd166)

#define SCR_W     640
#define SCR_H     180
#define DET_X     188
#define DET_W     264
#define RIGHT_X   460
#define RIGHT_W   (SCR_W - RIGHT_X)
#define HEAD_H    40
#define ROW_H     33
#define MAX_SHOWN 40

/* view numbers are the ones of ui.c: settings and the web panel use them */
#define VIEW_DETAIL 0
#define VIEW_MAP    1   /* route map overlay, not part of the cycle here */
#define VIEW_RADAR  2
#define VIEW_STATS  3
#define VIEW_FLIGHTS 7  /* 4 to 6 mean other things to ui_set_view */
#define VIEW_COUNT  8

#define CYCLE_MS       10000
#define CYCLE_HOLD_MS  30000
#define MOTION_TICK_MS 150
#define MOTION_COAST_S 28.0f

typedef struct {
    aircraft_t   ac;
    route_info_t route;      /* route.callsign[0] == 0: none known */
    char         airline[NAME_LEN];
    char         iata[10];
    uint8_t      trk;        /* TRK_*: the tracked flight, always first */
} shown_flight_t;

enum { TRK_NO, TRK_LIVE, TRK_LOST, TRK_UNSEEN };

/* every positioned aircraft, for the maps */
typedef struct {
    char   hex[ICAO_HEX_LEN];
    char   callsign[CALLSIGN_LEN];
    double lat, lon;             /* fix, valid at t0_ms */
    double disp_lat, disp_lon;   /* where it is drawn */
    float  track, gs_kts;
    int    alt_ft;
    bool   ground, trk;
    uint8_t sprite;
    int64_t t0_ms;
} target_t;

/* one map widget: background tiles, range ring, planes */
typedef struct {
    int w, h;
    bool labels;
    float plane_scale;
    tile_job_fn job;
    lv_obj_t *root, *img, *ring, *home, *trail, *range, *compass[4];
    float sx[MAX_AIRCRAFT], sy[MAX_AIRCRAFT];   /* where the planes are drawn */
    lv_point_t off[MAX_AIRCRAFT];               /* their callsigns, relative to that */
    bool named[MAX_AIRCRAFT];
    lv_obj_t *planes[MAX_AIRCRAFT];
    lv_obj_t *lbls[MAX_AIRCRAFT];
    plane_gfx_t gfx[MAX_AIRCRAFT];
    trail_gfx_t trail_gfx;
    lv_point_t trail_pts[TRAIL_LEN + 1];
    int16_t trail_alt[TRAIL_LEN + 1];
    uint16_t *tiles;
    lv_img_dsc_t dsc;
    tile_view_t view;
    bool view_ok;
    float scale;                 /* upscale of the tiles around home */
    int px, py;                  /* home in tile pixels = scale pivot */
    char key[56], want[56];
    double zoom;                 /* <1 = closer */
    double bbox[4];
    volatile bool busy;
    int missing;
    int64_t done_ms;
} scope_t;

static scope_t *s_small, *s_wide;

static shown_flight_t *s_shown;
static int  s_shown_count;
static int  s_selected = -1;
static char s_sel_hex[ICAO_HEX_LEN];
static target_t *s_tg;
static int  s_tg_count;

/* the flight being tracked, as last seen */
static struct {
    char id[12];                 /* empty: tracking is off */
    bool ever, visible;
    aircraft_t ac;
    route_info_t route;
    int64_t seen_ms;
    time_t seen;
} s_trk;
static int s_near;               /* aircraft within the radius */
static lv_point_t s_press;

static double s_home_lat, s_home_lon;
static bool   s_home_ok;
static app_stats_t s_stats;
static char   s_weather[96];
static int    s_view = VIEW_DETAIL;
static bool   s_amb;
static int    s_amb_prev;
static bool   s_bl_off, s_bl_forced;
static bool   s_wake_asleep, s_wake_in_rad;
static int64_t s_wake_last_ms;

static lv_obj_t *s_dash, *s_stats_v;
static lv_obj_t *s_detail, *s_empty, *s_empty_lbl;
static lv_obj_t *s_logo, *s_badge, *s_badge_lbl;
static lv_obj_t *s_cs, *s_type, *s_sub, *s_flag;
static lv_obj_t *s_ocode, *s_dcode, *s_ocity, *s_dcity, *s_bar, *s_prog;
static lv_obj_t *s_val[4], *s_look, *s_extra;
static lv_obj_t *s_clock, *s_wx, *s_status, *s_gear;
static lv_obj_t *s_list;
typedef struct {
    lv_obj_t *box, *logo, *cs, *dist, *alt, *route;
} row_t;
static row_t s_rows[MAX_SHOWN];
static lv_obj_t *s_w_clock, *s_w_wx, *s_w_card, *s_w_title, *s_w_info, *s_w_btns, *s_w_credit;
static lv_obj_t *s_sv_val[4], *s_sv_chart, *s_sv_top[6], *s_sv_line;
static lv_chart_series_t *s_sv_ser;
static lv_obj_t *s_shield;

static void render_all(void);
static void apply_view(int v);
static void amb_close(void);

#define HOLD_DETAIL (-1)
#define HOLD_MAP    (-2)

/* ---------- small helpers ---------- */

static int64_t now_ms(void)
{
    return esp_timer_get_time() / 1000;
}

static void set_text(lv_obj_t *l, const char *t)
{
    if (strcmp(lv_label_get_text(l), t) != 0) {
        lv_label_set_text(l, t);
    }
}

static void show(lv_obj_t *o, bool on)
{
    if (on == lv_obj_has_flag(o, LV_OBJ_FLAG_HIDDEN)) {
        if (on) {
            lv_obj_clear_flag(o, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(o, LV_OBJ_FLAG_HIDDEN);
        }
    }
}

static lv_obj_t *box(lv_obj_t *parent, int x, int y, int w, int h)
{
    lv_obj_t *o = lv_obj_create(parent);
    lv_obj_set_pos(o, x, y);
    lv_obj_set_size(o, w, h);
    lv_obj_set_style_bg_opa(o, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(o, 0, 0);
    lv_obj_set_style_radius(o, 0, 0);
    lv_obj_set_style_pad_all(o, 0, 0);
    lv_obj_clear_flag(o, LV_OBJ_FLAG_SCROLLABLE);
    return o;
}

static lv_obj_t *label(lv_obj_t *parent, const lv_font_t *f, lv_color_t c, int x, int y)
{
    lv_obj_t *l = lv_label_create(parent);
    lv_obj_set_style_text_font(l, f, 0);
    lv_obj_set_style_text_color(l, c, 0);
    lv_label_set_text(l, "");
    lv_obj_set_pos(l, x, y);
    return l;
}

/* single line of fixed width, "..." when it does not fit */
static lv_obj_t *label_w(lv_obj_t *parent, const lv_font_t *f, lv_color_t c,
                         int x, int y, int w, lv_text_align_t al)
{
    lv_obj_t *l = label(parent, f, c, x, y);
    lv_label_set_long_mode(l, LV_LABEL_LONG_DOT);
    lv_obj_set_size(l, w, lv_font_get_line_height(f));
    lv_obj_set_style_text_align(l, al, 0);
    return l;
}

static const lv_img_dsc_t *sprite_img(int s)
{
    switch (s) {
    case FSPR_SMALL:    return &img_small;
    case FSPR_HELI:     return &img_heli;
    case FSPR_MIL_HELI: return &img_mil_heli;
    case FSPR_MIL:      return &img_mil;
    case FSPR_GLIDER:   return &img_glider;
    case FSPR_BALLOON:  return &img_balloon;
    case FSPR_DRONE:    return &img_drone;
    default:            return &img_plane;
    }
}

static bool home_localtime(time_t t, struct tm *tm)
{
    if (t < 1600000000) {
        return false;
    }
    if (tz_home_known()) {
        time_t l = t + tz_home_offset();
        gmtime_r(&l, tm);
    } else {
        localtime_r(&t, tm);
    }
    return true;
}

static bool airline_code(const shown_flight_t *sf, char out[4])
{
    if (sf->route.callsign[0] && sf->route.valid && sf->route.airline_icao[0]) {
        strlcpy(out, sf->route.airline_icao, 4);
        return true;
    }
    for (int i = 0; i < 3; i++) {
        if (!isalpha((unsigned char)sf->ac.callsign[i])) {
            return false;
        }
        out[i] = (char)toupper((unsigned char)sf->ac.callsign[i]);
    }
    out[3] = '\0';
    return true;
}

static const char *apt_code(const airport_t *a)
{
    return a->iata[0] ? a->iata : a->icao;
}

static const shown_flight_t *selected(void)
{
    return s_selected >= 0 && s_selected < s_shown_count ? &s_shown[s_selected] : NULL;
}

static const char *shown_name(const shown_flight_t *sf, char *buf, size_t n)
{
    snprintf(buf, n, "%s%s", sf->trk ? LV_SYMBOL_EYE_OPEN " " : "",
             sf->ac.callsign[0] ? sf->ac.callsign : sf->ac.hex);
    return buf;
}

/* "last seen 13:20" */
static const char *trk_seen(char *buf, size_t n)
{
    struct tm tm;
    char hm[12];
    if (!s_trk.ever) {
        strlcpy(buf, "not in sight yet", n);
    } else if (home_localtime(s_trk.seen, &tm)) {
        clock_fmt(hm, sizeof(hm), tm.tm_hour, tm.tm_min);
        snprintf(buf, n, "last seen %s", hm);
    } else {
        strlcpy(buf, "out of sight", n);
    }
    return buf;
}

static const route_info_t *route_of(const shown_flight_t *sf)
{
    return sf->route.callsign[0] && sf->route.valid ? &sf->route : NULL;
}

/* A cached route the aircraft cannot be flying (reused callsign) is no route */
static const route_info_t *plausible_route(const aircraft_t *ac)
{
    const route_info_t *rt = routes_get_cached(ac->callsign);
    if (rt != NULL && rt->valid && ac->has_pos &&
        !geo_route_plausible_dir(rt->origin.lat, rt->origin.lon,
                                 rt->destination.lat, rt->destination.lon,
                                 ac->lat, ac->lon, ac->track_deg, ac->gs_kts,
                                 ac->baro_rate_fpm)) {
        return NULL;
    }
    return rt;
}

static void bl_restore(void)
{
    waveshare_rgb_lcd_bl_on();
    ui_apply_brightness();
    s_bl_off = false;
}

/* ---------- map scope ---------- */

/* Bilinear zoom by k around (px, py) */
static void upscale(const uint16_t *src, uint16_t *dst, int w, int h, int px, int py, float k)
{
    const int32_t step = (int32_t)(65536.0f / k);
    for (int y = 0; y < h; y++) {
        int32_t sy = (py << 16) + (y - py) * step;
        sy = LV_CLAMP(0, sy, ((h - 1) << 16) - 1);
        const uint16_t *r0 = src + (sy >> 16) * w;
        const uint16_t *r1 = r0 + w;
        const uint32_t fy = (sy >> 11) & 31;
        int32_t sx = (px << 16) - px * step;
        for (int x = 0; x < w; x++, sx += step) {
            int32_t cx = LV_CLAMP(0, sx, ((w - 1) << 16) - 1);
            const int ix = cx >> 16;
            const uint32_t fx = (cx >> 11) & 31;
            /* RGB565 spread over 32 bits: all channels in one multiply */
#define SPREAD(p) (((uint32_t)(p) | (uint32_t)(p) << 16) & 0x07E0F81F)
            uint32_t a = SPREAD(r0[ix]), b = SPREAD(r0[ix + 1]);
            uint32_t c = SPREAD(r1[ix]), d = SPREAD(r1[ix + 1]);
#undef SPREAD
            uint32_t t = ((a * (32 - fx) + b * fx) >> 5) & 0x07E0F81F;
            uint32_t u = ((c * (32 - fx) + d * fx) >> 5) & 0x07E0F81F;
            uint32_t v = ((t * (32 - fy) + u * fy) >> 5) & 0x07E0F81F;
            dst[y * w + x] = (uint16_t)(v | v >> 16);
        }
    }
}

static double scope_range_km(const scope_t *s)
{
    double r = settings_get()->radius_nm * 1.852 * s->zoom;
    return r < 2.0 ? 2.0 : r;
}

/* Target ring radius in pixels at zoom 1 */
static float scope_ring_px(const scope_t *s)
{
    return s->h * 0.5f * 0.94f;
}

/* Runs on the tile worker, without the LVGL lock */
static void scope_job(scope_t *s)
{
    char key[sizeof(s->want)];
    double b[4];
    strlcpy(key, s->want, sizeof(key));
    memcpy(b, s->bbox, sizeof(b));
    const size_t bytes = (size_t)s->w * s->h * 2;
    uint16_t *raw = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM);
    uint16_t *big = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM);
    tile_view_t view;
    bool ok = raw != NULL && big != NULL &&
              tilemap_render(raw, s->w, s->h, b[0], b[1], b[2], b[3], &view);
    float k = 1.0f;
    int hx = 0, hy = 0;
    const uint16_t *res = raw;
    if (ok) {
        runways_draw(raw, s->w, s->h, &view);
        /* integer tile zooms leave the range short of the edge: stretch */
        int ex, ey;
        tilemap_project(&view, s_home_lat, s_home_lon, &hx, &hy);
        tilemap_project(&view, b[1], s_home_lon, &ex, &ey);
        float r = (float)(hy - ey);
        if (r > 8.0f) {
            k = LV_CLAMP(1.0f, scope_ring_px(s) / r, 2.6f);
        }
        if (k > 1.03f && hx >= 0 && hx < s->w && hy >= 0 && hy < s->h) {
            upscale(raw, big, s->w, s->h, hx, hy, k);
            res = big;
        } else {
            k = 1.0f;
        }
    }
    lvgl_port_lock(-1);
    if (ok && strcmp(key, s->want) == 0 &&
        !(s->view_ok && strcmp(key, s->key) == 0 && view.missing > s->missing)) {
        memcpy(s->tiles, res, bytes);
        s->view = view;
        s->scale = k;
        s->px = hx;
        s->py = hy;
        s->missing = view.missing;
        strlcpy(s->key, key, sizeof(s->key));
        s->view_ok = true;
        s->dsc.header.cf = LV_IMG_CF_TRUE_COLOR;
        s->dsc.header.w = s->w;
        s->dsc.header.h = s->h;
        s->dsc.data = (const uint8_t *)s->tiles;
        s->dsc.data_size = bytes;
        lv_img_set_src(s->img, &s->dsc);
        show(s->img, true);
        lv_obj_invalidate(s->img);
    }
    s->done_ms = now_ms();
    s->busy = false;
    render_all();
    lvgl_port_unlock();
    free(raw);
    free(big);
}

static void small_job(void) { scope_job(s_small); }
static void wide_job(void)  { scope_job(s_wide); }

static void scope_want_tiles(scope_t *s)
{
    if (!s_home_ok || s->busy || s->tiles == NULL) {
        return;
    }
    const settings_t *c = settings_get();
    char key[sizeof(s->want)];
    snprintf(key, sizeof(key), "%.3f,%.3f,%d,%.2f", s_home_lat, s_home_lon,
             c->radius_nm, s->zoom);
    if (strcmp(key, s->want) == 0) {
        int64_t age = now_ms() - s->done_ms;
        bool have = s->view_ok && strcmp(s->key, key) == 0;
        bool retry = (!have || s->missing > 0) && age > 20000;
        /* the rain frame is baked into the picture */
        bool rain = have && c->rain_overlay && age > 10 * 60 * 1000;
        if (!retry && !rain) {
            return;
        }
    }
    double km = scope_range_km(s);
    double dlat = km / 111.0;
    double dlon = km / (111.0 * cos(s_home_lat * M_PI / 180.0));
    s->bbox[0] = s_home_lat - dlat;
    s->bbox[1] = s_home_lat + dlat;
    s->bbox[2] = s_home_lon - dlon;
    s->bbox[3] = s_home_lon + dlon;
    strlcpy(s->want, key, sizeof(s->want));
    s->busy = true;
    if (!tilemap_worker_submit(s->job)) {
        ESP_LOGW(TAG, "tile queue full");
        s->busy = false;
        s->done_ms = now_ms();
    }
}

static void scope_project(const scope_t *s, double lat, double lon, float *x, float *y)
{
    /* the picture belongs to an older zoom or radius until the new one lands */
    if (s->view_ok && strcmp(s->key, s->want) == 0) {
        double tx, ty;
        tilemap_project_f(&s->view, lat, lon, &tx, &ty);
        *x = s->px + (float)(tx - s->px) * s->scale;
        *y = s->py + (float)(ty - s->py) * s->scale;
        return;
    }
    float k = scope_ring_px(s) / (float)scope_range_km(s);
    double dlon = geo_lon_unwrap(s_home_lon, lon) - s_home_lon;
    *x = s->w * 0.5f + (float)(dlon * 111.0 * cos(s_home_lat * M_PI / 180.0)) * k;
    *y = s->h * 0.5f - (float)((lat - s_home_lat) * 111.0) * k;
}

static bool scope_inside(const scope_t *s, float x, float y)
{
    return x > -14 && y > -14 && x < s->w + 14 && y < s->h + 14;
}

static void scope_place_plane(scope_t *s, int i, bool sel)
{
    const target_t *t = &s_tg[i];
    float x, y;
    scope_project(s, t->disp_lat, t->disp_lon, &x, &y);
    if (t->trk && (x < 10 || y < 10 || x > s->w - 10 || y > s->h - 10)) {
        /* out of the picture: at its edge, in the right direction */
        float hx, hy;
        scope_project(s, s_home_lat, s_home_lon, &hx, &hy);
        double b = geo_bearing_deg(s_home_lat, s_home_lon, t->disp_lat, t->disp_lon) * M_PI / 180.0;
        float dx = sin(b), dy = -cos(b);
        float kx = fabsf(dx) < 1e-3f ? 1e6f : ((dx > 0 ? s->w - 12 : 12) - hx) / dx;
        float ky = fabsf(dy) < 1e-3f ? 1e6f : ((dy > 0 ? s->h - 12 : 12) - hy) / dy;
        float k = LV_MIN(kx, ky);
        x = hx + dx * k;
        y = hy + dy * k;
    }
    s->sx[i] = x;
    s->sy[i] = y;
    if (!scope_inside(s, x, y)) {
        show(s->planes[i], false);
        if (s->labels) {
            show(s->lbls[i], false);
        }
        return;
    }
    plane_gfx_set(s->planes[i], &s->gfx[i], sprite_img(t->sprite),
                  sel ? COL_SEL_PLANE : alt_color(t->alt_ft, t->ground),
                  x, y, t->track, s->plane_scale * (sel ? 1.25f : 1.0f));
    if (s->labels) {
        bool on = s->named[i] && !(s_amb && settings_get()->amb_no_labels);
        if (on) {
            lv_obj_set_pos(s->lbls[i], (lv_coord_t)x + s->off[i].x, (lv_coord_t)y + s->off[i].y);
        }
        show(s->lbls[i], on);
    }
}

static bool overlap(const lv_area_t *a, const lv_area_t *b)
{
    return a->x1 <= b->x2 && b->x1 <= a->x2 && a->y1 <= b->y2 && b->y1 <= a->y2;
}

/* Which callsigns to show, and on which side of the plane: the tracked and
 * the selected flight first, then the nearest, where they cover nothing. */
static void scope_name_planes(scope_t *s)
{
    static lv_area_t used[MAX_AIRCRAFT + 16];
    static uint8_t order[MAX_AIRCRAFT];
    int nu = 0, no = 0;
    lv_obj_t *const fixed[] = { s->range, s->compass[0], s->compass[1], s->compass[2], s->compass[3],
                                s == s_wide ? s_w_card : NULL, s == s_wide ? s_w_btns : NULL,
                                s == s_wide ? s_w_clock : NULL, s == s_wide ? s_w_wx : NULL,
                                s == s_wide ? s_w_credit : NULL };
    for (size_t i = 0; i < sizeof(fixed) / sizeof(fixed[0]); i++) {
        if (fixed[i] != NULL && !lv_obj_has_flag(fixed[i], LV_OBJ_FLAG_HIDDEN)) {
            lv_obj_get_coords(fixed[i], &used[nu++]);   /* the maps start at 0, 0 */
        }
    }
    for (int pass = 0; pass < 2; pass++) {
        for (int i = 0; i < s_tg_count; i++) {
            bool first = s_tg[i].trk || strcmp(s_tg[i].hex, s_sel_hex) == 0;
            if (first == (pass == 0)) {
                order[no++] = (uint8_t)i;
            }
        }
    }
    for (int o = 0; o < no; o++) {
        int i = order[o];
        s->named[i] = false;
        if (!s_tg[i].callsign[0] || !scope_inside(s, s->sx[i], s->sy[i])) {
            continue;
        }
        lv_point_t t;
        lv_txt_get_size(&t, s_tg[i].callsign, &font_pl_10, 0, 0, LV_COORD_MAX, 0);
        const lv_point_t side[4] = { { 11, -6 }, { -11 - t.x, -6 }, { -t.x / 2, 10 }, { -t.x / 2, -10 - t.y } };
        for (int k = 0; k < 4 && !s->named[i]; k++) {
            lv_area_t a = { .x1 = (int)s->sx[i] + side[k].x, .y1 = (int)s->sy[i] + side[k].y };
            a.x2 = a.x1 + t.x;
            a.y2 = a.y1 + t.y;
            bool ok = a.x1 >= 0 && a.y1 >= 0 && a.x2 < s->w && a.y2 < s->h;
            for (int u = 0; u < nu && ok; u++) {
                ok = !overlap(&a, &used[u]);
            }
            for (int j = 0; j < s_tg_count && ok; j++) {
                const lv_area_t pl = { (int)s->sx[j] - 7, (int)s->sy[j] - 7, (int)s->sx[j] + 7, (int)s->sy[j] + 7 };
                ok = j == i || !overlap(&a, &pl);
            }
            if (ok) {
                s->named[i] = true;
                s->off[i] = side[k];
                used[nu++] = a;
            }
        }
    }
}

static void scope_render(scope_t *s)
{
    show(s->home, s_home_ok);
    show(s->ring, s_home_ok);
    if (!s_home_ok) {
        for (int i = 0; i < MAX_AIRCRAFT; i++) {
            show(s->planes[i], false);
            if (s->labels) {
                show(s->lbls[i], false);
            }
        }
        show(s->trail, false);
        return;
    }
    scope_want_tiles(s);

    /* the ring is the configured search radius, whatever the zoom */
    float hx, hy, rx, ry;
    double rkm = settings_get()->radius_nm * 1.852;
    scope_project(s, s_home_lat, s_home_lon, &hx, &hy);
    scope_project(s, s_home_lat + rkm / 111.0, s_home_lon, &rx, &ry);
    int r = (int)(hy - ry);
    lv_obj_set_pos(s->home, (int)hx - 3, (int)hy - 3);
    lv_obj_set_size(s->ring, 2 * r, 2 * r);
    lv_obj_set_pos(s->ring, (int)hx - r, (int)hy - r);
    char buf[48];
    int n0 = snprintf(buf, sizeof(buf), "%.0f %s", units_dist(scope_range_km(s)), units_dist_unit());
    if (s == s_wide) {
        snprintf(buf + n0, sizeof(buf) - n0, " \xC2\xB7 %d plane%s", s_near, s_near == 1 ? "" : "s");
    }
    set_text(s->range, buf);

    int sel = -1;
    for (int i = 0; i < MAX_AIRCRAFT; i++) {
        if (i >= s_tg_count) {
            show(s->planes[i], false);
            if (s->labels) {
                show(s->lbls[i], false);
            }
            continue;
        }
        bool is_sel = strcmp(s_tg[i].hex, s_sel_hex) == 0;
        if (is_sel) {
            sel = i;
        }
        if (s->labels) {
            set_text(s->lbls[i], s_tg[i].callsign);
            lv_obj_set_style_text_color(s->lbls[i], is_sel ? COL_SEL_PLANE : COL_TEXT, 0);
        }
        scope_place_plane(s, i, is_sel);
    }
    if (s->labels) {
        scope_name_planes(s);
        for (int i = 0; i < s_tg_count; i++) {
            scope_place_plane(s, i, i == sel);
        }
    }

    int n = 0;
    if (sel >= 0) {
        static float lat[TRAIL_LEN], lon[TRAIL_LEN];
        n = trails_get_alt(s_sel_hex, lat, lon, s->trail_alt, TRAIL_LEN);
        for (int i = 0; i < n; i++) {
            float x, y;
            scope_project(s, lat[i], lon[i], &x, &y);
            s->trail_pts[i].x = (lv_coord_t)LV_CLAMP(-2000.0f, x, 2000.0f);
            s->trail_pts[i].y = (lv_coord_t)LV_CLAMP(-2000.0f, y, 2000.0f);
        }
    }
    trail_gfx_update(s->trail, &s->trail_gfx, (uint8_t)n, 2, LV_OPA_COVER);
}

static scope_t *scope_create(lv_obj_t *parent, int w, int h, bool labels, float plane_scale,
                             tile_job_fn job)
{
    scope_t *s = heap_caps_calloc(1, sizeof(*s), MALLOC_CAP_SPIRAM);
    assert(s != NULL);
    s->w = w;
    s->h = h;
    s->labels = labels;
    s->plane_scale = plane_scale;
    s->job = job;
    s->zoom = 1.0;
    s->scale = 1.0f;
    s->tiles = heap_caps_malloc((size_t)w * h * 2, MALLOC_CAP_SPIRAM);
    if (s->tiles == NULL) {
        ESP_LOGE(TAG, "no PSRAM for the %dx%d map", w, h);
    }
    s->root = box(parent, 0, 0, w, h);
    lv_obj_set_style_bg_color(s->root, COL_PANEL, 0);
    lv_obj_set_style_bg_opa(s->root, LV_OPA_COVER, 0);
    s->img = lv_img_create(s->root);
    lv_obj_add_flag(s->img, LV_OBJ_FLAG_HIDDEN);

    s->ring = box(s->root, 0, 0, 10, 10);
    lv_obj_set_style_radius(s->ring, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_border_width(s->ring, 1, 0);
    lv_obj_set_style_border_color(s->ring, COL_ACCENT, 0);
    lv_obj_set_style_border_opa(s->ring, LV_OPA_50, 0);
    lv_obj_clear_flag(s->ring, LV_OBJ_FLAG_CLICKABLE);
    s->home = box(s->root, 0, 0, 6, 6);
    lv_obj_set_style_radius(s->home, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(s->home, COL_ACCENT, 0);
    lv_obj_set_style_bg_opa(s->home, LV_OPA_COVER, 0);
    lv_obj_clear_flag(s->home, LV_OBJ_FLAG_CLICKABLE);

    s->trail_gfx.pts = s->trail_pts;
    s->trail_gfx.alt_hft = s->trail_alt;
    s->trail = trail_gfx_create(s->root, &s->trail_gfx);
    for (int i = 0; i < MAX_AIRCRAFT; i++) {
        s->planes[i] = plane_gfx_create(s->root, &s->gfx[i]);
        if (labels) {
            s->lbls[i] = label(s->root, &font_pl_10, COL_TEXT, 0, 0);
            lv_obj_add_flag(s->lbls[i], LV_OBJ_FLAG_HIDDEN);
        }
    }
    s->range = label(s->root, &font_pl_10, COL_TEXT, 0, 0);
    lv_obj_set_style_text_opa(s->range, LV_OPA_80, 0);
    lv_obj_align(s->range, LV_ALIGN_TOP_LEFT, 4, 2);
    static const struct { char t[2]; lv_align_t al; int x, y; } side[4] = {
        { "N", LV_ALIGN_TOP_MID, 0, 1 }, { "E", LV_ALIGN_RIGHT_MID, -3, 0 },
        { "S", LV_ALIGN_BOTTOM_MID, 0, -1 }, { "W", LV_ALIGN_LEFT_MID, 3, 0 } };
    for (int i = 0; i < 4; i++) {
        s->compass[i] = label(s->root, &font_pl_10, COL_TEXT, 0, 0);
        lv_label_set_text(s->compass[i], side[i].t);
        lv_obj_align(s->compass[i], side[i].al, w > h && i == 1 ? -52 : side[i].x,   /* left of the zoom buttons */
                     side[i].y);
    }
    return s;
}

/* ---------- rendering ---------- */

static void render_detail(void)
{
    const shown_flight_t *sf = selected();
    show(s_detail, sf != NULL);
    show(s_empty, sf == NULL);
    if (sf == NULL) {
        return;
    }
    const aircraft_t *ac = &sf->ac;
    const route_info_t *rt = route_of(sf);
    char buf[160], a[40];

    const bool here = sf->trk != TRK_UNSEEN;
    set_text(s_cs, shown_name(sf, buf, sizeof(buf)));
    set_text(s_type, sf->trk ? "" : ac->type_icao);   /* no room beside the eye */

    const char *model = ac->type_desc[0] ? ac->type_desc : "";
    snprintf(buf, sizeof(buf), "%s%s%s%s%s", sf->airline,
             sf->airline[0] && sf->iata[0] ? " " : "", sf->iata,
             (sf->airline[0] || sf->iata[0]) && model[0] ? " \xC2\xB7 " : "", model);
    set_text(s_sub, buf);

    char code[4] = "";
    bool has_code = airline_code(sf, code);
    const lv_img_dsc_t *logo = has_code ? logos_get(code) : NULL;
    if (logo != NULL) {
        lv_img_set_src(s_logo, logo);
    } else {
        snprintf(a, sizeof(a), "%.3s", has_code ? code : ac->callsign[0] ? ac->callsign : "?");
        set_text(s_badge_lbl, a);
    }
    show(s_logo, logo != NULL);
    show(s_badge, logo == NULL);

    if (rt != NULL) {
        set_text(s_ocode, apt_code(&rt->origin));
        set_text(s_dcode, apt_code(&rt->destination));
        set_text(s_ocity, rt->origin.city);
        set_text(s_dcity, rt->destination.city);
        double p = geo_progress(rt->origin.lat, rt->origin.lon, rt->destination.lat,
                                rt->destination.lon, ac->lat, ac->lon);
        double rem = geo_haversine_km(ac->lat, ac->lon, rt->destination.lat, rt->destination.lon);
        lv_bar_set_value(s_bar, (int)(p * 100.0), LV_ANIM_OFF);
        char eta[40] = "";
        if (ac->gs_kts >= 50 && rem > 0) {
            int mins = (int)(rem / (ac->gs_kts * 1.852) * 60.0 + 0.5);
            struct tm tm;
            if (home_localtime(time(NULL) + (time_t)mins * 60, &tm)) {
                char hm[12];
                clock_fmt(hm, sizeof(hm), tm.tm_hour, tm.tm_min);
                if (mins < 90) {
                    snprintf(eta, sizeof(eta), "~%d min (%s)", mins, hm);
                } else {
                    snprintf(eta, sizeof(eta), "~%dh%02d (%s)", mins / 60, mins % 60, hm);
                }
            } else {
                snprintf(eta, sizeof(eta), "~%d min", mins);
            }
        }
        snprintf(buf, sizeof(buf), L()->km_to_go_fmt, (int)(p * 100.0), units_dist(rem),
                 units_dist_unit(), eta[0] ? "  -  " : "", eta);
        if (!here) {
            lv_bar_set_value(s_bar, 0, LV_ANIM_OFF);
            snprintf(buf, sizeof(buf), "%.0f %s",
                     units_dist(geo_haversine_km(rt->origin.lat, rt->origin.lon,
                                                 rt->destination.lat, rt->destination.lon)),
                     units_dist_unit());
        }
        set_text(s_prog, buf);
    } else {
        set_text(s_prog, L()->route_unknown);
    }
    show(s_ocode, rt != NULL);
    show(s_dcode, rt != NULL);
    show(s_ocity, rt != NULL);
    show(s_dcity, rt != NULL);
    show(s_bar, rt != NULL);

    set_text(s_val[0], ac->on_ground ? L()->ground : units_alt(ac->alt_baro_ft, a, sizeof(a)));
    set_text(s_val[1], units_speed(ac->gs_kts, a, sizeof(a)));
    set_text(s_val[2], units_vrate(ac->baro_rate_fpm, a, sizeof(a)));
    double far = units_dist(ac->dist_nm >= 0 ? ac->dist_nm * 1.852 : 0.0);
    snprintf(a, sizeof(a), far < 100 ? "%.1f %s" : "%.0f %s", far, units_dist_unit());
    set_text(s_val[3], a);
    for (int i = 0; i < 4 && !here; i++) {
        set_text(s_val[i], "--");
    }

    /* spotter line: where to look, then the flyover prediction */
    buf[0] = '\0';
    double km = ac->dist_nm >= 0 ? ac->dist_nm * 1.852 : -1;
    if (ac->has_pos && !ac->on_ground && km >= 0 && s_home_ok &&
        geo_elevation_deg(km, ac->alt_baro_ft) >= 1.0) {
        double t_s, cpa;
        bool pass = geo_cpa(s_home_lat, s_home_lon, ac->lat, ac->lon, ac->track_deg,
                            ac->gs_kts, &t_s, &cpa) && cpa < 25.0 && t_s < 30 * 60;
        snprintf(buf, sizeof(buf), pass ? L()->look_short_fmt : L()->look_fmt,
                 lang_compass((int)ac->dir_deg), (int)geo_elevation_deg(km, ac->alt_baro_ft));
        if (pass) {
            char c[64];
            snprintf(c, sizeof(c), L()->cpa_fmt, (int)(t_s / 60), units_dist(cpa),
                     units_dist_unit());
            strlcat(buf, " \xC2\xB7 ", sizeof(buf));
            strlcat(buf, c, sizeof(buf));
        }
    }
    if (sf->trk >= TRK_LOST) {
        trk_seen(buf, sizeof(buf));
        buf[0] = (char)toupper((unsigned char)buf[0]);
        if (here && rt != NULL && !ac->on_ground) {
            strlcat(buf, ", position estimated", sizeof(buf));
        }
    }
    set_text(s_look, buf);

    /* registration, squawk, class, landing */
    const char *cc = reg_country(ac->reg);
    const lv_img_dsc_t *fl = ac->reg[0] && cc != NULL ? flags_get(cc) : NULL;
    if (fl != NULL) {
        lv_img_set_src(s_flag, fl);
        lv_obj_set_x(s_extra, flags_width(fl) * 12 / 20 + 5);
        lv_obj_set_width(s_extra, DET_W - flags_width(fl) * 12 / 20 - 5);
    } else {
        lv_obj_set_x(s_extra, 0);
        lv_obj_set_width(s_extra, DET_W);
    }
    show(s_flag, fl != NULL);
    strlcpy(buf, ac->reg, sizeof(buf));
#define ADD(...) do { char t_[80]; snprintf(t_, sizeof(t_), __VA_ARGS__);           \
                      if (buf[0]) strlcat(buf, " \xC2\xB7 ", sizeof(buf));          \
                      strlcat(buf, t_, sizeof(buf)); } while (0)
    char apt[8];
    int mins;
    if (ac->has_pos && runways_approach(ac->lat, ac->lon, ac->track_deg, ac->alt_baro_ft,
                                        ac->baro_rate_fpm, ac->gs_kts, apt, sizeof(apt), &mins)) {
        airport_t ai;
        ADD(L()->apr_fmt, airports_lookup(apt, &ai) && ai.city[0] ? ai.city : apt, mins);
    }
    if (ac->squawk[0]) {
        ADD("Squawk %s", ac->squawk);
    }
    flight_class_t fc = flight_class(ac);
    if (fc != FCLS_LINER) {
        ADD("%s", L()->cls_names[fc]);
    }
#undef ADD
    set_text(s_extra, buf);
}

static void render_list(void)
{
    char buf[48], a[24];
    for (int i = 0; i < MAX_SHOWN; i++) {
        row_t *r = &s_rows[i];
        if (i >= s_shown_count) {
            show(r->box, false);
            continue;
        }
        const shown_flight_t *sf = &s_shown[i];
        const aircraft_t *ac = &sf->ac;
        const route_info_t *rt = route_of(sf);
        bool sel = i == s_selected;
        lv_color_t bg = sel ? COL_ROW_SEL : COL_ROW;
        if (lv_obj_get_style_bg_color(r->box, 0).full != bg.full) {
            lv_obj_set_style_bg_color(r->box, bg, 0);
            lv_color_t c = sel ? COL_TEXT : COL_DIM;
            lv_obj_set_style_text_color(r->dist, c, 0);
            lv_obj_set_style_text_color(r->alt, c, 0);
        }
        set_text(r->cs, shown_name(sf, buf, sizeof(buf)));
        lv_color_t cc = ac->military ? COL_WARN : COL_TEXT;
        if (lv_obj_get_style_text_color(r->cs, 0).full != cc.full) {
            lv_obj_set_style_text_color(r->cs, cc, 0);
        }
        double far = units_dist(ac->dist_nm >= 0 ? ac->dist_nm * 1.852 : 0.0);
        snprintf(buf, sizeof(buf), far < 100 ? "%.1f %s" : "%.0f %s", far, units_dist_unit());
        set_text(r->dist, sf->trk == TRK_UNSEEN ? "" : buf);
        snprintf(buf, sizeof(buf), "%s%s",
                 ac->on_ground ? L()->ground : units_alt(ac->alt_baro_ft, a, sizeof(a)),
                 ac->on_ground ? "" : ac->baro_rate_fpm > 250 ? " " LV_SYMBOL_UP
                                    : ac->baro_rate_fpm < -250 ? " " LV_SYMBOL_DOWN : "");
        if (sf->trk >= TRK_LOST) {
            trk_seen(buf, sizeof(buf));
            if (s_trk.ever && strncmp(buf, "last ", 5) == 0) {
                memmove(buf, buf + 5, strlen(buf + 5) + 1);    /* the row is narrow */
            }
        }
        set_text(r->alt, buf);
        if (sf->trk == TRK_UNSEEN) {
            set_text(r->route, "");
        } else if (rt != NULL) {
            snprintf(buf, sizeof(buf), "%s-%s", apt_code(&rt->origin), apt_code(&rt->destination));
            set_text(r->route, buf);
        } else {
            set_text(r->route, ac->type_icao);
        }
        char code[4];
        const lv_img_dsc_t *logo = airline_code(sf, code) ? logos_get(code) : NULL;
        if (logo != NULL) {
            if (lv_img_get_src(r->logo) != logo) {
                lv_img_set_src(r->logo, logo);
            }
        }
        show(r->logo, logo != NULL);
        show(r->box, true);
    }
}

static void render_wide(void)
{
    const shown_flight_t *sf = selected();
    show(s_w_card, sf != NULL && !s_amb);
    show(s_w_btns, !s_amb);
    show(s_wide->range, !s_amb);
    if (sf == NULL) {
        scope_render(s_wide);
        return;
    }
    const route_info_t *rt = route_of(sf);
    char buf[128], a[24], b[24];
    char name[24];
    snprintf(buf, sizeof(buf), "%s  %s", shown_name(sf, name, sizeof(name)), sf->ac.type_icao);
    set_text(s_w_title, buf);
    size_t n = 0;
    buf[0] = '\0';
    if (rt != NULL) {
        n = snprintf(buf, sizeof(buf), "%s " LV_SYMBOL_RIGHT " %s\n", apt_code(&rt->origin),
                     apt_code(&rt->destination));
    }
    snprintf(buf + n, sizeof(buf) - n, "%s \xC2\xB7 %s",
             sf->ac.on_ground ? L()->ground : units_alt(sf->ac.alt_baro_ft, a, sizeof(a)),
             units_speed(sf->ac.gs_kts, b, sizeof(b)));
    if (sf->trk >= TRK_LOST) {
        trk_seen(buf + n, sizeof(buf) - n);
    }
    set_text(s_w_info, buf);
    lv_obj_update_layout(s_w_card);    /* callsigns keep clear of it */
    scope_render(s_wide);
}

static void render_stats(void)
{
    char buf[256];
    snprintf(buf, sizeof(buf), "%d", s_stats.unique);
    set_text(s_sv_val[0], buf);
    set_text(s_sv_val[1], units_alt(s_stats.max_alt_ft, buf, sizeof(buf)));
    set_text(s_sv_val[2], units_speed(s_stats.max_gs_kt, buf, sizeof(buf)));
    snprintf(buf, sizeof(buf), "%.0f %s", units_dist(s_stats.max_dist_km), units_dist_unit());
    set_text(s_sv_val[3], buf);

    int maxv = 1;
    for (int i = 0; i < 24; i++) {
        maxv = LV_MAX(maxv, s_stats.hours[i]);
    }
    lv_chart_set_range(s_sv_chart, LV_CHART_AXIS_PRIMARY_Y, 0, maxv);
    for (int i = 0; i < 24; i++) {
        lv_chart_set_value_by_id(s_sv_chart, s_sv_ser, i, s_stats.hours[i]);
    }
    for (int i = 0; i < 6; i++) {
        buf[0] = '\0';
        if (i < s_stats.top_n) {
            const char *name = airlines_get_cached(s_stats.top[i].code);
            snprintf(buf, sizeof(buf), "%d  %s", s_stats.top[i].n,
                     name != NULL && name[0] ? name : s_stats.top[i].code);
        }
        set_text(s_sv_top[i], buf);
    }
    /* METAR, or the multi-day summary while there is none */
    if (metar_get()[0] == '\0') {
        dailystats_summary(buf, sizeof(buf), L()->avg_word, L()->best_word);
    } else if (settings_get()->metar_decoded) {
        metar_decoded(buf, sizeof(buf));
    } else {
        strlcpy(buf, metar_get(), sizeof(buf));
        char *rmk = strstr(buf, " RMK");
        if (rmk != NULL) {
            *rmk = '\0';
        }
    }
    set_text(s_sv_line, buf);
}

/* the saved flights, six to a page */
static struct {
    lv_obj_t *box, *id, *route, *when;
    uint16_t uid;
} s_fl[TRIPS_MAX];
static lv_obj_t *s_flights_v, *s_fl_none;

static void render_flights(void)
{
    trip_t t[TRIPS_MAX];
    char buf[32];
    int n = trips_list(t);
    const settings_t *c = settings_get();
    show(s_fl_none, n == 0);
    for (int i = 0; i < TRIPS_MAX; i++) {
        show(s_fl[i].box, i < n);
        if (i >= n) {
            continue;
        }
        bool on = c->track_on && strcasecmp(c->track_id, t[i].id) == 0;
        s_fl[i].uid = t[i].uid;
        snprintf(buf, sizeof(buf), "%s%s", on ? LV_SYMBOL_EYE_OPEN " " : "", t[i].id);
        set_text(s_fl[i].id, buf);
        snprintf(buf, sizeof(buf), "%s%s%s", t[i].from, t[i].from[0] ? "-" : "", t[i].to);
        set_text(s_fl[i].route, buf);
        trips_when(&t[i], buf, sizeof(buf));
        set_text(s_fl[i].when, buf);
        lv_obj_set_style_bg_color(s_fl[i].box, on ? COL_ROW_SEL : COL_ROW, 0);
    }
}

/* only what is on screen; views re-render when they are shown */
static void render_all(void)
{
    if (s_view == VIEW_RADAR) {
        render_wide();
    } else if (s_view == VIEW_STATS) {
        render_stats();
    } else if (s_view == VIEW_FLIGHTS) {
        render_flights();
    } else {
        scope_render(s_small);
        render_detail();
        render_list();
    }
}

/* ---------- selection, views ---------- */

static void select_idx(int i, bool scroll)
{
    if (i < 0 || i >= s_shown_count) {
        return;
    }
    s_selected = i;
    strlcpy(s_sel_hex, s_shown[i].ac.hex, sizeof(s_sel_hex));
    render_all();
    if (scroll) {
        lv_obj_scroll_to_view(s_rows[i].box, LV_ANIM_OFF);
    }
}

static bool view_exists(int v)
{
    return v == VIEW_DETAIL || v == VIEW_RADAR || v == VIEW_STATS || v == VIEW_FLIGHTS;
}

static int view_step(int from, int dir)
{
    uint8_t m = settings_get()->view_mask & 0x1F;
    for (int i = 1; i < VIEW_COUNT; i++) {
        int v = ((from + dir * i) % VIEW_COUNT + VIEW_COUNT) % VIEW_COUNT;
        if (view_exists(v) && (m == 0 || v == VIEW_FLIGHTS || (m & (1u << v)))) {
            return v;
        }
    }
    return from;
}

static void apply_view(int v)
{
    s_view = view_exists(v) ? v : VIEW_DETAIL;
    show(s_dash, s_view == VIEW_DETAIL);
    show(s_wide->root, s_view == VIEW_RADAR);
    show(s_stats_v, s_view == VIEW_STATS);
    show(s_flights_v, s_view == VIEW_FLIGHTS);
    render_all();
}

static void open_route_map(void)
{
    const shown_flight_t *sf = selected();
    if (sf != NULL) {
        char note[32] = "";
        ui_map_set_note(sf->trk >= TRK_LOST ? trk_seen(note, sizeof(note)) : "");
        ui_map_open(&sf->ac, route_of(sf));
    }
}

/* the nearest aircraft in the list, which the tracked one may precede */
static int nearest_idx(void)
{
    return s_shown_count > 1 && s_shown[0].trk ? 1 : 0;
}

void ui_set_view(int mode)
{
    if (s_amb) {
        amb_close();
    }
    const shown_flight_t *sf = selected();
    if (mode == VIEW_MAP || mode == 5) {
        open_route_map();
    } else if (mode == 6) {
        if (sf != NULL && sf->trk != TRK_UNSEEN) {
            ui_photo_open(sf->ac.hex, sf->ac.callsign);
        }
    } else {
        apply_view(mode == 4 ? VIEW_RADAR : mode);   /* no retro scope here */
    }
}

/* Ships have no list on this layout; the web panel still shows them */
void ui_set_list_mode(int mode)
{
    (void)mode;
}

/* ---------- screensaver, night, wake ---------- */

static void amb_apply(bool on)
{
    s_amb = on;
    lv_obj_set_style_text_font(s_w_clock, on ? &lv_font_montserrat_32 : &lv_font_montserrat_16, 0);
    lv_obj_align(s_w_clock, LV_ALIGN_TOP_RIGHT, -8, 4);
    lv_obj_align(s_w_wx, LV_ALIGN_TOP_RIGHT, -8, on ? 42 : 24);
}

static void amb_show(void)
{
    if (s_amb || ui_settings_is_open()) {
        return;
    }
    ui_map_close();
    s_amb_prev = s_view;
    amb_apply(true);
    apply_view(VIEW_RADAR);
}

static void amb_close(void)
{
    if (s_amb) {
        amb_apply(false);
        apply_view(s_amb_prev);
    }
}

void ui_ambient_dismiss(void)
{
    amb_close();
}

/* catches the tap that wakes a dark screen, so it does nothing else */
static void shield_show(bool on)
{
    show(s_shield, on);
    if (on) {
        lv_obj_move_foreground(s_shield);
    }
}

static void screen_off(bool forced)
{
    waveshare_rgb_lcd_bl_off();
    s_bl_off = true;
    s_bl_forced = forced;
    shield_show(true);
}

static void screen_on(void)
{
    if (s_bl_off) {
        bl_restore();
    }
    s_bl_forced = false;
    s_wake_asleep = false;
    shield_show(false);
}

static void shield_cb(lv_event_t *e)
{
    (void)e;
    screen_on();
}

static bool in_window(int m, int a, int b)
{
    return a <= b ? (m >= a && m < b) : (m >= a || m < b);
}

static void idle_timer_cb(lv_timer_t *t)
{
    (void)t;
    const settings_t *c = settings_get();
    if (c->wake_display) {
        return;   /* wake_eval owns the screen */
    }
    uint32_t idle = lv_disp_get_inactive_time(NULL);
    time_t now = time(NULL);
    struct tm tm;
    bool clock_ok = home_localtime(now, &tm);
    int m = clock_ok ? tm.tm_hour * 60 + tm.tm_min : 0;

    bool amb_ok = !(c->track_on && c->track_id[0]);
    if (amb_ok && c->amb_sched && clock_ok && c->amb_from_min != c->amb_to_min) {
        amb_ok = in_window(m, c->amb_from_min, c->amb_to_min);
    }
    if (!s_amb && amb_ok && c->ambient_idle_min > 0 &&
        idle > (uint32_t)c->ambient_idle_min * 60000U) {
        amb_show();
    } else if (s_amb && !amb_ok && !s_bl_off) {
        amb_close();
    }

    bool night = false;
    if (c->night_enabled && clock_ok) {
        int a = c->night_start_min, b = c->night_end_min, rise, set;
        if (c->night_auto && s_home_ok &&
            geo_sun_times(s_home_lat, s_home_lon, (long long)now,
                          tz_home_known() ? tz_home_offset() : 0, &rise, &set)) {
            a = set;
            b = rise;
        }
        night = in_window(m, a, b);
    }
    if (night && !s_bl_off && !ui_settings_is_open() &&
        idle > (uint32_t)(c->ambient_idle_min + 5) * 60000U) {
        screen_off(false);
    } else if (!night && s_bl_off && !s_bl_forced) {
        screen_on();
    }
}

/* Wake-up display mode: dark until a plane enters wake_radius_nm */
static void wake_eval(bool from_poll)
{
    const settings_t *c = settings_get();
    if (!c->wake_display) {
        if (s_wake_asleep && !s_bl_forced) {
            screen_on();
        }
        s_wake_in_rad = false;
        return;
    }
    int rad = c->wake_radius_nm >= 1 ? c->wake_radius_nm : 5;
    uint32_t idle = lv_disp_get_inactive_time(NULL);
    int near = nearest_idx();
    s_wake_in_rad = s_shown_count > 0 && s_shown[near].ac.dist_nm >= 0 &&
                    s_shown[near].ac.dist_nm <= rad;
    if (s_wake_in_rad) {
        s_wake_last_ms = now_ms();
        if (s_bl_off || (from_poll && idle >= 30000 && !ui_settings_is_open())) {
            select_idx(near, true);
        }
        if (s_bl_off) {
            screen_on();
        }
    } else if (!s_bl_off && !ui_settings_is_open() && idle >= 30000 &&
               (s_wake_last_ms == 0 || now_ms() - s_wake_last_ms > 18000)) {
        screen_off(false);
        s_wake_asleep = true;
    }
}

bool ui_screen_dark(void)
{
    return s_bl_off;
}

void ui_apply_brightness(void)
{
    const settings_t *c = settings_get();
    if (c->brightness_ctl && c->brightness < 100) {
        waveshare_rgb_lcd_bl_pct(c->brightness);
    }
}

/* ---------- timers ---------- */

static void second_timer_cb(lv_timer_t *t)
{
    (void)t;
    struct tm tm;
    if (home_localtime(time(NULL), &tm)) {
        char hm[12];
        clock_fmt(hm, sizeof(hm), tm.tm_hour, tm.tm_min);
        set_text(s_clock, hm);
        set_text(s_w_clock, hm);
    }
    wake_eval(false);
    /* logos arrive from the network after the row was drawn */
    static uint32_t gen;
    if (logos_generation() != gen && s_view == VIEW_DETAIL) {
        gen = logos_generation();
        render_detail();
        render_list();
    }
}

static void cycle_timer_cb(lv_timer_t *t)
{
    (void)t;
    const settings_t *c = settings_get();
    if (s_shown_count == 0 || s_trk.id[0] || c->follow_mode || c->pin_nearest || s_view == VIEW_STATS ||
        s_view == VIEW_FLIGHTS ||
        (c->wake_display && s_wake_in_rad) || ui_map_hex() != NULL || ui_settings_is_open() ||
        lv_disp_get_inactive_time(NULL) < CYCLE_HOLD_MS) {
        return;
    }
    select_idx((s_selected + 1) % s_shown_count, true);
}

/* Dead-reckon between polls; the drawn position closes in on the predicted
 * one, so a new fix never makes a plane jump. */
static void motion_timer_cb(lv_timer_t *t)
{
    (void)t;
    if (s_tg_count == 0 || s_bl_off || !settings_get()->smooth_motion) {
        return;
    }
    const char *map_hex = ui_map_hex();
    bool draw = s_view != VIEW_STATS && s_view != VIEW_FLIGHTS && map_hex == NULL && !ui_settings_is_open();
    scope_t *s = s_view == VIEW_RADAR ? s_wide : s_small;
    int64_t now = now_ms();
    for (int i = 0; i < s_tg_count; i++) {
        target_t *g = &s_tg[i];
        double lat = g->lat, lon = g->lon;
        if (!g->ground && g->gs_kts > 20) {
            float dt = LV_CLAMP(0.0f, (now - g->t0_ms) / 1000.0f, MOTION_COAST_S);
            double deg = g->gs_kts * dt / 3600.0 / 60.0;
            double trk = g->track * M_PI / 180.0;
            lat += deg * cos(trk);
            lon += deg * sin(trk) / LV_MAX(0.05, cos(lat * M_PI / 180.0));
        }
        g->disp_lat += (lat - g->disp_lat) * 0.12;
        g->disp_lon += (lon - g->disp_lon) * 0.12;
        if (draw && s_home_ok) {
            scope_place_plane(s, i, strcmp(g->hex, s_sel_hex) == 0);
        }
        if (map_hex != NULL && strcmp(g->hex, map_hex) == 0) {
            ui_map_set_pos(g->disp_lat, g->disp_lon, g->track);
        }
    }
}

/* ---------- input ---------- */

static void step_view(int dir)
{
    apply_view(view_step(s_view, dir));
}

static void gesture_cb(lv_event_t *e)
{
    (void)e;
    lv_dir_t d = lv_indev_get_gesture_dir(lv_indev_get_act());
    if (d != LV_DIR_LEFT && d != LV_DIR_RIGHT) {
        return;
    }
    lv_indev_wait_release(lv_indev_get_act());   /* no click on lift */
    if (s_amb) {
        amb_close();
    } else {
        step_view(d == LV_DIR_LEFT ? 1 : -1);
    }
}

static void small_click_cb(lv_event_t *e)
{
    (void)e;
    apply_view(VIEW_RADAR);
}

static int wide_plane_under_finger(void);

static void wide_click_cb(lv_event_t *e)
{
    (void)e;
    if (s_amb) {
        amb_close();
        return;
    }
    int best = wide_plane_under_finger();
    if (best >= 0) {
        select_idx(best, true);
    } else {
        apply_view(VIEW_DETAIL);
    }
}

static int wide_plane_under_finger(void)
{
    lv_point_t p;
    lv_indev_get_point(lv_indev_get_act(), &p);
    int best = -1;
    float bd = 26 * 26;
    for (int i = 0; i < s_shown_count; i++) {
        for (int j = 0; j < s_tg_count; j++) {
            if (strcmp(s_shown[i].ac.hex, s_tg[j].hex) != 0) {
                continue;
            }
            float x = s_wide->sx[j], y = s_wide->sy[j];
            float d = (x - p.x) * (x - p.x) + (y - p.y) * (y - p.y);
            if (d < bd) {
                bd = d;
                best = i;
            }
        }
    }
    return best;
}

static void press_cb(lv_event_t *e)
{
    (void)e;
    lv_indev_get_point(lv_indev_get_act(), &s_press);
}

/* Holding a flight tracks it. It never stops or changes tracking: a finger
 * resting on the glass must not lose the flight. */
static void hold_cb(lv_event_t *e)
{
    int i = (int)(intptr_t)lv_event_get_user_data(e);     /* a row, or HOLD_* */
    lv_point_t p;
    lv_indev_get_point(lv_indev_get_act(), &p);
    if (s_trk.id[0] || s_amb || LV_ABS(p.x - s_press.x) > 12 || LV_ABS(p.y - s_press.y) > 12) {
        return;
    }
    i = i == HOLD_DETAIL ? s_selected : i == HOLD_MAP ? wide_plane_under_finger() : i;
    if (i < 0 || i >= s_shown_count) {
        return;
    }
    const aircraft_t *ac = &s_shown[i].ac;
    const char *id = ac->callsign[0] ? ac->callsign : ac->hex;
    for (const char *q = id; *q; q++) {
        if (!isalnum((unsigned char)*q)) {
            id = ac->hex;         /* it goes into a URL */
            break;
        }
    }
    lv_indev_wait_release(lv_indev_get_act());   /* no click on lift */
    settings_t *c = settings_get();
    strlcpy(c->track_id, id, sizeof(c->track_id));
    c->track_on = true;
    settings_save();
    ui_set_tracked(id, ac);
    s_shown[i].trk = TRK_LIVE;    /* first in the list from the next poll */
    for (int j = 0; j < s_tg_count; j++) {
        s_tg[j].trk = strcmp(s_tg[j].hex, ac->hex) == 0;
    }
    select_idx(i, true);
    char t[32];
    snprintf(t, sizeof(t), LV_SYMBOL_EYE_OPEN " Tracking %s", id);
    ui_toast(t);
}

static void hold_events(lv_obj_t *o, int what)
{
    lv_obj_add_event_cb(o, press_cb, LV_EVENT_PRESSED, NULL);
    lv_obj_add_event_cb(o, hold_cb, LV_EVENT_LONG_PRESSED, (void *)(intptr_t)what);
}

static void zoom_by(double f)
{
    double z = LV_CLAMP(0.18, s_wide->zoom * f, 3.4);
    s_wide->zoom = z > 0.95 && z < 1.06 ? 1.0 : z;
    s_small->zoom = s_wide->zoom;
    render_all();
}

static void zoom_cb(lv_event_t *e)
{
    zoom_by(lv_event_get_user_data(e) != NULL ? 1.0 / 1.5 : 1.5);
}

static void detail_click_cb(lv_event_t *e)
{
    (void)e;
    open_route_map();
}

static void logo_click_cb(lv_event_t *e)
{
    (void)e;
    const shown_flight_t *sf = selected();
    if (sf != NULL && sf->trk != TRK_UNSEEN) {
        ui_photo_open(sf->ac.hex, sf->ac.callsign);
    }
}

static void row_click_cb(lv_event_t *e)
{
    select_idx((int)(intptr_t)lv_event_get_user_data(e), false);
}

static void gear_cb(lv_event_t *e)
{
    (void)e;
    ui_settings_open();
}

bool ui_input_action(const char *a)
{
    bool darken = strcmp(a, "screen_off") == 0 || (strcmp(a, "screen_toggle") == 0 && !s_bl_off);
    if (!darken && strcmp(a, "screensaver") != 0) {
        lv_disp_trig_activity(NULL);
    }
    if (darken) {
        screen_off(true);
    } else if (strcmp(a, "screen_on") == 0 || strcmp(a, "screen_toggle") == 0) {
        screen_on();
    } else if (strcmp(a, "wake") == 0) {
        screen_on();
        amb_close();
    } else if (strcmp(a, "screensaver") == 0) {
        amb_show();
    } else if (strcmp(a, "next_view") == 0 || strcmp(a, "prev_view") == 0) {
        /* like a tap: the first press only wakes a dark or idle screen */
        if (s_bl_off) {
            screen_on();
        } else if (s_amb) {
            amb_close();
        } else {
            step_view(a[0] == 'n' ? 1 : -1);
        }
    } else if (strcmp(a, "next_ac") == 0 || strcmp(a, "prev_ac") == 0) {
        if (s_shown_count > 0) {
            int d = a[0] == 'n' ? 1 : s_shown_count - 1;
            select_idx((LV_MAX(s_selected, 0) + d) % s_shown_count, true);
        }
    } else if (strcmp(a, "zoom_in") == 0) {
        zoom_by(1.0 / 1.5);
    } else if (strcmp(a, "zoom_out") == 0) {
        zoom_by(1.5);
    } else {
        /* list_*: known names without a function on this layout */
        return strncmp(a, "list_", 5) == 0;
    }
    return true;
}

/* ---------- construction ---------- */

static void view_root(lv_obj_t *o)
{
    /* gestures go to the first object that does not bubble them */
    lv_obj_clear_flag(o, LV_OBJ_FLAG_GESTURE_BUBBLE);
    lv_obj_add_event_cb(o, gesture_cb, LV_EVENT_GESTURE, NULL);
}

static void build_detail(void)
{
    s_empty = box(s_dash, DET_X, 0, DET_W, SCR_H);
    s_empty_lbl = label(s_empty, &font_pl_14, COL_DIM, 0, 0);
    lv_obj_set_width(s_empty_lbl, DET_W - 16);
    lv_obj_set_style_text_align(s_empty_lbl, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_text(s_empty_lbl, L()->waiting_aircraft);
    lv_obj_center(s_empty_lbl);

    lv_obj_t *d = s_detail = box(s_dash, DET_X, 0, DET_W, SCR_H);
    lv_obj_add_event_cb(d, detail_click_cb, LV_EVENT_CLICKED, NULL);
    hold_events(d, HOLD_DETAIL);

    s_badge = box(d, 0, 4, 40, 40);
    lv_obj_set_style_bg_color(s_badge, COL_ROW, 0);
    lv_obj_set_style_bg_opa(s_badge, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(s_badge, 6, 0);
    lv_obj_add_event_cb(s_badge, logo_click_cb, LV_EVENT_CLICKED, NULL);
    s_badge_lbl = label(s_badge, &font_pl_14, COL_ACCENT, 0, 0);
    lv_obj_center(s_badge_lbl);
    s_logo = lv_img_create(d);
    lv_img_set_pivot(s_logo, 0, 0);
    lv_img_set_zoom(s_logo, 256 * 40 / 90);
    lv_img_set_size_mode(s_logo, LV_IMG_SIZE_MODE_REAL);
    lv_obj_set_pos(s_logo, 0, 4);
    lv_obj_add_flag(s_logo, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(s_logo, logo_click_cb, LV_EVENT_CLICKED, NULL);

    s_cs = label(d, &lv_font_montserrat_24, COL_TEXT, 48, 1);
    s_type = label_w(d, &lv_font_montserrat_16, COL_ACCENT, DET_W - 60, 6, 60, LV_TEXT_ALIGN_RIGHT);
    s_sub = label_w(d, &font_pl_12, COL_DIM, 48, 29, DET_W - 48, LV_TEXT_ALIGN_LEFT);

    s_ocode = label(d, &lv_font_montserrat_24, COL_TEXT, 0, 49);
    s_dcode = label_w(d, &lv_font_montserrat_24, COL_TEXT, DET_W - 76, 49, 76, LV_TEXT_ALIGN_RIGHT);
    s_bar = lv_bar_create(d);
    lv_obj_set_size(s_bar, DET_W - 160, 6);
    lv_obj_set_pos(s_bar, 80, 60);
    lv_bar_set_range(s_bar, 0, 100);
    lv_obj_set_style_bg_color(s_bar, COL_ROW, LV_PART_MAIN);
    lv_obj_set_style_bg_opa(s_bar, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_bar, COL_ACCENT, LV_PART_INDICATOR);
    s_ocity = label_w(d, &font_pl_12, COL_DIM, 0, 76, DET_W / 2 - 4, LV_TEXT_ALIGN_LEFT);
    s_dcity = label_w(d, &font_pl_12, COL_DIM, DET_W / 2 + 4, 76, DET_W / 2 - 4, LV_TEXT_ALIGN_RIGHT);
    s_prog = label_w(d, &font_pl_12, COL_TEXT, 0, 92, DET_W, LV_TEXT_ALIGN_CENTER);

    const char *names[4] = { L()->st_alt, L()->st_speed, L()->st_vrate, L()->st_dist };
    static const int tx[4] = { 0, 64, 130, 208 }, tw[4] = { 62, 64, 76, 56 };
    for (int i = 0; i < 4; i++) {
        lv_obj_t *t = box(d, tx[i], 111, tw[i], 34);
        lv_obj_set_style_bg_color(t, COL_ROW, 0);
        lv_obj_set_style_bg_opa(t, LV_OPA_COVER, 0);
        lv_obj_set_style_radius(t, 5, 0);
        lv_obj_clear_flag(t, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_t *n = label_w(t, &font_pl_10, COL_DIM, 2, 3, tw[i] - 4, LV_TEXT_ALIGN_CENTER);
        lv_label_set_text(n, names[i]);
        s_val[i] = label_w(t, &font_pl_12, COL_TEXT, 1, 16, tw[i] - 2, LV_TEXT_ALIGN_CENTER);
    }
    s_look = label_w(d, &font_pl_12, COL_ACCENT, 0, 148, DET_W, LV_TEXT_ALIGN_LEFT);
    s_flag = lv_img_create(d);
    lv_img_set_pivot(s_flag, 0, 0);
    lv_img_set_zoom(s_flag, 256 * 12 / 20);
    lv_img_set_size_mode(s_flag, LV_IMG_SIZE_MODE_REAL);
    lv_obj_set_pos(s_flag, 0, 165);
    s_extra = label_w(d, &font_pl_12, COL_DIM, 0, 163, DET_W, LV_TEXT_ALIGN_LEFT);
}

static void build_right(void)
{
    lv_obj_t *r = box(s_dash, RIGHT_X, 0, RIGHT_W, SCR_H);
    s_clock = label(r, &lv_font_montserrat_16, COL_TEXT, 0, 3);
    s_wx = label_w(r, &font_pl_12, COL_DIM, 66, 6, RIGHT_W - 66 - 38, LV_TEXT_ALIGN_LEFT);
    s_status = label_w(r, &font_pl_10, COL_DIM, 0, 24, RIGHT_W - 38, LV_TEXT_ALIGN_LEFT);

    lv_obj_t *g = box(r, RIGHT_W - 36, 0, 36, HEAD_H - 2);
    lv_obj_add_event_cb(g, gear_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_set_ext_click_area(g, 4);
    s_gear = label(g, &font_pl_20, COL_TEXT, 0, 0);
    lv_label_set_text(s_gear, LV_SYMBOL_SETTINGS);
    lv_obj_center(s_gear);

    s_list = box(r, 0, HEAD_H, RIGHT_W, SCR_H - HEAD_H);
    lv_obj_add_flag(s_list, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_scroll_dir(s_list, LV_DIR_VER);
    lv_obj_set_scrollbar_mode(s_list, LV_SCROLLBAR_MODE_OFF);
    for (int i = 0; i < MAX_SHOWN; i++) {
        row_t *w = &s_rows[i];
        w->box = box(s_list, 0, i * (ROW_H + 2), RIGHT_W - 4, ROW_H);
        lv_obj_set_style_bg_color(w->box, COL_ROW, 0);
        lv_obj_set_style_bg_opa(w->box, LV_OPA_COVER, 0);
        lv_obj_set_style_radius(w->box, 5, 0);
        lv_obj_add_flag(w->box, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_event_cb(w->box, row_click_cb, LV_EVENT_CLICKED, (void *)(intptr_t)i);
        hold_events(w->box, i);
        w->logo = lv_img_create(w->box);
        lv_img_set_pivot(w->logo, 0, 0);
        lv_img_set_zoom(w->logo, 256 * 27 / 90);
        lv_img_set_size_mode(w->logo, LV_IMG_SIZE_MODE_REAL);
        lv_obj_set_pos(w->logo, 3, 3);
        w->cs = label(w->box, &font_pl_14, COL_TEXT, 34, 1);
        w->dist = label_w(w->box, &font_pl_10, COL_DIM, 116, 4, 57, LV_TEXT_ALIGN_RIGHT);
        w->alt = label(w->box, &font_pl_10, COL_DIM, 34, 18);
        w->route = label_w(w->box, &font_pl_10, COL_ACCENT, 106, 18, 67, LV_TEXT_ALIGN_RIGHT);
    }
}

static lv_obj_t *pill(lv_obj_t *l)
{
    lv_obj_set_style_bg_color(l, COL_BG, 0);
    lv_obj_set_style_bg_opa(l, LV_OPA_70, 0);
    lv_obj_set_style_radius(l, 4, 0);
    lv_obj_set_style_pad_hor(l, 5, 0);
    lv_obj_set_style_pad_ver(l, 1, 0);
    return l;
}

static void build_wide(lv_obj_t *scr)
{
    s_wide = scope_create(scr, SCR_W, SCR_H, true, 0.8f, wide_job);
    lv_obj_t *r = s_wide->root;
    view_root(r);
    lv_obj_add_event_cb(r, wide_click_cb, LV_EVENT_CLICKED, NULL);
    hold_events(r, HOLD_MAP);
    pill(s_wide->range);

    s_w_clock = pill(label(r, &lv_font_montserrat_16, COL_TEXT, 0, 0));
    s_w_wx = pill(label(r, &font_pl_12, COL_TEXT, 0, 0));
    amb_apply(false);

    s_w_card = box(r, 6, 0, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_align(s_w_card, LV_ALIGN_BOTTOM_LEFT, 6, -6);
    lv_obj_set_style_bg_color(s_w_card, COL_BG, 0);
    lv_obj_set_style_bg_opa(s_w_card, LV_OPA_80, 0);
    lv_obj_set_style_radius(s_w_card, 6, 0);
    lv_obj_set_style_pad_all(s_w_card, 6, 0);
    lv_obj_add_event_cb(s_w_card, detail_click_cb, LV_EVENT_CLICKED, NULL);
    s_w_title = label(s_w_card, &font_pl_16, COL_TEXT, 0, 0);
    s_w_info = label(s_w_card, &font_pl_12, COL_DIM, 0, 20);

    s_w_btns = box(r, SCR_W - 48, SCR_H - 100, 44, 82);
    lv_obj_clear_flag(s_w_btns, LV_OBJ_FLAG_CLICKABLE);
    for (int i = 0; i < 2; i++) {
        lv_obj_t *b = box(s_w_btns, 0, i * 42, 44, 40);
        lv_obj_set_style_bg_color(b, COL_ACCENT, 0);
        lv_obj_set_style_bg_opa(b, LV_OPA_80, 0);
        lv_obj_set_style_radius(b, 8, 0);
        lv_obj_add_event_cb(b, zoom_cb, LV_EVENT_CLICKED, (void *)(intptr_t)(i == 0));
        lv_obj_t *l = label(b, &font_pl_16, COL_BG, 0, 0);
        lv_label_set_text(l, i == 0 ? LV_SYMBOL_PLUS : LV_SYMBOL_MINUS);
        lv_obj_center(l);
    }
    s_w_credit = label(r, &font_pl_10, lv_color_hex(0x9a9a9a), 0, 0);
    char cr[96];
    snprintf(cr, sizeof(cr), "%s%s", tilemap_source_credit(),
             settings_get()->rain_overlay ? " \xC2\xB7 \xC2\xA9 RainViewer" : "");
    lv_label_set_text(s_w_credit, cr);
    lv_obj_align(s_w_credit, LV_ALIGN_BOTTOM_RIGHT, -4, -2);
    lv_obj_add_flag(r, LV_OBJ_FLAG_HIDDEN);
}

static void flight_click_cb(lv_event_t *e)
{
    int i = (int)(intptr_t)lv_event_get_user_data(e);
    const settings_t *c = settings_get();
    char id[12], was[12], t[40];
    strlcpy(was, c->track_on ? c->track_id : "", sizeof(was));
    if (!trips_track(s_fl[i].uid, id, sizeof(id))) {
        return;
    }
    if (strcasecmp(was, id) == 0) {
        if (s_shown_count > 0) {
            select_idx(0, true);
        }
        apply_view(VIEW_DETAIL);      /* tracked already: show it */
        return;
    }
    render_flights();
    snprintf(t, sizeof(t), LV_SYMBOL_EYE_OPEN " Tracking %s", id);
    ui_toast(t);
}

static void build_flights(lv_obj_t *scr)
{
    lv_obj_t *r = s_flights_v = box(scr, 0, 0, SCR_W, SCR_H);
    view_root(r);
    lv_obj_add_flag(r, LV_OBJ_FLAG_HIDDEN);
    lv_label_set_text(label(r, &font_pl_12, COL_ACCENT, 8, 5), "SAVED FLIGHTS");
    for (int i = 0; i < TRIPS_MAX; i++) {
        lv_obj_t *b = s_fl[i].box = box(r, 6 + (i % 2) * 317, 24 + (i / 2) * 46, 311, 42);
        lv_obj_set_style_bg_opa(b, LV_OPA_COVER, 0);
        lv_obj_set_style_radius(b, 6, 0);
        lv_obj_add_event_cb(b, flight_click_cb, LV_EVENT_CLICKED, (void *)(intptr_t)i);
        s_fl[i].id = label_w(b, &font_pl_16, COL_TEXT, 10, 11, 122, LV_TEXT_ALIGN_LEFT);
        s_fl[i].route = label_w(b, &font_pl_14, COL_ACCENT, 134, 13, 68, LV_TEXT_ALIGN_LEFT);
        s_fl[i].when = label_w(b, &font_pl_12, COL_DIM, 200, 14, 102, LV_TEXT_ALIGN_RIGHT);
    }
    s_fl_none = label_w(r, &font_pl_14, COL_DIM, 0, 78, SCR_W, LV_TEXT_ALIGN_CENTER);
    lv_label_set_text(s_fl_none, "No saved flights yet");
    lv_label_set_text(label_w(r, &font_pl_12, COL_DIM, 8, 163, SCR_W - 16, LV_TEXT_ALIGN_LEFT),
                      "Tap a flight to track it. Add flights at http://esp32flight.local");
}

static void build_stats(lv_obj_t *scr)
{
    lv_obj_t *r = s_stats_v = box(scr, 0, 0, SCR_W, SCR_H);
    view_root(r);
    lv_obj_add_flag(r, LV_OBJ_FLAG_HIDDEN);
    const char *n[4] = { L()->st_unique, L()->st_highest, L()->st_fastest, L()->st_farthest };
    for (int i = 0; i < 4; i++) {
        lv_obj_t *t = box(r, 6 + (i % 2) * 102, 6 + (i / 2) * 74, 98, 70);
        lv_obj_set_style_bg_color(t, COL_ROW, 0);
        lv_obj_set_style_bg_opa(t, LV_OPA_COVER, 0);
        lv_obj_set_style_radius(t, 6, 0);
        lv_obj_clear_flag(t, LV_OBJ_FLAG_CLICKABLE);
        lv_label_set_text(label_w(t, &font_pl_10, COL_DIM, 4, 10, 90, LV_TEXT_ALIGN_CENTER), n[i]);
        s_sv_val[i] = label_w(t, &font_pl_16, COL_TEXT, 2, 32, 94, LV_TEXT_ALIGN_CENTER);
    }
    lv_label_set_text(label(r, &font_pl_12, COL_ACCENT, 222, 6), L()->st_hourly);
    s_sv_chart = lv_chart_create(r);
    lv_obj_set_pos(s_sv_chart, 222, 26);
    lv_obj_set_size(s_sv_chart, 224, 112);
    lv_chart_set_type(s_sv_chart, LV_CHART_TYPE_BAR);
    lv_chart_set_point_count(s_sv_chart, 24);
    lv_chart_set_div_line_count(s_sv_chart, 3, 0);
    lv_obj_set_style_pad_all(s_sv_chart, 4, 0);
    lv_obj_set_style_pad_column(s_sv_chart, 2, 0);
    lv_obj_set_style_radius(s_sv_chart, 6, 0);
    lv_obj_set_style_border_width(s_sv_chart, 0, 0);
    lv_obj_set_style_bg_color(s_sv_chart, COL_ROW, 0);
    lv_obj_set_style_line_color(s_sv_chart, COL_PANEL, 0);
    lv_obj_clear_flag(s_sv_chart, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    s_sv_ser = lv_chart_add_series(s_sv_chart, COL_ACCENT, LV_CHART_AXIS_PRIMARY_Y);
    static const int hrs[5] = { 0, 6, 12, 18, 23 };
    for (int i = 0; i < 5; i++) {
        char h[4];
        snprintf(h, sizeof(h), "%d", hrs[i]);
        lv_obj_t *l = label_w(r, &font_pl_10, COL_DIM, 226 + hrs[i] * 216 / 24 - 6, 140, 20,
                              LV_TEXT_ALIGN_CENTER);
        lv_label_set_text(l, h);
    }
    lv_label_set_text(label(r, &font_pl_12, COL_ACCENT, 460, 6), L()->st_top_airlines);
    for (int i = 0; i < 6; i++) {
        s_sv_top[i] = label_w(r, &font_pl_12, COL_TEXT, 460, 28 + i * 20, 172, LV_TEXT_ALIGN_LEFT);
    }
    s_sv_line = label_w(r, &font_pl_12, COL_DIM, 6, 160, SCR_W - 12, LV_TEXT_ALIGN_LEFT);
}

void ui_init(void)
{
    s_shown = heap_caps_calloc(MAX_SHOWN, sizeof(*s_shown), MALLOC_CAP_SPIRAM);
    s_tg = heap_caps_calloc(MAX_AIRCRAFT, sizeof(*s_tg), MALLOC_CAP_SPIRAM);
    assert(s_shown != NULL && s_tg != NULL);

    lv_obj_t *scr = lv_scr_act();
    lv_obj_set_style_bg_color(scr, COL_BG, 0);
    lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);

    s_dash = box(scr, 0, 0, SCR_W, SCR_H);
    view_root(s_dash);
    s_small = scope_create(s_dash, SCR_H, SCR_H, true, 0.62f, small_job);
    lv_obj_add_event_cb(s_small->root, small_click_cb, LV_EVENT_CLICKED, NULL);
    build_detail();
    build_right();
    build_wide(scr);
    build_stats(scr);
    build_flights(scr);

    s_shield = box(lv_layer_top(), 0, 0, SCR_W, SCR_H);
    lv_obj_add_flag(s_shield, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_event_cb(s_shield, shield_cb, LV_EVENT_CLICKED, NULL);

    lv_timer_create(second_timer_cb, 1000, NULL);
    lv_timer_create(cycle_timer_cb, CYCLE_MS, NULL);
    lv_timer_create(idle_timer_cb, 10000, NULL);
    lv_timer_create(motion_timer_cb, MOTION_TICK_MS, NULL);
    apply_view(VIEW_DETAIL);
}

/* ---------- data in ---------- */

void ui_set_home(double lat, double lon)
{
    s_home_lat = lat;
    s_home_lon = lon;
    s_home_ok = true;
    ESP_LOGI(TAG, "home set");
}

void ui_set_tracked(const char *id, const aircraft_t *ac)
{
    if (id == NULL || strcmp(id, s_trk.id) != 0) {
        memset(&s_trk, 0, sizeof(s_trk));
        if (id == NULL) {
            return;
        }
        strlcpy(s_trk.id, id, sizeof(s_trk.id));
    }
    s_trk.visible = ac != NULL;
    if (ac != NULL) {
        s_trk.ever = true;
        s_trk.ac = *ac;
        s_trk.seen = time(NULL);
        s_trk.seen_ms = now_ms();
    }
    const route_info_t *rt = s_trk.ever ? plausible_route(&s_trk.ac) : routes_get_cached(id);
    if (rt != NULL && rt->valid) {
        s_trk.route = *rt;
    }
}

/* The tracked flight now: as reported, or moved on along its route at its
 * last speed while nobody hears it. */
static void tracked_now(aircraft_t *ac)
{
    *ac = s_trk.ac;
    if (!s_trk.ever) {
        strlcpy(ac->callsign, s_trk.id, sizeof(ac->callsign));
        strlcpy(ac->hex, "?", sizeof(ac->hex));
        ac->dist_nm = -1;
        return;
    }
    const route_info_t *r = &s_trk.route;
    if (s_trk.visible || !r->valid || ac->on_ground) {
        return;
    }
    double total = geo_haversine_km(r->origin.lat, r->origin.lon, r->destination.lat, r->destination.lon);
    if (total < 1) {
        return;
    }
    double p = geo_progress(r->origin.lat, r->origin.lon, r->destination.lat, r->destination.lon,
                            ac->lat, ac->lon);
    p = LV_MIN(0.99, p + ac->gs_kts * 1.852 * ((now_ms() - s_trk.seen_ms) / 3.6e6) / total);
    geo_gc_point(r->origin.lat, r->origin.lon, r->destination.lat, r->destination.lon, p,
                 &ac->lat, &ac->lon);
    ac->track_deg = (float)geo_bearing_deg(ac->lat, ac->lon, r->destination.lat, r->destination.lon);
    ac->dist_nm = (float)(geo_haversine_km(s_home_lat, s_home_lon, ac->lat, ac->lon) / 1.852);
    ac->dir_deg = (float)geo_bearing_deg(s_home_lat, s_home_lon, ac->lat, ac->lon);
    ac->baro_rate_fpm = 0;
}

void ui_tracked_info(char *out, size_t n)
{
    char seen[32], alt[24], rt[16] = "";
    if (s_trk.route.valid) {
        snprintf(rt, sizeof(rt), " %s-%s", apt_code(&s_trk.route.origin), apt_code(&s_trk.route.destination));
    }
    trk_seen(seen, sizeof(seen));
    if (!s_trk.id[0] || strcmp(s_trk.id, settings_get()->track_id) != 0) {
        out[0] = '\0';            /* chosen a moment ago */
    } else if (!s_trk.ever) {
        snprintf(out, n, "%s%s: %s", s_trk.id, rt, seen);
    } else {
        snprintf(out, n, "%s%s: %s, %.0f %s %s, %s", s_trk.id, rt,
                 s_trk.ac.on_ground ? "on the ground" : units_alt(s_trk.ac.alt_baro_ft, alt, sizeof(alt)),
                 units_dist(s_trk.ac.dist_nm * 1.852), units_dist_unit(),
                 lang_compass((int)s_trk.ac.dir_deg), seen);
    }
}

static void fill_shown(shown_flight_t *sf, const aircraft_t *ac)
{
    memset(sf, 0, sizeof(*sf));
    sf->ac = *ac;
    const route_info_t *rt = plausible_route(ac);
    if (rt != NULL) {
        sf->route = *rt;
    }
    const char *fa = faflight_get_cached(ac->callsign);
    if (fa != NULL) {
        strlcpy(sf->iata, fa, sizeof(sf->iata));
    }
    char code[4];
    if (rt != NULL && rt->valid && rt->airline_name[0]) {
        strlcpy(sf->airline, rt->airline_name, sizeof(sf->airline));
    } else if (airline_code(sf, code)) {
        const char *name = airlines_get_cached(code);
        if (name != NULL) {
            strlcpy(sf->airline, name, sizeof(sf->airline));
        }
    }
}

void ui_update(const aircraft_list_t *list)
{
    const settings_t *c = settings_get();
    flight_stats_get(&s_stats);

    /* map targets: carry the drawn position over from the previous poll */
    static target_t old[MAX_AIRCRAFT];
    int nold = s_tg_count;
    memcpy(old, s_tg, sizeof(old[0]) * nold);
    s_tg_count = 0;
    int64_t now = now_ms();
    aircraft_t trk;
    const bool tracking = s_trk.id[0] != '\0';
    if (tracking) {
        tracked_now(&trk);
    }
    /* the tracked one first, then the list without it */
    for (int i = tracking ? -1 : 0; i < list->count && s_tg_count < MAX_AIRCRAFT; i++) {
        const aircraft_t *ac = i < 0 ? &trk : &list->ac[i];
        if (!ac->has_pos || (i >= 0 && tracking && strcmp(ac->hex, trk.hex) == 0)) {
            continue;
        }
        target_t *t = &s_tg[s_tg_count++];
        strlcpy(t->hex, ac->hex, sizeof(t->hex));
        strlcpy(t->callsign, ac->callsign, sizeof(t->callsign));
        t->lat = t->disp_lat = ac->lat;
        t->lon = t->disp_lon = ac->lon;
        t->track = ac->track_deg;
        t->gs_kts = ac->gs_kts;
        t->alt_ft = ac->alt_baro_ft;
        t->ground = ac->on_ground;
        t->trk = i < 0;
        t->sprite = (uint8_t)flight_sprite(ac);
        t->t0_ms = now - (int64_t)(LV_CLAMP(0.0f, ac->seen_pos_s, 20.0f) * 1000.0f);
        if (!c->smooth_motion) {
            continue;
        }
        for (int j = 0; j < nold; j++) {
            if (strcmp(old[j].hex, t->hex) == 0) {
                /* ~25 km apart is a new contact, not motion */
                if (fabs(old[j].disp_lat - t->lat) < 0.25 && fabs(old[j].disp_lon - t->lon) < 0.4) {
                    t->disp_lat = old[j].disp_lat;
                    t->disp_lon = old[j].disp_lon;
                }
                break;
            }
        }
    }

    /* list: the tracked flight, then by distance within the search radius */
    s_shown_count = s_near = 0;
    if (tracking) {
        shown_flight_t *sf = &s_shown[s_shown_count++];
        fill_shown(sf, &trk);
        sf->trk = !s_trk.ever ? TRK_UNSEEN : s_trk.visible ? TRK_LIVE : TRK_LOST;
        if (s_trk.route.valid) {
            sf->route = s_trk.route;
        }
    }
    for (int i = 0; i < list->count; i++) {
        const aircraft_t *ac = &list->ac[i];
        if (ac->dist_nm > (float)c->radius_nm) {
            break;
        }
        s_near++;
        if (s_shown_count < MAX_SHOWN && !(tracking && strcmp(ac->hex, trk.hex) == 0)) {
            fill_shown(&s_shown[s_shown_count++], ac);
        }
    }

    /* the selection follows its aircraft; nearest one when it is gone */
    s_selected = -1;
    for (int i = 0; i < s_shown_count; i++) {
        if (s_sel_hex[0] && strcmp(s_shown[i].ac.hex, s_sel_hex) == 0) {
            s_selected = i;
            break;
        }
    }
    if (s_shown_count > 0 &&
        (s_selected < 0 || ((c->pin_nearest || tracking) && lv_disp_get_inactive_time(NULL) > 30000U))) {
        s_selected = 0;           /* the tracked one, or the nearest */
        strlcpy(s_sel_hex, s_shown[0].ac.hex, sizeof(s_sel_hex));
    }
    render_all();

    const char *mh = ui_map_hex();
    if (mh != NULL && tracking && (mh[0] == '?' || strcmp(mh, trk.hex) == 0)) {
        char note[32] = "";
        ui_map_set_note(s_shown[0].trk >= TRK_LOST ? trk_seen(note, sizeof(note)) : "");
        if (strcmp(mh, trk.hex) != 0) {
            ui_map_close();       /* it came into sight: once more, with a plane */
            ui_map_open(&trk, route_of(&s_shown[0]));
        } else {
            ui_map_update(&trk, route_of(&s_shown[0]));
        }
        mh = NULL;
    }
    for (int i = 0; mh != NULL && i < list->count; i++) {
        if (strcmp(list->ac[i].hex, mh) == 0) {
            ui_map_update(&list->ac[i], plausible_route(&list->ac[i]));
            break;
        }
    }
    wake_eval(true);
}

void ui_selected_hex(char *out, size_t n)
{
    strlcpy(out, s_sel_hex, n);
}

void ui_set_status(const char *text)
{
    if (s_status != NULL) {
        set_text(s_status, text);
        /* before the first aircraft this is the only news: show it large */
        char b[160];
        snprintf(b, sizeof(b), "%s", text[0] ? text : L()->waiting_aircraft);
        set_text(s_empty_lbl, b);
        lv_obj_center(s_empty_lbl);
    }
}

void ui_set_status_alert(bool alert)
{
    if (s_status != NULL) {
        lv_obj_set_style_text_color(s_status, alert ? lv_color_hex(0xff5252) : COL_DIM, 0);
        lv_obj_set_style_text_font(s_status, alert ? &font_pl_12 : &font_pl_10, 0);
    }
}

void ui_set_weather(const char *text)
{
    strlcpy(s_weather, text, sizeof(s_weather));
    if (s_wx != NULL) {
        set_text(s_wx, s_weather);
        set_text(s_w_wx, s_weather);
    }
}

/* The wide map is composed on first use: at this size it takes a moment */
void ui_prewarm_ambient(void)
{
    if (lvgl_port_lock(1000)) {
        scope_want_tiles(s_wide);
        lvgl_port_unlock();
    }
}

/* No spare canvas to lend: the route map allocates its own 225 KB */
uint16_t *ui_amb_canvas_lend(size_t bytes)
{
    (void)bytes;
    return NULL;
}

void ui_amb_canvas_return(void)
{
}

/* ---------- update marker, notices ---------- */

static bool s_update_avail;
static char s_update_tag[16];

void ui_set_update_available(bool available, const char *tag)
{
    s_update_avail = available;
    if (tag != NULL) {
        strlcpy(s_update_tag, tag, sizeof(s_update_tag));
    }
    if (s_gear != NULL) {
        lv_obj_set_style_text_color(s_gear, available ? COL_WARN : COL_TEXT, 0);
    }
}

bool ui_update_available(void)
{
    return s_update_avail;
}

const char *ui_update_tag(void)
{
    return s_update_tag;
}

/* One notice at a time; a new one replaces the old */
static lv_obj_t *s_note;
static lv_timer_t *s_note_timer;

static void note_close(void)
{
    if (s_note_timer != NULL) {
        lv_timer_del(s_note_timer);
        s_note_timer = NULL;
    }
    if (s_note != NULL) {
        lv_obj_del_async(s_note);
        s_note = NULL;
    }
}

static void note_timer_cb(lv_timer_t *t)
{
    (void)t;
    note_close();
}

static void note_click_cb(lv_event_t *e)
{
    (void)e;
    note_close();
}

static void note_show(const char *text, uint32_t ms, lv_color_t bg, lv_color_t fg)
{
    if (!lvgl_port_lock(200)) {
        return;
    }
    note_close();
    s_note = lv_obj_create(lv_layer_top());
    lv_obj_set_size(s_note, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_style_max_width(s_note, SCR_W - 40, 0);
    lv_obj_align(s_note, LV_ALIGN_BOTTOM_MID, 0, -10);
    lv_obj_set_style_bg_color(s_note, bg, 0);
    lv_obj_set_style_border_width(s_note, 1, 0);
    lv_obj_set_style_border_color(s_note, COL_ACCENT, 0);
    lv_obj_set_style_radius(s_note, 8, 0);
    lv_obj_set_style_pad_all(s_note, 10, 0);
    lv_obj_clear_flag(s_note, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(s_note, note_click_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *l = label(s_note, &font_pl_14, fg, 0, 0);
    lv_obj_set_style_max_width(l, SCR_W - 62, 0);
    lv_label_set_text(l, text);
    s_note_timer = lv_timer_create(note_timer_cb, ms, NULL);
    lvgl_port_unlock();
}

void ui_toast(const char *text)
{
    note_show(text, 2200, COL_PANEL, COL_TEXT);
}

void ui_notice(const char *text)
{
    note_show(text, 20000, COL_PANEL, COL_TEXT);
}

void ui_flyover_banner(const char *callsign, int eta_min, double cpa_km)
{
    char cpa[64], txt[96];
    snprintf(cpa, sizeof(cpa), L()->cpa_fmt, eta_min, units_dist(cpa_km), units_dist_unit());
    snprintf(txt, sizeof(txt), LV_SYMBOL_EYE_OPEN "  %s \xC2\xB7 %s", callsign, cpa);
    note_show(txt, 20000, lv_color_hex(0xb8860b), lv_color_white());
}

#endif /* CONFIG_CANFLIGHT_BOARD_TDISPLAY_LONG */
