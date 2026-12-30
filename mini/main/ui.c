/* Three round views: radar, selected flight, clock */
#include "app.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include "esp_timer.h"
#include "geo_math.h"
#include "lvgl.h"
#include "trips.h"

LV_FONT_DECLARE(font_pl_10);
LV_FONT_DECLARE(font_pl_14);
LV_FONT_DECLARE(font_pl_16);
LV_FONT_DECLARE(font_pl_20);

#define C_BG     lv_color_hex(0x060a14)
#define C_RING   lv_color_hex(0x1f4a3a)
#define C_TEXT   lv_color_hex(0xf0f4ff)
#define C_DIM    lv_color_hex(0x8fa0b8)
#define C_ACC    lv_color_hex(0x4aa8ff)
#define C_SEL    lv_color_hex(0xff5a36)
#define C_MIL    lv_color_hex(0xffd166)
#define HOLD_US  30000000LL   /* a tapped flight stays selected this long */

static flight_t s_f[MAX_FLIGHTS + 1];    /* and the followed one, if out of range */
static int s_n, s_view;
static char s_sel[8];                    /* hex */
static int64_t s_hold_until;
static time_t s_fol_seen;
static lv_point_t s_press;
static float s_lat, s_lon;
static int s_off;
static const char *s_problem = "offline";
static route_t s_route, s_fol_route;     /* of the selected and the followed flight */
static int s_changes;
static flight_t s_fol;                    /* the followed one as last seen */
static lv_img_dsc_t s_map = { .header = { .cf = LV_IMG_CF_TRUE_COLOR, .w = MAP_PX, .h = MAP_PX },
                              .data_size = MAP_PX * MAP_PX * 2 };
static lv_img_dsc_t s_rmap;               /* of the route s_rmap_who flies */
static const lv_img_dsc_t *s_bg = &s_map; /* what is being drawn on */
static char s_rmap_who[10];

static lv_obj_t *s_views[VIEW_COUNT], *s_msg, *s_msg_t, *s_msg_x, *s_qr;
static lv_obj_t *s_r_cs, *s_r_info, *s_r_top, *s_r_range;
static lv_obj_t *s_t_cs, *s_t_osm, *s_t_left, *s_t_sub;
static lv_obj_t *s_d_arc, *s_d_cs, *s_d_type, *s_d_route, *s_d_city, *s_d_alt, *s_d_gs, *s_d_dist;
static struct { lv_obj_t *box, *id, *when; uint16_t uid; } s_fl[TRIPS_MAX];
static lv_obj_t *s_fl_none;
static lv_obj_t *s_c_time, *s_c_date, *s_c_near;

static const flight_t *sel(void)
{
    for (int i = 0; i < s_n; i++) {
        if (strcmp(s_f[i].hex, s_sel) == 0) {
            return &s_f[i];
        }
    }
    return NULL;
}

static void set(lv_obj_t *l, const char *t);
static void redraw_route(void);

static bool followed(const flight_t *f)
{
    return g_cfg.follow[0] && !f->other_day && strcmp(f->callsign, g_cfg.follow) == 0;
}

static const char *compass(float d)
{
    static const char *const n[] = { "N", "NE", "E", "SE", "S", "SW", "W", "NW" };
    return n[(int)lroundf(d / 45.0f) & 7];
}

static void fmt_alt(const flight_t *f, char *o, size_t n)
{
    const char *a = f->vrate_fpm > 250 ? " " LV_SYMBOL_UP : f->vrate_fpm < -250 ? " " LV_SYMBOL_DOWN : "";
    if (f->ground) {
        strlcpy(o, "on ground", n);
    } else if (g_cfg.metric) {
        snprintf(o, n, "%d m%s", (int)(f->alt_ft * 0.3048f), a);
    } else {
        snprintf(o, n, "%d ft%s", f->alt_ft, a);
    }
}

/* where the aircraft should be by now, in km east/north of home */
static void now_km(const flight_t *f, float *e, float *n)
{
    float dt = LV_CLAMP(0.0f, (esp_timer_get_time() - f->fix_us) / 1e6f, 40.0f);
    float go = f->gs_kts * 1.852f * dt / 3600.0f, t = f->track_deg * (float)M_PI / 180.0f;
    *e = geo_lon_unwrap(s_lon, f->lon) - s_lon;
    *e = *e * 111.32f * cosf(s_lat * (float)M_PI / 180.0f) + go * sinf(t);
    *n = (f->lat - s_lat) * 110.57f + go * cosf(t);
}

static void screen_pos(const flight_t *f, int *x, int *y)
{
    float e, n, k = (float)R_MAX / g_cfg.radius_km;
    now_km(f, &e, &n);
    *x = 120 + (int)lroundf(e * k);
    *y = 120 - (int)lroundf(n * k);
}

static bool light(void)
{
    return s_bg->data != NULL && g_cfg.map == MAP_LIGHT;
}

static lv_color_t alt_col(const flight_t *f)
{
    if (f->military) {
        return light() ? lv_color_hex(0x8a5a00) : C_MIL;
    }
    /* green on the deck, through blue, to violet at cruise */
    return lv_color_hsv_to_rgb(100 + LV_CLAMP(0, f->alt_ft, 40000) * 190 / 40000,
                               light() ? 100 : 70, light() ? 60 : 100);
}

static void draw_plane(lv_draw_ctx_t *dc, const lv_area_t *o, const flight_t *f, int x, int y, bool s)
{
    /* nose, tail, wings (swept), tailplane: forward, right */
    static const int8_t jet[][4] = { { 8, 0, -7, 0 }, { 2, 0, -3, 8 }, { 2, 0, -3, -8 },
                                     { -5, 0, -8, 4 }, { -5, 0, -8, -4 } };
    static const int8_t heli[][4] = { { 4, 0, -9, 0 }, { 6, 6, -6, -6 }, { 6, -6, -6, 6 },
                                      { -9, 3, -9, -3 }, { 3, 0, 3, 0 } };
    const int8_t (*g)[4] = f->heli ? heli : jet;
    float a = f->track_deg * (float)M_PI / 180.0f, sn = sinf(a), cs = cosf(a), k = s ? 1.35f : 1.0f;
    lv_draw_line_dsc_t d;
    lv_draw_line_dsc_init(&d);
    d.color = s ? C_SEL : alt_col(f);
    d.round_start = d.round_end = 1;
    /* over a map, first a wider outline to set it off */
    lv_color_t col = d.color;
    for (int i = s_bg->data != NULL ? 0 : 5; i < 10; i++) {
        d.color = i >= 5 ? col : light() ? lv_color_white() : C_BG;
        d.width = (i % 5 == 0 ? 3 : 2) + (i < 5 ? 3 : 0);
        lv_point_t p[2];
        for (int j = 0; j < 2; j++) {
            float fw = g[i % 5][2 * j] * k, rt = g[i % 5][2 * j + 1] * k;
            p[j].x = o->x1 + x + (int)lroundf(fw * sn + rt * cs);
            p[j].y = o->y1 + y + (int)lroundf(-fw * cs + rt * sn);
        }
        lv_draw_line(dc, &d, &p[0], &p[1]);
    }
}

/* Where everything goes on the radar. Worked out once per picture: it is
 * drawn in bands, and an aircraft must not move between two of them. */
static struct { int16_t x, y; bool named; lv_area_t name; } s_at[MAX_FLIGHTS + 1];

static bool overlap(const lv_area_t *a, const lv_area_t *b)
{
    return a->x1 <= b->x2 && b->x1 <= a->x2 && a->y1 <= b->y2 && b->y1 <= a->y2;
}

static bool name_fits(int me, const lv_area_t *a)
{
    /* the captions at the top and bottom, and the compass letters */
    static const lv_area_t taken[] = { { 46, 0, 193, 47 }, { 65, 180, 174, 239 },
                                       { 0, 111, 16, 128 }, { 223, 111, 239, 128 } };
    for (int i = 0; i < 4; i++) {
        int dx = (i & 1 ? a->x2 : a->x1) - 120, dy = (i & 2 ? a->y2 : a->y1) - 120;
        if (dx * dx + dy * dy > 118 * 118 || overlap(a, &taken[i])) {
            return false;
        }
    }
    for (int i = 0; i < s_n; i++) {
        const lv_area_t plane = { s_at[i].x - 7, s_at[i].y - 7, s_at[i].x + 7, s_at[i].y + 7 };
        if (i != me && (overlap(a, &plane) || (s_at[i].named && overlap(a, &s_at[i].name)))) {
            return false;
        }
    }
    return true;
}

static void lay_out(void)
{
    for (int i = 0; i < s_n; i++) {
        int x, y;
        screen_pos(&s_f[i], &x, &y);
        if (followed(&s_f[i]) && (x - 120) * (x - 120) + (y - 120) * (y - 120) > 108 * 108) {
            /* out of range: at the rim, in its direction */
            float a = geo_bearing_deg(s_lat, s_lon, s_f[i].lat, s_f[i].lon) * (float)M_PI / 180.0f;
            x = 120 + (int)lroundf(108 * sinf(a));
            y = 120 - (int)lroundf(108 * cosf(a));
        }
        s_at[i].x = LV_CLAMP(-99, x, 339);
        s_at[i].y = LV_CLAMP(-99, y, 339);
        s_at[i].named = false;
    }
    /* nearest first; the selected one is named at the bottom already */
    for (int i = 0; i < s_n; i++) {
        lv_point_t t;
        if (strcmp(s_f[i].hex, s_sel) == 0) {
            continue;
        }
        lv_txt_get_size(&t, s_f[i].callsign, &font_pl_10, 0, 0, LV_COORD_MAX, 0);
        const int8_t side[4][2] = { { 11, -t.y / 2 }, { -11 - t.x, -t.y / 2 }, { -t.x / 2, 10 }, { -t.x / 2, -10 - t.y } };
        for (int k = 0; k < 4 && !s_at[i].named; k++) {
            lv_area_t a = { .x1 = s_at[i].x + side[k][0], .y1 = s_at[i].y + side[k][1] };
            a.x2 = a.x1 + t.x - 1;
            a.y2 = a.y1 + t.y - 1;
            if (name_fits(i, &a)) {
                s_at[i].name = a;
                s_at[i].named = true;
            }
        }
    }
}

static void redraw_radar(void)
{
    lay_out();
    lv_obj_invalidate(s_views[VIEW_RADAR]);
}

/* small text with an outline, readable on any map */
static void draw_name(lv_draw_ctx_t *dc, const lv_area_t *o, const lv_area_t *at, const char *t,
                      const lv_font_t *font)
{
    static const int8_t off[5][2] = { { -1, 0 }, { 1, 0 }, { 0, -1 }, { 0, 1 }, { 0, 0 } };
    lv_draw_label_dsc_t d;
    lv_draw_label_dsc_init(&d);
    d.font = font;
    for (int i = s_bg->data != NULL ? 0 : 4; i < 5; i++) {
        lv_area_t a = *at;
        lv_area_move(&a, o->x1 + off[i][0], o->y1 + off[i][1]);
        d.color = (i == 4) != light() ? C_TEXT : C_BG;
        lv_draw_label(dc, &d, &a, t, NULL);
    }
}

static void radar_draw(lv_event_t *e)
{
    lv_draw_ctx_t *dc = lv_event_get_draw_ctx(e);
    lv_area_t o;
    lv_obj_get_coords(lv_event_get_target(e), &o);
    const lv_point_t c = { o.x1 + 120, o.y1 + 120 };
    s_bg = &s_map;
    if (s_map.data != NULL) {
        lv_draw_img_dsc_t m;
        lv_draw_img_dsc_init(&m);
        lv_draw_img(dc, &m, &o, &s_map);
    }
    lv_color_t ring = s_map.data == NULL ? C_RING : lv_color_hex(light() ? 0x7a9aa8 : 0x3f8a6c);
    lv_draw_arc_dsc_t a;
    lv_draw_arc_dsc_init(&a);
    a.color = ring;
    a.width = 1;
    for (int i = 1; i <= 3; i++) {
        lv_draw_arc(dc, &a, &c, R_MAX * i / 3, 0, 360);
    }
    lv_draw_line_dsc_t l;
    lv_draw_line_dsc_init(&l);
    l.color = ring;
    l.width = 1;
    const lv_point_t h[2] = { { c.x - R_MAX, c.y }, { c.x + R_MAX, c.y } };
    const lv_point_t v[2] = { { c.x, c.y - R_MAX }, { c.x, c.y + R_MAX } };
    lv_draw_line(dc, &l, &h[0], &h[1]);
    lv_draw_line(dc, &l, &v[0], &v[1]);
    lv_draw_rect_dsc_t r;
    lv_draw_rect_dsc_init(&r);
    r.bg_color = C_ACC;
    r.radius = LV_RADIUS_CIRCLE;
    const lv_area_t home = { c.x - 3, c.y - 3, c.x + 3, c.y + 3 };
    lv_draw_rect(dc, &r, &home);
    static const struct { lv_area_t at; char t[2]; } side[] = {
        { { 116, 2, 126, 14 }, "N" }, { { 228, 114, 238, 126 }, "E" },
        { { 117, 225, 127, 237 }, "S" }, { { 4, 114, 16, 126 }, "W" } };
    for (int i = 0; i < 4; i++) {
        draw_name(dc, &o, &side[i].at, side[i].t, &font_pl_10);
    }

    for (int pass = 0; pass < 2; pass++) {       /* the selected one on top */
        for (int i = s_n - 1; i >= 0; i--) {
            bool s = strcmp(s_f[i].hex, s_sel) == 0;
            int x = s_at[i].x, y = s_at[i].y;
            if (s != (pass == 1)) {
                continue;
            }
            if (s_at[i].named) {
                draw_name(dc, &o, &s_at[i].name, s_f[i].callsign, &font_pl_10);
            }
            if ((x - 120) * (x - 120) + (y - 120) * (y - 120) < 122 * 122) {
                draw_plane(dc, &o, &s_f[i], x, y, s);
            }
        }
    }
}

/* The route view: worked out once per picture, like the radar */
#define ROUTE_PTS 25
static struct {
    bool valid, plane, guess;     /* guess: out of sight, moved on at its last speed */
    route_t r;
    lv_point_t line[ROUTE_PTS], from, to;
    int done;                     /* points of the line already flown */
    flight_t f;
    int x, y;
    float left_km;
} s_t;

static void lay_out_route(void)
{
    const flight_t *f = sel();
    memset(&s_t, 0, sizeof(s_t));
    static flight_t lost;
    if (f == NULL && g_cfg.follow[0]) {
        s_t.guess = true;
        if (strcmp(s_fol.callsign, g_cfg.follow) == 0) {
            f = &s_fol;
        } else {                  /* never seen: only its route */
            strlcpy(lost.callsign, g_cfg.follow, sizeof(lost.callsign));
            f = &lost;
        }
    }
    if (f == NULL) {
        return;
    }
    const route_t *r = strcmp(s_route.callsign, f->callsign) == 0 && s_route.valid ? &s_route :
                       strcmp(s_fol_route.callsign, f->callsign) == 0 ? &s_fol_route : NULL;
    if (r == NULL || !r->valid) {
        return;
    }
    s_t.valid = true;
    s_t.r = *r;
    s_t.f = *f;
    double total = geo_haversine_km(r->from_lat, r->from_lon, r->to_lat, r->to_lon), la = f->lat, lo = f->lon;
    s_t.plane = f->fix_us != 0;
    if (!s_t.plane) {
        la = r->from_lat;
        lo = r->from_lon;
    }
    double p = geo_progress(r->from_lat, r->from_lon, r->to_lat, r->to_lon, la, lo);
    if (s_t.guess && s_t.plane && !f->ground && total > 1) {
        p += f->gs_kts * 1.852 * ((esp_timer_get_time() - f->fix_us) / 3.6e9) / total;
        p = p > 0.99 ? 0.99 : p;
        geo_gc_point(r->from_lat, r->from_lon, r->to_lat, r->to_lon, p, &la, &lo);
        s_t.f.track_deg = geo_bearing_deg(la, lo, r->to_lat, r->to_lon);
    }
    s_t.left_km = geo_haversine_km(la, lo, r->to_lat, r->to_lon);
    route_view_t v;
    route_view(r, &v);
    int x, y;
    for (int i = 0; i < ROUTE_PTS; i++) {
        double a, b, at = i / (ROUTE_PTS - 1.0);
        geo_gc_point(r->from_lat, r->from_lon, r->to_lat, r->to_lon, at, &a, &b);
        route_xy(&v, a, b, &x, &y);
        s_t.line[i] = (lv_point_t){ x, y };
        s_t.done = at <= p ? i : s_t.done;
    }
    s_t.from = s_t.line[0];
    s_t.to = s_t.line[ROUTE_PTS - 1];
    route_xy(&v, la, lo, &s_t.x, &s_t.y);
}

static void route_draw(lv_event_t *e)
{
    static const lv_img_dsc_t none;
    lv_draw_ctx_t *dc = lv_event_get_draw_ctx(e);
    lv_area_t o;
    lv_obj_get_coords(lv_event_get_target(e), &o);
    if (!s_t.valid) {
        return;
    }
    s_bg = s_rmap.data != NULL && strcmp(s_rmap_who, s_t.r.callsign) == 0 ? &s_rmap : &none;
    if (s_bg->data != NULL) {
        lv_draw_img_dsc_t m;
        lv_draw_img_dsc_init(&m);
        lv_draw_img(dc, &m, &o, s_bg);
    }
    lv_draw_line_dsc_t l;
    lv_draw_line_dsc_init(&l);
    l.round_start = l.round_end = 1;
    for (int i = 0; i + 1 < ROUTE_PTS; i++) {
        lv_point_t a = { o.x1 + s_t.line[i].x, o.y1 + s_t.line[i].y };
        lv_point_t b = { o.x1 + s_t.line[i + 1].x, o.y1 + s_t.line[i + 1].y };
        bool flown = i < s_t.done;
        l.color = flown ? C_ACC : light() ? lv_color_hex(0x40506a) : C_DIM;
        l.width = flown ? 3 : 2;
        if (flown || i % 2 == 0) {        /* the rest is dashed */
            lv_draw_line(dc, &l, &a, &b);
        }
    }
    const lv_point_t *end[2] = { &s_t.from, &s_t.to };
    const char *code[2] = { s_t.r.from, s_t.r.to };
    lv_draw_rect_dsc_t d;
    lv_draw_rect_dsc_init(&d);
    d.bg_color = C_ACC;
    d.radius = LV_RADIUS_CIRCLE;
    d.border_color = light() ? lv_color_white() : C_BG;
    d.border_width = 1;
    for (int i = 0; i < 2; i++) {
        int x = end[i]->x, y = end[i]->y;
        const lv_area_t dot = { o.x1 + x - 4, o.y1 + y - 4, o.x1 + x + 4, o.y1 + y + 4 };
        lv_draw_rect(dc, &d, &dot);
        lv_point_t t;
        lv_txt_get_size(&t, code[i], &font_pl_14, 0, 0, LV_COORD_MAX, 0);
        /* beside the dot, on the side away from the other end */
        int nx = x >= end[!i]->x ? x + 8 : x - 8 - t.x;
        nx = LV_CLAMP(22, nx, 218 - t.x);
        lv_area_t at = { nx, y - t.y / 2, nx + t.x - 1, y - t.y / 2 + t.y - 1 };
        draw_name(dc, &o, &at, code[i], &font_pl_14);
    }
    if (s_t.plane) {
        draw_plane(dc, &o, &s_t.f, s_t.x, s_t.y, true);
    }
}

static void render_route(const char *seen)
{
    char b[48];
    (s_rmap.data != NULL && s_t.valid && strcmp(s_rmap_who, s_t.r.callsign) == 0 ?
     lv_obj_clear_flag : lv_obj_add_flag)(s_t_osm, LV_OBJ_FLAG_HIDDEN);
    const flight_t *f = sel();
    const char *cs = f != NULL ? f->callsign : g_cfg.follow;
    snprintf(b, sizeof(b), "%s%s", g_cfg.follow[0] && strcmp(cs, g_cfg.follow) == 0 ? LV_SYMBOL_EYE_OPEN " " : "",
             cs[0] ? cs : "No aircraft");
    set(s_t_cs, b);
    if (!s_t.valid) {
        set(s_t_left, cs[0] ? "no route" : "");
        set(s_t_sub, "");
        return;
    }
    snprintf(b, sizeof(b), s_t.plane ? "%s%.0f km left" : "%s%.0f km", s_t.guess && s_t.plane ? "~" : "", s_t.left_km);
    set(s_t_left, b);
    int min = s_t.f.gs_kts > 100 ? (int)(s_t.left_km / (s_t.f.gs_kts * 1.852f) * 60) : 0;
    if (s_t.guess) {
        set(s_t_sub, seen);
    } else if (s_t.f.ground) {
        set(s_t_sub, "on ground");
    } else if (min > 0) {
        snprintf(b, sizeof(b), min >= 60 ? "%d h %02d min" : "%d min", min >= 60 ? min / 60 : min, min % 60);
        set(s_t_sub, b);
    } else {
        set(s_t_sub, "");
    }
}

static void set(lv_obj_t *l, const char *t)
{
    if (strcmp(lv_label_get_text(l), t) != 0) {
        lv_label_set_text(l, t);
    }
}

static void render(void)
{
    const flight_t *f = sel();
    char b[80], a[24], clock[10] = "";
    snprintf(b, sizeof(b), s_map.data ? "%d km  \u00A9 OpenStreetMap" : "%d km", g_cfg.radius_km);
    set(s_r_range, b);
    (f != NULL || g_cfg.follow[0] ? lv_obj_clear_flag : lv_obj_add_flag)(s_r_cs, LV_OBJ_FLAG_HIDDEN);

    time_t t = time(NULL);
    if (t > 1700000000) {
        t += s_off;
        struct tm tm;
        gmtime_r(&t, &tm);
        strftime(clock, sizeof(clock), "  %H:%M", &tm);
        strftime(b, sizeof(b), "%H:%M", &tm);
        set(s_c_time, b);
        strftime(b, sizeof(b), "%a %d %b", &tm);
        set(s_c_date, b);
    }

    int near = s_n - (s_n > 0 && s_f[s_n - 1].extra);
    if (s_problem != NULL) {
        snprintf(b, sizeof(b), LV_SYMBOL_WARNING " %s%s", s_problem, clock);
    } else {
        snprintf(b, sizeof(b), "%d%s plane%s%s", near, near == MAX_FLIGHTS ? "+" : "", near == 1 ? "" : "s", clock);
    }
    set(s_r_top, b);
    lv_obj_set_style_text_color(s_r_top, s_problem ? C_SEL : C_TEXT, 0);

    char seen[24] = "not in sight";
    if (s_fol_seen > 1700000000) {
        time_t l = s_fol_seen + s_off;
        struct tm tm;
        gmtime_r(&l, &tm);
        strftime(seen, sizeof(seen), "last seen %H:%M", &tm);
    }
    render_route(seen);

    if (f == NULL) {
        if (g_cfg.follow[0]) {
            snprintf(b, sizeof(b), LV_SYMBOL_EYE_OPEN " %s", g_cfg.follow);
            set(s_r_cs, b);
            set(s_r_info, "not in sight");
            set(s_d_cs, b);
            set(s_d_type, seen);
        } else {
            set(s_r_cs, "");
            set(s_r_info, "no aircraft");
            set(s_d_cs, "Clear skies");
            snprintf(b, sizeof(b), "nothing within %d km", g_cfg.radius_km);
            set(s_d_type, b);
        }
        set(s_d_route, "");
        set(s_d_city, "");
        set(s_d_alt, "");
        set(s_d_gs, "");
        set(s_d_dist, "");
        set(s_c_near, "");
        lv_arc_set_value(s_d_arc, 0);
        return;
    }
    float e, n;
    now_km(f, &e, &n);
    float km = sqrtf(e * e + n * n), dir = atan2f(e, n) * 180.0f / (float)M_PI;
    if (dir < 0) {
        dir += 360;
    }
    if (km > 300) {               /* the flat sums are only good nearby */
        km = geo_haversine_km(s_lat, s_lon, f->lat, f->lon);
        dir = geo_bearing_deg(s_lat, s_lon, f->lat, f->lon);
    }
    char name[20];
    snprintf(name, sizeof(name), "%s%s", followed(f) ? LV_SYMBOL_EYE_OPEN " " : "", f->callsign);
    const route_t *r = s_route.valid && strcmp(s_route.callsign, f->callsign) == 0 ? &s_route : NULL;
    const char *al = strcmp(s_route.callsign, f->callsign) == 0 ? s_route.airline : "";

    fmt_alt(f, a, sizeof(a));
    set(s_r_cs, name);
    if (r != NULL) {
        snprintf(b, sizeof(b), "%s-%s", r->from, r->to);
    } else {
        strlcpy(b, a, sizeof(b));
    }
    set(s_r_info, b);

    set(s_d_cs, name);
    snprintf(b, sizeof(b), "%s%s%s", al, al[0] && f->type[0] ? "  " : "", f->type);
    set(s_d_type, b);
    set(s_d_alt, a);
    snprintf(b, sizeof(b), "%d %s", (int)(f->gs_kts * (g_cfg.metric ? 1.852f : 1)), g_cfg.metric ? "km/h" : "kt");
    set(s_d_gs, b);
    snprintf(b, sizeof(b), km < 100 ? "%.1f km %s" : "%.0f km %s", km, compass(dir));
    set(s_d_dist, b);
    if (r != NULL) {
        snprintf(b, sizeof(b), "%s " LV_SYMBOL_RIGHT " %s", r->from, r->to);
        set(s_d_route, b);
        snprintf(b, sizeof(b), "%s\n%s", r->from_city, r->to_city);
        set(s_d_city, b);
        lv_arc_set_value(s_d_arc, (int)(100 * geo_progress(r->from_lat, r->from_lon, r->to_lat, r->to_lon,
                                                           f->lat, f->lon)));
    } else {
        set(s_d_route, f->reg);
        set(s_d_city, f->military ? "military" : f->heli ? "helicopter" : "");
        lv_arc_set_value(s_d_arc, 0);
    }
    snprintf(b, sizeof(b), "%s\n%.0f km %s", f->callsign, km, compass(dir));
    set(s_c_near, b);
}

static void render_flights(void)
{
    trip_t t[TRIPS_MAX];
    char b[32], w[24];
    int n = trips_list(t);
    (n == 0 ? lv_obj_clear_flag : lv_obj_add_flag)(s_fl_none, LV_OBJ_FLAG_HIDDEN);
    for (int i = 0; i < TRIPS_MAX; i++) {
        (i < n ? lv_obj_clear_flag : lv_obj_add_flag)(s_fl[i].box, LV_OBJ_FLAG_HIDDEN);
        if (i >= n) {
            continue;
        }
        bool on = g_cfg.follow[0] && strcmp(g_cfg.follow, t[i].id) == 0;
        s_fl[i].uid = t[i].uid;
        snprintf(b, sizeof(b), "%s%s", on ? LV_SYMBOL_EYE_OPEN " " : "", t[i].id);
        set(s_fl[i].id, b);
        trips_when(&t[i], w, sizeof(w));
        snprintf(b, sizeof(b), "%s%s%s%s%s", t[i].from, t[i].from[0] ? "-" : "", t[i].to,
                 t[i].from[0] ? "  " : "", w);
        set(s_fl[i].when, b);
        lv_obj_set_style_bg_color(s_fl[i].box, lv_color_hex(on ? 0x1f4a80 : 0x141d30), 0);
    }
}

static void show_view(int v)
{
    s_view = (v + VIEW_COUNT) % VIEW_COUNT;
    lay_out();
    lay_out_route();
    for (int i = 0; i < VIEW_COUNT; i++) {
        (i == s_view ? lv_obj_clear_flag : lv_obj_add_flag)(s_views[i], LV_OBJ_FLAG_HIDDEN);
    }
    if (s_view == VIEW_FLIGHTS) {
        render_flights();
    }
    render();
}

void ui_next_view(int dir)
{
    show_view(s_view + dir);
}

static void select_idx(int i)
{
    strlcpy(s_sel, s_f[i].hex, sizeof(s_sel));
    s_hold_until = esp_timer_get_time() + HOLD_US;
    redraw_route();
    render();
    redraw_radar();
}

static void gesture_cb(lv_event_t *e)
{
    lv_dir_t d = lv_indev_get_gesture_dir(lv_indev_get_act());
    if (d == LV_DIR_LEFT || d == LV_DIR_RIGHT) {
        lv_indev_wait_release(lv_indev_get_act());
        ui_next_view(d == LV_DIR_LEFT ? 1 : -1);
    }
}

static int plane_under(const lv_point_t *p)
{
    int best = -1, bd = 30 * 30;
    for (int i = 0; i < s_n; i++) {
        int dx = s_at[i].x - p->x, dy = s_at[i].y - p->y;
        if (dx * dx + dy * dy < bd) {
            bd = dx * dx + dy * dy;
            best = i;
        }
    }
    return best;
}

static void press_cb(lv_event_t *e)
{
    lv_indev_get_point(lv_indev_get_act(), &s_press);
}

void ui_follow(const char *cs)
{
    const flight_t *f = NULL;
    for (int i = 0; i < s_n; i++) {
        if (cs[0] && !s_f[i].other_day && strcmp(s_f[i].callsign, cs) == 0) {
            f = &s_f[i];
        }
    }
    bool same = strcmp(s_fol.callsign, cs) == 0;
    memmove(g_cfg.follow, cs, strlen(cs) + 1);
    if (cs[0]) {
        strlcpy(g_cfg.last, g_cfg.follow, sizeof(g_cfg.last));
    }
    if (f != NULL) {
        s_fol = *f;
        s_fol_seen = time(NULL);
    } else if (!same && cs[0]) {
        memset(&s_fol, 0, sizeof(s_fol));
        s_fol_seen = 0;
    }
    if (strcmp(s_fol_route.callsign, g_cfg.follow) != 0) {
        memset(&s_fol_route, 0, sizeof(s_fol_route));
    }
    if (s_route.valid && cs[0] && strcmp(s_route.callsign, g_cfg.follow) == 0) {
        s_fol_route = s_route;
    }
    strlcpy(s_sel, f != NULL ? f->hex : !cs[0] && s_n > 0 ? s_f[0].hex : "", sizeof(s_sel));
    s_hold_until = 0;
    s_changes++;
    config_save();
    redraw_route();
    render();
    redraw_radar();
}

int ui_follow_changes(void)
{
    return s_changes;
}

void ui_follow_status(char *out, size_t n)
{
    char alt[24], when[24] = "", way[24] = "";
    if (!g_cfg.follow[0]) {
        strlcpy(out, "Not tracking a flight: the radar shows the nearest one.", n);
        return;
    }
    if (strcmp(s_fol_route.callsign, g_cfg.follow) == 0) {
        snprintf(way, sizeof(way), " from %s to %s", s_fol_route.from, s_fol_route.to);
    }
    if (s_fol.callsign[0] == '\0') {
        snprintf(out, n, "%s%s: not in sight so far. It appears as soon as a receiver hears it.", g_cfg.follow, way);
        return;
    }
    time_t l = s_fol_seen + s_off;
    struct tm tm;
    gmtime_r(&l, &tm);
    if (s_fol_seen > 1700000000) {
        strftime(when, sizeof(when), ", last seen %H:%M", &tm);
    }
    if (s_fol.ground) {
        strlcpy(alt, "on the ground", sizeof(alt));
    } else {
        snprintf(alt, sizeof(alt), g_cfg.metric ? "%d m" : "%d ft",
                 g_cfg.metric ? (int)(s_fol.alt_ft * 0.3048f) : s_fol.alt_ft);
    }
    snprintf(out, n, "%s%s: %s, %.0f km %s of you%s.", g_cfg.follow, way, alt,
             geo_haversine_km(s_lat, s_lon, s_fol.lat, s_fol.lon),
             compass(geo_bearing_deg(s_lat, s_lon, s_fol.lat, s_fol.lon)), when);
}

/* hold an aircraft, or its details: follow it. Only the settings page stops
 * or changes that: a finger resting on the display must not lose the flight. */
static void hold_cb(lv_event_t *e)
{
    if (g_cfg.follow[0]) {
        return;
    }
    lv_point_t p;
    lv_indev_get_point(lv_indev_get_act(), &p);
    if (LV_ABS(p.x - s_press.x) > 12 || LV_ABS(p.y - s_press.y) > 12 || s_view == VIEW_CLOCK ||
        s_view == VIEW_FLIGHTS) {
        return;                   /* a slow swipe */
    }
    const flight_t *f = sel();
    if (s_view == VIEW_RADAR) {
        int i = plane_under(&p);
        if (i < 0) {
            return;
        }
        f = &s_f[i];
    }
    if (f == NULL) {
        return;
    }
    for (const char *c = f->callsign; *c; c++) {
        if (!isalnum((unsigned char)*c)) {
            return;               /* goes into a URL */
        }
    }
    char cs[sizeof(g_cfg.follow)];
    strlcpy(cs, f->callsign, sizeof(cs));
    ui_follow(cs);
    lv_indev_wait_release(lv_indev_get_act());
}

static void redraw_route(void)
{
    lay_out_route();
    lv_obj_invalidate(s_views[VIEW_ROUTE]);
}

static void click_cb(lv_event_t *e)
{
    if (s_n == 0) {
        return;
    }
    if (s_view == VIEW_RADAR) {
        lv_point_t p;
        lv_indev_get_point(lv_indev_get_act(), &p);
        int best = plane_under(&p);
        if (best >= 0) {
            select_idx(best);
        }
    } else if (s_view == VIEW_DETAIL) {          /* next nearest */
        const flight_t *f = sel();
        select_idx(f == NULL ? 0 : (int)(f - s_f + 1) % s_n);
    } else {
        show_view(VIEW_RADAR);
    }
}

static void tick_cb(lv_timer_t *t)
{
    if (s_view == VIEW_RADAR && s_n > 0) {
        redraw_radar();
    }
    if (s_view == VIEW_ROUTE) {
        redraw_route();
    }
    if (s_view == VIEW_FLIGHTS) {
        render_flights();
    }
    render();
}

static void flight_click_cb(lv_event_t *e)
{
    int i = (int)(intptr_t)lv_event_get_user_data(e);
    char was[sizeof(g_cfg.follow)], id[12];
    strlcpy(was, g_cfg.follow, sizeof(was));
    if (!trips_track(s_fl[i].uid, id, sizeof(id))) {
        return;
    }
    if (strcmp(was, id) == 0) {
        show_view(VIEW_ROUTE);         /* followed already: show it */
    } else {
        render_flights();
    }
}

static lv_obj_t *lbl(lv_obj_t *p, const lv_font_t *f, lv_color_t c, int y, int w)
{
    lv_obj_t *l = lv_label_create(p);
    lv_obj_set_style_text_font(l, f, 0);
    lv_obj_set_style_text_color(l, c, 0);
    lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(l, LV_LABEL_LONG_DOT);
    lv_obj_set_size(l, w, lv_font_get_line_height(f));
    lv_label_set_text(l, "");
    lv_obj_align(l, LV_ALIGN_TOP_MID, 0, y);
    return l;
}

static lv_obj_t *page(void)
{
    lv_obj_t *o = lv_obj_create(lv_scr_act());
    lv_obj_remove_style_all(o);
    lv_obj_set_size(o, 240, 240);
    lv_obj_set_style_bg_color(o, C_BG, 0);
    lv_obj_set_style_bg_opa(o, LV_OPA_COVER, 0);
    lv_obj_clear_flag(o, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_GESTURE_BUBBLE);
    lv_obj_add_flag(o, LV_OBJ_FLAG_HIDDEN);
    return o;
}

static void pill(lv_obj_t *l)
{
    lv_obj_set_style_bg_color(l, C_BG, 0);
    lv_obj_set_style_bg_opa(l, LV_OPA_80, 0);
    lv_obj_set_style_radius(l, 6, 0);
}

void ui_init(void)
{
    lv_obj_set_style_bg_color(lv_scr_act(), C_BG, 0);
    lv_obj_clear_flag(lv_scr_act(), LV_OBJ_FLAG_SCROLLABLE);
    for (int i = 0; i < VIEW_COUNT; i++) {
        s_views[i] = page();
        lv_obj_add_flag(s_views[i], LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_event_cb(s_views[i], gesture_cb, LV_EVENT_GESTURE, NULL);
        lv_obj_add_event_cb(s_views[i], click_cb, LV_EVENT_SHORT_CLICKED, NULL);
        lv_obj_add_event_cb(s_views[i], press_cb, LV_EVENT_PRESSED, NULL);
        lv_obj_add_event_cb(s_views[i], hold_cb, LV_EVENT_LONG_PRESSED, NULL);
    }
    lv_obj_t *p = s_views[VIEW_RADAR];
    lv_obj_add_event_cb(p, radar_draw, LV_EVENT_DRAW_MAIN_END, NULL);
    s_r_top = lbl(p, &lv_font_montserrat_12, C_TEXT, 16, 116);
    s_r_range = lbl(p, &font_pl_10, C_DIM, 33, 146);
    s_r_cs = lbl(p, &font_pl_16, C_TEXT, 182, 110);
    s_r_info = lbl(p, &font_pl_14, C_DIM, 204, 90);
    pill(s_r_top);
    pill(s_r_cs);
    pill(s_r_info);

    p = s_views[VIEW_DETAIL];
    s_d_arc = lv_arc_create(p);
    lv_obj_remove_style(s_d_arc, NULL, LV_PART_KNOB);
    lv_obj_clear_flag(s_d_arc, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_size(s_d_arc, 234, 234);
    lv_obj_center(s_d_arc);
    lv_arc_set_bg_angles(s_d_arc, 135, 45);
    lv_arc_set_range(s_d_arc, 0, 100);
    lv_obj_set_style_arc_width(s_d_arc, 6, LV_PART_MAIN);
    lv_obj_set_style_arc_width(s_d_arc, 6, LV_PART_INDICATOR);
    lv_obj_set_style_arc_color(s_d_arc, lv_color_hex(0x1a2438), LV_PART_MAIN);
    lv_obj_set_style_arc_color(s_d_arc, C_ACC, LV_PART_INDICATOR);
    s_d_cs = lbl(p, &lv_font_montserrat_24, C_TEXT, 24, 150);
    s_d_type = lbl(p, &font_pl_14, C_DIM, 52, 180);
    s_d_route = lbl(p, &lv_font_montserrat_28, C_ACC, 74, 200);
    s_d_city = lbl(p, &font_pl_14, C_TEXT, 107, 200);
    lv_obj_set_height(s_d_city, 2 * lv_font_get_line_height(&font_pl_14));
    s_d_alt = lbl(p, &font_pl_16, C_TEXT, 148, 100);
    lv_obj_align(s_d_alt, LV_ALIGN_TOP_MID, -48, 148);
    s_d_gs = lbl(p, &font_pl_16, C_TEXT, 148, 90);
    lv_obj_align(s_d_gs, LV_ALIGN_TOP_MID, 50, 148);
    s_d_dist = lbl(p, &font_pl_20, C_SEL, 176, 150);

    p = s_views[VIEW_ROUTE];
    lv_obj_add_event_cb(p, route_draw, LV_EVENT_DRAW_MAIN_END, NULL);
    s_t_cs = lbl(p, &font_pl_16, C_TEXT, 14, 120);
    s_t_osm = lbl(p, &font_pl_10, C_DIM, 36, 100);
    set(s_t_osm, "\u00A9 OpenStreetMap");
    s_t_left = lbl(p, &font_pl_16, C_TEXT, 182, 126);
    s_t_sub = lbl(p, &font_pl_14, C_DIM, 204, 112);
    pill(s_t_cs);
    pill(s_t_osm);
    pill(s_t_left);
    pill(s_t_sub);

    p = s_views[VIEW_FLIGHTS];
    set(lbl(p, &font_pl_14, C_ACC, 20, 120), "Saved flights");
    lv_obj_t *list = lv_obj_create(p);
    lv_obj_remove_style_all(list);
    lv_obj_set_size(list, 190, 150);
    lv_obj_align(list, LV_ALIGN_TOP_MID, 0, 42);
    lv_obj_set_scroll_dir(list, LV_DIR_VER);
    lv_obj_set_scrollbar_mode(list, LV_SCROLLBAR_MODE_ACTIVE);
    for (int i = 0; i < TRIPS_MAX; i++) {
        lv_obj_t *b = s_fl[i].box = lv_obj_create(list);
        lv_obj_remove_style_all(b);
        lv_obj_set_size(b, 184, 44);
        lv_obj_set_pos(b, 3, i * 48);
        lv_obj_set_style_radius(b, 8, 0);
        lv_obj_set_style_bg_opa(b, LV_OPA_COVER, 0);
        lv_obj_clear_flag(b, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_add_event_cb(b, flight_click_cb, LV_EVENT_SHORT_CLICKED, (void *)(intptr_t)i);
        s_fl[i].id = lbl(b, &font_pl_16, C_TEXT, 3, 170);
        s_fl[i].when = lbl(b, &font_pl_14, C_DIM, 22, 176);
    }
    s_fl_none = lbl(p, &font_pl_14, C_DIM, 96, 190);
    lv_obj_set_height(s_fl_none, 3 * lv_font_get_line_height(&font_pl_14));
    set(s_fl_none, "None yet.\nAdd them on the\nsettings page");

    p = s_views[VIEW_CLOCK];
    s_c_date = lbl(p, &font_pl_16, C_DIM, 48, 160);
    s_c_time = lbl(p, &lv_font_montserrat_44, C_TEXT, 76, 200);
    set(s_c_time, "--:--");
    s_c_near = lbl(p, &font_pl_20, C_ACC, 142, 180);
    lv_obj_set_height(s_c_near, 2 * lv_font_get_line_height(&font_pl_20));

    s_msg = page();
    s_msg_t = lbl(s_msg, &font_pl_20, C_ACC, 78, 200);
    s_msg_x = lbl(s_msg, &font_pl_16, C_TEXT, 110, 200);
    lv_obj_set_height(s_msg_x, 4 * lv_font_get_line_height(&font_pl_16));
    ui_message("Flight radar", "Starting");
    lv_timer_create(tick_cb, 1000, NULL);
}

void ui_message(const char *title, const char *text)
{
    if (title == NULL) {
        lv_obj_add_flag(s_msg, LV_OBJ_FLAG_HIDDEN);
        show_view(s_view);
        return;
    }
    set(s_msg_t, title);
    set(s_msg_x, text);
    lv_obj_clear_flag(s_msg, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(s_msg);
}

void ui_portal(const char *ssid, const char *pass)
{
    char b[80];
    ui_message("", "");
    snprintf(b, sizeof(b), "WIFI:T:WPA;S:%s;P:%s;;", ssid, pass);
    s_qr = lv_qrcode_create(s_msg, 116, lv_color_black(), lv_color_white());
    lv_qrcode_update(s_qr, b, strlen(b));
    lv_obj_set_style_border_color(s_qr, lv_color_white(), 0);
    lv_obj_set_style_border_width(s_qr, 6, 0);
    lv_obj_align(s_qr, LV_ALIGN_TOP_MID, 0, 46);
    lv_obj_align(s_msg_t, LV_ALIGN_TOP_MID, 0, 18);
    set(s_msg_t, "Scan me");
    snprintf(b, sizeof(b), "%s\n%s", ssid, pass);
    lv_obj_align(s_msg_x, LV_ALIGN_TOP_MID, 0, 180);
    lv_obj_set_height(s_msg_x, 2 * lv_font_get_line_height(&font_pl_16));
    set(s_msg_x, b);
}

void ui_set_home(float lat, float lon, int utc_offset_s)
{
    s_lat = lat;
    s_lon = lon;
    s_off = utc_offset_s;
}

void ui_set_flights(const flight_t *f, int n, int64_t now_us)
{
    memcpy(s_f, f, sizeof(*f) * n);
    s_n = n;
    /* the followed or else the nearest one, unless someone just picked another */
    const flight_t *want = g_cfg.follow[0] ? NULL : n > 0 ? &s_f[0] : NULL;
    for (int i = 0; i < n; i++) {
        if (followed(&s_f[i])) {
            want = &s_f[i];
            s_fol_seen = time(NULL);
            s_fol = s_f[i];
        }
    }
    if (sel() == NULL || now_us > s_hold_until) {
        strlcpy(s_sel, want ? want->hex : "", sizeof(s_sel));
    }
    redraw_route();
    render();
    redraw_radar();
}

void ui_set_map(const void *px)
{
    s_map.data = px;
    if (px != NULL) {
        pill(s_r_range);
    }
    redraw_route();
    render();
    redraw_radar();
}

void ui_set_route(const route_t *r)
{
    s_route = *r;
    if (r->valid && strcmp(r->callsign, g_cfg.follow) == 0) {
        s_fol_route = *r;
    }
    redraw_route();
    render();
}

bool ui_followed_route(route_t *out)
{
    *out = s_fol_route;
    return g_cfg.follow[0] && strcmp(s_fol_route.callsign, g_cfg.follow) == 0;
}

void ui_set_route_map(const void *px, const char *callsign)
{
    s_rmap = s_map;
    s_rmap.data = px;
    strlcpy(s_rmap_who, callsign, sizeof(s_rmap_who));
    redraw_route();
    render();
}

void ui_set_status(const char *problem)
{
    s_problem = problem;
    render();
}

bool ui_selected(flight_t *out)
{
    const flight_t *f = sel();
    if (f != NULL) {
        *out = *f;
    }
    return f != NULL;
}
