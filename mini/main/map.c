/* The maps behind the radar and the route: OpenStreetMap tiles, scaled to
 * the display. A decoded tile alone is bigger than the free memory, so the
 * PNGs are unpacked row by row as they arrive, and the finished picture is
 * kept in flash. It is drawn once and then survives restarts. */
#include "app.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_log.h"
#include "esp_partition.h"
#include "geo_math.h"
#include "lvgl.h"
#include "miniz.h"

static const char *TAG = "map";

#define N        MAP_PX
#define HDR_AT   0x1F000          /* last sector of the partition */
#define MAGIC    0x3150414D

typedef struct {
    uint32_t magic;
    float a, b;                   /* where: lat, lon, or the middle of a route */
    int32_t size, style;
} hdr_t;

typedef struct {
    /* PNG container */
    uint8_t head[13];
    char type[5];
    uint32_t pos, left;           /* bytes seen of the file, left in the chunk */
    enum { P_SIG, P_HEAD, P_DATA, P_CRC } st;
    int got, bits, chan, npal, ntype;
    bool bad;
    uint8_t pal[256][3];
    /* deflate */
    tinfl_decompressor inf;
    uint8_t dict[TINFL_LZ_DICT_SIZE];
    uint32_t dpos;
    bool done;
    /* rows */
    uint8_t row[2][1 + 256 * 4];
    int cur, fill, stride, y;
    /* picture */
    const esp_partition_t *part;
    int style, c0, c1, r, r1;     /* the columns and rows this tile covers */
    int16_t sx[N][2], sy[N][2];   /* the source pixels of each, end exclusive */
    uint32_t sum[N][3];
    uint16_t out[N];
    int rows_done;
} dec_t;

static uint16_t colour(int style, int r, int g, int b)
{
    if (style == MAP_DARK) {
        /* brightness turned over, with a hint of the colour left */
        int l = (r * 77 + g * 150 + b * 29) >> 8, v = 14 + (255 - l) * 5 / 4;
        int c[3] = { v + (r - l) / 3, v + (g - l) / 3, v + 4 + (b - l) / 3 };
        r = LV_CLAMP(0, c[0], 190);
        g = LV_CLAMP(0, c[1], 190);
        b = LV_CLAMP(0, c[2], 200);
    }
    uint16_t c = (r & 0xF8) << 8 | (g & 0xFC) << 3 | b >> 3;
#if LV_COLOR_16_SWAP
    c = c << 8 | c >> 8;
#endif
    return c;
}

static void scale_row(dec_t *d, const uint8_t *px)
{
    while (d->r < d->r1 && d->sy[d->r][0] <= d->y) {
        for (int c = d->c0; c < d->c1; c++) {
            for (int x = d->sx[c][0]; x < d->sx[c][1]; x++) {
                const uint8_t *p;
                if (d->ntype == 3) {
                    int i = px[x * d->bits / 8] >> (8 - d->bits - x * d->bits % 8) & ((1 << d->bits) - 1);
                    p = d->pal[i];
                } else {
                    p = px + x * d->chan;
                }
                bool grey = d->ntype == 0 || d->ntype == 4;
                d->sum[c][0] += p[0];
                d->sum[c][1] += p[grey ? 0 : 1];
                d->sum[c][2] += p[grey ? 0 : 2];
            }
        }
        if (d->y < d->sy[d->r][1] - 1) {
            return;
        }
        int h = d->sy[d->r][1] - d->sy[d->r][0];
        for (int c = d->c0; c < d->c1; c++) {
            int n = h * (d->sx[c][1] - d->sx[c][0]);
            d->out[c] = colour(d->style, d->sum[c][0] / n, d->sum[c][1] / n, d->sum[c][2] / n);
        }
        memset(d->sum, 0, sizeof(d->sum));
        if (esp_partition_write(d->part, (d->r * N + d->c0) * 2, d->out + d->c0, (d->c1 - d->c0) * 2) != ESP_OK) {
            d->bad = true;
        }
        d->rows_done++;
        d->r++;
    }
}

static void unfilter(dec_t *d)
{
    uint8_t *a = d->row[d->cur] + 1;
    const uint8_t *b = d->row[!d->cur] + 1;
    int bpp = d->bits * d->chan / 8;
    bpp = bpp ? bpp : 1;
    for (int i = 0; i < d->stride; i++) {
        int l = i >= bpp ? a[i - bpp] : 0, u = b[i], ul = i >= bpp ? b[i - bpp] : 0, p = l + u - ul;
        int pl = abs(p - l), pu = abs(p - u), pul = abs(p - ul);
        switch (a[-1]) {
        case 0: break;
        case 1: a[i] += l; break;
        case 2: a[i] += u; break;
        case 3: a[i] += (l + u) / 2; break;
        case 4: a[i] += pl <= pu && pl <= pul ? l : pu <= pul ? u : ul; break;
        default: d->bad = true; return;
        }
    }
}

static void pixels(dec_t *d, const uint8_t *p, size_t n)
{
    while (n > 0 && d->y < 256 && !d->bad) {
        size_t k = d->stride + 1 - d->fill;
        k = k < n ? k : n;
        memcpy(d->row[d->cur] + d->fill, p, k);
        d->fill += k;
        p += k;
        n -= k;
        if (d->fill == d->stride + 1) {
            unfilter(d);
            if (!d->bad) {
                scale_row(d, d->row[d->cur] + 1);
            }
            d->cur ^= 1;
            d->fill = 0;
            d->y++;
        }
    }
}

static void inflate_some(dec_t *d, const uint8_t *p, size_t n)
{
    while (!d->done && !d->bad) {
        size_t in = n, out = TINFL_LZ_DICT_SIZE - d->dpos;
        tinfl_status s = tinfl_decompress(&d->inf, p, &in, d->dict, d->dict + d->dpos, &out,
                                          TINFL_FLAG_PARSE_ZLIB_HEADER | TINFL_FLAG_HAS_MORE_INPUT);
        p += in;
        n -= in;
        pixels(d, d->dict + d->dpos, out);
        d->dpos = (d->dpos + out) & (TINFL_LZ_DICT_SIZE - 1);
        d->done = s == TINFL_STATUS_DONE;
        d->bad |= s < 0;
        if (s != TINFL_STATUS_HAS_MORE_OUTPUT && n == 0) {
            break;
        }
    }
}

static uint32_t be32(const uint8_t *p)
{
    return (uint32_t)p[0] << 24 | p[1] << 16 | p[2] << 8 | p[3];
}

static void chunk_part(dec_t *d, const uint8_t *p, int n)
{
    if (strcmp(d->type, "IDAT") == 0) {
        d->bad |= d->stride == 0;
        inflate_some(d, p, n);
    } else if (strcmp(d->type, "PLTE") == 0) {
        for (int i = 0; i < n && d->npal < 768; i++, d->npal++) {
            d->pal[d->npal / 3][d->npal % 3] = p[i];
        }
    } else if (strcmp(d->type, "IHDR") == 0) {
        for (int i = 0; i < n && d->got < 13; i++) {
            d->head[d->got++] = p[i];
        }
        if (d->got == 13) {
            static const uint8_t chan[7] = { 1, 0, 3, 1, 2, 0, 4 };
            const uint8_t *h = d->head;
            d->bits = h[8];
            d->ntype = h[9];
            d->chan = h[9] < 7 ? chan[h[9]] : 0;
            /* 256 x 256, not interlaced, 8 bits or a small palette */
            d->bad |= be32(h) != 256 || be32(h + 4) != 256 || h[12] != 0 || d->chan == 0 ||
                      !(h[8] == 8 || (h[9] == 3 && (h[8] == 1 || h[8] == 2 || h[8] == 4)));
            d->stride = 256 * d->bits * d->chan / 8;
        }
    }
}

static void png_bytes(const char *src, int n, void *ctx)
{
    dec_t *d = ctx;
    const uint8_t *p = (const uint8_t *)src;
    static const uint8_t sig[8] = { 0x89, 'P', 'N', 'G', '\r', '\n', 0x1A, '\n' };
    while (n > 0 && !d->bad && !d->done) {
        if (d->st == P_SIG) {
            d->bad |= *p != sig[d->pos];
            p++;
            n--;
            if (++d->pos == 8) {
                d->st = P_HEAD;
                d->pos = 0;
            }
        } else if (d->st == P_HEAD) {
            uint8_t c = *p++;
            n--;
            if (d->pos < 4) {
                d->left = d->left << 8 | c;
            } else {
                d->type[d->pos - 4] = c;
            }
            if (++d->pos == 8) {
                d->st = d->left ? P_DATA : P_CRC;
                d->pos = 0;
            }
        } else if (d->st == P_DATA) {
            int k = d->left < (uint32_t)n ? (int)d->left : n;
            chunk_part(d, p, k);
            p += k;
            n -= k;
            d->left -= k;
            if (d->left == 0) {
                d->st = P_CRC;
            }
        } else {
            p++;
            n--;
            if (++d->pos == 4) {
                d->st = P_HEAD;
                d->pos = 0;
                d->left = 0;
            }
        }
    }
}

/* Splits the picture's columns (or rows) between tiles: e[i]..e[i + 1] are
 * global map pixels. Returns the first one whose centre is in tile t. */
static int spans(const float *e, int t, int16_t (*s)[2], int *end)
{
    int first = N;
    *end = 0;
    for (int i = 0; i < N; i++) {
        float lo = e[i] - t * 256.0f, hi = e[i + 1] - t * 256.0f, mid = (lo + hi) / 2;
        if (mid < 0 || mid >= 256) {
            continue;
        }
        int a = (int)floorf(lo + 0.5f), b = (int)floorf(hi + 0.5f);
        if (b <= a) {
            a = (int)mid;
            b = a + 1;
        }
        s[i][0] = a < 0 ? 0 : a > 255 ? 255 : a;
        s[i][1] = b > 256 ? 256 : b <= s[i][0] ? s[i][0] + 1 : b;
        first = i < first ? i : first;
        *end = i + 1;
    }
    return first;
}

/* 0..1 across the world, web Mercator */
static double merc_y(double lat)
{
    return (1 - asinh(tan(fmin(85, fmax(-85, lat)) * M_PI / 180)) / M_PI) / 2;
}

static const void *stored(const char *name, const hdr_t *want, float a_px, float b_px, const void **mem)
{
    hdr_t h;
    const esp_partition_t *p = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, name);
    if (p == NULL || esp_partition_read(p, HDR_AT, &h, sizeof(h)) != ESP_OK || h.magic != MAGIC ||
        h.style != want->style || h.size != want->size) {
        return NULL;
    }
    float da = (h.a - want->a) * a_px, db = (h.b - want->b) * b_px;
    if (da * da + db * db > 4) {
        return NULL;
    }
    esp_partition_mmap_handle_t mh;
    if (*mem == NULL && esp_partition_mmap(p, 0, N * N * 2, ESP_PARTITION_MMAP_DATA, mem, &mh) != ESP_OK) {
        *mem = NULL;
    }
    return *mem;
}

/* wx, wy: the edges of the picture's columns and rows, 0..1 across the world */
static bool build(const char *name, const hdr_t *h, const double *wx, const double *wy)
{
    const esp_partition_t *p = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, name);
    dec_t *d = malloc(sizeof(*d));
    float *ex = malloc(2 * (N + 1) * sizeof(float)), *ey = ex + N + 1;
    if (p == NULL || d == NULL || ex == NULL) {
        ESP_LOGE(TAG, "no %s", p == NULL ? "map partition" : "memory");
        free(d);
        free(ex);
        return false;
    }
    /* the first zoom about as sharp as the display: its labels stay readable */
    int z = 0;
    while (z < 13 && 256.0 * (1 << z) * (wx[N] - wx[0]) * 1.15 < N) {
        z++;
    }
    double world = 256.0 * (1 << z), ox = floor(wx[0] * (1 << z)), oy = floor(wy[0] * (1 << z));
    for (int i = 0; i <= N; i++) {        /* small numbers, for float */
        ex[i] = wx[i] * world - ox * 256;
        ey[i] = wy[i] * world - oy * 256;
    }
    int nx = (int)(ex[N] / 256) + 1, ny = (int)(ey[N] / 256) + 1, tiles = 0;
    bool ok = esp_partition_erase_range(p, 0, p->size) == ESP_OK;
    void *conn = NULL;
    for (int t = 0; ok && t < nx * ny; t++) {
        memset(d, 0, sizeof(*d));
        tinfl_init(&d->inf);
        d->part = p;
        d->style = h->style;
        d->c0 = spans(ex, t % nx, d->sx, &d->c1);
        d->r = spans(ey, t / nx, d->sy, &d->r1);
        int want = d->r1 - d->r, tx = (int)ox + t % nx, ty = (int)oy + t / nx, n = 1 << z;
        if (want <= 0 || d->c1 <= d->c0 || ty < 0 || ty >= n) {
            continue;
        }
        char url[72];
        snprintf(url, sizeof(url), "https://tile.openstreetmap.org/%d/%d/%d.png", z, (tx % n + n) % n, ty);
        int st = http_stream(url, png_bytes, d, &conn);
        ok = st == 200 && !d->bad && d->rows_done == want;
        ESP_LOGI(TAG, "tile %d/%d/%d: http %d, %d of %d rows", z, tx, ty, st, d->rows_done, want);
        tiles++;
    }
    http_close(&conn);
    free(d);
    free(ex);
    ok = ok && esp_partition_write(p, HDR_AT, h, sizeof(*h)) == ESP_OK;
    ESP_LOGI(TAG, "%s %s, %d tiles", name, ok ? "drawn" : "failed", tiles);
    return ok;
}

/* ---------- around home ---------- */

static hdr_t home_hdr(float lat, float lon)
{
    return (hdr_t){ MAGIC, lat, lon, g_cfg.radius_km, g_cfg.map };
}

const void *map_ready(float lat, float lon)
{
    static const void *mem;
    const hdr_t h = home_hdr(lat, lon);
    /* found by internet address, home wanders a little: not worth a new map */
    float px = R_MAX / (float)g_cfg.radius_km;
    return stored("map", &h, 110.57f * px, 111.32f * cosf(lat * (float)M_PI / 180) * px, &mem);
}

bool map_build(float lat, float lon)
{
    double *wx = malloc(2 * (N + 1) * sizeof(double)), *wy = wx + N + 1;
    if (wx == NULL) {
        return false;
    }
    double k = g_cfg.radius_km / (double)R_MAX, cs = cos(lat * M_PI / 180);
    for (int i = 0; i <= N; i++) {
        double off = (i - N / 2 - 0.5) * k;
        wx[i] = (lon + off / (111.32 * cs) + 180) / 360;
        wy[i] = merc_y(lat - off / 110.57);
    }
    const hdr_t h = home_hdr(lat, lon);
    bool ok = build("map", &h, wx, wy);
    free(wx);
    return ok;
}

/* ---------- a whole route ---------- */

void route_view(const route_t *r, route_view_t *v)
{
    double x0 = 9, x1 = -9, y0 = 9, y1 = -9;
    for (int i = 0; i <= 16; i++) {
        double la, lo;
        geo_gc_point(r->from_lat, r->from_lon, r->to_lat, r->to_lon, i / 16.0, &la, &lo);
        double x = (geo_lon_unwrap(r->from_lon, lo) + 180) / 360, y = merc_y(la);
        x0 = fmin(x0, x);
        x1 = fmax(x1, x);
        y0 = fmin(y0, y);
        y1 = fmax(y1, y);
    }
    /* into the space between the captions; never closer than about zoom 9 */
    v->world = fmin(131072, fmin(136 / fmax(x1 - x0, 1e-6), 116 / fmax(y1 - y0, 1e-6)));
    v->world = fmax(v->world, N + 2);
    v->cx = (x0 + x1) / 2;
    v->cy = (y0 + y1) / 2 + 6 / v->world;
    double half = (N / 2 + 1) / v->world;
    v->cy = fmin(1 - half, fmax(half, v->cy));
}

void route_xy(const route_view_t *v, double lat, double lon, int *x, int *y)
{
    double dx = (lon + 180) / 360 - v->cx;
    *x = N / 2 + (int)lround((dx - round(dx)) * v->world);
    *y = N / 2 + (int)lround((merc_y(lat) - v->cy) * v->world);
}

static hdr_t route_hdr(const route_view_t *v)
{
    return (hdr_t){ MAGIC, v->cx, v->cy, (int)v->world, g_cfg.map };
}

const void *route_map_ready(const route_t *r)
{
    static const void *mem;
    route_view_t v;
    route_view(r, &v);
    const hdr_t h = route_hdr(&v);
    return stored("route", &h, v.world, v.world, &mem);
}

bool route_map_build(const route_t *r)
{
    double *wx = malloc(2 * (N + 1) * sizeof(double)), *wy = wx + N + 1;
    if (wx == NULL) {
        return false;
    }
    route_view_t v;
    route_view(r, &v);
    for (int i = 0; i <= N; i++) {
        wx[i] = v.cx + (i - N / 2 - 0.5) / v.world;
        wy[i] = v.cy + (i - N / 2 - 0.5) / v.world;
    }
    const hdr_t h = route_hdr(&v);
    bool ok = build("route", &h, wx, wy);
    free(wx);
    return ok;
}
