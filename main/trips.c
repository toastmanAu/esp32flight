#include "sdkconfig.h"
#if CONFIG_CANFLIGHT_BOARD_TDISPLAY_LONG

#include "trips.h"

#include <ctype.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include "clock_fmt.h"
#include "esp_log.h"
#include "flight_task.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "settings.h"
#include "trips_time.h"
#include "tz.h"
#include "ui.h"
#ifdef ESP_PLATFORM
#include "nvs.h"
#endif

static const char *TAG = "trips";

/* what is stored; another size or version is not read */
static struct {
    uint16_t version, next_uid;
    int32_t  n;
    trip_t   t[TRIPS_MAX];
} s_db = { .version = 1, .next_uid = 1 };
static SemaphoreHandle_t s_lock;

#define LOCK()   xSemaphoreTake(s_lock, portMAX_DELAY)
#define UNLOCK() xSemaphoreGive(s_lock)

static void save(void)
{
#ifdef ESP_PLATFORM
    nvs_handle_t h;
    if (nvs_open("trips", NVS_READWRITE, &h) == ESP_OK) {
        esp_err_t err = nvs_set_blob(h, "list", &s_db, sizeof(s_db));
        if (err == ESP_OK) {
            err = nvs_commit(h);
        }
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "not saved: %s", esp_err_to_name(err));
        }
        nvs_close(h);
    }
#endif
}

void trips_init(void)
{
    s_lock = xSemaphoreCreateMutex();
#ifdef ESP_PLATFORM
    nvs_handle_t h;
    static typeof(s_db) in;
    size_t len = sizeof(in);
    if (nvs_open("trips", NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_blob(h, "list", &in, &len) == ESP_OK && len == sizeof(in) && in.version == s_db.version &&
            in.n >= 0 && in.n <= TRIPS_MAX) {
            s_db = in;
        }
        nvs_close(h);
    }
#endif
    ESP_LOGI(TAG, "%d saved flight(s)", (int)s_db.n);
}

static trip_t *by_uid(uint16_t uid)
{
    for (int i = 0; i < s_db.n; i++) {
        if (s_db.t[i].uid == uid) {
            return &s_db.t[i];
        }
    }
    return NULL;
}

static trip_t *active(const char *id)
{
    for (int i = 0; i < s_db.n; i++) {
        if (s_db.t[i].state == TRIP_ACTIVE && strcasecmp(s_db.t[i].id, id) == 0) {
            return &s_db.t[i];
        }
    }
    return NULL;
}

static void drop(trip_t *t)
{
    int i = (int)(t - s_db.t);
    memmove(t, t + 1, (s_db.n - i - 1) * sizeof(*t));
    s_db.n--;
}

static bool tracked(const trip_t *t)
{
    const settings_t *c = settings_get();
    return c->track_on && strcasecmp(c->track_id, t->id) == 0;
}

/* present time at the airport it leaves from, else at home */
static int64_t local_now(const trip_t *t)
{
    return (int64_t)time(NULL) + (t->off_ok ? t->off_s : tz_home_offset());
}

static bool clock_ok(void)
{
    return time(NULL) > 1700000000 && tz_home_known();
}

int trips_list(trip_t out[TRIPS_MAX])
{
    LOCK();
    int n = s_db.n;
    memcpy(out, s_db.t, sizeof(s_db.t));
    UNLOCK();
    return n;
}

const char *trips_add(const char *id, const char *date, const char *time)
{
    trip_t t = { 0 };
    size_t n = 0;
    for (; *id; id++) {
        if (*id == ' ') {
            continue;
        }
        if ((!isalnum((unsigned char)*id) && *id != '-') || n >= sizeof(t.id) - 1) {
            return "That is not a flight number.";
        }
        t.id[n++] = (char)toupper((unsigned char)*id);
    }
    if (n < 2) {
        return "Enter a flight number.";
    }
    t.dated = date[0] != '\0';
    if (!t.dated && time[0]) {
        return "Enter a date too.";
    }
    if (t.dated && !trip_parse(date, time, &t.dep, &t.timed)) {
        return "That is not a date and time.";
    }
    if (t.dated && clock_ok() && local_now(&t) > trip_give_up(t.dep, t.timed)) {
        return "That day is over.";
    }
    const char *err = NULL;
    LOCK();
    for (int i = 0; i < s_db.n && s_db.n == TRIPS_MAX; i++) {
        if (s_db.t[i].state == TRIP_DONE) {
            drop(&s_db.t[i]);
        }
    }
    for (int i = 0; i < s_db.n; i++) {
        const trip_t *o = &s_db.t[i];
        if (strcmp(o->id, t.id) == 0 && o->dated == t.dated && o->dep == t.dep) {
            err = "That flight is already saved.";
        }
    }
    if (err == NULL && s_db.n == TRIPS_MAX) {
        err = "The list is full. Delete a flight first.";
    }
    if (err == NULL) {
        t.uid = s_db.next_uid++;
        /* by date, those for any day last */
        int i = s_db.n;
        while (i > 0 && t.dated && (!s_db.t[i - 1].dated || s_db.t[i - 1].dep > t.dep)) {
            s_db.t[i] = s_db.t[i - 1];
            i--;
        }
        s_db.t[i] = t;
        s_db.n++;
        save();
    }
    UNLOCK();
    return err;
}

bool trips_delete(uint16_t uid)
{
    LOCK();
    trip_t *t = by_uid(uid);
    if (t != NULL) {
        drop(t);
        save();
    }
    UNLOCK();
    return t != NULL;
}

static void track(const char *id)
{
    settings_t *c = settings_get();
    strlcpy(c->track_id, id, sizeof(c->track_id));
    c->track_on = true;
    settings_save();
    flight_task_track_now();
}

bool trips_track(uint16_t uid, char *id, size_t n)
{
    LOCK();
    const trip_t *t = by_uid(uid);
    if (t != NULL) {
        strlcpy(id, t->id, n);
    }
    UNLOCK();
    if (t != NULL) {
        track(id);
    }
    return t != NULL;
}

void trips_when(const trip_t *t, char *out, size_t n)
{
    static const char mon[12][4] = { "Jan", "Feb", "Mar", "Apr", "May", "Jun",
                                     "Jul", "Aug", "Sep", "Oct", "Nov", "Dec" };
    if (t->state == TRIP_DONE) {
        strlcpy(out, t->landed ? "landed" : t->first_air ? "finished" : "was not seen", n);
    } else if (tracked(t) && (!t->dated || t->state == TRIP_ACTIVE)) {
        strlcpy(out, t->landed ? "landed" : "tracking", n);
    } else if (!t->dated) {
        strlcpy(out, "any day", n);
    } else {
        time_t d = (time_t)t->dep;
        struct tm tm;
        char hm[12] = "";
        gmtime_r(&d, &tm);
        if (t->timed) {
            clock_fmt(hm, sizeof(hm), tm.tm_hour, tm.tm_min);
        }
        snprintf(out, n, "%d %s%s%s", tm.tm_mday, mon[tm.tm_mon], hm[0] ? " " : "", hm);
    }
}

void trips_tick(void)
{
    if (!clock_ok()) {
        return;
    }
    const int64_t now = time(NULL);
    char start[12] = "", stop[12] = "";
    bool changed = false;
    LOCK();
    for (int i = s_db.n - 1; i >= 0; i--) {
        trip_t *t = &s_db.t[i];
        if (!t->dated) {
            continue;
        }
        int64_t local = local_now(t);
        if (t->state == TRIP_PLANNED && local >= trip_begin(t->dep, t->timed)) {
            t->state = TRIP_ACTIVE;
            changed = true;
            if (local <= trip_give_up(t->dep, t->timed) && !start[0]) {
                strlcpy(start, t->id, sizeof(start));    /* of several, the last to leave */
            }
        }
        if (t->state == TRIP_ACTIVE &&
            (t->landed ? now > t->landed + TRIP_H / 2
             : t->first_air ? now > t->first_air + 22 * TRIP_H
                            : local > trip_give_up(t->dep, t->timed))) {
            t->state = TRIP_DONE;
            t->ended = now;
            changed = true;
            if (tracked(t)) {
                strlcpy(stop, t->id, sizeof(stop));
            }
        } else if (t->state == TRIP_DONE && now > t->ended + 24 * TRIP_H) {
            drop(t);
            changed = true;
        }
    }
    if (changed) {
        save();
    }
    UNLOCK();
    if (start[0]) {
        char m[48];
        ESP_LOGI(TAG, "%s is due", start);
        track(start);
        snprintf(m, sizeof(m), "Now tracking %s", start);
        ui_notice(m);
    } else if (stop[0]) {
        ESP_LOGI(TAG, "%s is over", stop);
        settings_get()->track_on = false;
        settings_save();
    }
}

bool trips_next_lookup(trip_t *out)
{
    const int64_t now = time(NULL);
    bool found = false;
    LOCK();
    for (int i = 0; i < s_db.n && !found; i++) {
        trip_t *t = &s_db.t[i];
        if (!t->looked && t->tries < 5 && now >= t->next_try) {
            t->tries++;
            t->next_try = now + 120;
            *out = *t;
            found = true;
        }
    }
    UNLOCK();
    return found;
}

void trips_looked(uint16_t uid, const char *id, const char *from, const char *to, bool off_ok, int off_s)
{
    LOCK();
    trip_t *t = by_uid(uid);
    if (t != NULL) {
        strlcpy(t->id, id, sizeof(t->id));
        strlcpy(t->from, from, sizeof(t->from));
        strlcpy(t->to, to, sizeof(t->to));
        t->off_ok = off_ok;
        t->off_s = off_s;
        t->looked = off_ok;
        save();
    }
    UNLOCK();
}

void trips_rename(const char *id, const char *callsign)
{
    bool any = false;
    LOCK();
    for (int i = 0; i < s_db.n; i++) {
        if (strcmp(s_db.t[i].id, id) == 0) {
            strlcpy(s_db.t[i].id, callsign, sizeof(s_db.t[i].id));
            any = true;
        }
    }
    if (any) {
        save();
    }
    UNLOCK();
}

bool trips_other_day(const char *id, double flown_km)
{
    LOCK();
    const trip_t *t = active(id);
    bool other = t != NULL && !t->first_air && trip_other_day(local_now(t), flown_km, t->dep, t->timed);
    UNLOCK();
    return other;
}

void trips_seen(const char *id, bool in_air, bool landed)
{
    LOCK();
    trip_t *t = active(id);
    if (t != NULL) {
        if (in_air && (!t->first_air || t->landed)) {
            t->first_air = t->first_air ? t->first_air : time(NULL);
            t->landed = 0;
            save();
        } else if (landed && t->first_air && !t->landed) {
            t->landed = time(NULL);
            save();
        }
    }
    UNLOCK();
}

#endif
