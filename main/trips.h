/* Saved flights: a short list to switch between, and flights that are
 * tracked by themselves on their day. For the bar display and the mini, which
 * supply the trips_port_ functions. Any task. */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define TRIPS_MAX 6

enum { TRIP_PLANNED, TRIP_ACTIVE, TRIP_DONE };

typedef struct {
    uint16_t uid;
    char     id[12];
    char     from[5], to[5];    /* "" until looked up */
    uint8_t  state;             /* TRIP_*, of a dated one */
    bool     dated, timed;
    bool     off_ok;            /* off_s: UTC offset of the airport it leaves */
    int32_t  off_s;
    int64_t  dep;               /* see trips_time.h */
    int64_t  first_air, landed, ended;   /* UTC, 0: not yet */
    uint8_t  tries;             /* look-ups made */
    bool     looked;
    int64_t  next_try;
    bool     has_from;          /* where it leaves from */
    float    from_lat, from_lon;
} trip_t;

void trips_init(void);
int  trips_list(trip_t out[TRIPS_MAX]);
/* date "" for any day, time "" when unknown. NULL, or what is wrong. */
const char *trips_add(const char *id, const char *date, const char *time);
bool trips_delete(uint16_t uid);
/* Track one now; copies its id. */
bool trips_track(uint16_t uid, char *id, size_t n);
/* "31 Dec 14:05", "tracking", "landed" ... */
void trips_when(const trip_t *t, char *out, size_t n);

/* for the flight task */
void trips_tick(void);                      /* start and end what is due */
bool trips_next_lookup(trip_t *out);        /* one that lacks its route */
void trips_looked(const trip_t *t);         /* the same, with what was found */
void trips_rename(const char *id, const char *callsign);
/* an aircraft in the air there is the same flight number of another day */
bool trips_other_day(const char *id, double lat, double lon);
void trips_seen(const char *id, bool in_air, bool landed);

/* what differs between the boards */
bool trips_port_tracked(const char *id);    /* is it the one being tracked? */
void trips_port_track(const char *id);      /* NULL: stop */
void trips_port_started(const char *id);    /* it began by itself */
bool trips_port_home_offset(int *off_s);    /* false: not known yet */
void trips_port_clock(char *out, size_t n, int hour, int min);
