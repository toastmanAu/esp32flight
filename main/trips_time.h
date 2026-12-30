/* Date rules of the saved flights. No device code: tools/host_tests.sh runs
 * them. "dep" is the departure as on the ticket, local time of the airport,
 * in seconds since 1970 as if it were UTC; "local" is the present time there
 * in the same form. Without a time, dep is midnight. */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#define TRIP_H 3600LL

static inline int64_t trip_days(int y, int m, int d)
{
    y -= m <= 2;
    int era = y / 400, yoe = y - era * 400;
    int doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    return era * 146097LL + yoe * 365 + yoe / 4 - yoe / 100 + doy - 719468;
}

/* "2026-12-31" and "14:05" or "" */
static inline bool trip_parse(const char *date, const char *time, int64_t *dep, bool *timed)
{
    static const uint8_t len[12] = { 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };
    int y, m, d, hh = 0, mm = 0;
    char x;
    if (sscanf(date, "%4d-%2d-%2d%c", &y, &m, &d, &x) != 3 || y < 2024 || y > 2099 || m < 1 || m > 12 ||
        d < 1 || d > len[m - 1] + (m == 2 && y % 4 == 0)) {
        return false;
    }
    *timed = time[0] != '\0';
    if (*timed && (sscanf(time, "%2d:%2d%c", &hh, &mm, &x) != 2 || hh < 0 || hh > 23 || mm < 0 || mm > 59)) {
        return false;
    }
    *dep = trip_days(y, m, d) * 24 * TRIP_H + hh * TRIP_H + mm * 60;
    return true;
}

/* tracking begins an hour early, to see it at the gate */
static inline int64_t trip_begin(int64_t dep, bool timed)
{
    return timed ? dep - TRIP_H : dep;
}

/* given up on when it was never seen in the air by then */
static inline int64_t trip_give_up(int64_t dep, bool timed)
{
    return dep + (timed ? 12 : 26) * TRIP_H;
}

/* The same flight number of another day, by when it must have taken off?
 * The speed is on the high side: rather accept a neighbour than reject the
 * right one. */
static inline bool trip_other_day(int64_t local, double flown_km, int64_t dep, bool timed)
{
    int64_t off = local - (int64_t)(flown_km / 1000.0 * TRIP_H);
    return off < dep - (timed ? 2 : 1) * TRIP_H || off > trip_give_up(dep, timed);
}
