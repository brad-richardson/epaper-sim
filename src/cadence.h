#pragma once
#include <stdint.h>

// ---------------------------------------------------------------------------
// cadence — pure scheduling logic: when to wake next and whether to re-fetch
// weather. Kept hardware-free so it can be unit-tested on the host.
// ---------------------------------------------------------------------------

// Is the given local minute-of-day within daylight? Handles the normal case
// (sunrise < sunset). If sun times look invalid, defaults to daytime.
static inline bool is_daytime(int minute_of_day, int sunrise_min, int sunset_min)
{
    if (sunrise_min <= 0 || sunset_min <= 0 || sunset_min <= sunrise_min)
        return true;
    return minute_of_day >= sunrise_min && minute_of_day < sunset_min;
}

// Minutes to sleep until the next re-render, based on time of day.
static inline int next_wake_minutes(bool daytime, int day_wake_min,
                                    int night_wake_min)
{
    int m = daytime ? day_wake_min : night_wake_min;
    return m < 1 ? 1 : m;
}

// Should we hit the network this wake? True if we have never fetched, or if at
// least `refresh_min` minutes have elapsed since the last successful fetch.
static inline bool weather_due(uint32_t now_epoch, uint32_t last_fetch_epoch,
                               int refresh_min)
{
    if (last_fetch_epoch == 0) return true;
    if (now_epoch == 0)        return true;   // no clock yet → try to fetch
    if (now_epoch < last_fetch_epoch) return true;  // clock moved backwards
    return (now_epoch - last_fetch_epoch) >= (uint32_t)refresh_min * 60UL;
}

// Convert a wall-clock epoch to local minute-of-day given a UTC offset.
static inline int local_minute_of_day_from_epoch(uint32_t now_epoch, long offset)
{
    long local = (long)now_epoch + offset;
    int m = (int)((local % 86400L) / 60L);
    if (m < 0) m += 1440;
    return m;
}
