#pragma once
#include "TFT_eSPI.h"
#include "weather.h"

// ---------------------------------------------------------------------------
// dashboard — owns the screen layout and composes the widgets into a single
// frame on the EPaper sprite. The caller (main) gathers inputs (weather, time,
// art state) and hands them over; the dashboard knows nothing about WiFi,
// deep sleep, or RTC memory.
// ---------------------------------------------------------------------------

struct DashInput {
    const WeatherModel *wx;     // current weather (may be !valid)
    int   hour24;               // local clock time for the analog face
    int   minute;
    char  weekday[4];           // "Sat"
    char  monthday[16];         // "June 14"
    bool  stale;                // weather data is not fresh
    int   as_of_hour;           // timestamp of the last good fetch
    int   as_of_min;
    const uint8_t *art_cells;   // ART_CELLS bytes, or nullptr to skip the tile
};

// Render the whole dashboard into the sprite. Does not call update().
void dashboard_render(EPaper *g, const DashInput &in);
