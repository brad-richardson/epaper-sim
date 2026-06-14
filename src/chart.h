#pragma once
#include "weather.h"

// ---------------------------------------------------------------------------
// chart — pure scaling math for the hourly timeline. No drawing, no Arduino,
// so it can be unit-tested on the host. The widget layer turns these numbers
// into GFX calls.
// ---------------------------------------------------------------------------

struct ChartScale {
    float tmin;   // bottom of the temperature axis (already padded)
    float tmax;   // top of the temperature axis
};

// Temperature axis range across `n` hours, padded by 1 degree on each side so
// the line never touches the plot edges. Falls back to a sane band if n == 0.
static inline ChartScale chart_temp_range(const struct WxHour *hours, int n)
{
    ChartScale s = { 0.0f, 1.0f };
    if (n <= 0) { s.tmin = 50.0f; s.tmax = 70.0f; return s; }
    float lo = hours[0].temp, hi = hours[0].temp;
    for (int i = 1; i < n; i++) {
        if (hours[i].temp < lo) lo = hours[i].temp;
        if (hours[i].temp > hi) hi = hours[i].temp;
    }
    if (hi - lo < 1.0f) hi = lo + 1.0f;   // avoid divide-by-zero on flat data
    s.tmin = lo - 1.0f;
    s.tmax = hi + 1.0f;
    return s;
}

// Map a temperature to a y pixel inside [top, top+height). Higher temperature
// maps to a smaller y (closer to the top), matching screen coordinates.
static inline int chart_temp_y(float temp, ChartScale s, int top, int height)
{
    float frac = (temp - s.tmin) / (s.tmax - s.tmin);
    if (frac < 0.0f) frac = 0.0f;
    if (frac > 1.0f) frac = 1.0f;
    return top + (int)((1.0f - frac) * (height - 1) + 0.5f);
}

// Map a precipitation probability (0–100) to a bar height in [0, max_h].
static inline int chart_precip_h(int prob, int max_h)
{
    if (prob < 0)   prob = 0;
    if (prob > 100) prob = 100;
    return (int)((prob / 100.0f) * max_h + 0.5f);
}
