#pragma once
#include <math.h>

// ---------------------------------------------------------------------------
// clockface — pure geometry for the analog clock. Angles measured in degrees
// clockwise from 12 o'clock. Endpoint helpers convert an angle + length into
// the screen coordinates of a hand tip (y grows downward).
// ---------------------------------------------------------------------------

static inline float clock_hour_angle(int hour24, int minute)
{
    int h = hour24 % 12;
    return (h + minute / 60.0f) * 30.0f;   // 360 / 12
}

static inline float clock_minute_angle(int minute)
{
    return (minute % 60) * 6.0f;           // 360 / 60
}

// Tip coordinate of a hand of length `len` at `angle_deg` from a centre.
static inline void clock_hand_tip(int cx, int cy, float len, float angle_deg,
                                  int *out_x, int *out_y)
{
    float rad = angle_deg * 3.14159265358979f / 180.0f;
    *out_x = cx + (int)(len * sinf(rad) + 0.5f);
    *out_y = cy - (int)(len * cosf(rad) + 0.5f);   // 0° points up
}

// Tip coordinate of the i-th hour tick (0..11) on a circle of radius `r`.
static inline void clock_tick_point(int cx, int cy, float r, int i,
                                    int *out_x, int *out_y)
{
    clock_hand_tip(cx, cy, r, i * 30.0f, out_x, out_y);
}
