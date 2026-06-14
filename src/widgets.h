#pragma once
#include "TFT_eSPI.h"
#include "geometry.h"
#include "weather.h"

// ---------------------------------------------------------------------------
// widgets — each function renders one dashboard element into its Rect on the
// EPaper sprite. They read only their inputs and never touch global state, so
// each can be exercised in isolation against a mock WeatherModel.
// ---------------------------------------------------------------------------

// Analog clock face: hour ticks, hour + minute hands. `hour24` 0–23.
void widget_clock(EPaper *g, const Rect &r, int hour24, int minute);

// Day-of-week (large) over month/day (smaller). Strings supplied by caller.
void widget_datehead(EPaper *g, const Rect &r, const char *weekday,
                     const char *monthday);

// Current conditions: big temperature, icon, and a feels/wind/humidity line.
// `stale` draws a small "as of HH:MM" marker when the data is not fresh.
void widget_current(EPaper *g, const Rect &r, const WeatherModel &m,
                    bool stale, int as_of_hour, int as_of_min);

// Multi-day forecast column: per day a label, icon, and hi/lo.
void widget_forecast(EPaper *g, const Rect &r, const WeatherModel &m);

// Apple-style hourly timeline: temperature line + rain-chance bars + legend.
void widget_hourly(EPaper *g, const Rect &r, const WeatherModel &m);

// "Waiting for weather…" placeholder shown before the first successful fetch.
void widget_weather_placeholder(EPaper *g, const Rect &r);
