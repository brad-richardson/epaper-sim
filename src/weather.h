#pragma once
#include <stdint.h>
#include <stddef.h>

// ---------------------------------------------------------------------------
// WeatherModel — the parsed, display-ready weather state. Populated from an
// Open-Meteo JSON response by weather_parse(). All temperatures are already in
// the configured units (the request asks Open-Meteo to convert), so the
// renderer never does unit math.
// ---------------------------------------------------------------------------

#define WX_MAX_HOURS 12   // hourly points shown in the timeline
#define WX_MAX_DAYS  5    // days shown in the forecast column

// Coarse weather category derived from a WMO weather code. Used to pick an
// icon and a one-word description without the renderer knowing WMO codes.
enum WxIcon {
    WX_CLEAR = 0,
    WX_PARTLY,
    WX_CLOUDY,
    WX_FOG,
    WX_DRIZZLE,
    WX_RAIN,
    WX_SNOW,
    WX_THUNDER,
    WX_UNKNOWN
};

struct WxHour {
    int   hour;          // local hour-of-day, 0–23
    float temp;          // temperature in configured units
    int   precip_prob;   // precipitation probability, 0–100
};

struct WxDay {
    char     label[4];   // "Sun", "Mon", … (3 chars + NUL)
    enum WxIcon icon;
    float    temp_max;
    float    temp_min;
};

struct WeatherModel {
    bool   valid;        // false until a successful parse

    // Current conditions
    float  current_temp;
    float  apparent_temp;
    enum WxIcon current_icon;
    int    current_code; // raw WMO code (kept for description lookup)
    float  wind_speed;
    int    humidity;     // relative humidity %

    // Next-N-hours timeline
    int    hour_count;
    struct WxHour hours[WX_MAX_HOURS];

    // Multi-day forecast
    int    day_count;
    struct WxDay days[WX_MAX_DAYS];

    // Sun (local minutes since midnight) — drives day/night cadence
    int    sunrise_min;
    int    sunset_min;

    long   utc_offset_sec;  // seconds to add to UTC for local time
    uint32_t fetched_epoch; // unixtime of the current reading (0 if none)
};

// Map a WMO weather code to a coarse icon category.
enum WxIcon weather_icon_for_code(int wmo_code);

// One-word, display-ready description for a WMO code (e.g. "Clear", "Rain").
const char *weather_desc_for_code(int wmo_code);

// Three-letter weekday label ("Sun".."Sat") for a unix timestamp + the UTC
// offset (seconds) that makes it local. Writes into out[4].
void weekday_label(uint32_t unix_local_seconds, char out[4]);

// Parse an Open-Meteo JSON response into `out`. Returns true on success; on
// failure leaves out->valid as-is (caller keeps the last-good model).
//
// `now_unixtime` is the device's current epoch, used to pick which hourly
// entries are "next". Pass 0 to start from the first hourly entry.
bool weather_parse(const char *json, size_t len, uint32_t now_unixtime,
                   WeatherModel *out);
