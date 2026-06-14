#include "weather.h"
#include <ArduinoJson.h>
#include <string.h>

// ---------------------------------------------------------------------------
// WMO weather-code interpretation
// https://open-meteo.com/en/docs  (WW interpretation codes)
// ---------------------------------------------------------------------------
enum WxIcon weather_icon_for_code(int c)
{
    switch (c) {
        case 0:                      return WX_CLEAR;
        case 1: case 2:              return WX_PARTLY;
        case 3:                      return WX_CLOUDY;
        case 45: case 48:            return WX_FOG;
        case 51: case 53: case 55:
        case 56: case 57:            return WX_DRIZZLE;
        case 61: case 63: case 65:
        case 66: case 67:
        case 80: case 81: case 82:   return WX_RAIN;
        case 71: case 73: case 75:
        case 77: case 85: case 86:   return WX_SNOW;
        case 95: case 96: case 99:   return WX_THUNDER;
        default:                     return WX_UNKNOWN;
    }
}

const char *weather_desc_for_code(int c)
{
    switch (weather_icon_for_code(c)) {
        case WX_CLEAR:   return "Clear";
        case WX_PARTLY:  return "Partly";
        case WX_CLOUDY:  return "Cloudy";
        case WX_FOG:     return "Fog";
        case WX_DRIZZLE: return "Drizzle";
        case WX_RAIN:    return "Rain";
        case WX_SNOW:    return "Snow";
        case WX_THUNDER: return "Storm";
        default:         return "--";
    }
}

void weekday_label(uint32_t unix_local_seconds, char out[4])
{
    static const char *names[7] =
        {"Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat"};
    long days = (long)(unix_local_seconds / 86400UL);
    int wd = (int)((days + 4) % 7);   // 1970-01-01 was a Thursday
    if (wd < 0) wd += 7;
    memcpy(out, names[wd], 4);
}

static int local_hour_of(uint32_t unix_utc, long offset)
{
    long local = (long)unix_utc + offset;
    int h = (int)((local % 86400L) / 3600L);
    if (h < 0) h += 24;
    return h;
}

static int local_minute_of_day(uint32_t unix_utc, long offset)
{
    long local = (long)unix_utc + offset;
    int m = (int)((local % 86400L) / 60L);
    if (m < 0) m += 1440;
    return m;
}

bool weather_parse(const char *json, size_t len, uint32_t now_unixtime,
                   WeatherModel *out)
{
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, json, len);
    if (err) return false;

    JsonObject current = doc["current"];
    JsonObject hourly  = doc["hourly"];
    JsonObject daily   = doc["daily"];
    if (current.isNull() || hourly.isNull() || daily.isNull()) return false;

    long offset = doc["utc_offset_seconds"] | 0L;

    WeatherModel m;
    memset(&m, 0, sizeof(m));
    m.utc_offset_sec = offset;

    // --- current ---
    m.current_temp   = current["temperature_2m"]       | 0.0f;
    m.apparent_temp  = current["apparent_temperature"]  | m.current_temp;
    m.current_code   = current["weather_code"]          | 0;
    m.current_icon   = weather_icon_for_code(m.current_code);
    m.wind_speed     = current["wind_speed_10m"]        | 0.0f;
    m.humidity       = current["relative_humidity_2m"]  | 0;
    m.fetched_epoch  = current["time"]                  | now_unixtime;

    // --- hourly: take the first WX_MAX_HOURS entries at/after now ---
    JsonArray h_time   = hourly["time"];
    JsonArray h_temp   = hourly["temperature_2m"];
    JsonArray h_precip = hourly["precipitation_probability"];
    int total = h_time.size();
    int start = 0;
    if (now_unixtime > 0) {
        for (int i = 0; i < total; i++) {
            uint32_t t = h_time[i] | 0UL;
            if (t >= now_unixtime) { start = i; break; }
        }
    }
    int hc = 0;
    for (int i = start; i < total && hc < WX_MAX_HOURS; i++, hc++) {
        uint32_t t = h_time[i] | 0UL;
        m.hours[hc].hour        = local_hour_of(t, offset);
        m.hours[hc].temp        = h_temp[i]   | 0.0f;
        m.hours[hc].precip_prob = h_precip[i] | 0;
    }
    m.hour_count = hc;

    // --- daily forecast ---
    JsonArray d_time = daily["time"];
    JsonArray d_code = daily["weather_code"];
    JsonArray d_max  = daily["temperature_2m_max"];
    JsonArray d_min  = daily["temperature_2m_min"];
    int dtotal = d_time.size();
    int dc = 0;
    for (int i = 0; i < dtotal && dc < WX_MAX_DAYS; i++, dc++) {
        uint32_t t = d_time[i] | 0UL;
        weekday_label((uint32_t)((long)t + offset), m.days[dc].label);
        int code = d_code[i] | 0;
        m.days[dc].icon     = weather_icon_for_code(code);
        m.days[dc].temp_max = d_max[i] | 0.0f;
        m.days[dc].temp_min = d_min[i] | 0.0f;
    }
    m.day_count = dc;

    // --- sun times (day 0) ---
    JsonArray sunrise = daily["sunrise"];
    JsonArray sunset  = daily["sunset"];
    m.sunrise_min = sunrise.size() ? local_minute_of_day(sunrise[0] | 0UL, offset) : 6 * 60;
    m.sunset_min  = sunset.size()  ? local_minute_of_day(sunset[0]  | 0UL, offset) : 20 * 60;

    m.valid = true;
    *out = m;
    return true;
}
