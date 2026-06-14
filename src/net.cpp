#include "net.h"
#include "config.h"

#include <WiFi.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <time.h>

bool net_connect(uint32_t timeout_ms)
{
    if (WiFi.status() == WL_CONNECTED) return true;

    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    uint32_t start = millis();
    while (WiFi.status() != WL_CONNECTED && (millis() - start) < timeout_ms) {
        delay(200);
    }
    bool ok = WiFi.status() == WL_CONNECTED;
    Serial0.printf("[net] WiFi %s\n", ok ? "connected" : "FAILED");
    return ok;
}

// Replace '/' with %2F so an IANA timezone survives the query string.
static String url_escape_tz(const char *tz)
{
    String out;
    for (const char *p = tz; *p; p++) {
        if (*p == '/') out += "%2F";
        else           out += *p;
    }
    return out;
}

static String build_url()
{
    String u = "https://api.open-meteo.com/v1/forecast";
    u += "?latitude=";  u += String(LATITUDE, 4);
    u += "&longitude="; u += String(LONGITUDE, 4);
    u += "&current=temperature_2m,relative_humidity_2m,apparent_temperature,"
         "weather_code,wind_speed_10m";
    u += "&hourly=temperature_2m,precipitation_probability";
    u += "&daily=weather_code,temperature_2m_max,temperature_2m_min,"
         "sunrise,sunset";
    u += "&timezone=";  u += url_escape_tz(TIMEZONE);
    u += "&timeformat=unixtime&forecast_days=6";
#if UNITS_FAHRENHEIT
    u += "&temperature_unit=fahrenheit&wind_speed_unit=mph";
#endif
    return u;
}

size_t net_fetch_weather(char *buf, size_t cap)
{
    WiFiClientSecure client;
    client.setInsecure();             // Open-Meteo over TLS, skip cert pinning

    HTTPClient http;
    String url = build_url();
    if (!http.begin(client, url)) {
        Serial0.println("[net] http.begin failed");
        return 0;
    }

    int code = http.GET();
    if (code != HTTP_CODE_OK) {
        Serial0.printf("[net] HTTP GET -> %d\n", code);
        http.end();
        return 0;
    }

    String payload = http.getString();
    http.end();

    size_t n = payload.length();
    if (n == 0 || n >= cap) {
        Serial0.printf("[net] payload size %u (cap %u) rejected\n",
                       (unsigned)n, (unsigned)cap);
        return 0;
    }
    memcpy(buf, payload.c_str(), n);
    buf[n] = '\0';
    Serial0.printf("[net] fetched %u bytes\n", (unsigned)n);
    return n;
}

uint32_t net_now_epoch()
{
    time_t now = time(nullptr);
    if (now < 1000000000UL) return 0;   // clock not set yet
    return (uint32_t)now;
}

bool net_sync_time(uint32_t timeout_ms)
{
    // UTC; Open-Meteo already returns local-adjusted minute fields via offset.
    configTime(0, 0, "pool.ntp.org", "time.nist.gov");
    uint32_t start = millis();
    while (net_now_epoch() == 0 && (millis() - start) < timeout_ms) {
        delay(200);
    }
    bool ok = net_now_epoch() != 0;
    Serial0.printf("[net] NTP %s\n", ok ? "synced" : "FAILED");
    return ok;
}

void net_shutdown()
{
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
}
