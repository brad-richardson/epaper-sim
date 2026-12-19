// ===========================================================================
// SIM_DOOR — office door status sign (busy / focus / free)
//
// Every wake:
//   1. read the battery
//   2. join Wi-Fi (fast path: channel + BSSID remembered in RTC memory)
//   3. if a side button woke us, POST it to DOOR_BUTTON_URL (optional)
//   4. GET DOOR_STATUS_URL — a Home Assistant entity or tools/door_server.py
//   5. redraw only if what's on screen would change
//   6. deep sleep until the server's next_check, or until a button press
//
// The panel keeps its image with no power, so the battery is only spent on
// the short Wi-Fi wake and on real changes (~17 s per colour refresh).
// ===========================================================================
#ifdef SIM_DOOR

#include <Arduino.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <ArduinoJson.h>
#include <esp_sleep.h>

#include "TFT_eSPI.h"
#include "door_logic.h"

#if __has_include("door_config.h")
#include "door_config.h"
#else
#error "Copy include/door_config.example.h to include/door_config.h and fill in your Wi-Fi and status URL"
#endif

#ifndef DOOR_STATUS_TOKEN
#define DOOR_STATUS_TOKEN ""
#endif
#ifndef DOOR_BUTTON_TOKEN
#define DOOR_BUTTON_TOKEN ""
#endif
#ifndef DOOR_LOW_BATTERY_MV
#define DOOR_LOW_BATTERY_MV 3450
#endif
#ifndef DOOR_OFFLINE_AFTER_FAILS
#define DOOR_OFFLINE_AFTER_FAILS 4
#endif

// ---------------------------------------------------------------------------
// reTerminal E1002 pins (Seeed wiki, "Onboard Peripherals")
// ---------------------------------------------------------------------------
#define PIN_KEY_GREEN   3   // KEY0, right (green) button, active low
#define PIN_KEY_MIDDLE  4   // KEY1, active low
#define PIN_KEY_LEFT    5   // KEY2, active low
#define PIN_LED         6   // active low
#define PIN_BAT_ADC     1
#define PIN_BAT_ENABLE  21

#define KEY_WAKE_MASK ((1ULL << PIN_KEY_GREEN) | (1ULL << PIN_KEY_MIDDLE) | (1ULL << PIN_KEY_LEFT))

// ---------------------------------------------------------------------------
// State kept across deep sleep
// ---------------------------------------------------------------------------
RTC_DATA_ATTR static uint32_t rtc_screen_hash = 0;
RTC_DATA_ATTR static uint8_t  rtc_fail_count  = 0;
RTC_DATA_ATTR static bool     rtc_have_ap     = false;
RTC_DATA_ATTR static uint8_t  rtc_bssid[6];
RTC_DATA_ATTR static int32_t  rtc_channel     = 0;
RTC_DATA_ATTR static DoorStatus rtc_last;      // last good status, redrawn on failure flags

static EPaper *epaper = nullptr;

// ---------------------------------------------------------------------------
static uint32_t read_battery_mv()
{
    pinMode(PIN_BAT_ENABLE, OUTPUT);
    digitalWrite(PIN_BAT_ENABLE, HIGH);
    delay(5);
    uint32_t sum = 0;
    for (int i = 0; i < 4; i++) sum += analogReadMilliVolts(PIN_BAT_ADC);
    digitalWrite(PIN_BAT_ENABLE, LOW);
    return (sum / 4) * 2;  // 1:2 divider on the board
}

static void blink_led(int ms)
{
    pinMode(PIN_LED, OUTPUT);
    digitalWrite(PIN_LED, LOW);
    delay(ms);
    digitalWrite(PIN_LED, HIGH);
}

// ---------------------------------------------------------------------------
static bool wifi_connect()
{
    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);

    if (rtc_have_ap) {
        WiFi.begin(DOOR_WIFI_SSID, DOOR_WIFI_PASS, rtc_channel, rtc_bssid, true);
        uint32_t t0 = millis();
        while (WiFi.status() != WL_CONNECTED && millis() - t0 < 5000) delay(20);
        if (WiFi.status() == WL_CONNECTED) return true;
        Serial0.println("[wifi] fast reconnect failed, scanning");
        WiFi.disconnect();
        rtc_have_ap = false;
    }

    WiFi.begin(DOOR_WIFI_SSID, DOOR_WIFI_PASS);
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 12000) delay(50);
    if (WiFi.status() != WL_CONNECTED) return false;

    const uint8_t *b = WiFi.BSSID();
    if (b) {
        memcpy(rtc_bssid, b, 6);
        rtc_channel = WiFi.channel();
        rtc_have_ap = true;
    }
    return true;
}

static bool http_begin(HTTPClient &http, WiFiClient &plain, WiFiClientSecure &tls,
                       const char *url, const char *token)
{
    bool ok;
    if (strncmp(url, "https://", 8) == 0) {
        tls.setInsecure();  // LAN device; see README if you want pinning
        ok = http.begin(tls, url);
    } else {
        ok = http.begin(plain, url);
    }
    if (!ok) return false;
    http.setConnectTimeout(5000);
    http.setTimeout(8000);
    if (token && *token) {
        String auth = String("Bearer ") + token;
        http.addHeader("Authorization", auth);
    }
    return true;
}

// ---------------------------------------------------------------------------
#ifdef DOOR_BUTTON_URL
static void post_button(const char *name, uint32_t battery_mv)
{
    WiFiClient plain;
    WiFiClientSecure tls;
    HTTPClient http;
    if (!http_begin(http, plain, tls, DOOR_BUTTON_URL, DOOR_BUTTON_TOKEN)) return;
    http.addHeader("Content-Type", "application/json");
    char body[96];
    snprintf(body, sizeof(body), "{\"button\":\"%s\",\"battery_mv\":%lu}",
             name, (unsigned long)battery_mv);
    int code = http.POST((uint8_t *)body, strlen(body));
    Serial0.printf("[button] POST %s -> %d\n", name, code);
    http.end();
    delay(1500);  // give Home Assistant a moment to re-render its template
}
#endif

// Accepts either a plain document
//   {"state":"busy","label":"Free at 2:30","until":"2:30","next_check":900}
// or a Home Assistant state object
//   {"state":"busy","attributes":{"label":...,"until":...,"next_check":...}}
static bool fetch_status(DoorStatus *out, uint32_t battery_mv, const char *wake)
{
    WiFiClient plain;
    WiFiClientSecure tls;
    HTTPClient http;
    if (!http_begin(http, plain, tls, DOOR_STATUS_URL, DOOR_STATUS_TOKEN)) return false;

    char mv[12];
    snprintf(mv, sizeof(mv), "%lu", (unsigned long)battery_mv);
    http.addHeader("X-Battery-mV", mv);
    http.addHeader("X-Door-Wake", wake);

    int code = http.GET();
    if (code != 200) {
        Serial0.printf("[http] GET -> %d\n", code);
        http.end();
        return false;
    }
    String body = http.getString();
    http.end();

    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, body);
    if (err) {
        Serial0.printf("[http] bad JSON: %s\n", err.c_str());
        return false;
    }

    JsonObjectConst root = doc.as<JsonObjectConst>();
    JsonObjectConst attrs = root["attributes"].is<JsonObjectConst>()
                                ? root["attributes"].as<JsonObjectConst>()
                                : root;

    memset(out, 0, sizeof(*out));
    out->state = door_state_from_string(root["state"] | "");
    door_copy(out->headline, sizeof(out->headline), attrs["headline"] | "");
    door_copy(out->label,    sizeof(out->label),    attrs["label"] | "");
    door_copy(out->until,    sizeof(out->until),    attrs["until"] | "");
    out->next_check_s = door_clamp_sleep(attrs["next_check"] | 0UL);
    door_apply_defaults(out);
    return true;
}

// ---------------------------------------------------------------------------
// Drawing
// ---------------------------------------------------------------------------
static void state_colors(DoorState st, uint16_t *bg, uint16_t *fg)
{
    switch (st) {
        case DOOR_BUSY:  *bg = TFT_RED;    *fg = TFT_WHITE; break;
        case DOOR_FOCUS: *bg = TFT_YELLOW; *fg = TFT_BLACK; break;
        case DOOR_FREE:  *bg = TFT_GREEN;  *fg = TFT_WHITE; break;
        case DOOR_AWAY:  *bg = TFT_BLUE;   *fg = TFT_WHITE; break;
        default:         *bg = TFT_WHITE;  *fg = TFT_BLACK; break;
    }
}

// Draw centred text at the largest scale (max_size down to 1) that fits
// max_w; if even scale 1 of the big font is too wide, step down fonts.
static void draw_fit(const char *s, int max_size, int cy, int max_w, uint16_t color)
{
    if (!s || !*s) return;
    static const GFXfont *fonts[] = { &FreeSansBold24pt7b, &FreeSansBold18pt7b, &FreeSansBold12pt7b };
    epaper->setTextColor(color);
    epaper->setTextDatum(MC_DATUM);
    for (size_t f = 0; f < sizeof(fonts) / sizeof(fonts[0]); f++) {
        epaper->setFreeFont(fonts[f]);
        int start = (f == 0) ? max_size : 1;
        for (int size = start; size >= 1; size--) {
            epaper->setTextSize(size);
            if (epaper->textWidth(s) <= max_w) {
                epaper->drawString(s, DISP_W / 2, cy);
                return;
            }
        }
    }
    epaper->setTextSize(1);
    epaper->drawString(s, DISP_W / 2, cy);  // too long; let it clip
}

static void draw_status(const DoorStatus *st, uint8_t flags)
{
    uint16_t bg, fg;
    state_colors(st->state, &bg, &fg);

    epaper = new EPaper();
    epaper->begin();
    epaper->fillSprite(bg);

    draw_fit(st->headline, 4, 175, DISP_W - 60, fg);
    draw_fit(st->label, 2, 330, DISP_W - 60, fg);

    char footer[40] = "";
    if (flags & DOOR_FLAG_OFFLINE)     strcat(footer, "Offline  ");
    if (flags & DOOR_FLAG_LOW_BATTERY) strcat(footer, "Charge me");
    if (footer[0]) {
        epaper->setFreeFont(&FreeSansBold12pt7b);
        epaper->setTextSize(1);
        epaper->setTextColor(fg);
        epaper->setTextDatum(BR_DATUM);
        epaper->drawString(footer, DISP_W - 16, DISP_H - 12);
    }

    epaper->update();
    epaper->sleep();
}

// ---------------------------------------------------------------------------
static void deep_sleep(uint32_t seconds)
{
    Serial0.printf("[sleep] %lu s\n", (unsigned long)seconds);
    Serial0.flush();
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
    esp_sleep_enable_timer_wakeup((uint64_t)seconds * 1000000ULL);
    esp_sleep_enable_ext1_wakeup(KEY_WAKE_MASK, ESP_EXT1_WAKEUP_ANY_LOW);
    esp_deep_sleep_start();
}

static const char *wake_reason(uint64_t *keys)
{
    *keys = 0;
    switch (esp_sleep_get_wakeup_cause()) {
        case ESP_SLEEP_WAKEUP_TIMER: return "timer";
        case ESP_SLEEP_WAKEUP_EXT1:
            *keys = esp_sleep_get_ext1_wakeup_status();
            if (*keys & (1ULL << PIN_KEY_MIDDLE)) return "middle";
            if (*keys & (1ULL << PIN_KEY_LEFT))   return "left";
            return "green";
        default: return "boot";
    }
}

// ---------------------------------------------------------------------------
void setup()
{
    Serial0.begin(115200);

    uint64_t keys;
    const char *wake = wake_reason(&keys);
    if (keys) blink_led(150);  // a press was seen; the refresh takes a bit
    Serial0.printf("[boot] door sign, wake=%s\n", wake);

    uint32_t battery_mv = read_battery_mv();
    uint8_t flags = (battery_mv > 1000 && battery_mv < DOOR_LOW_BATTERY_MV)
                        ? DOOR_FLAG_LOW_BATTERY : 0;

    DoorStatus st;
    bool ok = wifi_connect();
    if (ok) {
#ifdef DOOR_BUTTON_URL
        if (strcmp(wake, "middle") == 0 || strcmp(wake, "left") == 0) {
            post_button(wake, battery_mv);
        }
#endif
        ok = fetch_status(&st, battery_mv, wake);
    }

    uint32_t sleep_s;
    if (ok) {
        rtc_fail_count = 0;
        rtc_last = st;
        sleep_s = st.next_check_s;
    } else {
        if (rtc_fail_count < 255) rtc_fail_count++;
        if (rtc_last.headline[0]) {
            st = rtc_last;           // keep showing the last good status
        } else {
            memset(&st, 0, sizeof(st));
            door_apply_defaults(&st);
        }
        if (rtc_fail_count >= DOOR_OFFLINE_AFTER_FAILS) flags |= DOOR_FLAG_OFFLINE;
        sleep_s = DOOR_RETRY_SLEEP_S;
    }

    uint32_t h = door_screen_hash(&st, flags);
    if (h != rtc_screen_hash || strcmp(wake, "boot") == 0) {
        Serial0.printf("[draw] %s / %s (battery %lu mV)\n",
                       st.headline, st.label, (unsigned long)battery_mv);
        draw_status(&st, flags);
        rtc_screen_hash = h;
    } else {
        Serial0.println("[draw] unchanged, skipping refresh");
    }

    deep_sleep(sleep_s);
}

void loop()
{
    // never reached; setup() always ends in deep sleep
}

#endif // SIM_DOOR
