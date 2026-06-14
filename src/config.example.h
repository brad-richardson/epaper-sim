#pragma once
// ---------------------------------------------------------------------------
// Dashboard configuration — copy this file to `config.h` and fill in your
// own values. `config.h` is gitignored so your WiFi credentials never get
// committed.
// ---------------------------------------------------------------------------

// --- WiFi ---
#define WIFI_SSID       "your-network"
#define WIFI_PASSWORD   "your-password"

// --- Location (decimal degrees) ---
#define LATITUDE         47.6062f
#define LONGITUDE      -122.3321f

// IANA timezone name, passed to Open-Meteo so daily/sunrise times are local.
#define TIMEZONE        "America/Los_Angeles"

// --- Units ---
// 1 = Fahrenheit / mph, 0 = Celsius / km/h
#define UNITS_FAHRENHEIT 1

// --- Refresh cadence (minutes) ---
// How often to re-fetch weather over WiFi. Most wakes just re-render cached
// data; the network is only hit this often.
#define WEATHER_REFRESH_MIN 30

// Daytime re-render interval. Drives how fresh the analog clock looks. Lower
// = a more believable clock, but more color refreshes (panel wears faster).
#define DAY_WAKE_MIN         5

// Nighttime / quiet-hours re-render interval (longer to spare the panel).
#define NIGHT_WAKE_MIN      45

// --- Art tile ---
// 0 = sandpile, 1 = Game of Life
#define ART_USE_GOL 0
