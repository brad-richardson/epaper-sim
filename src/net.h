#pragma once
#include <Arduino.h>

// ---------------------------------------------------------------------------
// net — WiFi connection + Open-Meteo fetch. Keeps all network concerns out of
// the dashboard/render code. The dashboard only ever sees a WeatherModel.
// ---------------------------------------------------------------------------

// Connect to WiFi using the credentials in config.h. Blocks up to
// `timeout_ms`. Returns true on success.
bool net_connect(uint32_t timeout_ms = 15000);

// Fetch the Open-Meteo forecast for the configured location into `buf`
// (capacity `cap`). Returns the number of bytes written, or 0 on failure.
// Assumes WiFi is already connected.
size_t net_fetch_weather(char *buf, size_t cap);

// Current epoch (seconds) from the system clock. 0 if time has not been set.
uint32_t net_now_epoch();

// Sync the RTC clock from NTP. Blocks up to `timeout_ms`. Returns true on
// success. Requires WiFi.
bool net_sync_time(uint32_t timeout_ms = 8000);

// Disconnect WiFi and power down the radio (saves power before deep sleep).
void net_shutdown();
