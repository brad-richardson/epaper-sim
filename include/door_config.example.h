#pragma once
// Copy to include/door_config.h (git-ignored) and fill in.

#define DOOR_WIFI_SSID "your-ssid"
#define DOOR_WIFI_PASS "your-wifi-password"

// Where the sign reads its status. Use an IP address: the ESP32 doesn't
// resolve .local names without extra mDNS code.
//
// Home Assistant (see homeassistant/README.md):
#define DOOR_STATUS_URL   "http://192.168.1.10:8123/api/states/sensor.office_door_status"
#define DOOR_STATUS_TOKEN "paste-a-long-lived-access-token"
//
// ...or tools/door_server.py on a nearby machine:
// #define DOOR_STATUS_URL   "http://192.168.1.20:8787/status"
// #define DOOR_STATUS_TOKEN ""   // set if you started the server with DOOR_TOKEN

// Optional: the middle and left buttons POST {"button":"middle"|"left"} here.
// The green button always just refreshes.
// #define DOOR_BUTTON_URL   "http://192.168.1.10:8123/api/webhook/office-door-button-CHANGE-ME"
// #define DOOR_BUTTON_TOKEN ""

// Optional tuning
// #define DOOR_LOW_BATTERY_MV 3450      // show "Charge me" below this
// #define DOOR_OFFLINE_AFTER_FAILS 4    // show "Offline" after this many failed wakes
