#pragma once
// ---------------------------------------------------------------------------
// Door status — pure logic (no Arduino dependencies, unit-testable on host)
//
// The firmware fetches a small JSON status document, either from Home
// Assistant's REST API or from tools/door_server.py on a nearby machine,
// and turns it into a full-screen sign.  Everything here is plain C++ so it
// can be tested with g++ (see test/native/door_logic_test.cpp).
// ---------------------------------------------------------------------------
#include <stddef.h>
#include <stdint.h>

enum DoorState : uint8_t {
    DOOR_UNKNOWN = 0,
    DOOR_FREE,
    DOOR_FOCUS,
    DOOR_BUSY,
    DOOR_AWAY,
};

#define DOOR_TEXT_MAX 48

struct DoorStatus {
    DoorState state;
    char      headline[DOOR_TEXT_MAX]; // big word, e.g. "BUSY"
    char      label[DOOR_TEXT_MAX];    // second line, e.g. "Free at 2:30"
    char      until[16];               // preformatted time from the server
    uint32_t  next_check_s;            // how long to sleep before polling again
};

// Sleep bounds.  The server decides when to look again (usually the moment
// the status next changes); the firmware only clamps it.
#define DOOR_MIN_SLEEP_S      60UL
#define DOOR_MAX_SLEEP_S      43200UL  // 12 h
#define DOOR_DEFAULT_SLEEP_S  600UL    // server gave no hint
#define DOOR_RETRY_SLEEP_S    900UL    // Wi-Fi or HTTP failed

// "busy", "In a meeting", "on" ... -> DoorState.  Case-insensitive.
DoorState door_state_from_string(const char *s);

// Default big word for a state ("FREE", "FOCUSING", "BUSY", "AWAY", "?").
const char *door_default_headline(DoorState st);

// Fill in headline/label when the server left them empty:
//   busy/focus with an until time  -> "Free at <until>"
//   free                           -> "Come on in!"
//   away                           -> "Back later"
void door_apply_defaults(DoorStatus *st);

// Clamp a server-provided next_check (0 = not provided).
uint32_t door_clamp_sleep(uint32_t requested_s);

// Copy src into dst (size n), always NUL-terminated; NULL src -> "".
void door_copy(char *dst, size_t n, const char *src);

// FNV-1a hash over everything that ends up on screen, plus extra flags
// (low battery, offline).  Used to skip e-paper refreshes when nothing
// visible changed.
uint32_t door_screen_hash(const DoorStatus *st, uint8_t flags);

#define DOOR_FLAG_LOW_BATTERY 0x01
#define DOOR_FLAG_OFFLINE     0x02
