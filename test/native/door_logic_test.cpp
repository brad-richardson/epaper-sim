// Host-side tests for src/door_logic.cpp.
//   g++ -std=c++17 -Wall -Wextra -Isrc test/native/door_logic_test.cpp src/door_logic.cpp -o /tmp/door_test && /tmp/door_test
#include "door_logic.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static DoorStatus make(DoorState s, const char *until)
{
    DoorStatus st;
    memset(&st, 0, sizeof(st));
    st.state = s;
    door_copy(st.until, sizeof(st.until), until);
    return st;
}

int main()
{
    assert(door_state_from_string("busy") == DOOR_BUSY);
    assert(door_state_from_string("In a Meeting") == DOOR_BUSY);
    assert(door_state_from_string("on") == DOOR_BUSY);
    assert(door_state_from_string("FOCUS") == DOOR_FOCUS);
    assert(door_state_from_string("focusing") == DOOR_FOCUS);
    assert(door_state_from_string("free") == DOOR_FREE);
    assert(door_state_from_string("off") == DOOR_FREE);
    assert(door_state_from_string("away") == DOOR_AWAY);
    assert(door_state_from_string("") == DOOR_UNKNOWN);
    assert(door_state_from_string(nullptr) == DOOR_UNKNOWN);
    assert(door_state_from_string("unavailable") == DOOR_UNKNOWN);

    DoorStatus b = make(DOOR_BUSY, "2:30");
    door_apply_defaults(&b);
    assert(strcmp(b.headline, "BUSY") == 0);
    assert(strcmp(b.label, "Free at 2:30") == 0);

    DoorStatus b2 = make(DOOR_BUSY, "");
    door_apply_defaults(&b2);
    assert(b2.label[0] == '\0');

    DoorStatus f = make(DOOR_FREE, "3:00");
    door_apply_defaults(&f);
    assert(strcmp(f.headline, "FREE") == 0);
    assert(strcmp(f.label, "Come on in!") == 0);

    DoorStatus custom = make(DOOR_FOCUS, "4:00");
    door_copy(custom.label, sizeof(custom.label), "Writing, back soon");
    door_apply_defaults(&custom);
    assert(strcmp(custom.label, "Writing, back soon") == 0);
    assert(strcmp(custom.headline, "FOCUSING") == 0);

    assert(door_clamp_sleep(0) == DOOR_DEFAULT_SLEEP_S);
    assert(door_clamp_sleep(5) == DOOR_MIN_SLEEP_S);
    assert(door_clamp_sleep(999999) == DOOR_MAX_SLEEP_S);
    assert(door_clamp_sleep(1800) == 1800);

    char small[5];
    door_copy(small, sizeof(small), "abcdefgh");
    assert(strcmp(small, "abcd") == 0);

    assert(door_screen_hash(&b, 0) == door_screen_hash(&b, 0));
    assert(door_screen_hash(&b, 0) != door_screen_hash(&b, DOOR_FLAG_LOW_BATTERY));
    assert(door_screen_hash(&b, 0) != door_screen_hash(&f, 0));
    // next_check and until alone don't force a redraw if the visible text is the same
    DoorStatus b3 = b;
    b3.next_check_s = 42;
    assert(door_screen_hash(&b, 0) == door_screen_hash(&b3, 0));

    printf("door_logic: all tests passed\n");
    return 0;
}
