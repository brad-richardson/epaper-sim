#include "door_logic.h"
#include <ctype.h>
#include <string.h>

static bool ieq(const char *a, const char *b)
{
    for (; *a && *b; a++, b++) {
        if (tolower((unsigned char)*a) != tolower((unsigned char)*b)) return false;
    }
    return *a == *b;
}

static bool icontains(const char *hay, const char *needle)
{
    size_t n = strlen(needle);
    for (; *hay; hay++) {
        size_t i = 0;
        while (i < n && hay[i] &&
               tolower((unsigned char)hay[i]) == tolower((unsigned char)needle[i])) {
            i++;
        }
        if (i == n) return true;
    }
    return false;
}

DoorState door_state_from_string(const char *s)
{
    if (!s || !*s) return DOOR_UNKNOWN;
    if (ieq(s, "free") || ieq(s, "available") || ieq(s, "off") || ieq(s, "green"))
        return DOOR_FREE;
    if (icontains(s, "focus") || ieq(s, "yellow") || ieq(s, "dnd"))
        return DOOR_FOCUS;
    if (ieq(s, "busy") || icontains(s, "meeting") || ieq(s, "on") || ieq(s, "red") ||
        icontains(s, "call"))
        return DOOR_BUSY;
    if (ieq(s, "away") || ieq(s, "out") || ieq(s, "blue"))
        return DOOR_AWAY;
    return DOOR_UNKNOWN;
}

const char *door_default_headline(DoorState st)
{
    switch (st) {
        case DOOR_FREE:  return "FREE";
        case DOOR_FOCUS: return "FOCUSING";
        case DOOR_BUSY:  return "BUSY";
        case DOOR_AWAY:  return "AWAY";
        default:         return "?";
    }
}

void door_copy(char *dst, size_t n, const char *src)
{
    if (!dst || n == 0) return;
    if (!src) src = "";
    size_t i = 0;
    for (; i + 1 < n && src[i]; i++) dst[i] = src[i];
    dst[i] = '\0';
}

void door_apply_defaults(DoorStatus *st)
{
    if (!st) return;
    if (!st->headline[0]) {
        door_copy(st->headline, sizeof(st->headline), door_default_headline(st->state));
    }
    if (!st->label[0]) {
        switch (st->state) {
            case DOOR_BUSY:
            case DOOR_FOCUS:
                if (st->until[0]) {
                    char buf[DOOR_TEXT_MAX];
                    door_copy(buf, sizeof(buf), "Free at ");
                    size_t used = strlen(buf);
                    door_copy(buf + used, sizeof(buf) - used, st->until);
                    door_copy(st->label, sizeof(st->label), buf);
                }
                break;
            case DOOR_FREE:
                door_copy(st->label, sizeof(st->label), "Come on in!");
                break;
            case DOOR_AWAY:
                door_copy(st->label, sizeof(st->label), "Back later");
                break;
            default:
                break;
        }
    }
}

uint32_t door_clamp_sleep(uint32_t requested_s)
{
    if (requested_s == 0) return DOOR_DEFAULT_SLEEP_S;
    if (requested_s < DOOR_MIN_SLEEP_S) return DOOR_MIN_SLEEP_S;
    if (requested_s > DOOR_MAX_SLEEP_S) return DOOR_MAX_SLEEP_S;
    return requested_s;
}

static uint32_t fnv(uint32_t h, const void *data, size_t n)
{
    const uint8_t *p = (const uint8_t *)data;
    for (size_t i = 0; i < n; i++) {
        h ^= p[i];
        h *= 16777619u;
    }
    return h;
}

uint32_t door_screen_hash(const DoorStatus *st, uint8_t flags)
{
    uint32_t h = 2166136261u;
    uint8_t s = (uint8_t)st->state;
    h = fnv(h, &s, 1);
    h = fnv(h, st->headline, strlen(st->headline) + 1);
    h = fnv(h, st->label, strlen(st->label) + 1);
    h = fnv(h, &flags, 1);
    return h;
}
