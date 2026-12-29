#pragma once
/* Battery status from the Teensy, and when to rumble the controller about it.
 * One line a second: BAT,<volts>,<level>,<armed>*<checksum>
 * Plain C++ with no Arduino calls, so tests/firmware checks it against the Teensy's sender. */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define BATLINK_STALE_MS 3000UL

enum { BATLINK_UNKNOWN = 0, BATLINK_OK = 1, BATLINK_LOW = 2, BATLINK_CRITICAL = 3 };

struct BatteryLink {
    char buf[40];
    uint8_t len;
    bool overflow;
    bool seen;
    unsigned long last_ms;
    float volts;
    int level;
    int armed;
    bool rumbled;
    unsigned long last_rumble_ms;
};

static inline bool batlink_parse(BatteryLink* b, unsigned long now_ms) {
    char* star = strrchr(b->buf, '*');
    if (!star || strlen(star + 1) != 2) return false;
    uint8_t sum = 0;
    for (const char* p = b->buf; p < star; ++p) sum ^= (uint8_t)*p;
    char* end = nullptr;
    if (strtoul(star + 1, &end, 16) != sum || *end != '\0') return false;
    *star = '\0';
    float v; int level, armed;
    if (sscanf(b->buf, "BAT,%f,%d,%d", &v, &level, &armed) != 3) return false;
    if (level < BATLINK_UNKNOWN || level > BATLINK_CRITICAL) return false;
    b->volts = v; b->level = level; b->armed = armed;
    b->seen = true; b->last_ms = now_ms;
    return true;
}

/* Feed one received byte. True when a good line has just arrived. */
static inline bool batlink_feed(BatteryLink* b, char c, unsigned long now_ms) {
    if (c == '\n') {
        b->buf[b->len] = '\0';
        const bool ok = !b->overflow && b->len > 0 && batlink_parse(b, now_ms);
        b->len = 0; b->overflow = false;
        return ok;
    }
    if (c == '\r') return false;
    if (b->len >= sizeof(b->buf) - 1) { b->overflow = true; return false; }
    b->buf[b->len++] = c;
    return false;
}

/* Low: a short buzz every 10 s. Critical: a strong one every 2 s. Silent if the Teensy stops reporting. */
static inline bool batlink_rumble_due(BatteryLink* b, unsigned long now_ms, float* intensity, int* duration_ms) {
    if (!b->seen || now_ms - b->last_ms >= BATLINK_STALE_MS || b->level < BATLINK_LOW) {
        b->rumbled = false;
        return false;
    }
    const bool critical = b->level == BATLINK_CRITICAL;
    if (b->rumbled && now_ms - b->last_rumble_ms < (critical ? 2000UL : 10000UL)) return false;
    b->rumbled = true;
    b->last_rumble_ms = now_ms;
    *intensity = critical ? 100.0f : 50.0f;
    *duration_ms = critical ? 600 : 300;
    return true;
}
