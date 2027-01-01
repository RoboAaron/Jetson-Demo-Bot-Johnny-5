#pragma once
/* Rules between the phone page and the Teensy. Plain C++ with no Arduino calls, so tests/firmware checks it.
 *
 * Phone to ESP32 (WebSocket text):
 *   H,<key>                      first message; the key is in the page, so other web sites cannot connect
 *   D,<count>,<ms>,<v>,<w>       20 times a second. count rises only while a finger is on a button.
 *                                ms = phone clock, v = mm/s (+ forward), w = mrad/s (+ left)
 *   K                            motors off
 * ESP32 to Teensy, one line per phone message, never repeated:
 *   DRV,<session>,<count>,<v>,<w>*<checksum>     KILL*<checksum>
 * session changes with every new driver, so a restarted count is never mistaken for an old one. */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PHONE_MAX_V 100            /* mm/s */
#define PHONE_MAX_W 500            /* mrad/s */
#define PHONE_CLIENTS 4
#define PHONE_DRIVER_GONE_MS 1000UL /* silent this long: someone else may drive */
#define PHONE_GAP_MS 250UL          /* silent this long while driving: let go and press again */
#define PHONE_LATE_MS 150           /* messages stuck in Wi-Fi longer than this do not move the robot */

enum PhoneResult { PHONE_BAD = 0, PHONE_HELLO, PHONE_NO_KEY, PHONE_BUSY, PHONE_HELD_BACK, PHONE_SEND };

struct PhoneLink {
    uint32_t key;
    uint16_t session;
    int clients[PHONE_CLIENTS];  /* those that sent the key; 0 = free, otherwise id + 1 */
    int driver;                  /* id + 1, or 0 */
    unsigned long driver_ms, creep_ms;
    uint32_t count;
    int32_t offset;              /* smallest (our clock - phone clock) seen: the no-delay case */
    bool need_release;
};

static inline void phone_link_init(PhoneLink* p, uint32_t key, uint16_t first_session) {
    memset(p, 0, sizeof(*p));
    p->key = key;
    p->session = first_session;
}

static inline void phone_link_closed(PhoneLink* p, int id) {
    for (int i = 0; i < PHONE_CLIENTS; ++i) if (p->clients[i] == id + 1) p->clients[i] = 0;
    if (p->driver == id + 1) p->driver = 0;
}

static inline void phone_link_line(char* out, size_t n, const char* body) {
    uint8_t sum = 0;
    for (const char* c = body; *c; ++c) sum ^= (uint8_t)*c;
    snprintf(out, n, "%s*%02X\n", body, sum);
}

/* Four comma-separated whole numbers and nothing else. */
static inline bool phone_link_numbers(const char* s, long long v[4]) {
    for (int i = 0; i < 4; ++i) {
        if (!((*s >= '0' && *s <= '9') || (*s == '-' && s[1] >= '0' && s[1] <= '9'))) return false;
        char* end = nullptr;
        v[i] = strtoll(s, &end, 10);
        if (*end != (i < 3 ? ',' : '\0')) return false;
        s = end + 1;
    }
    return true;
}

/* One phone message. On PHONE_SEND, out holds the line for the Teensy. */
static inline PhoneResult phone_link_message(PhoneLink* p, int id, const char* msg, unsigned long now_ms,
                                             char* out, size_t out_n) {
    out[0] = '\0';
    bool known = false;
    for (int i = 0; i < PHONE_CLIENTS; ++i) known |= p->clients[i] == id + 1;

    if (msg[0] == 'H' && msg[1] == ',') {
        char* end = nullptr;
        const unsigned long k = strtoul(msg + 2, &end, 16);
        if (end == msg + 2 || *end || k != p->key) return PHONE_NO_KEY;
        for (int i = 0; i < PHONE_CLIENTS && !known; ++i) {
            if (!p->clients[i]) { p->clients[i] = id + 1; known = true; }
        }
        return known ? PHONE_HELLO : PHONE_BUSY;
    }
    if (!known) return PHONE_NO_KEY;
    if (strcmp(msg, "K") == 0) {  /* from any phone that has the page, driving or not */
        phone_link_line(out, out_n, "KILL");
        return PHONE_SEND;
    }

    long long n[4];
    if (msg[0] != 'D' || msg[1] != ',' || !phone_link_numbers(msg + 2, n)) return PHONE_BAD;
    if (n[0] < 0 || n[0] > 0xFFFFFFFFLL || n[1] < 0 || n[1] > 0x7FFFFFFFLL ||
        n[2] < -PHONE_MAX_V || n[2] > PHONE_MAX_V || n[3] < -PHONE_MAX_W || n[3] > PHONE_MAX_W) return PHONE_BAD;
    const uint32_t count = (uint32_t)n[0];
    const int32_t offset = (int32_t)((uint32_t)now_ms - (uint32_t)n[1]);
    const int v = (int)n[2], w = (int)n[3];
    const bool moving = v != 0 || w != 0;

    if (p->driver && p->driver != id + 1 && now_ms - p->driver_ms < PHONE_DRIVER_GONE_MS) return PHONE_BUSY;
    if (p->driver != id + 1) {
        p->driver = id + 1;
        p->session++;
        p->count = count;
        p->offset = offset;
        p->creep_ms = now_ms;
        p->need_release = true;
    } else if (now_ms - p->driver_ms > PHONE_GAP_MS) {
        p->need_release = true;
    }
    p->driver_ms = now_ms;

    /* The two clocks drift apart slowly: let the no-delay value follow by 1 ms every 5 s. */
    while (now_ms - p->creep_ms >= 5000UL) { p->creep_ms += 5000UL; p->offset++; }
    if (offset - p->offset < 0) p->offset = offset;

    if (moving) {
        if (p->need_release || offset - p->offset > PHONE_LATE_MS || !(count > p->count)) return PHONE_HELD_BACK;
    } else {
        if (count < p->count) return PHONE_BAD;
        p->need_release = false;  /* a release is always passed on, however late */
    }
    p->count = count;
    char body[48];
    snprintf(body, sizeof(body), "DRV,%u,%lu,%d,%d", (unsigned)p->session, (unsigned long)count, v, w);
    phone_link_line(out, out_n, body);
    return PHONE_SEND;
}
