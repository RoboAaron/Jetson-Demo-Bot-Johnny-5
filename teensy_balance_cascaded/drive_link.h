#ifndef DRIVE_LINK_H
#define DRIVE_LINK_H

// Driving from the phone. The ESP32 (esp32/phone_drive) sends these lines on Serial7:
//   DRV,<session>,<count>,<mm/s>,<mrad/s>*<checksum>     KILL*<checksum>
// count rises only while a finger is on a button. Anything that is not a fresh, checked press means
// "stop and keep balancing". Plain C with no Arduino calls, so tests/firmware checks it.

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define DRIVE_TIMEOUT_MS 250UL
#define DRIVE_MAX_MMPS 200          // the ESP32 limits it to 100 for now
#define DRIVE_MAX_MRADPS 500
#define DRIVE_ACCEL_MPS2 0.08f      // uses about 1 deg of the 2.5 deg lean limit
#define DRIVE_REVERSE_MPS 0.03f     // slower than this counts as stopped, so it may reverse
#define DRIVE_TURN_LEAD_DEG 18.0f   // the heading target never gets further ahead than this
#define DRIVE_PRESENT_MS 1000UL

typedef struct {
    char buf[48];
    uint8_t len;
    bool overflow;
    bool seen;            // a good line has arrived since power-up
    uint16_t session;
    uint32_t count;
    unsigned long last_ms;
    bool need_release;    // nothing moves until the button has been let go once
    bool lost;            // the last stop was a timeout, not a release
    float v_mps;          // + forward
    float w_radps;        // + left
    uint32_t bad_lines;
} DriveLink;

typedef enum { DRIVE_NOTHING = 0, DRIVE_LINE, DRIVE_KILL } DriveEvent;

// Stops now, and wants a release and a fresh press before moving again.
static inline void drive_link_stop(DriveLink* d) {
    d->v_mps = 0.0f;
    d->w_radps = 0.0f;
    d->need_release = true;
}

static inline void drive_link_init(DriveLink* d) {
    memset(d, 0, sizeof(*d));
    d->need_release = true;
}

static inline bool drive_link_whole_number(const char** s, char end, long long low, long long high, long long* out) {
    const char* p = *s;
    if (!((*p >= '0' && *p <= '9') || (*p == '-' && p[1] >= '0' && p[1] <= '9'))) return false;
    char* stop = NULL;
    const long long v = strtoll(p, &stop, 10);
    if (*stop != end || v < low || v > high) return false;
    *s = stop + 1;
    *out = v;
    return true;
}

static inline int drive_link_hex(char c) {
    return c >= '0' && c <= '9' ? c - '0' : (c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1);
}

static inline DriveEvent drive_link_line(DriveLink* d, unsigned long now_ms, bool may_drive) {
    // Exactly "<body>*HH"
    if (d->len < 4 || d->buf[d->len - 3] != '*') return DRIVE_NOTHING;
    const int hi = drive_link_hex(d->buf[d->len - 2]), lo = drive_link_hex(d->buf[d->len - 1]);
    uint8_t sum = 0;
    for (uint8_t i = 0; i < d->len - 3; ++i) sum ^= (uint8_t)d->buf[i];
    if (hi < 0 || lo < 0 || sum != (uint8_t)(hi * 16 + lo)) return DRIVE_NOTHING;
    d->buf[d->len - 3] = '\0';
    if (strcmp(d->buf, "KILL") == 0) return DRIVE_KILL;

    long long session, count, v, w;
    const char* p = d->buf + 4;
    if (strncmp(d->buf, "DRV,", 4) != 0 || !drive_link_whole_number(&p, ',', 0, 65535, &session) ||
        !drive_link_whole_number(&p, ',', 0, 0xFFFFFFFFLL, &count) ||
        !drive_link_whole_number(&p, ',', -DRIVE_MAX_MMPS, DRIVE_MAX_MMPS, &v) ||
        !drive_link_whole_number(&p, '\0', -DRIVE_MAX_MRADPS, DRIVE_MAX_MRADPS, &w)) return DRIVE_NOTHING;

    const bool moving = v != 0 || w != 0;
    if (!d->seen || d->session != (uint16_t)session) {  // a new driver, or the ESP32 restarted
        drive_link_stop(d);
        d->seen = true;
        d->session = (uint16_t)session;
    } else if ((uint32_t)count < d->count || (moving && (uint32_t)count == d->count)) {
        return DRIVE_NOTHING;                            // old or repeated: must not keep it moving
    }
    d->count = (uint32_t)count;
    d->last_ms = now_ms;
    d->lost = false;
    if (!moving) {
        d->v_mps = d->w_radps = 0.0f;
        d->need_release = false;
    } else if (!may_drive || d->need_release) {
        drive_link_stop(d);
    } else {
        d->v_mps = (float)v / 1000.0f;
        d->w_radps = (float)w / 1000.0f;
    }
    return DRIVE_LINE;
}

// Feed one received byte.
static inline DriveEvent drive_link_feed(DriveLink* d, char c, unsigned long now_ms, bool may_drive) {
    if (c == '\r') return DRIVE_NOTHING;
    if (c != '\n') {
        if (c == '\0' || d->len >= sizeof(d->buf) - 1) d->overflow = true;
        else d->buf[d->len++] = c;
        return DRIVE_NOTHING;
    }
    d->buf[d->len] = '\0';
    const DriveEvent e = d->overflow ? DRIVE_NOTHING : drive_link_line(d, now_ms, may_drive);
    if (e == DRIVE_NOTHING && (d->len || d->overflow)) d->bad_lines++;
    d->len = 0;
    d->overflow = false;
    return e;
}

// Call every pass. Silence, or losing permission to drive, is a stop.
static inline void drive_link_tick(DriveLink* d, unsigned long now_ms, bool may_drive) {
    if (!d->seen) return;
    const bool quiet = now_ms - d->last_ms >= DRIVE_TIMEOUT_MS;
    if (quiet && (d->v_mps != 0.0f || d->w_radps != 0.0f)) d->lost = true;
    if (quiet || !may_drive) drive_link_stop(d);
}

static inline bool drive_link_present(const DriveLink* d, unsigned long now_ms) {
    return d->seen && now_ms - d->last_ms < DRIVE_PRESENT_MS;
}

// The speed to ask for now. Speeding up is gradual, letting go is at once, and reversing stops first.
static inline float drive_ramp(float now_mps, float wanted_mps, float speed_mps, float dt_s) {
    if (!(wanted_mps == wanted_mps) || wanted_mps == 0.0f) return 0.0f;
    if (wanted_mps * now_mps < 0.0f) return 0.0f;
    if (now_mps == 0.0f && wanted_mps * speed_mps < 0.0f && fabsf(speed_mps) > DRIVE_REVERSE_MPS) return 0.0f;
    const float step = DRIVE_ACCEL_MPS2 * dt_s;
    if (fabsf(wanted_mps) <= fabsf(now_mps) + step) return wanted_mps;
    return wanted_mps > 0.0f ? now_mps + step : now_mps - step;
}

static inline float drive_wrap_deg(float a) {
    while (a > 180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

// Moves the heading target at the turn rate, but never far ahead of the real heading (blocked wheels).
static inline float drive_turn_target(float target_deg, float yaw_deg, float w_radps, float dt_s) {
    float lead = drive_wrap_deg(target_deg - yaw_deg) + w_radps * 57.29578f * dt_s;
    if (!(lead == lead)) lead = 0.0f;
    if (lead > DRIVE_TURN_LEAD_DEG) lead = DRIVE_TURN_LEAD_DEG;
    if (lead < -DRIVE_TURN_LEAD_DEG) lead = -DRIVE_TURN_LEAD_DEG;
    return drive_wrap_deg(yaw_deg + lead);
}

#endif
