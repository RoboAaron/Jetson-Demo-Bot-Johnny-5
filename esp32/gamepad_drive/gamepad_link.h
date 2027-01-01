#pragma once
/* Rules between a Bluetooth gamepad (Bluepad32: PS3 DualShock 3 or Xbox BT)
 * and the Teensy (teensy_balance_cascaded/drive_link.h).
 * Plain C++ with no Arduino or Bluepad32 calls, so tests/firmware checks it
 * end-to-end against drive_link.h.
 *
 * Wire format on Serial2 -> Teensy Serial7 (115200 baud):
 *   DRV,<session>,<count>,<mm/s>,<mrad/s>*<checksum>\n
 *   KILL*<checksum>\n
 *
 * count rises only while emitting non-zero movement. Releasing R1/RB, pressing
 * Circle/B, holding the kill combo, or disconnecting always sends zero and
 * latches need_release where required so nothing restarts unexpectedly. */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define GAMEPAD_MAX_V_MMPS 100      /* 0.10 m/s starting cap, matches PHONE_MAX_V */
#define GAMEPAD_MAX_W_MRADPS 500    /* 0.50 rad/s, matches PHONE_MAX_W / DRIVE_MAX_MRADPS */
#define GAMEPAD_AXIS_MAX 512        /* Bluepad32 sticks span roughly -511..512 */
#define GAMEPAD_DEADZONE 50         /* ~10% center deadband */
#define GAMEPAD_PERIOD_MS 50UL      /* 20 Hz output rate */
#define GAMEPAD_KILL_HOLD_MS 500UL  /* hold L2 + R2 + Select/View this long for KILL */
#define GAMEPAD_KILL_BURST 3        /* send KILL this many consecutive ticks */

struct GamepadInput {
    int16_t axis_y;     /* Bluepad32 left stick Y: up is negative */
    int16_t axis_rx;    /* Bluepad32 right stick X: left is negative */
    bool r1;            /* deadman enable: R1 (PS3) / RB (Xbox) */
    bool stop_btn;      /* stop latch: Circle (PS3) / B (Xbox) */
    bool kill_combo;    /* L2/LT + R2/RT + Select/View */
};

enum GamepadResult { GAMEPAD_NONE = 0, GAMEPAD_SEND_DRV, GAMEPAD_SEND_KILL };

struct GamepadLink {
    uint16_t session;
    uint32_t count;
    bool connected;
    bool need_release;
    bool kill_holding;
    bool kill_fired;
    unsigned long kill_start_ms;
    uint8_t kill_burst_left;
};

static inline void gamepad_link_line(char* out, size_t n, const char* body) {
    uint8_t sum = 0;
    for (const char* c = body; *c; ++c) sum ^= (uint8_t)*c;
    snprintf(out, n, "%s*%02X\n", body, sum);
}

static inline int gamepad_scale_axis(int raw, int max_out) {
    if (raw > GAMEPAD_AXIS_MAX) raw = GAMEPAD_AXIS_MAX;
    if (raw < -GAMEPAD_AXIS_MAX) raw = -GAMEPAD_AXIS_MAX;
    const int mag = raw < 0 ? -raw : raw;
    if (mag <= GAMEPAD_DEADZONE) return 0;
    const int span = GAMEPAD_AXIS_MAX - GAMEPAD_DEADZONE;
    const int scaled = ((mag - GAMEPAD_DEADZONE) * max_out + span / 2) / span;
    return raw < 0 ? -scaled : scaled;
}

static inline void gamepad_link_init(GamepadLink* g, uint16_t first_session) {
    memset(g, 0, sizeof(*g));
    g->session = first_session;
    g->need_release = true;
}

static inline void gamepad_link_connect(GamepadLink* g) {
    g->session++;
    g->count = 0;
    g->connected = true;
    g->need_release = true;
    g->kill_holding = false;
    g->kill_fired = false;
    g->kill_start_ms = 0;
    g->kill_burst_left = 0;
}

static inline GamepadResult gamepad_link_disconnect(GamepadLink* g, char* out, size_t out_n) {
    out[0] = '\0';
    if (!g->connected) return GAMEPAD_NONE;
    g->connected = false;
    g->need_release = true;
    g->kill_holding = false;
    g->kill_fired = false;
    g->kill_start_ms = 0;
    g->kill_burst_left = 0;
    char body[48];
    snprintf(body, sizeof(body), "DRV,%u,%lu,0,0", (unsigned)g->session, (unsigned long)g->count);
    gamepad_link_line(out, out_n, body);
    return GAMEPAD_SEND_DRV;
}

static inline GamepadResult gamepad_link_step(GamepadLink* g, const GamepadInput* in, unsigned long now_ms,
                                              char* out, size_t out_n) {
    out[0] = '\0';
    if (!g->connected) return GAMEPAD_NONE;

    if (g->kill_burst_left > 0) {
        g->kill_burst_left--;
        g->need_release = true;
        gamepad_link_line(out, out_n, "KILL");
        return GAMEPAD_SEND_KILL;
    }

    if (in->kill_combo) {
        if (!g->kill_fired) {
            if (!g->kill_holding) {
                g->kill_holding = true;
                g->kill_start_ms = now_ms;
            }
            if (now_ms - g->kill_start_ms >= GAMEPAD_KILL_HOLD_MS) {
                g->kill_fired = true;
                g->kill_holding = false;
                g->need_release = true;
                g->kill_burst_left = GAMEPAD_KILL_BURST - 1;
                gamepad_link_line(out, out_n, "KILL");
                return GAMEPAD_SEND_KILL;
            }
        }
    } else {
        g->kill_holding = false;
        g->kill_fired = false;
    }

    if (in->stop_btn) {
        g->need_release = true;
    } else if (!in->r1) {
        g->need_release = false;
    }

    int v = 0, w = 0;
    if (in->r1 && !g->need_release && !in->stop_btn && !in->kill_combo) {
        v = gamepad_scale_axis(-in->axis_y, GAMEPAD_MAX_V_MMPS);   /* up (neg) -> +forward */
        w = gamepad_scale_axis(-in->axis_rx, GAMEPAD_MAX_W_MRADPS); /* left (neg) -> +left turn */
    }
    if (v != 0 || w != 0) g->count++;
    char body[48];
    snprintf(body, sizeof(body), "DRV,%u,%lu,%d,%d", (unsigned)g->session, (unsigned long)g->count, v, w);
    gamepad_link_line(out, out_n, body);
    return GAMEPAD_SEND_DRV;
}
