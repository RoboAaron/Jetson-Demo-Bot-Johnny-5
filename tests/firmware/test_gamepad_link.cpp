/* Unit + end-to-end integration tests for esp32/gamepad_drive/gamepad_link.h
 * paired directly with teensy_balance_cascaded/drive_link.h. */
#include "../../esp32/gamepad_drive/gamepad_link.h"
#include "../../teensy_balance_cascaded/drive_link.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static int failed = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); failed++; } } while (0)

static DriveEvent feed_line(DriveLink* d, const char* line, unsigned long now_ms, bool may_drive = true) {
    DriveEvent last = DRIVE_NOTHING;
    for (const char* p = line; *p; ++p) {
        const DriveEvent e = drive_link_feed(d, *p, now_ms, may_drive);
        if (e != DRIVE_NOTHING) last = e;
    }
    return last;
}

static bool has_valid_checksum(const char* line) {
    const size_t n = strlen(line);
    if (n < 5 || line[n - 1] != '\n' || line[n - 4] != '*') return false;
    uint8_t sum = 0;
    for (size_t i = 0; i < n - 4; ++i) sum ^= (uint8_t)line[i];
    char hex[3];
    snprintf(hex, sizeof(hex), "%02X", sum);
    return line[n - 3] == hex[0] && line[n - 2] == hex[1];
}

static bool parse_drv(const char* line, unsigned* session, unsigned long* count, int* v, int* w) {
    if (!has_valid_checksum(line)) return false;
    return sscanf(line, "DRV,%u,%lu,%d,%d*", session, count, v, w) == 4;
}

int main() {
    /* 1. Axis scaling, deadzone, clamping, and sign convention */
    CHECK(gamepad_scale_axis(0, GAMEPAD_MAX_V_MMPS) == 0);
    CHECK(gamepad_scale_axis(GAMEPAD_DEADZONE, GAMEPAD_MAX_V_MMPS) == 0);
    CHECK(gamepad_scale_axis(-GAMEPAD_DEADZONE, GAMEPAD_MAX_V_MMPS) == 0);
    CHECK(gamepad_scale_axis(GAMEPAD_AXIS_MAX, GAMEPAD_MAX_V_MMPS) == GAMEPAD_MAX_V_MMPS);
    CHECK(gamepad_scale_axis(-GAMEPAD_AXIS_MAX, GAMEPAD_MAX_V_MMPS) == -GAMEPAD_MAX_V_MMPS);
    CHECK(gamepad_scale_axis(600, GAMEPAD_MAX_V_MMPS) == GAMEPAD_MAX_V_MMPS);
    CHECK(gamepad_scale_axis(-600, GAMEPAD_MAX_V_MMPS) == -GAMEPAD_MAX_V_MMPS);
    CHECK(gamepad_scale_axis(GAMEPAD_AXIS_MAX, GAMEPAD_MAX_W_MRADPS) == GAMEPAD_MAX_W_MRADPS);
    CHECK(gamepad_scale_axis(-GAMEPAD_AXIS_MAX, GAMEPAD_MAX_W_MRADPS) == -GAMEPAD_MAX_W_MRADPS);
    const int mid = (GAMEPAD_DEADZONE + GAMEPAD_AXIS_MAX) / 2;
    CHECK(gamepad_scale_axis(mid, GAMEPAD_MAX_V_MMPS) == 50);
    CHECK(gamepad_scale_axis(-mid, GAMEPAD_MAX_V_MMPS) == -50);

    /* 2. Connect with R1 held stays at (0,0) until released, then drives with exact signs */
    GamepadLink g;
    DriveLink d;
    char line[64];
    unsigned ses = 0;
    unsigned long cnt = 0;
    int v = 0, w = 0;

    gamepad_link_init(&g, 10);
    drive_link_init(&d);
    CHECK(gamepad_link_step(&g, nullptr, 0, line, sizeof(line)) == GAMEPAD_NONE);
    gamepad_link_connect(&g);
    CHECK(g.session == 11 && g.count == 0 && g.need_release);

    GamepadInput in = {-512, -512, true, false, false};
    CHECK(gamepad_link_step(&g, &in, 1000, line, sizeof(line)) == GAMEPAD_SEND_DRV);
    CHECK(parse_drv(line, &ses, &cnt, &v, &w) && ses == 11 && cnt == 0 && v == 0 && w == 0);
    CHECK(feed_line(&d, line, 1000) == DRIVE_LINE && d.v_mps == 0.0f && d.w_radps == 0.0f);

    /* Release R1 -> clears need_release */
    in = {0, 0, false, false, false};
    CHECK(gamepad_link_step(&g, &in, 1050, line, sizeof(line)) == GAMEPAD_SEND_DRV);
    CHECK(parse_drv(line, &ses, &cnt, &v, &w) && cnt == 0 && v == 0 && w == 0 && !g.need_release);
    CHECK(feed_line(&d, line, 1050) == DRIVE_LINE && !d.need_release);

    /* Full forward (axis_y = -512 -> +100) and full left (axis_rx = -512 -> +500) */
    in = {-512, -512, true, false, false};
    CHECK(gamepad_link_step(&g, &in, 1100, line, sizeof(line)) == GAMEPAD_SEND_DRV);
    CHECK(parse_drv(line, &ses, &cnt, &v, &w) && cnt == 1 && v == 100 && w == 500);
    CHECK(feed_line(&d, line, 1100) == DRIVE_LINE);
    CHECK(fabsf(d.v_mps - 0.10f) < 1e-5f && fabsf(d.w_radps - 0.50f) < 1e-5f);

    /* Full back (axis_y = +512 -> -100) and full right (axis_rx = +512 -> -500) */
    in = {512, 512, true, false, false};
    CHECK(gamepad_link_step(&g, &in, 1150, line, sizeof(line)) == GAMEPAD_SEND_DRV);
    CHECK(parse_drv(line, &ses, &cnt, &v, &w) && cnt == 2 && v == -100 && w == -500);
    CHECK(feed_line(&d, line, 1150) == DRIVE_LINE);
    CHECK(fabsf(d.v_mps - (-0.10f)) < 1e-5f && fabsf(d.w_radps - (-0.50f)) < 1e-5f);

    /* 3. Releasing R1 outputs (0,0) immediately and does not advance count */
    in = {-512, 0, false, false, false};
    CHECK(gamepad_link_step(&g, &in, 1200, line, sizeof(line)) == GAMEPAD_SEND_DRV);
    CHECK(parse_drv(line, &ses, &cnt, &v, &w) && cnt == 2 && v == 0 && w == 0);
    CHECK(feed_line(&d, line, 1200) == DRIVE_LINE && d.v_mps == 0.0f && d.w_radps == 0.0f);

    /* 4. Circle/B stop latch stays stopped even after stop_btn released while R1 stays held */
    in = {-512, 0, true, false, false};
    CHECK(gamepad_link_step(&g, &in, 1250, line, sizeof(line)) == GAMEPAD_SEND_DRV);
    CHECK(parse_drv(line, &ses, &cnt, &v, &w) && cnt == 3 && v == 100 && w == 0);
    CHECK(feed_line(&d, line, 1250) == DRIVE_LINE && fabsf(d.v_mps - 0.10f) < 1e-5f);

    in = {-512, 0, true, true, false};
    CHECK(gamepad_link_step(&g, &in, 1300, line, sizeof(line)) == GAMEPAD_SEND_DRV);
    CHECK(parse_drv(line, &ses, &cnt, &v, &w) && cnt == 3 && v == 0 && w == 0 && g.need_release);
    CHECK(feed_line(&d, line, 1300) == DRIVE_LINE && d.v_mps == 0.0f);

    in = {-512, 0, true, false, false};
    CHECK(gamepad_link_step(&g, &in, 1350, line, sizeof(line)) == GAMEPAD_SEND_DRV);
    CHECK(parse_drv(line, &ses, &cnt, &v, &w) && cnt == 3 && v == 0 && w == 0 && g.need_release);
    CHECK(feed_line(&d, line, 1350) == DRIVE_LINE && d.v_mps == 0.0f);

    /* Release R1 clears stop latch, then press R1 again drives */
    in = {-512, 0, false, false, false};
    CHECK(gamepad_link_step(&g, &in, 1400, line, sizeof(line)) == GAMEPAD_SEND_DRV);
    CHECK(feed_line(&d, line, 1400) == DRIVE_LINE && !g.need_release);
    in = {-512, 0, true, false, false};
    CHECK(gamepad_link_step(&g, &in, 1450, line, sizeof(line)) == GAMEPAD_SEND_DRV);
    CHECK(parse_drv(line, &ses, &cnt, &v, &w) && cnt == 4 && v == 100 && w == 0);
    CHECK(feed_line(&d, line, 1450) == DRIVE_LINE && fabsf(d.v_mps - 0.10f) < 1e-5f);

    /* 5. Disconnect sends one (0,0) line and stops; reconnect increments session and needs release */
    CHECK(gamepad_link_disconnect(&g, line, sizeof(line)) == GAMEPAD_SEND_DRV);
    CHECK(parse_drv(line, &ses, &cnt, &v, &w) && ses == 11 && cnt == 4 && v == 0 && w == 0);
    CHECK(feed_line(&d, line, 1500) == DRIVE_LINE && d.v_mps == 0.0f && d.w_radps == 0.0f);
    CHECK(gamepad_link_disconnect(&g, line, sizeof(line)) == GAMEPAD_NONE);

    gamepad_link_connect(&g);
    CHECK(g.session == 12 && g.count == 0 && g.need_release);
    in = {-512, 0, true, false, false};
    CHECK(gamepad_link_step(&g, &in, 1600, line, sizeof(line)) == GAMEPAD_SEND_DRV);
    CHECK(parse_drv(line, &ses, &cnt, &v, &w) && ses == 12 && cnt == 0 && v == 0 && w == 0);
    /* ESP32 keeps g.need_release=true and sends 0,0, so Teensy stays stopped; Teensy clears
     * d.need_release on any 0,0 frame per drive_link.h. */
    CHECK(feed_line(&d, line, 1600) == DRIVE_LINE && d.v_mps == 0.0f && g.need_release);

    in = {0, 0, false, false, false};
    CHECK(gamepad_link_step(&g, &in, 1650, line, sizeof(line)) == GAMEPAD_SEND_DRV);
    CHECK(feed_line(&d, line, 1650) == DRIVE_LINE && !g.need_release && !d.need_release);

    /* 6. Teensy timeout stops after 250 ms of silence */
    in = {-512, 0, true, false, false};
    CHECK(gamepad_link_step(&g, &in, 1700, line, sizeof(line)) == GAMEPAD_SEND_DRV);
    CHECK(feed_line(&d, line, 1700) == DRIVE_LINE && fabsf(d.v_mps - 0.10f) < 1e-5f);
    drive_link_tick(&d, 1949, true);
    CHECK(fabsf(d.v_mps - 0.10f) < 1e-5f);
    drive_link_tick(&d, 1950, true);
    CHECK(d.v_mps == 0.0f && d.w_radps == 0.0f && d.lost && d.need_release);

    /* Re-release R1 to clear Teensy timeout latch */
    in = {0, 0, false, false, false};
    CHECK(gamepad_link_step(&g, &in, 2000, line, sizeof(line)) == GAMEPAD_SEND_DRV);
    CHECK(feed_line(&d, line, 2000) == DRIVE_LINE && !d.need_release);

    /* 7. Kill combo: < 500 ms emits (0,0) and no KILL; >= 500 ms emits exactly 3 KILL frames */
    in = {-512, 0, true, false, true};
    for (int i = 0; i < 10; ++i) {
        const unsigned long t = 2100 + (unsigned long)(i * 50);
        CHECK(gamepad_link_step(&g, &in, t, line, sizeof(line)) == GAMEPAD_SEND_DRV);
        CHECK(parse_drv(line, &ses, &cnt, &v, &w) && v == 0 && w == 0);
        CHECK(feed_line(&d, line, t) == DRIVE_LINE && d.v_mps == 0.0f);
    }
    int kill_count = 0;
    for (int i = 0; i < 3; ++i) {
        const unsigned long t = 2600 + (unsigned long)(i * 50);
        CHECK(gamepad_link_step(&g, &in, t, line, sizeof(line)) == GAMEPAD_SEND_KILL);
        CHECK(has_valid_checksum(line) && strncmp(line, "KILL*", 5) == 0);
        CHECK(feed_line(&d, line, t) == DRIVE_KILL);
        kill_count++;
    }
    CHECK(kill_count == GAMEPAD_KILL_BURST && g.need_release);

    /* Holding combo continuously does NOT re-fire KILL */
    CHECK(gamepad_link_step(&g, &in, 2800, line, sizeof(line)) == GAMEPAD_SEND_DRV);
    CHECK(parse_drv(line, &ses, &cnt, &v, &w) && v == 0 && w == 0 && g.need_release);
    CHECK(feed_line(&d, line, 2800) == DRIVE_LINE);

    /* Releasing combo allows future arming/kill again, while R1 must still be released */
    in = {-512, 0, true, false, false};
    CHECK(gamepad_link_step(&g, &in, 2850, line, sizeof(line)) == GAMEPAD_SEND_DRV);
    CHECK(parse_drv(line, &ses, &cnt, &v, &w) && v == 0 && w == 0 && g.need_release);
    CHECK(feed_line(&d, line, 2850) == DRIVE_LINE);

    CHECK(d.bad_lines == 0);
    printf(failed ? "%d checks FAILED\n" : "gamepad link: all checks passed\n", failed);
    return failed != 0;
}
