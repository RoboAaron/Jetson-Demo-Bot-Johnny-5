/* The rules between the phone page and the Teensy (esp32/phone_drive/phone_link.h).
 * With the argument "pipe" it becomes the ESP32's stand-in for tests/test_phone_page.py. */
#include "../../esp32/phone_drive/phone_link.h"
#include <string>

static int failed = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); failed++; } } while (0)

static PhoneLink p;
static char out[64];
static PhoneResult say(int id, unsigned long now, const char* m) { return phone_link_message(&p, id, m, now, out, sizeof(out)); }
static PhoneResult drive(int id, unsigned long now, unsigned count, long ms, int v, int w = 0) {
    char m[64]; snprintf(m, sizeof(m), "D,%u,%ld,%d,%d", count, ms, v, w);
    return say(id, now, m);
}
static void start() { phone_link_init(&p, 0xabc123, 7); CHECK(say(5, 1000, "H,abc123") == PHONE_HELLO); }

static int pipe_mode() {  /* "<id> <now> <message>" or "<id> <now> CLOSE" in, "<result> <line>" out */
    phone_link_init(&p, 0xabc123, 7);
    char in[128];
    while (fgets(in, sizeof(in), stdin)) {
        in[strcspn(in, "\n")] = 0;
        char* a = nullptr; const int id = (int)strtol(in, &a, 10); const unsigned long now = strtoul(a, &a, 10); const char* m = a + 1;
        if (!strcmp(m, "CLOSE")) { phone_link_closed(&p, id); printf("0 \n"); }
        else { const int r = say(id, now, m); if (!out[0]) strcpy(out, "\n"); printf("%d %s", r, out); }
        fflush(stdout);
    }
    return 0;
}

int main(int argc, char** argv) {
    if (argc > 1 && !strcmp(argv[1], "pipe")) return pipe_mode();

    start();  /* the key is needed for everything, even motors off */
    CHECK(say(6, 1000, "H,abc124") == PHONE_NO_KEY && say(6, 1000, "H,") == PHONE_NO_KEY);
    CHECK(drive(6, 1000, 1, 0, 0) == PHONE_NO_KEY && say(6, 1000, "K") == PHONE_NO_KEY && !out[0]);

    /* A normal press: signs, checksum, once per message. */
    CHECK(drive(5, 1000, 0, 500, 0) == PHONE_SEND && !strncmp(out, "DRV,8,0,0,0*", 12));
    CHECK(drive(5, 1050, 1, 550, 100, 500) == PHONE_SEND && !strncmp(out, "DRV,8,1,100,500*", 16));
    { uint8_t sum = 0; const char* c = out; for (; *c != '*'; ++c) sum ^= (uint8_t)*c; CHECK(strtoul(c + 1, nullptr, 16) == sum && c[3] == '\n'); }
    CHECK(drive(5, 1100, 1, 600, 100) == PHONE_HELD_BACK && !out[0]);  /* count did not rise: no finger */
    CHECK(drive(5, 1150, 2, 650, -100, -500) == PHONE_SEND && strstr(out, ",-100,-500*"));
    CHECK(drive(5, 1200, 2, 700, 0) == PHONE_SEND);

    /* Pressed already when it connects, or after a gap: let go first. */
    start();
    CHECK(drive(5, 1000, 9, 500, 100) == PHONE_HELD_BACK && drive(5, 1050, 10, 550, 100) == PHONE_HELD_BACK);
    CHECK(drive(5, 1100, 10, 600, 0) == PHONE_SEND && drive(5, 1150, 11, 650, 100) == PHONE_SEND);
    CHECK(drive(5, 1401, 12, 901, 100) == PHONE_HELD_BACK && drive(5, 1450, 13, 950, 100) == PHONE_HELD_BACK);
    CHECK(drive(5, 1500, 13, 1000, 0) == PHONE_SEND && drive(5, 1550, 14, 1050, 100) == PHONE_SEND);

    /* Movement stuck in Wi-Fi is dropped when it finally arrives. A late release still counts. */
    start();
    drive(5, 1000, 0, 500, 0);
    for (int i = 1; i <= 10; ++i) CHECK(drive(5, 1700 - 50, i, 500 + i * 10, 100) == PHONE_HELD_BACK);
    CHECK(drive(5, 1700, 10, 600, 0) == PHONE_SEND);
    start();
    drive(5, 1000, 0, 500, 0);
    CHECK(drive(5, 1200, 1, 540, 100) == PHONE_HELD_BACK);  /* 160 ms late */
    CHECK(drive(5, 1220, 2, 700, 100) == PHONE_SEND);       /* caught up */

    /* An hour of driving with clocks 100 ppm apart, and our clock wrapping, never counts as late. */
    start();
    { bool ok = drive(5, 1000, 0, 500, 0) == PHONE_SEND; unsigned n = 0;
      for (unsigned long t = 1050; t < 3600000UL && ok; t += 50) ok = drive(5, t, ++n, (long)((t - 500) - t / 10000), 100) == PHONE_SEND;
      CHECK(ok); }

    /* One driver at a time. Motors off works from either phone. The next driver gets a new session. */
    start();
    CHECK(say(9, 1000, "H,abc123") == PHONE_HELLO);
    CHECK(drive(5, 1000, 0, 500, 0) == PHONE_SEND && drive(9, 1100, 0, 90, 0) == PHONE_BUSY && !out[0]);
    CHECK(say(9, 1100, "K") == PHONE_SEND && !strncmp(out, "KILL*", 5));
    CHECK(drive(9, 2001, 0, 991, 0) == PHONE_SEND && !strncmp(out, "DRV,9,", 6));
    CHECK(drive(5, 2050, 1, 1550, 100) == PHONE_BUSY);
    phone_link_closed(&p, 9);
    CHECK(say(9, 2060, "K") == PHONE_NO_KEY);
    CHECK(drive(5, 2100, 5, 1600, 0) == PHONE_SEND && !strncmp(out, "DRV,10,", 7));

    /* Damaged, too fast or odd messages never reach the Teensy. */
    for (const char* m : {"", "D", "D,", "D,1,2,3", "D,1,2,3,4,5", "D,1,2,3,4x", "D,1,2, 3,4", "D,1,2,101,0", "D,1,2,0,-501", "D,-1,2,0,0",
                          "D,1,-2,0,0", "D,1,2,,0", "D,99999999999999999999,2,0,0", "K1", "k", "#KILL", "D,4294967296,2,0,0", "D,1,2,3.5,0", "D,1,2,--3,0"}) {
        start();
        CHECK(say(5, 1000, m) == PHONE_BAD && !out[0]);
    }
    for (int i = 0; i < 3; ++i) CHECK(say(20 + i, 1000, "H,abc123") == PHONE_HELLO);
    CHECK(say(30, 1000, "H,abc123") == PHONE_BUSY);  /* no room: refused, not crashed */

    printf(failed ? "%d checks FAILED\n" : "phone link: all checks passed\n", failed);
    return failed != 0;
}
