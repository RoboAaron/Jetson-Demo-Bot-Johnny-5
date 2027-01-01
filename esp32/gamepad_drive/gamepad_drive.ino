/* gamepad_drive.ino: drive Johnny-5 directly from a PS3 DualShock 3 or Bluetooth Xbox controller.
 * Sends the same checksummed DRV/KILL lines to Teensy Serial7 as esp32/phone_drive, and receives
 * BAT lines back for low-battery rumble. No Teensy firmware changes required.
 *
 * Board: SparkFun ESP32 Thing Plus C (WRL-20168), using the Bluepad32 board package (esp32_bluepad32):
 *   Additional Boards Manager URL:
 *     https://raw.githubusercontent.com/ricardoquesada/esp32-arduino-lib-builder/master/bluepad32_files/package_esp32_bluepad32_index.json
 *   Keep the original ESP32 (WROOM) — PS3 requires Bluetooth Classic (not on S3/C3).
 *
 * Wiring (same as phone_drive.ino):
 *   ESP32 GPIO 17 (TX2) -> Teensy pin 28 (RX7)
 *   ESP32 GPIO 16 (RX2) -> Teensy pin 29 (TX7)
 *   GND                 -> GND
 *
 * Controls:
 *   Hold R1 / RB               Enable driving (release = stop and balance)
 *   Left stick up / down       Forward / Back (capped at 0.10 m/s to start)
 *   Right stick left / right   Turn left / right (capped at 0.50 rad/s)
 *   Circle / B                 Stop latch (must release R1 / RB before driving again)
 *   Hold L2 + R2 + Select/View 0.5 s: KILL (motors off — robot falls)
 *
 * Serial Monitor (115200):
 *   Send '#FORGET' (newline-terminated) to forget stored Bluetooth keys (re-pair Xbox controllers).
 *   Send '?' or '#HELP' to reprint the Bluetooth MAC and pairing help. */
#include <Bluepad32.h>
#include <Preferences.h>
#include "battery_link.h"
#include "gamepad_link.h"

static const int LED_PIN = 13, TEENSY_RX_PIN = 16, TEENSY_TX_PIN = 17;
static const unsigned long NON_GAMEPAD_TIMEOUT_MS = 2000UL;

static ControllerPtr g_ctl = nullptr;
static GamepadLink g_link = {};
static BatteryLink g_battery = {};
static unsigned long g_lastSendMs = 0;
static unsigned long g_connectMs = 0;
static bool g_connectBuzzed = false;
static bool g_prevStopBtn = false;
static bool g_armedKnown = false;
static int g_prevArmed = 0;
static char g_cmdBuf[16];
static uint8_t g_cmdLen = 0;
static bool g_cmdOverflow = false;

static void sendLine(const char* line) {
    if (!line || !line[0]) return;
    Serial2.print(line);
    Serial.print(line);
}

static void printInfo() {
    const uint8_t* addr = BP32.localBdAddress();
    Serial.printf("# ESP32 BT MAC: %02X:%02X:%02X:%02X:%02X:%02X\n",
                  addr[0], addr[1], addr[2], addr[3], addr[4], addr[5]);
    Serial.printf("# PS3 pairing (one-time via USB): sudo sixpair %02X:%02X:%02X:%02X:%02X:%02X  (or SixaxisPairTool)\n",
                  addr[0], addr[1], addr[2], addr[3], addr[4], addr[5]);
    Serial.println("# Xbox pairing (1708 / 1797 / 1914 fw >= 5.15): hold Pair button until fast blink.");
    Serial.println("# Controls: hold R1/RB to drive, L-stick Y=fwd/back, R-stick X=turn, Circle/B=stop latch.");
    Serial.println("#           hold L2/LT + R2/RT + Select/View 0.5 s = KILL (motors off, robot falls).");
    Serial.println("# Serial: send '#FORGET' + newline to forget stored BT keys, '?' or '#HELP' for this help.");
}

static void onConnectedController(ControllerPtr ctl) {
    if (g_ctl != nullptr) {
        // Do NOT call ctl->disconnect() on extra slots due to a known Bluepad32 slot-index quirk.
        Serial.printf("# ignoring extra controller: %s\n", ctl->getModelName().c_str());
        return;
    }
    g_ctl = ctl;
    g_connectMs = millis();
    g_connectBuzzed = false;
    g_prevStopBtn = false;
    BP32.enableNewBluetoothConnections(false);
    ctl->setPlayerLEDs(1);
    digitalWrite(LED_PIN, HIGH);
    gamepad_link_connect(&g_link);
    Serial.printf("# controller connected: %s (session %u)\n",
                  ctl->getModelName().c_str(), (unsigned)g_link.session);
}

static void onDisconnectedController(ControllerPtr ctl) {
    if (ctl != g_ctl) return;
    g_ctl = nullptr;
    g_connectBuzzed = false;
    g_prevStopBtn = false;
    digitalWrite(LED_PIN, LOW);
    BP32.enableNewBluetoothConnections(true);
    char line[64];
    if (gamepad_link_disconnect(&g_link, line, sizeof(line)) != GAMEPAD_NONE) {
        sendLine(line);
    }
    Serial.println("# controller disconnected");
}

void setup() {
    Serial.begin(115200);
    Serial2.begin(115200, SERIAL_8N1, TEENSY_RX_PIN, TEENSY_TX_PIN);
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);

    // Persistent monotonic session counter so an ESP32 reboot never reuses a session
    // while the Teensy stays powered (unlike esp_random() before RF startup).
    Preferences store;
    uint16_t firstSession = 0;
    if (store.begin("gamepad", false)) {
        firstSession = (uint16_t)(store.getUShort("ses", 0) + 1);
        store.putUShort("ses", firstSession);
        store.end();
    }

    BP32.setup(&onConnectedController, &onDisconnectedController);
    BP32.enableNewBluetoothConnections(true);
    BP32.enableVirtualDevice(false);
    // Do NOT call BP32.forgetBluetoothKeys() here — it would wipe Xbox pairings on every reboot.

    if (firstSession == 0) {
        firstSession = (uint16_t)esp_random();
    }
    gamepad_link_init(&g_link, firstSession);

    printInfo();
}

void loop() {
    const unsigned long now = millis();

    while (Serial2.available() > 0) {
        batlink_feed(&g_battery, (char)Serial2.read(), now);
    }

    BP32.update();

    if (g_ctl && g_ctl->isConnected() && !g_ctl->isGamepad() && (now - g_connectMs > NON_GAMEPAD_TIMEOUT_MS)) {
        Serial.println("# connected device is not a gamepad — releasing slot");
        g_ctl = nullptr;
        g_connectBuzzed = false;
        g_prevStopBtn = false;
        digitalWrite(LED_PIN, LOW);
        BP32.enableNewBluetoothConnections(true);
        char discard[64];
        gamepad_link_disconnect(&g_link, discard, sizeof(discard));
    }

    if (g_battery.seen) {
        if (g_armedKnown && g_battery.armed != g_prevArmed && g_ctl && g_ctl->isConnected() && g_ctl->isGamepad()) {
            if (g_battery.armed) {
                g_ctl->playDualRumble(0, 100, 0x60, 0x60);
            } else {
                g_ctl->playDualRumble(0, 250, 0xB0, 0xB0);
            }
        }
        g_armedKnown = true;
        g_prevArmed = g_battery.armed;
    }

    if (g_ctl && g_ctl->isConnected() && g_ctl->isGamepad()) {
        if (!g_connectBuzzed) {
            g_connectBuzzed = true;
            g_ctl->playDualRumble(0, 100, 0x60, 0x60);
        }
        float intensity = 0.0f;
        int durationMs = 0;
        if (batlink_rumble_due(&g_battery, now, &intensity, &durationMs)) {
            const uint8_t mag = (uint8_t)(intensity * 2.55f);
            g_ctl->playDualRumble(0, (uint16_t)durationMs, mag, mag);
        }
    }

    if (now - g_lastSendMs >= GAMEPAD_PERIOD_MS) {
        g_lastSendMs = now;
        if (g_ctl && g_ctl->isConnected() && g_ctl->isGamepad()) {
            GamepadInput in = {};
            in.axis_y = (int16_t)g_ctl->axisY();
            in.axis_rx = (int16_t)g_ctl->axisRX();
            in.r1 = g_ctl->r1();
            in.stop_btn = g_ctl->b();
            in.kill_combo = (g_ctl->l2() || g_ctl->brake() > 512) &&
                            (g_ctl->r2() || g_ctl->throttle() > 512) &&
                            g_ctl->miscSelect();
            if (in.stop_btn && !g_prevStopBtn) {
                g_ctl->playDualRumble(0, 150, 0x90, 0x90);
            }
            g_prevStopBtn = in.stop_btn;
            char line[64];
            if (gamepad_link_step(&g_link, &in, now, line, sizeof(line)) != GAMEPAD_NONE) {
                sendLine(line);
            }
        }
    }

    int rxBudget = 32;
    while (rxBudget-- > 0 && Serial.available() > 0) {
        const char c = (char)Serial.read();
        if (c == '\r' || c == '\n') {
            if (!g_cmdOverflow && g_cmdLen > 0) {
                g_cmdBuf[g_cmdLen] = '\0';
                if (strcmp(g_cmdBuf, "#FORGET") == 0) {
                    BP32.forgetBluetoothKeys();
                    Serial.println("# forgot stored Bluetooth keys");
                } else if (strcmp(g_cmdBuf, "?") == 0 || strcmp(g_cmdBuf, "#HELP") == 0) {
                    printInfo();
                }
            }
            g_cmdLen = 0;
            g_cmdOverflow = false;
        } else if (g_cmdLen < sizeof(g_cmdBuf) - 1) {
            g_cmdBuf[g_cmdLen++] = c;
        } else {
            g_cmdOverflow = true;
        }
    }

    delay(2);
}
