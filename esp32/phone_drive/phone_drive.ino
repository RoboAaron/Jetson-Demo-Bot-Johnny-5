/* phone_drive.ino: drive Johnny-5 from a phone's web browser. The Teensy reads these lines (drive_link.h), but driving is not floor tested.
 *
 * Board: "SparkFun ESP32 Thing Plus C" (WRL-20168). Pin 13 is its blue light. No extra libraries. Plan: docs/WIRELESS_DRIVING_PLAN.md
 * 1. Flash it and open the Serial Monitor at 115200. It prints the Wi-Fi name and password.
 * 2. Join that Wi-Fi on the phone. If the phone says there is no internet, stay connected.
 * 3. Open http://192.168.4.1
 * Everything meant for the Teensy is also printed here, so it can be checked with nothing wired.
 *
 * Wiring, only after the bench test: ESP32 GPIO 17 to Teensy 28, ESP32 GPIO 16 to Teensy 29, GND to GND.
 * The password is made on first start and kept in the ESP32. It is never in this repository. */
#include <Preferences.h>
#include <WiFi.h>
#include <esp_http_server.h>
#include <mutex>
#include "battery_link.h"
#include "page.h"
#include "phone_link.h"

static const char* WIFI_NAME = "Johnny-5";
static const int LED_PIN = 13, TEENSY_RX_PIN = 16, TEENSY_TX_PIN = 17;

static std::mutex g_lock;  // the web server runs in its own task
static PhoneLink g_link;
static BatteryLink g_battery = {};
static String g_password;
static bool g_ready = false;

static esp_err_t sendPage(httpd_req_t* req) {
    const char* mark = strstr(PAGE, "%KEY%");
    char key[12];
    snprintf(key, sizeof(key), "%lx", (unsigned long)g_link.key);
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "X-Frame-Options", "DENY");
    if (httpd_resp_send_chunk(req, PAGE, mark - PAGE) != ESP_OK || httpd_resp_sendstr_chunk(req, key) != ESP_OK ||
        httpd_resp_sendstr_chunk(req, mark + 5) != ESP_OK) return ESP_FAIL;
    return httpd_resp_sendstr_chunk(req, nullptr);
}

static esp_err_t reply(httpd_req_t* req, const char* text) {
    httpd_ws_frame_t f = {};
    f.type = HTTPD_WS_TYPE_TEXT;
    f.payload = (uint8_t*)text;
    f.len = strlen(text);
    return httpd_ws_send_frame(req, &f);
}

static esp_err_t onSocket(httpd_req_t* req) {
    if (req->method == HTTP_GET) return ESP_OK;  // the connection itself, no message yet
    uint8_t buf[64] = {};
    httpd_ws_frame_t f = {};
    f.payload = buf;
    if (httpd_ws_recv_frame(req, &f, 0) != ESP_OK || f.len >= sizeof(buf)) return ESP_FAIL;  // closes it
    if (f.len && httpd_ws_recv_frame(req, &f, f.len) != ESP_OK) return ESP_FAIL;
    if (f.type != HTTPD_WS_TYPE_TEXT) return ESP_OK;
    buf[f.len] = 0;

    char line[64], status[64] = "";
    PhoneResult r;
    bool heldBackNeedsRelease = false;
    {
        std::lock_guard<std::mutex> hold(g_lock);
        const unsigned long now = millis();
        r = phone_link_message(&g_link, httpd_req_to_sockfd(req), (const char*)buf, now, line, sizeof(line));
        heldBackNeedsRelease = (r == PHONE_HELD_BACK && g_link.need_release);
        static uint8_t n = 0;
        if (!heldBackNeedsRelease && (r == PHONE_SEND || r == PHONE_HELD_BACK) && buf[0] == 'D' && ++n % 5 == 0) {
            const char* sent_ms = strchr((const char*)buf + 2, ',') + 1;
            const int digits = (int)strcspn(sent_ms, ",");
            if (g_battery.seen && now - g_battery.last_ms < BATLINK_STALE_MS) {
                snprintf(status, sizeof(status), "S,%.*s,%.1f,%d,%d", digits, sent_ms, g_battery.volts, g_battery.level, g_battery.armed);
            } else {
                snprintf(status, sizeof(status), "S,%.*s,-,0,0", digits, sent_ms);
            }
        }
    }
    if (r == PHONE_SEND) {
        Serial2.print(line);
        Serial.print(line);
    }
    if (r == PHONE_BAD) return ESP_FAIL;
    if (r == PHONE_HELLO) return reply(req, "OK");
    if (r == PHONE_NO_KEY) return reply(req, "N");
    if (r == PHONE_BUSY) return reply(req, "B");
    if (heldBackNeedsRelease) return reply(req, "H");
    return status[0] ? reply(req, status) : ESP_OK;
}

static void onClose(httpd_handle_t, int fd) {
    {
        std::lock_guard<std::mutex> hold(g_lock);
        phone_link_closed(&g_link, fd);
    }
    close(fd);
}

static void printWifi() {
    Serial.printf("# Wi-Fi: %s   password: %s   page: http://%s\n", WIFI_NAME, g_password.c_str(), WiFi.softAPIP().toString().c_str());
}

void setup() {
    Serial.begin(115200);
    Serial2.begin(115200, SERIAL_8N1, TEENSY_RX_PIN, TEENSY_TX_PIN);
    pinMode(LED_PIN, OUTPUT);

    WiFi.mode(WIFI_AP);  // also gives esp_random() real randomness
    Preferences store;
    store.begin("phone", false);
    g_password = store.getString("pw", "");
    if (g_password.length() < 8) {
        const char* letters = "abcdefghjkmnpqrstuvwxyz23456789";
        g_password = "";
        for (int i = 0; i < 10; ++i) g_password += letters[esp_random() % 31];
        store.putString("pw", g_password);
    }
    store.end();
    phone_link_init(&g_link, esp_random(), (uint16_t)esp_random());

    const bool wifi = WiFi.softAP(WIFI_NAME, g_password.c_str(), 6, 0, 2);
    WiFi.setSleep(false);
    WiFi.setTxPower(WIFI_POWER_11dBm);

    httpd_config_t c = HTTPD_DEFAULT_CONFIG();
    c.max_open_sockets = 6;
    c.lru_purge_enable = true;
    c.send_wait_timeout = 1;
    c.recv_wait_timeout = 1;
    c.stack_size = 6144;
    c.close_fn = onClose;
    httpd_handle_t server = nullptr;
    httpd_uri_t page = {};
    page.uri = "/";
    page.method = HTTP_GET;
    page.handler = sendPage;
    httpd_uri_t sock = {};
    sock.uri = "/ws";
    sock.method = HTTP_GET;
    sock.handler = onSocket;
    sock.is_websocket = true;
    g_ready = wifi && httpd_start(&server, &c) == ESP_OK && httpd_register_uri_handler(server, &page) == ESP_OK &&
              httpd_register_uri_handler(server, &sock) == ESP_OK;
    if (g_ready) printWifi();
    else Serial.println("# FAILED to start Wi-Fi or the web page");
}

void loop() {
    static bool driving = false;
    bool now_driving;
    {
        std::lock_guard<std::mutex> hold(g_lock);
        const unsigned long now = millis();
        while (Serial2.available() > 0) batlink_feed(&g_battery, (char)Serial2.read(), now);
        now_driving = g_link.driver && now - g_link.driver_ms < PHONE_GAP_MS;
    }
    if (now_driving != driving) {
        driving = now_driving;
        digitalWrite(LED_PIN, driving ? HIGH : LOW);
        Serial.println(driving ? "# phone connected" : "# phone quiet");
    }
    if (Serial.available() > 0) {  // press any key to see the password again
        while (Serial.available() > 0) Serial.read();
        if (g_ready) printWifi();
    }
    delay(2);
}
