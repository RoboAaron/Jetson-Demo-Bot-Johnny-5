#pragma once
#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#ifndef PI
#define PI 3.14159265358979323846
#endif

#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define LOW 0
#define HIGH 1
#define LED_BUILTIN 13
#define DMAMEM

#ifndef constrain
#define constrain(amt, low, high) \
    ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt)))
#endif

namespace sim {
    extern uint64_t now_us;
    extern int pin_state[64];
    extern bool interrupts_enabled;
    extern int tx_room;
    extern std::string rx_buf;
    extern std::string tx_log;
    extern std::vector<std::string> tx_lines;
    extern uint64_t event_seq;
    extern uint64_t last_stop_event;
    extern uint64_t last_diag_event;
    extern uint64_t last_print_event;

    void reset_clock_and_io();
    void advance_ms(uint32_t ms);
    void advance_us(uint64_t us);
    void inject_rx(const std::string& s);
    void clear_tx();
}

inline unsigned long millis() { return static_cast<unsigned long>(sim::now_us / 1000ULL); }
inline unsigned long micros() { return static_cast<unsigned long>(sim::now_us); }
inline void delay(unsigned long ms) { sim::now_us += static_cast<uint64_t>(ms) * 1000ULL; }
inline void pinMode(int, int) {}
inline void digitalWrite(int pin, int val) {
    if (pin >= 0 && pin < 64) sim::pin_state[pin] = val;
}
inline int digitalRead(int pin) {
    return (pin >= 0 && pin < 64) ? sim::pin_state[pin] : HIGH;
}
inline void noInterrupts() { sim::interrupts_enabled = false; }
inline void interrupts() { sim::interrupts_enabled = true; }

struct MockSerial {
    bool use_global_io;
    std::string inst_rx;
    std::vector<uint8_t> inst_tx;

    explicit MockSerial(bool global_io = false) : use_global_io(global_io) {}

    void begin(unsigned long) {}
    void addMemoryForRead(void*, size_t) {}
    void reset_inst() {
        inst_rx.clear();
        inst_tx.clear();
    }
    void inject_bytes(const uint8_t* data, size_t n) {
        if (use_global_io) {
            sim::rx_buf.append(reinterpret_cast<const char*>(data), n);
        } else {
            inst_rx.append(reinterpret_cast<const char*>(data), n);
        }
    }
    int available() const {
        return static_cast<int>(use_global_io ? sim::rx_buf.size() : inst_rx.size());
    }
    int read() {
        std::string& buf = use_global_io ? sim::rx_buf : inst_rx;
        if (buf.empty()) return -1;
        unsigned char c = static_cast<unsigned char>(buf[0]);
        buf.erase(0, 1);
        return c;
    }
    int availableForWrite() const { return sim::tx_room; }
    size_t write(const uint8_t* data, size_t n) {
        if (!use_global_io && data && n > 0) {
            inst_tx.insert(inst_tx.end(), data, data + n);
        }
        return n;
    }
    void flush() {}
    void _emit(const char* s) {
        if (!s) return;
        sim::tx_log += s;
        if (std::strstr(s, "IMU_DIAG:") != nullptr) {
            sim::last_diag_event = ++sim::event_seq;
        }
        if (std::strstr(s, "SAFETY:") != nullptr || std::strstr(s, "TIP-OVER") != nullptr) {
            sim::last_print_event = ++sim::event_seq;
        }
        static std::string pending;
        for (const char* p = s; *p; ++p) {
            if (*p == '\n') {
                sim::tx_lines.push_back(pending);
                pending.clear();
            } else {
                pending.push_back(*p);
            }
        }
    }
    size_t println() { _emit("\n"); return 1; }
    size_t println(const char* s) { _emit(s); _emit("\n"); return std::strlen(s) + 1; }
    size_t print(const char* s) { _emit(s); return std::strlen(s); }
    int printf(const char* fmt, ...) {
        char buf[1024];
        va_list ap;
        va_start(ap, fmt);
        int n = std::vsnprintf(buf, sizeof(buf), fmt, ap);
        va_end(ap);
        _emit(buf);
        return n;
    }
};

struct IntervalTimer {
    void (*fn)() = nullptr;
    unsigned long interval_us = 0;
    bool begin(void (*f)(), unsigned long us) { fn = f; interval_us = us; return true; }
    void tick() { if (fn) fn(); }
};

extern MockSerial Serial;
extern MockSerial Serial1;
extern MockSerial Serial2;
extern MockSerial Serial7;
