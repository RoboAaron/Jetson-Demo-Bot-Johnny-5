#pragma once
#include <cstdint>

struct TwoWire {
    uint32_t clock_hz = 100000;
    uint8_t ack_status = 0;
    void begin() { clock_hz = 100000; }
    void setClock(uint32_t hz) { clock_hz = hz; }
    void beginTransmission(uint8_t) {}
    uint8_t endTransmission() { return ack_status; }
};

extern TwoWire Wire;
