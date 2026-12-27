#pragma once
#include <cstdint>

struct TwoWire {
    uint32_t clock_hz = 100000;
    void begin() { clock_hz = 100000; }
    void setClock(uint32_t hz) { clock_hz = hz; }
};

extern TwoWire Wire;
