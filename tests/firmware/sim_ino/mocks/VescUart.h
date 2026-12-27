#pragma once
#include "Arduino.h"
#include <vector>

struct VescData {
    float rpm = 0.0f;
};

struct VescUart {
    VescData data{};
    MockSerial* port = nullptr;
    bool get_values_ok = true;
    std::vector<std::pair<unsigned long, float>> sent_currents;
    int call_count = 0;

    void setSerialPort(MockSerial* p) { port = p; }
    void setCurrent(float amps) {
        call_count++;
        sent_currents.push_back({millis(), amps});
        if (amps == 0.0f) {
            sim::last_stop_event = ++sim::event_seq;
        }
    }
    bool getVescValues() { return get_values_ok; }
    float last_current() const {
        return sent_currents.empty() ? 0.0f : sent_currents.back().second;
    }
};
