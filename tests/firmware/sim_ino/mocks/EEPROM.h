#pragma once
#include <cstdint>
#include <cstring>

struct EEPROMClass {
    uint8_t bytes[4096]{};
    template <typename T>
    T& get(int idx, T& t) const {
        std::memcpy(&t, bytes + idx, sizeof(T));
        return t;
    }
    template <typename T>
    const T& put(int idx, const T& t) {
        std::memcpy(bytes + idx, &t, sizeof(T));
        return t;
    }
};

extern EEPROMClass EEPROM;
