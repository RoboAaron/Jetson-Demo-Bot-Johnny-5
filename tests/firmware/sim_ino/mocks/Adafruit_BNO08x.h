#pragma once
#include "Arduino.h"
#include "Wire.h"
#include <cstdint>
#include <deque>
#include <functional>

#define SH2_ROTATION_VECTOR 0x05
#define SH2_GYROSCOPE_CALIBRATED 0x02

typedef struct {
    uint8_t resetCause;
    uint8_t swVersionMajor;
    uint8_t swVersionMinor;
    uint32_t swPartNumber;
    uint32_t swBuildNumber;
    uint16_t swVersionPatch;
} sh2_ProductId_t;

typedef struct {
    sh2_ProductId_t entry[5];
    uint8_t numEntries;
} sh2_ProductIds_t;

typedef struct {
    uint8_t sensorId;
    uint64_t timestamp;
    union {
        struct {
            float real;
            float i;
            float j;
            float k;
        } rotationVector;
        struct {
            float x;
            float y;
            float z;
        } gyroscope;
    } un;
} sh2_SensorValue_t;

struct Adafruit_BNO08x {
    int8_t rst_pin;
    sh2_ProductIds_t prodIds{};
    std::deque<sh2_SensorValue_t> queue;
    bool reset_pending = false;
    bool enable_rv_ok = true;
    bool enable_gyro_ok = true;
    std::function<void()> on_get_sensor_event;

    explicit Adafruit_BNO08x(int8_t rst = -1) : rst_pin(rst) {
        prodIds.numEntries = 1;
        prodIds.entry[0].resetCause = 1;
    }

    bool begin_I2C(uint8_t addr) {
        if (addr == 0x4A) {
            // Simulate expected reset after begin_I2C()
            reset_pending = true;
            Wire.begin();  // the real library does this, resetting the bus to 100 kHz
            return true;
        }
        return false;
    }

    uint32_t gyro_interval_us = 0;
    int rv_enables = 0;
    bool enableReport(uint8_t sensorId, uint32_t interval_us = 0) {
        if (sensorId == SH2_GYROSCOPE_CALIBRATED) gyro_interval_us = interval_us;
        if (sensorId == SH2_ROTATION_VECTOR) rv_enables++;
        if (sensorId == SH2_ROTATION_VECTOR) return enable_rv_ok;
        if (sensorId == SH2_GYROSCOPE_CALIBRATED) return enable_gyro_ok;
        return true;
    }

    bool wasReset() {
        bool r = reset_pending;
        reset_pending = false;
        return r;
    }

    void push_rv_roll_deg(float roll_deg, uint64_t ts_us) {
        // Firmware applies upside-down correction: roll += 180 deg, wrapped to [-180, 180].
        // So raw quaternion roll = roll_deg - 180 deg.
        float raw_rad = (roll_deg - 180.0f) * static_cast<float>(PI / 180.0);
        float half = raw_rad * 0.5f;
        sh2_SensorValue_t ev{};
        ev.sensorId = SH2_ROTATION_VECTOR;
        ev.timestamp = ts_us;
        ev.un.rotationVector.real = std::cos(half);
        ev.un.rotationVector.i = std::sin(half);
        ev.un.rotationVector.j = 0.0f;
        ev.un.rotationVector.k = 0.0f;
        queue.push_back(ev);
    }

    void push_gyro(float gx, float gy, float gz, uint64_t ts_us) {
        sh2_SensorValue_t ev{};
        ev.sensorId = SH2_GYROSCOPE_CALIBRATED;
        ev.timestamp = ts_us;
        ev.un.gyroscope.x = gx;
        ev.un.gyroscope.y = gy;
        ev.un.gyroscope.z = gz;
        queue.push_back(ev);
    }

    bool getSensorEvent(sh2_SensorValue_t* out) {
        if (on_get_sensor_event) {
            auto cb = on_get_sensor_event;
            on_get_sensor_event = nullptr;
            cb();
        }
        if (queue.empty()) return false;
        *out = queue.front();
        queue.pop_front();
        if (queue.empty()) {
            sim::pin_state[20] = HIGH;
        }
        return true;
    }
};
