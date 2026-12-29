#ifndef FAST_RECORDER_H
#define FAST_RECORDER_H

// 500 Hz "black box" recorder.
//
// Records by itself whenever the motors are armed, keeping the newest 20 s in RAM.
// It stops 1 s after a disarm or trip, so a fall is always captured. The host then
// downloads it while the motors are off. HOLD freezes the newest 20 s mid-run.
//
// The 500 Hz timer interrupt is the only writer while RUNNING; loop() reads the
// buffer only in STOPPED or HELD. Nothing here affects motor output.

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define REC_RATE_HZ 500
#define REC_CAPACITY 10000u          // 20 s
#define REC_TAIL_SAMPLES 500u        // keep recording 1 s after the motors stop
#define REC_SAMPLES_PER_LINE 4u
#define REC_FORMAT_VERSION 1

#define REC_FLAG_ARMED 0x01u
#define REC_FLAG_VEL_LOOP 0x02u
#define REC_FLAG_YAW 0x04u
#define REC_FLAG_MATCH 0x08u
#define REC_FLAG_DITHER 0x10u
#define REC_FLAG_NOTCH 0x20u
#define REC_FLAG_POS_HOLD 0x40u
#define REC_FLAG_SHAKE 0x80u

// 32 bytes, little-endian. tuning_code/fast_recording.py decodes this layout.
typedef struct {
    uint32_t t_us;
    int16_t roll;        // 0.005 deg
    int16_t angle_in;    // 0.005 deg, filtered roll used by the controller
    int16_t setpoint;    // 0.005 deg, base + velocity-loop trim
    int16_t gyro;        // 0.1 deg/s
    int16_t yaw;         // 0.01 deg
    int16_t cmd_left;    // mA, last command actually sent to the VESC
    int16_t cmd_right;   // mA
    int16_t meas_left;   // mA, motor current reported by the VESC
    int16_t meas_right;  // mA
    int16_t vel_left;    // mm/s
    int16_t vel_right;   // mm/s
    uint8_t rv_seq;      // These count new readings, so repeated values can be told
    uint8_t gyro_seq;    // apart from fresh ones: the sensors are slower than 500 Hz.
    uint8_t left_seq;
    uint8_t right_seq;
    uint8_t flags;
    uint8_t reserved;
} RecSample;

#ifdef __cplusplus
static_assert(sizeof(RecSample) == 32, "RecSample layout is shared with the host");
#endif

typedef enum {
    REC_EMPTY = 0,
    REC_RUNNING,
    REC_STOPPED,   // has data; the next arm overwrites it
    REC_HELD       // has data; kept until downloaded or cleared
} RecState;

typedef struct {
    volatile uint8_t state;
    volatile uint32_t head;    // next slot to write
    volatile uint32_t count;
    volatile uint32_t tail;    // samples since the motors stopped
} FastRecorder;

static inline int16_t rec_scale(float value, float per_unit) {
    const float v = value * per_unit;
    if (isnan(v)) return INT16_MIN;
    if (v >= 32767.0f) return 32767;
    if (v <= -32767.0f) return -32767;
    return (int16_t)lroundf(v);
}

// Decides whether this tick should be recorded. Call once per 500 Hz tick.
static inline bool rec_tick(FastRecorder* r, bool armed, bool blocked) {
    if (r->state == REC_HELD || blocked) return false;
    if (r->state != REC_RUNNING) {
        if (!armed) return false;
        r->head = r->count = r->tail = 0;
        r->state = REC_RUNNING;
    }
    if (armed) {
        r->tail = 0;
    } else if (++r->tail > REC_TAIL_SAMPLES) {
        r->state = REC_STOPPED;
        return false;
    }
    return true;
}

static inline void rec_push(FastRecorder* r, RecSample* buf, const RecSample* s) {
    buf[r->head] = *s;
    r->head = (r->head + 1u) % REC_CAPACITY;
    if (r->count < REC_CAPACITY) r->count = r->count + 1u;
}

// i = 0 is the oldest sample.
static inline const RecSample* rec_get(const FastRecorder* r, const RecSample* buf, uint32_t i) {
    return &buf[(r->head + REC_CAPACITY - r->count + i) % REC_CAPACITY];
}

static inline size_t rec_to_hex(const uint8_t* data, size_t n, char* out) {
    static const char digits[] = "0123456789abcdef";
    for (size_t i = 0; i < n; ++i) {
        out[2 * i] = digits[data[i] >> 4];
        out[2 * i + 1] = digits[data[i] & 0x0Fu];
    }
    out[2 * n] = '\0';
    return 2 * n;
}

#endif
