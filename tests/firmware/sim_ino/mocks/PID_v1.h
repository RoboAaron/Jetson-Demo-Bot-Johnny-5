#pragma once
#include "Arduino.h"

#define AUTOMATIC 1
#define MANUAL 0
#define DIRECT 0
#define REVERSE 1

/* Mirrors Arduino PID_v1 1.2.x (P_ON_E): integrator state, sample-time gate,
 * and re-initialization only on a MANUAL -> AUTOMATIC transition. */
struct PID {
    double* input;
    double* output;
    double* setpoint;
    double kp, ki, kd;   // user gains (ki, kd per second)
    int direction;
    int mode = MANUAL;
    double out_min = -10.0;
    double out_max = 10.0;
    double output_sum = 0.0;
    double last_input = 0.0;
    unsigned long sample_ms = 100;
    unsigned long last_time = 0;

    PID(double* in, double* out, double* sp, double p, double i, double d, int dir)
        : input(in), output(out), setpoint(sp), kp(p), ki(i), kd(d), direction(dir) {}

    double clamp(double v) const { return v > out_max ? out_max : (v < out_min ? out_min : v); }
    void SetMode(int m) {
        if (m == AUTOMATIC && mode != AUTOMATIC) {
            output_sum = clamp(*output);
            last_input = *input;
        }
        mode = m;
    }
    void SetOutputLimits(double mn, double mx) {
        out_min = mn;
        out_max = mx;
        if (mode == AUTOMATIC) {
            *output = clamp(*output);
            output_sum = clamp(output_sum);
        }
    }
    void SetSampleTime(int ms) { if (ms > 0) sample_ms = static_cast<unsigned long>(ms); }
    void SetTunings(double p, double i, double d) { kp = p; ki = i; kd = d; }
    bool Compute() {
        if (mode == MANUAL) return false;
        const unsigned long now = millis();
        if (now - last_time < sample_ms) return false;
        const double dt = sample_ms / 1000.0;
        const double sgn = (direction == DIRECT) ? 1.0 : -1.0;
        const double err = *setpoint - *input;
        const double d_input = *input - last_input;
        output_sum = clamp(output_sum + sgn * ki * dt * err);
        *output = clamp(sgn * kp * err + output_sum - sgn * kd / dt * d_input);
        last_input = *input;
        last_time = now;
        return true;
    }
};
