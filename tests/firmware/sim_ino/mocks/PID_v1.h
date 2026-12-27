#pragma once
#include "Arduino.h"

#define AUTOMATIC 1
#define MANUAL 0
#define DIRECT 0
#define REVERSE 1

struct PID {
    double* input;
    double* output;
    double* setpoint;
    double kp, ki, kd;
    int direction;
    int mode = MANUAL;
    double out_min = -10.0;
    double out_max = 10.0;

    PID(double* in, double* out, double* sp, double p, double i, double d, int dir)
        : input(in), output(out), setpoint(sp), kp(p), ki(i), kd(d), direction(dir) {}

    void SetMode(int m) { mode = m; }
    void SetOutputLimits(double mn, double mx) { out_min = mn; out_max = mx; }
    void SetSampleTime(int) {}
    void SetTunings(double p, double i, double d) { kp = p; ki = i; kd = d; }
    bool Compute() {
        if (mode == MANUAL) return false;
        double err = (direction == DIRECT) ? (*setpoint - *input) : (*input - *setpoint);
        double out = kp * err;
        if (out > out_max) out = out_max;
        if (out < out_min) out = out_min;
        *output = out;
        return true;
    }
};
