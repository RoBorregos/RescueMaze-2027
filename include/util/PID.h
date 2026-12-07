#pragma once

#include <stdint.h>

// Incremental PID: tryCalculate() returns a CORRECTION to add to the previous output, not the output itself. Time is in milliseconds:

//   correction = kp*e + ki*(e + e_prev) + kd*(e - e_prev) / elapsed_ms

// If the caller accumulates the correction (wheel PWM, Chassis::pidWheel): kp and ki act as integral gains, kd acts as a proportional gain.
// If the caller uses the correction directly as the output (ramp side PIDs): kp and ki act as proportional gains (ki does not integrate), kd as derivative.

class PID {
private:
    float kp = 6.0f;
    float ki = 0.1f;
    float kd = 0.8f;
    float lastError = 0.0f;
    uint32_t lastUpdateMs = 0;

public:
    PID() = default;
    PID(float kp, float ki, float kd, float periodMs);
    double calculate_PID(float setpoint, float input);
    bool tryCalculate(float setpoint, float input, double &output);
    void changeConstants(float kp, float ki, float kd, float periodMs);
    void reset();
    float minimumPeriodMs = 20.0f;
};
