#pragma once
#include <Arduino.h>

enum PID_Mode
{
    NORMAL,
    REVERSED
};

class PID {
    private:

    unsigned long prev_tick = 0, integral_steady_tick = 0, reference_tick = 0;
    bool integral_unlocked = false, output_limited = false;
    double integral_threshold = __DBL_MAX__, integral_steady_difference = 0.0;
    double min_output = -__DBL_MAX__, max_output = __DBL_MAX__;
    double integral = 0.0, prev_error = 0.0, reference_error = 0.0;
    double Kp, Ki, Kd, constant_add = 0;
    double *input, *output, *setpoint;
    PID_Mode pid_mode;

    public:

    PID(double* input, double* output, double* setpoint, double Kp, double Ki, double Kd, PID_Mode pid_mode);
    PID(double* input, double* output, double* setpoint, double Kp, double Ki, double Kd, PID_Mode pid_mode, double min, double max);

    void IntegralLock();
    void IntegralUnlock();
    void IntegralReset();
    void IntegralUnlockCheck(double error, unsigned long current_tick);
    void SetIntegralUnlockThreshold(double threshold);
    void SetIntegralUnlockSteadyState(unsigned long tick);
    void SetIntegralUnlockSteadyState(unsigned long tick, double difference);
    void SetOutputLimits(double min, double max);
    void SetConstantAdd(double c_add);
    void SetTunings(double kp, double ki, double kd);

    void CalculatePID();
};