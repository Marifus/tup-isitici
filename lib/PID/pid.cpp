#include "pid.hpp"

PID::PID(double* input, double* output, double* setpoint, double Kp, double Ki, double Kd, PID_Mode pid_mode)
{
    this->Kp = Kp;
    this->Ki = Ki;
    this->Kd = Kd;
    this->input = input;
    this->output = output;
    this->setpoint = setpoint;
    this->pid_mode = pid_mode;
}

PID::PID(double* input, double* output, double* setpoint, double Kp, double Ki, double Kd, PID_Mode pid_mode, double min, double max) : PID(input, output, setpoint, Kp, Ki, Kd, pid_mode)
{
    SetOutputLimits(min, max);
}
    
void PID::IntegralLock()
{
    reference_tick = 0;
    integral_unlocked = false;
}

void PID::IntegralUnlock()
{
    integral_unlocked = true;
}

void PID::IntegralReset()
{
    integral = 0;
}

void PID::IntegralUnlockCheck(double error, unsigned long current_tick)
{
    if(integral_steady_tick != 0)
    {
        if(reference_tick == 0)
        {
            if(fabs(error-prev_error) < integral_steady_difference)
            {
                reference_tick = current_tick;
                reference_error = error;
            }
        } 

        else 
        {
            if(fabs(error-reference_error) > integral_steady_difference)
            {
                reference_tick = 0;
            }

            else 
            {
                if (current_tick-reference_tick >= integral_steady_tick)
                {
                    reference_tick = 0;
                    IntegralUnlock();
                }
            }
        }
    }


    if(fabs(error) <= integral_threshold && integral_threshold != __DBL_MAX__)
    {
        IntegralUnlock();
    }
}

void PID::SetIntegralUnlockThreshold(double threshold)
{
    integral_threshold = threshold;
    IntegralLock();
}

void PID::SetIntegralUnlockSteadyState(unsigned long tick, double difference)
{
    integral_steady_difference = difference;
    integral_steady_tick = tick;
    IntegralLock();
}

void PID::SetIntegralUnlockSteadyState(unsigned long tick)
{
    SetIntegralUnlockSteadyState(tick, 0.5);
}

void PID::SetOutputLimits(double min, double max)
{
    min_output = min;
    max_output = max;
    output_limited = true;
}

void PID::CalculatePID()
{
    double derivative = 0;
    unsigned long current_tick = millis();
    double delta_time = (current_tick - prev_tick) / 1000.0;
    double error = *setpoint - *input;
    double calculated_output = 0;

    if(pid_mode == REVERSED) error = -error;

    calculated_output += Kp * error;
    if (prev_tick != 0 && delta_time != 0)
    {
        if(!integral_unlocked)
        {
            IntegralUnlockCheck(error, current_tick);
        }

        if(integral_unlocked)
        {
            integral += error*delta_time;
            if(fabs(error) > integral_threshold)
            {
                IntegralLock();
                IntegralReset();
            }
        }

        derivative = (error-prev_error) / delta_time;
        calculated_output += Ki * integral + Kd * derivative;
    }

    calculated_output += constant_add;

    if(output_limited)
    {
        if(min_output > calculated_output)
        {
            *output = min_output;
            if(integral_unlocked) integral -= error*delta_time;
        }

        else if(max_output < calculated_output)
        {
            *output = max_output;
            if(integral_unlocked) integral -= error*delta_time;
        }

        else
        {
            *output = calculated_output;
        }
    } else *output = calculated_output;
    
    prev_error = error;
    prev_tick = current_tick;
}

void PID::SetConstantAdd(double c_add)
{
    constant_add = c_add;
}

void PID::SetTunings(double kp, double ki, double kd)
{
    Kp = kp;
    Ki = ki;
    Kd = kd;
}