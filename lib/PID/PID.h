#ifndef PID_
#define PID_
#include<Arduino.h>
#include<stdexcept>
#include<cmath>
#include<array>

class PID{
public:
    PID(const float& input, float& output, const float& setpoint): 
        input_{input}, output_{output}, setpoint_{setpoint}, init_{false}, cycle_time_{0}, kp_{0.0}, ki_{0.0}, kd_{0.0}, last_error_{0.0}, integral_{0.0}
        { last_time_ = micros(); }
    void begin(float kp, float ki, float kd, uint32_t f);
    void compute(const bool saturation = false);
private:
    uint32_t last_time_;
    uint32_t cycle_time_;
    const float& input_;
    const float& setpoint_;
    float& output_;
    float kp_;
    float ki_;
    float kd_;
    float last_error_;
    float integral_;
    bool init_;
};

#endif