#ifndef PID_
#define PID_
#include<Arduino.h>

class PID{
public:
    PID(const float& input, float& output, const float& setpoint): 
        input_{input}, output_{output}, setpoint_{setpoint}, threshold_{50}, kp_{0.0}, ki_{0.0}, kd_{0.0}, last_error_{0.0}, integral_{0.0}
        { last_time_ = micros(); }
    void set_threshold(uint32_t thres){ threshold_ = thres; }
    void set_gains(float kp, float ki, float kd){ kp_ = kp; ki_ = ki; kd_ = kd; }
    uint32_t get_time() { return last_time_; }
    void compute(const bool saturation=false);
private:
    uint32_t last_time_;
    uint32_t threshold_;
    const float& input_;
    const float& setpoint_;
    float& output_;
    float kp_;
    float ki_;
    float kd_;
    float last_error_;
    float integral_;
};

#endif