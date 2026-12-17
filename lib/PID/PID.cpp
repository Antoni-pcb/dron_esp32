#include "PID.h"

void PID::begin(float kp, float ki, float kd, uint32_t f){
    std::array<float, 3> tunings{kp, ki, kd};
    for(const float& k : tunings){
        if(k < 0 || !std::isfinite(k)){ throw std::invalid_argument("input proper tunings"); }
    } if(f < 100 || f > 1000) { throw std::invalid_argument("input proper frequency"); }
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
    cycle_time_ = 1e+6 / f;
    init_ = true;
}

void PID::compute(const bool saturation){
    if(!init_){ return; }
    uint32_t current_time = micros();
    float dt = current_time - last_time_;
    if(dt < cycle_time_) { return; } 
    dt /= 1e+6;
    float error = setpoint_ - input_;
    float derivative = (error - last_error_) / dt;
    if(!saturation){
        integral_ += dt * (last_error_ + error) / 2.0;
    }
    output_ = kp_ * error + ki_ * integral_ + kd_ * derivative;
    last_time_ = current_time;
    last_error_ = error;
}