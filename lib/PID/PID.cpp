#include "PID.h"

void PID::compute(const bool saturation){
    uint32_t current_time = micros();
    float dt = current_time - last_time_;
    if(dt < threshold_) { return; } 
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