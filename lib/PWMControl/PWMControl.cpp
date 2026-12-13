#include "PWMControl.h"

void PWMController::begin(){
    for(Motor& m : motors_){
        m.init_flag = ledcSetup(m.id, FREQ, BITS);
        if(!m.init_flag){
            std::ostringstream err;
            err << "motor: " << m.id << ", initialization failed";
            throw std::logic_error(err.str());
        }
        ledcAttachPin(m.pin, m.id);
    }
    ok_ = true;
}

void PWMController::update(){
    if(armed_){
        for(int i = 0; i < 4; ++i){
            float in = clamp(input_[i]);
            uint32_t duty = (pow(2, BITS) / (1 / FREQ)) * (1 + in); 
            ledcWrite(motors_[i].id, duty);
        }
    }
}

float clamp(float x){
    if(x > 1.0f){ return 1.0f; }
    else if(x < 0.0f){ return 0.0f; }
    else{ return x; }
}