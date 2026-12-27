#include "PWMControl.h"

float clamp(float x){
    if(x > 1.0f){ return 1.0f; }
    else if(x < 0.0f || std::isnan(x)){ return 0.0f; }
    else{ return x; }
}

void PWMController::begin(uint32_t freq){
    if(freq < 50 || freq * (max_us + min_gap_us) >= 1e+06){
        throw std::invalid_argument("input proper ESC frequency");
    }
    freq_ = freq;
    multiplier_ = pow(2.0f, bits) / (1.0f / freq_) * (1.0f / 1e+06);
    for(Motor& m : motors_){
        m.init_flag = ledcSetup(m.id, freq_, bits);
        if(!m.init_flag){
            std::ostringstream err;
            err << "motor: " << m.id << ", initialization failed";
            throw std::logic_error(err.str());
        }
        ledcAttachPin(m.pin, m.id);
    }
    init_ = true;
}

void PWMController::update(){
    if(!init_){ return; }
    if(armed_){
        for(int i = 0; i < 4; ++i){
            float in = clamp(input_[i]);
            uint32_t duty = multiplier_ * (min_us + in * (max_us - min_us)); 
            ledcWrite(motors_[i].id, duty);
        }
    } else{
        for(const Motor& m : motors_){
            ledcWrite(m.id, multiplier_ * min_us);
        }
    }
}
