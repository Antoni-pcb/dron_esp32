#ifndef PWM
#define PWM
#include<Arduino.h>
#include<array>
#include<sstream>

#define FREQ 50
#define BITS 16

struct Motor{
    int id;
    int pin;
    bool init_flag;
};

class PWMController{
public:
    PWMController(const std::array<float, 4>& in, std::array<int, 4> pins): input_{in}, ok_{false}, armed_{false} {
        for(int i = 0; i < 4; ++i){
            motors_[i] = Motor{i, pins[i], false};
        }
    }
    bool check() { return ok_; }
    void begin();
    void update();
private:
    uint32_t multiplier_ = pow(2.0f, BITS) / (1.0f / FREQ) / 1000.0f;
    const std::array<float, 4>& input_;
    std::array<Motor, 4> motors_;
    bool ok_;
    bool armed_;
};

#endif