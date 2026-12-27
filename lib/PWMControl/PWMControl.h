#ifndef PWM
#define PWM
#include<Arduino.h>
#include<array>
#include<sstream>
#include<cmath>

static constexpr uint8_t bits = 16;
static constexpr uint16_t min_us = 1000;
static constexpr uint16_t max_us = 2000;
static constexpr uint8_t min_gap_us = 100;

struct Motor{
    int id;
    int pin;
    bool init_flag;
};

class PWMController{
public:
    PWMController(const std::array<float, 4>& in, std::array<int, 4> pins, const bool& armed): input_{in}, freq_{0}, init_{false}, armed_{armed} {
        for(int i = 0; i < 4; ++i){
            motors_[i] = Motor{i, pins[i], false};
        }
    }
    void begin(uint32_t freq);
    void update();
private:
    bool input_ok();
    uint32_t freq_;
    float multiplier_;
    const std::array<float, 4>& input_;
    std::array<Motor, 4> motors_;
    bool init_;
    const bool& armed_;
};

#endif