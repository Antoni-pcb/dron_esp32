#ifndef PWM
#define PWM
#include<array>

class PWMController{
public:

private:
const std::array<float, 4>& input_;
std::array<int, 4> motor_pins_;
};

#endif