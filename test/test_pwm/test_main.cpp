// Testy klasy PWMController (lib/PWMControl).
//
// LEDC jest podmienione atrapą (test/mocks/Arduino.h): ledcSetup/ledcAttachPin/ledcWrite
// tylko zapisują, z czym zostały wywołane, a testy to sprawdzają.
//
// Oczekiwane wypełnienie liczone jest wzorem:
//   duty = impuls_us * FREQ * 2^BITS / 1 000 000
// czyli przy 50 Hz i 16 bitach: 1000 us -> 3276.8, 2000 us -> 6553.6.

#include <unity.h>
#include <Arduino.h>
#include <PWMControl.h>

#include <array>
#include <cmath>
#include <limits>

static constexpr std::array<int, 4> PINS = {13, 25, 26, 27};

static double duty_for_us(double pulse_us) {
    return pulse_us * FREQ * std::pow(2.0, BITS) / 1e6;
}

static std::array<float, 4> input;

void setUp() {
    mock::reset();
    input = {0.0f, 0.0f, 0.0f, 0.0f};
}

void tearDown() {}

static bool try_begin(PWMController& pwm) {
    try {
        pwm.begin();
        return true;
    } catch (...) {
        return false;
    }
}

// ---------- begin() ----------

void test_begin_configures_each_channel() {
    PWMController pwm(input, PINS);
    try_begin(pwm);
    TEST_ASSERT_TRUE(pwm.check());
    TEST_ASSERT_EQUAL(4, (int)mock::ledc_setup.size());
    for (const auto& [channel, setup] : mock::ledc_setup) {
        TEST_ASSERT_EQUAL_INT(FREQ, (int)std::lround(setup.freq));
        TEST_ASSERT_EQUAL(BITS, setup.bits);
    }
}

void test_begin_attaches_every_pin_to_its_own_channel() {
    PWMController pwm(input, PINS);
    try_begin(pwm);
    TEST_ASSERT_EQUAL(4, (int)mock::ledc_pin_channel.size());
    std::array<bool, 16> used{};
    for (int pin : PINS) {
        TEST_ASSERT_TRUE_MESSAGE(mock::ledc_pin_channel.count(pin) == 1, "pin nie zostal podpiety");
        const uint8_t channel = mock::ledc_pin_channel[pin];
        TEST_ASSERT_TRUE_MESSAGE(mock::ledc_setup.count(channel) == 1, "pin podpiety do nieskonfigurowanego kanalu");
        TEST_ASSERT_FALSE_MESSAGE(used[channel], "dwa piny na jednym kanale");
        used[channel] = true;
    }
}

void test_begin_failure_is_reported() {
    mock::ledc_fail_channel = 2;
    PWMController pwm(input, PINS);
    try_begin(pwm);  // może rzucić wyjątek albo nie - ważne, żeby check() zwrócił false
    TEST_ASSERT_FALSE(pwm.check());
}

// ---------- update() bez uzbrojenia ----------

void test_update_before_begin_writes_nothing() {
    PWMController pwm(input, PINS);
    pwm.update();
    TEST_ASSERT_EQUAL(0, (int)mock::ledc_duty.size());
}

// ESC musi od startu widzieć impuls minimalny, żeby się uzbroić. Dopóki dron
// nie jest uzbrojony, każde update() wysyła minimum, niezależnie od wejścia.
void test_disarmed_update_sends_min_pulse() {
    PWMController pwm(input, PINS);
    try_begin(pwm);
    input = {0.5f, 1.0f, 0.3f, 0.8f};
    pwm.update();
    TEST_ASSERT_EQUAL_MESSAGE(4, (int)mock::ledc_duty.size(), "nie wyslano sygnalu na wszystkie kanaly");
    for (const auto& [channel, duty] : mock::ledc_duty) {
        TEST_ASSERT_UINT32_WITHIN(1, (uint32_t)std::lround(duty_for_us(1000)), duty);
    }
}

// ---------- update() po uzbrojeniu ----------
// PWMController nie ma jeszcze publicznej metody uzbrajającej, więc tych testów
// nie da się teraz uruchomić. Gdy dodasz metodę (tu zakładam nazwę arm()),
// zdefiniuj PWM_HAS_ARM (albo usuń #ifdef) i dopasuj nazwę.

#ifdef PWM_HAS_ARM
static uint32_t armed_duty_for(float value) {
    PWMController pwm(input, PINS);
    try_begin(pwm);
    pwm.arm();
    input = {value, value, value, value};
    pwm.update();
    return mock::ledc_duty.at(mock::ledc_pin_channel.at(PINS[0]));
}

void test_armed_zero_gives_min_pulse() {
    TEST_ASSERT_UINT32_WITHIN(1, (uint32_t)std::lround(duty_for_us(1000)), armed_duty_for(0.0f));
}
void test_armed_one_gives_max_pulse() {
    TEST_ASSERT_UINT32_WITHIN(1, (uint32_t)std::lround(duty_for_us(2000)), armed_duty_for(1.0f));
}
void test_armed_half_gives_middle_pulse() {
    TEST_ASSERT_UINT32_WITHIN(1, (uint32_t)std::lround(duty_for_us(1500)), armed_duty_for(0.5f));
}
void test_armed_input_above_range_is_clamped() {
    TEST_ASSERT_UINT32_WITHIN(1, (uint32_t)std::lround(duty_for_us(2000)), armed_duty_for(1.5f));
}
void test_armed_input_below_range_is_clamped() {
    TEST_ASSERT_UINT32_WITHIN(1, (uint32_t)std::lround(duty_for_us(1000)), armed_duty_for(-0.5f));
}
void test_armed_nan_gives_min_pulse() {
    TEST_ASSERT_UINT32_WITHIN(1, (uint32_t)std::lround(duty_for_us(1000)),
                              armed_duty_for(std::numeric_limits<float>::quiet_NaN()));
}
#else
static void needs_arm() { TEST_IGNORE_MESSAGE("brak publicznej metody uzbrajajacej (arm)"); }
void test_armed_zero_gives_min_pulse() { needs_arm(); }
void test_armed_one_gives_max_pulse() { needs_arm(); }
void test_armed_half_gives_middle_pulse() { needs_arm(); }
void test_armed_input_above_range_is_clamped() { needs_arm(); }
void test_armed_input_below_range_is_clamped() { needs_arm(); }
void test_armed_nan_gives_min_pulse() { needs_arm(); }
#endif

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_begin_configures_each_channel);
    RUN_TEST(test_begin_attaches_every_pin_to_its_own_channel);
    RUN_TEST(test_begin_failure_is_reported);
    RUN_TEST(test_update_before_begin_writes_nothing);
    RUN_TEST(test_disarmed_update_sends_min_pulse);
    RUN_TEST(test_armed_zero_gives_min_pulse);
    RUN_TEST(test_armed_one_gives_max_pulse);
    RUN_TEST(test_armed_half_gives_middle_pulse);
    RUN_TEST(test_armed_input_above_range_is_clamped);
    RUN_TEST(test_armed_input_below_range_is_clamped);
    RUN_TEST(test_armed_nan_gives_min_pulse);
    return UNITY_END();
}
