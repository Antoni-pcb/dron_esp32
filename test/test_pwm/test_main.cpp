// Testy klasy PWMController (lib/PWMControl).
//
// LEDC jest podmienione atrapą (test/mocks/Arduino.h): ledcSetup/ledcAttachPin/ledcWrite
// tylko zapisują, z czym zostały wywołane, a testy to sprawdzają.
//
// Założenia o API:
//   PWMController(const std::array<float,4>& in, std::array<int,4> pins, const bool& armed)
//   begin(freq)
// Flaga armed należy do DroneControl; PWMController tylko ją czyta przez referencję.
//
// Oczekiwane wypełnienie:
//   impuls_us = min_us + wejście * (max_us - min_us)
//   duty      = impuls_us * freq * 2^bits / 1 000 000
// z tolerancją odpowiadającą 1 us impulsu.

#include <unity.h>
#include <Arduino.h>
#include <PWMControl.h>

#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>

static constexpr std::array<int, 4> PINS = {13, 25, 26, 27};
static constexpr uint32_t FREQ_HZ = 50;

static double duty_for_us(double pulse_us, uint32_t freq) {
    return pulse_us * freq * std::pow(2.0, bits) / 1e6;
}

// Dopuszczalny błąd wypełnienia: równowartość 1 us impulsu.
static uint32_t tolerance(uint32_t freq) {
    return (uint32_t)std::ceil(duty_for_us(1.0, freq));
}

static uint32_t expected_duty(double pulse_us, uint32_t freq) {
    return (uint32_t)std::lround(duty_for_us(pulse_us, freq));
}

static std::array<float, 4> input;
static bool armed;

void setUp() {
    mock::reset();
    input = {0.0f, 0.0f, 0.0f, 0.0f};
    armed = false;
}

void tearDown() {}

static bool begin_throws(PWMController& pwm, uint32_t freq) {
    try {
        pwm.begin(freq);
        return false;
    } catch (...) {
        return true;
    }
}

// ---------- stałe kalibracji ----------

// Zakres impulsu musi mieć sens fizyczny: min < max, typowe ESC pracują w okolicy 1000..2000 us.
void test_calibration_constants_are_sensible() {
    TEST_ASSERT_TRUE_MESSAGE(min_us < max_us, "min_us nie jest mniejsze od max_us");
    TEST_ASSERT_TRUE_MESSAGE(min_us >= 800 && min_us <= 1200, "min_us poza rozsadnym zakresem 800..1200 us");
    TEST_ASSERT_TRUE_MESSAGE(max_us >= 1800 && max_us <= 2200, "max_us poza rozsadnym zakresem 1800..2200 us");
    TEST_ASSERT_TRUE_MESSAGE(min_gap_us > 0, "min_gap_us musi byc dodatnie");
}

// ---------- begin(): konfiguracja ----------

static void check_channels_configured(uint32_t freq) {
    PWMController pwm(input, PINS, armed);
    pwm.begin(freq);
    TEST_ASSERT_EQUAL(4, (int)mock::ledc_setup.size());
    for (const auto& [channel, setup] : mock::ledc_setup) {
        TEST_ASSERT_EQUAL_INT(freq, (int)std::lround(setup.freq));
        TEST_ASSERT_EQUAL(bits, setup.bits);
    }
}

void test_begin_configures_each_channel_50hz() { check_channels_configured(50); }
void test_begin_configures_each_channel_400hz() { check_channels_configured(400); }

void test_begin_attaches_every_pin_to_its_own_channel() {
    PWMController pwm(input, PINS, armed);
    pwm.begin(FREQ_HZ);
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

// ---------- begin(): walidacja częstotliwości ----------

void test_begin_rejects_frequency_below_50hz() {
    PWMController pwm(input, PINS, armed);
    TEST_ASSERT_TRUE_MESSAGE(begin_throws(pwm, 49), "przyjeto 49 Hz");
    TEST_ASSERT_TRUE_MESSAGE(begin_throws(pwm, 0), "przyjeto 0 Hz");
}

// Okres sygnału musi zmieścić najdłuższy impuls (max_us) z przerwą (min_gap_us):
//   freq * (max_us + min_gap_us) <= 1 000 000
void test_begin_rejects_frequency_too_high_for_max_pulse() {
    PWMController pwm(input, PINS, armed);
    TEST_ASSERT_TRUE_MESSAGE(begin_throws(pwm, 500), "przyjeto 500 Hz (okres = maks. impuls)");
    TEST_ASSERT_TRUE_MESSAGE(begin_throws(pwm, 1000), "przyjeto 1000 Hz (okres krotszy niz impuls)");
}

void test_begin_frequency_limit_follows_max_pulse_and_gap() {
    const uint32_t f_max = 1000000u / (uint32_t)(max_us + min_gap_us);
    PWMController ok(input, PINS, armed);
    TEST_ASSERT_FALSE_MESSAGE(begin_throws(ok, f_max), "odrzucono najwyzsza dopuszczalna czestotliwosc");
    PWMController too_high(input, PINS, armed);
    TEST_ASSERT_TRUE_MESSAGE(begin_throws(too_high, f_max + 1), "przyjeto czestotliwosc tuz ponad limitem");
}

void test_begin_accepts_400hz() {
    PWMController pwm(input, PINS, armed);
    TEST_ASSERT_FALSE(begin_throws(pwm, 400));
}

// ---------- begin(): błąd LEDC ----------

void test_begin_failure_throws() {
    mock::ledc_fail_channel = 2;
    PWMController pwm(input, PINS, armed);
    bool threw = false;
    try {
        pwm.begin(FREQ_HZ);
    } catch (const std::logic_error&) {
        threw = true;
    }
    TEST_ASSERT_TRUE_MESSAGE(threw, "blad ledcSetup nie zostal zgloszony");
}

void test_update_after_failed_begin_writes_nothing() {
    mock::ledc_fail_channel = 2;
    armed = true;
    PWMController pwm(input, PINS, armed);
    begin_throws(pwm, FREQ_HZ);
    pwm.update();
    TEST_ASSERT_EQUAL_MESSAGE(0, (int)mock::ledc_duty.size(), "wyslano sygnal mimo nieudanego begin()");
}

// ---------- update() bez uzbrojenia ----------

void test_update_before_begin_writes_nothing() {
    armed = true;
    PWMController pwm(input, PINS, armed);
    pwm.update();
    TEST_ASSERT_EQUAL(0, (int)mock::ledc_duty.size());
}

// Dopóki dron nie jest uzbrojony, każde update() wysyła impuls minimalny, niezależnie od wejścia.
static void check_disarmed_min_pulse(uint32_t freq) {
    PWMController pwm(input, PINS, armed);
    pwm.begin(freq);
    input = {0.5f, 1.0f, 0.3f, 0.8f};
    pwm.update();
    TEST_ASSERT_EQUAL_MESSAGE(4, (int)mock::ledc_duty.size(), "nie wyslano sygnalu na wszystkie kanaly");
    for (const auto& [channel, duty] : mock::ledc_duty) {
        TEST_ASSERT_UINT32_WITHIN(tolerance(freq), expected_duty(min_us, freq), duty);
    }
}

void test_disarmed_update_sends_min_pulse_50hz() { check_disarmed_min_pulse(50); }
void test_disarmed_update_sends_min_pulse_400hz() { check_disarmed_min_pulse(400); }

// ---------- update() po uzbrojeniu ----------

static uint32_t armed_duty_for(float value, uint32_t freq = FREQ_HZ) {
    armed = true;
    PWMController pwm(input, PINS, armed);
    pwm.begin(freq);
    input = {value, value, value, value};
    pwm.update();
    return mock::ledc_duty.at(mock::ledc_pin_channel.at(PINS[0]));
}

void test_armed_zero_gives_min_pulse() {
    TEST_ASSERT_UINT32_WITHIN(tolerance(FREQ_HZ), expected_duty(min_us, FREQ_HZ), armed_duty_for(0.0f));
}
void test_armed_one_gives_max_pulse() {
    TEST_ASSERT_UINT32_WITHIN(tolerance(FREQ_HZ), expected_duty(max_us, FREQ_HZ), armed_duty_for(1.0f));
}
void test_armed_half_gives_middle_pulse() {
    const double middle = (min_us + max_us) / 2.0;
    TEST_ASSERT_UINT32_WITHIN(tolerance(FREQ_HZ), expected_duty(middle, FREQ_HZ), armed_duty_for(0.5f));
}
void test_armed_one_gives_max_pulse_400hz() {
    TEST_ASSERT_UINT32_WITHIN(tolerance(400), expected_duty(max_us, 400), armed_duty_for(1.0f, 400));
}
void test_armed_input_above_range_is_clamped() {
    TEST_ASSERT_UINT32_WITHIN(tolerance(FREQ_HZ), expected_duty(max_us, FREQ_HZ), armed_duty_for(1.5f));
}
void test_armed_input_below_range_is_clamped() {
    TEST_ASSERT_UINT32_WITHIN(tolerance(FREQ_HZ), expected_duty(min_us, FREQ_HZ), armed_duty_for(-0.5f));
}
void test_armed_nan_gives_min_pulse() {
    TEST_ASSERT_UINT32_WITHIN(tolerance(FREQ_HZ), expected_duty(min_us, FREQ_HZ),
                              armed_duty_for(std::numeric_limits<float>::quiet_NaN()));
}

// Flaga armed jest czytana przez referencję: zmiana jej wartości po utworzeniu
// obiektu musi od razu zmienić to, co trafia do ESC.
void test_armed_flag_is_read_live_through_reference() {
    PWMController pwm(input, PINS, armed);
    pwm.begin(FREQ_HZ);
    input = {1.0f, 1.0f, 1.0f, 1.0f};
    const uint8_t channel = mock::ledc_pin_channel.at(PINS[0]);

    pwm.update();  // nieuzbrojony
    TEST_ASSERT_UINT32_WITHIN(tolerance(FREQ_HZ), expected_duty(min_us, FREQ_HZ), mock::ledc_duty.at(channel));

    armed = true;
    pwm.update();  // uzbrojony
    TEST_ASSERT_UINT32_WITHIN(tolerance(FREQ_HZ), expected_duty(max_us, FREQ_HZ), mock::ledc_duty.at(channel));

    armed = false;
    pwm.update();  // znowu nieuzbrojony
    TEST_ASSERT_UINT32_WITHIN(tolerance(FREQ_HZ), expected_duty(min_us, FREQ_HZ), mock::ledc_duty.at(channel));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_calibration_constants_are_sensible);
    RUN_TEST(test_begin_configures_each_channel_50hz);
    RUN_TEST(test_begin_configures_each_channel_400hz);
    RUN_TEST(test_begin_attaches_every_pin_to_its_own_channel);
    RUN_TEST(test_begin_rejects_frequency_below_50hz);
    RUN_TEST(test_begin_rejects_frequency_too_high_for_max_pulse);
    RUN_TEST(test_begin_frequency_limit_follows_max_pulse_and_gap);
    RUN_TEST(test_begin_accepts_400hz);
    RUN_TEST(test_begin_failure_throws);
    RUN_TEST(test_update_after_failed_begin_writes_nothing);
    RUN_TEST(test_update_before_begin_writes_nothing);
    RUN_TEST(test_disarmed_update_sends_min_pulse_50hz);
    RUN_TEST(test_disarmed_update_sends_min_pulse_400hz);
    RUN_TEST(test_armed_zero_gives_min_pulse);
    RUN_TEST(test_armed_one_gives_max_pulse);
    RUN_TEST(test_armed_half_gives_middle_pulse);
    RUN_TEST(test_armed_one_gives_max_pulse_400hz);
    RUN_TEST(test_armed_input_above_range_is_clamped);
    RUN_TEST(test_armed_input_below_range_is_clamped);
    RUN_TEST(test_armed_nan_gives_min_pulse);
    RUN_TEST(test_armed_flag_is_read_live_through_reference);
    return UNITY_END();
}
