// Testy klasy PWMController (lib/PWMControl).
//
// LEDC jest podmienione atrapą (test/mocks/Arduino.h): ledcSetup/ledcAttachPin/ledcWrite
// tylko zapisują, z czym zostały wywołane, a testy to sprawdzają.
//
// PWMController konfiguruje się przez begin(freq). Oczekiwane wypełnienie:
//   duty = impuls_us * freq * 2^bits / 1 000 000
// z tolerancją odpowiadającą 1 us impulsu.
// czyli przy 50 Hz i 16 bitach: 1000 us -> 3276.8, 2000 us -> 6553.6.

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

// Dopuszczalny błąd wypełnienia: równowartość 1 us impulsu
// (ESC i tak nie rozróżnia mniejszych zmian).
static uint32_t tolerance(uint32_t freq) {
    return (uint32_t)std::ceil(duty_for_us(1.0, freq));
}

static std::array<float, 4> input;

void setUp() {
    mock::reset();
    input = {0.0f, 0.0f, 0.0f, 0.0f};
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

// ---------- begin(): konfiguracja ----------

static void check_channels_configured(uint32_t freq) {
    PWMController pwm(input, PINS);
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
    PWMController pwm(input, PINS);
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

// ---------- begin(): walidacja ----------

void test_begin_rejects_frequency_below_50hz() {
    PWMController pwm(input, PINS);
    TEST_ASSERT_TRUE_MESSAGE(begin_throws(pwm, 49), "przyjeto 49 Hz");
    TEST_ASSERT_TRUE_MESSAGE(begin_throws(pwm, 0), "przyjeto 0 Hz");
}

// Okres sygnału musi zmieścić najdłuższy impuls (2000 us) z przerwą.
// Przy 500 Hz okres to dokładnie 2000 us, więc pełny gaz dałby stały stan wysoki.
void test_begin_rejects_frequency_too_high_for_max_pulse() {
    PWMController pwm(input, PINS);
    TEST_ASSERT_TRUE_MESSAGE(begin_throws(pwm, 500), "przyjeto 500 Hz (okres = maks. impuls)");
    TEST_ASSERT_TRUE_MESSAGE(begin_throws(pwm, 1000), "przyjeto 1000 Hz (okres krotszy niz impuls)");
}

void test_begin_accepts_400hz() {
    PWMController pwm(input, PINS);
    TEST_ASSERT_FALSE(begin_throws(pwm, 400));
}

void test_begin_failure_throws() {
    mock::ledc_fail_channel = 2;
    PWMController pwm(input, PINS);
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
    PWMController pwm(input, PINS);
    begin_throws(pwm, FREQ_HZ);
    pwm.update();
    TEST_ASSERT_EQUAL_MESSAGE(0, (int)mock::ledc_duty.size(), "wyslano sygnal mimo nieudanego begin()");
}

// ---------- update() bez uzbrojenia ----------

void test_update_before_begin_writes_nothing() {
    PWMController pwm(input, PINS);
    pwm.update();
    TEST_ASSERT_EQUAL(0, (int)mock::ledc_duty.size());
}

// ESC musi od startu widzieć impuls minimalny, żeby się uzbroić. Dopóki dron
// nie jest uzbrojony, każde update() wysyła minimum, niezależnie od wejścia.
static void check_disarmed_min_pulse(uint32_t freq) {
    PWMController pwm(input, PINS);
    pwm.begin(freq);
    input = {0.5f, 1.0f, 0.3f, 0.8f};
    pwm.update();
    TEST_ASSERT_EQUAL_MESSAGE(4, (int)mock::ledc_duty.size(), "nie wyslano sygnalu na wszystkie kanaly");
    for (const auto& [channel, duty] : mock::ledc_duty) {
        TEST_ASSERT_UINT32_WITHIN(tolerance(freq), (uint32_t)std::lround(duty_for_us(1000, freq)), duty);
    }
}

void test_disarmed_update_sends_min_pulse_50hz() { check_disarmed_min_pulse(50); }
void test_disarmed_update_sends_min_pulse_400hz() { check_disarmed_min_pulse(400); }

// ---------- update() po uzbrojeniu ----------
// PWMController nie ma jeszcze publicznej metody uzbrajającej, więc tych testów
// nie da się teraz uruchomić. Gdy dodasz metodę (tu zakładam nazwę arm()),
// zdefiniuj PWM_HAS_ARM (albo usuń #ifdef) i dopasuj nazwę.

#ifdef PWM_HAS_ARM
static uint32_t armed_duty_for(float value) {
    PWMController pwm(input, PINS);
    pwm.begin(FREQ_HZ);
    pwm.arm();
    input = {value, value, value, value};
    pwm.update();
    return mock::ledc_duty.at(mock::ledc_pin_channel.at(PINS[0]));
}

static uint32_t expected(double pulse_us) {
    return (uint32_t)std::lround(duty_for_us(pulse_us, FREQ_HZ));
}

void test_armed_zero_gives_min_pulse() {
    TEST_ASSERT_UINT32_WITHIN(tolerance(FREQ_HZ), expected(1000), armed_duty_for(0.0f));
}
void test_armed_one_gives_max_pulse() {
    TEST_ASSERT_UINT32_WITHIN(tolerance(FREQ_HZ), expected(2000), armed_duty_for(1.0f));
}
void test_armed_half_gives_middle_pulse() {
    TEST_ASSERT_UINT32_WITHIN(tolerance(FREQ_HZ), expected(1500), armed_duty_for(0.5f));
}
void test_armed_input_above_range_is_clamped() {
    TEST_ASSERT_UINT32_WITHIN(tolerance(FREQ_HZ), expected(2000), armed_duty_for(1.5f));
}
void test_armed_input_below_range_is_clamped() {
    TEST_ASSERT_UINT32_WITHIN(tolerance(FREQ_HZ), expected(1000), armed_duty_for(-0.5f));
}
void test_armed_nan_gives_min_pulse() {
    TEST_ASSERT_UINT32_WITHIN(tolerance(FREQ_HZ), expected(1000), armed_duty_for(std::numeric_limits<float>::quiet_NaN()));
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
    RUN_TEST(test_begin_configures_each_channel_50hz);
    RUN_TEST(test_begin_configures_each_channel_400hz);
    RUN_TEST(test_begin_attaches_every_pin_to_its_own_channel);
    RUN_TEST(test_begin_rejects_frequency_below_50hz);
    RUN_TEST(test_begin_rejects_frequency_too_high_for_max_pulse);
    RUN_TEST(test_begin_accepts_400hz);
    RUN_TEST(test_begin_failure_throws);
    RUN_TEST(test_update_after_failed_begin_writes_nothing);
    RUN_TEST(test_update_before_begin_writes_nothing);
    RUN_TEST(test_disarmed_update_sends_min_pulse_50hz);
    RUN_TEST(test_disarmed_update_sends_min_pulse_400hz);
    RUN_TEST(test_armed_zero_gives_min_pulse);
    RUN_TEST(test_armed_one_gives_max_pulse);
    RUN_TEST(test_armed_half_gives_middle_pulse);
    RUN_TEST(test_armed_input_above_range_is_clamped);
    RUN_TEST(test_armed_input_below_range_is_clamped);
    RUN_TEST(test_armed_nan_gives_min_pulse);
    return UNITY_END();
}
