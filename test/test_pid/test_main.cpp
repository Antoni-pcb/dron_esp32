// Testy klasy PID (lib/PID).
//
// Czas pochodzi z atrapy micros() (test/mocks/Arduino.h), więc testy same
// decydują, ile czasu "minęło" między wywołaniami compute().
//
// PID konfiguruje się przez begin(kp, ki, kd, f), gdzie f to częstotliwość pracy
// w Hz (dopuszczalnie 100..1000). compute() liczy tylko wtedy, gdy od ostatniego
// obliczenia minął co najmniej okres 1/f.
//
// Założenie o jednostkach: PID liczy dt w SEKUNDACH.

#include <unity.h>
#include <Arduino.h>
#include <PID.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

static constexpr uint32_t FREQ_HZ = 1000;            // częstotliwość pracy PID w testach
static constexpr uint32_t STEP_US = 1000000 / FREQ_HZ;  // krok pętli: 1 ms
static constexpr float STEP = STEP_US * 1e-6f;          // ten sam krok w sekundach
static constexpr float EPS = 1e-4f;

static float input, output, setpoint;

void setUp() {
    mock::reset();
    mock::set_micros(1000000);  // dowolny punkt startowy, różny od zera
    input = output = setpoint = 0.0f;
}

void tearDown() {}

// ---------- begin() ----------

static void check_begin_rejected(float kp, float ki, float kd, uint32_t f, const char* msg) {
    PID pid(input, output, setpoint);
    bool threw = false;
    try {
        pid.begin(kp, ki, kd, f);
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    TEST_ASSERT_TRUE_MESSAGE(threw, msg);
}

void test_begin_rejects_negative_gain() {
    check_begin_rejected(-1.0f, 0.0f, 0.0f, FREQ_HZ, "przyjeto ujemne kp");
    check_begin_rejected(0.0f, -1.0f, 0.0f, FREQ_HZ, "przyjeto ujemne ki");
    check_begin_rejected(0.0f, 0.0f, -1.0f, FREQ_HZ, "przyjeto ujemne kd");
}

void test_begin_rejects_non_finite_gain() {
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    check_begin_rejected(nan, 0.0f, 0.0f, FREQ_HZ, "przyjeto NaN jako kp");
    check_begin_rejected(0.0f, inf, 0.0f, FREQ_HZ, "przyjeto nieskonczonosc jako ki");
}

void test_begin_rejects_frequency_out_of_range() {
    check_begin_rejected(1.0f, 0.0f, 0.0f, 99, "przyjeto f ponizej 100 Hz");
    check_begin_rejected(1.0f, 0.0f, 0.0f, 1001, "przyjeto f powyzej 1000 Hz");
    check_begin_rejected(1.0f, 0.0f, 0.0f, 0, "przyjeto f = 0");
}

void test_begin_accepts_frequency_limits() {
    PID pid(input, output, setpoint);
    pid.begin(1.0f, 0.0f, 0.0f, 100);
    pid.begin(1.0f, 0.0f, 0.0f, 1000);
    TEST_PASS();
}

void test_compute_before_begin_does_nothing() {
    PID pid(input, output, setpoint);
    output = 123.0f;  // znacznik: compute() nie powinno tego nadpisać
    setpoint = 1.0f;
    mock::advance_micros(STEP_US);
    pid.compute();
    TEST_ASSERT_EQUAL_FLOAT(123.0f, output);
}

// ---------- częstotliwość pracy ----------

void test_compute_skipped_before_cycle_time() {
    PID pid(input, output, setpoint);
    pid.begin(1.0f, 0.0f, 0.0f, 500);  // okres 2000 us
    output = 123.0f;
    setpoint = 1.0f;

    mock::advance_micros(1000);  // pół okresu: jeszcze nie liczymy
    pid.compute();
    TEST_ASSERT_EQUAL_FLOAT(123.0f, output);

    mock::advance_micros(1000);  // pełny okres: liczymy
    pid.compute();
    TEST_ASSERT_FLOAT_WITHIN(EPS, 1.0f, output);
}

// ---------- człon P ----------

void test_p_only_output_is_kp_times_error() {
    PID pid(input, output, setpoint);
    pid.begin(2.0f, 0.0f, 0.0f, FREQ_HZ);
    setpoint = 1.0f;
    input = 0.25f;
    mock::advance_micros(STEP_US);
    pid.compute();
    TEST_ASSERT_FLOAT_WITHIN(EPS, 1.5f, output);
}

void test_p_sign_follows_error() {
    PID pid(input, output, setpoint);
    pid.begin(1.0f, 0.0f, 0.0f, FREQ_HZ);
    setpoint = 0.0f;
    input = 0.5f;  // jesteśmy powyżej zadanej -> wyjście ujemne
    mock::advance_micros(STEP_US);
    pid.compute();
    TEST_ASSERT_TRUE(output < 0.0f);
}

// ---------- człon I ----------

// Przy stałym błędzie całka rośnie liniowo: każdy krok dodaje ki * error * dt.
void test_i_grows_linearly_with_constant_error() {
    PID pid(input, output, setpoint);
    pid.begin(0.0f, 1.0f, 0.0f, FREQ_HZ);
    setpoint = 1.0f;

    float previous = 0.0f;
    for (int step = 1; step <= 5; ++step) {
        mock::advance_micros(STEP_US);
        pid.compute();
        if (step >= 3) {  // pomijamy pierwsze kroki (stan początkowy)
            TEST_ASSERT_FLOAT_WITHIN_MESSAGE(EPS * STEP, 1.0f * STEP, output - previous,
                                             "przyrost calki rozny od ki*error*dt");
        }
        previous = output;
    }
}

void test_saturation_freezes_integral() {
    PID pid(input, output, setpoint);
    pid.begin(0.0f, 1.0f, 0.0f, FREQ_HZ);
    setpoint = 1.0f;
    for (int i = 0; i < 3; ++i) {
        mock::advance_micros(STEP_US);
        pid.compute();
    }
    const float frozen = output;
    for (int i = 0; i < 3; ++i) {
        mock::advance_micros(STEP_US);
        pid.compute(true);
    }
    TEST_ASSERT_FLOAT_WITHIN(EPS * STEP, frozen, output);
}

// ---------- człon D ----------

void test_d_zero_when_error_constant() {
    PID pid(input, output, setpoint);
    pid.begin(0.0f, 0.0f, 1.0f, FREQ_HZ);
    setpoint = 1.0f;
    mock::advance_micros(STEP_US);
    pid.compute();
    mock::advance_micros(STEP_US);
    pid.compute();  // błąd się nie zmienił -> pochodna 0
    TEST_ASSERT_FLOAT_WITHIN(EPS, 0.0f, output);
}

void test_d_reacts_to_error_change() {
    PID pid(input, output, setpoint);
    pid.begin(0.0f, 0.0f, 1.0f, FREQ_HZ);
    mock::advance_micros(STEP_US);
    pid.compute();  // błąd 0
    setpoint = 1.0f;
    mock::advance_micros(STEP_US);
    pid.compute();  // błąd 1 -> pochodna = 1 / dt
    const float expected = 1.0f / STEP;
    TEST_ASSERT_FLOAT_WITHIN(expected * 1e-3f, expected, output);
}

// ---------- czas ----------

// compute() wołane bez upływu czasu (dt = 0) nie może dać NaN ani nieskończoności.
void test_output_finite_when_no_time_passed() {
    PID pid(input, output, setpoint);
    pid.begin(1.0f, 1.0f, 1.0f, FREQ_HZ);
    setpoint = 1.0f;
    pid.compute();
    TEST_ASSERT_FLOAT_IS_DETERMINATE(output);
}

// Przepełnienie micros() (co ok. 71 minut) nie może zaburzyć dt.
void test_dt_correct_across_micros_overflow() {
    mock::set_micros(UINT32_MAX - 2500);  // przepełnienie wypadnie w 3. kroku
    PID pid(input, output, setpoint);
    pid.begin(0.0f, 1.0f, 0.0f, FREQ_HZ);
    setpoint = 1.0f;
    float previous = 0.0f;
    for (int step = 1; step <= 5; ++step) {
        mock::advance_micros(STEP_US);
        pid.compute();
        if (step >= 3) {
            TEST_ASSERT_FLOAT_WITHIN_MESSAGE(EPS * STEP, 1.0f * STEP, output - previous,
                                             "zly dt przy przepelnieniu micros()");
        }
        previous = output;
    }
}

// Dwa regulatory liczone w tej samej iteracji pętli (np. roll i pitch)
// powinny zobaczyć ten sam upływ czasu i dać ten sam wynik.
void test_two_controllers_in_same_loop_see_same_dt() {
    float in_a = 0.0f, out_a = 0.0f, set_a = 1.0f;
    float in_b = 0.0f, out_b = 0.0f, set_b = 1.0f;
    PID a(in_a, out_a, set_a);
    PID b(in_b, out_b, set_b);
    a.begin(0.0f, 1.0f, 0.0f, FREQ_HZ);
    b.begin(0.0f, 1.0f, 0.0f, FREQ_HZ);
    for (int i = 0; i < 3; ++i) {
        mock::advance_micros(STEP_US);
        a.compute();
        b.compute();
    }
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(EPS * STEP, out_a, out_b,
                                     "drugi regulator w tej samej petli dostal inny dt");
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_begin_rejects_negative_gain);
    RUN_TEST(test_begin_rejects_non_finite_gain);
    RUN_TEST(test_begin_rejects_frequency_out_of_range);
    RUN_TEST(test_begin_accepts_frequency_limits);
    RUN_TEST(test_compute_before_begin_does_nothing);
    RUN_TEST(test_compute_skipped_before_cycle_time);
    RUN_TEST(test_p_only_output_is_kp_times_error);
    RUN_TEST(test_p_sign_follows_error);
    RUN_TEST(test_i_grows_linearly_with_constant_error);
    RUN_TEST(test_saturation_freezes_integral);
    RUN_TEST(test_d_zero_when_error_constant);
    RUN_TEST(test_d_reacts_to_error_change);
    RUN_TEST(test_output_finite_when_no_time_passed);
    RUN_TEST(test_dt_correct_across_micros_overflow);
    RUN_TEST(test_two_controllers_in_same_loop_see_same_dt);
    return UNITY_END();
}
