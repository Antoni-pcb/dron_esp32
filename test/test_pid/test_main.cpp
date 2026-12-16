// Testy klasy PID (lib/PID).
//
// Czas pochodzi z atrapy micros() (test/mocks/Arduino.h), więc testy same
// decydują, ile czasu "minęło" między wywołaniami compute().
//
// Założenie o jednostkach: testy zakładają, że PID liczy dt w SEKUNDACH
// (wtedy Ki i Kd nie zależą od tego, jakim zegarem mierzysz czas).
// Jeśli świadomie liczysz dt w mikrosekundach, ustaw SECONDS_PER_US = 1.0f.

#include <unity.h>
#include <Arduino.h>
#include <PID.h>

#include <cmath>
#include <cstdint>

static constexpr float SECONDS_PER_US = 1e-6f;
static constexpr uint32_t STEP_US = 1000;  // krok pętli: 1 ms
static constexpr float STEP = STEP_US * SECONDS_PER_US;
static constexpr float EPS = 1e-4f;

static float input, output, setpoint;

void setUp() {
    mock::reset();
    mock::set_micros(1000000);  // dowolny punkt startowy, różny od zera
    input = output = setpoint = 0.0f;
}

void tearDown() {}

// ---------- człon P ----------

void test_p_only_output_is_kp_times_error() {
    PID pid(input, output, setpoint);
    pid.set_gains(2.0f, 0.0f, 0.0f);
    setpoint = 1.0f;
    input = 0.25f;
    mock::advance_micros(STEP_US);
    pid.compute();
    TEST_ASSERT_FLOAT_WITHIN(EPS, 1.5f, output);
}

void test_p_sign_follows_error() {
    PID pid(input, output, setpoint);
    pid.set_gains(1.0f, 0.0f, 0.0f);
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
    pid.set_gains(0.0f, 1.0f, 0.0f);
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
    pid.set_gains(0.0f, 1.0f, 0.0f);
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
    pid.set_gains(0.0f, 0.0f, 1.0f);
    setpoint = 1.0f;
    mock::advance_micros(STEP_US);
    pid.compute();
    mock::advance_micros(STEP_US);
    pid.compute();  // błąd się nie zmienił -> pochodna 0
    TEST_ASSERT_FLOAT_WITHIN(EPS, 0.0f, output);
}

void test_d_reacts_to_error_change() {
    PID pid(input, output, setpoint);
    pid.set_gains(0.0f, 0.0f, 1.0f);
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
    pid.set_gains(1.0f, 1.0f, 1.0f);
    setpoint = 1.0f;
    pid.compute();
    TEST_ASSERT_FLOAT_IS_DETERMINATE(output);
}

// Przepełnienie micros() (co ok. 71 minut) nie może zaburzyć dt.
void test_dt_correct_across_micros_overflow() {
    mock::set_micros(UINT32_MAX - 2500);  // przepełnienie wypadnie w 3. kroku
    PID pid(input, output, setpoint);
    pid.set_gains(0.0f, 1.0f, 0.0f);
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
    a.set_gains(0.0f, 1.0f, 0.0f);
    b.set_gains(0.0f, 1.0f, 0.0f);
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
