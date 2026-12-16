// Testy klasy Mixer (lib/MotorMix).
//
// Konwencje przyjęte w testach (zgodne z obecną macierzą mix_):
//   wiersz YAW   = { 1, -1,  1, -1}
//   wiersz PITCH = { 1,  1, -1, -1}
//   wiersz ROLL  = {-1,  1,  1, -1}
//   wejścia yaw/pitch/roll w zakresie -1..1, throttle 0..1, wyjścia silników 0..1.
// Jeśli zmienisz numerację silników albo znaki w macierzy, zaktualizuj EXPECTED_* niżej.

#include <unity.h>
#include <MotorMix.h>

#include <array>
#include <cmath>
#include <limits>

static constexpr float EPS = 1e-5f;

static const std::array<float, 4> EXPECTED_YAW   = { 1.0f, -1.0f,  1.0f, -1.0f};
static const std::array<float, 4> EXPECTED_PITCH = { 1.0f,  1.0f, -1.0f, -1.0f};
static const std::array<float, 4> EXPECTED_ROLL  = {-1.0f,  1.0f,  1.0f, -1.0f};

// Zmienne, na które wskazują referencje w Control. Muszą żyć dłużej niż Mixer.
static float yaw, pitch, roll, throttle;

void setUp() {
    yaw = pitch = roll = throttle = 0.0f;
}

void tearDown() {}

static Mixer make_mixer() {
    return Mixer(Control{yaw, pitch, roll, throttle});
}

static void assert_outputs(const std::array<float, 4>& expected, const std::array<float, 4>& actual) {
    for (std::size_t i = 0; i < 4; ++i) {
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(EPS, expected[i], actual[i], "rozne wyjscie silnika");
    }
}

// ---------- podstawowe zachowanie ----------

void test_hover_all_motors_equal_throttle() {
    Mixer mixer = make_mixer();
    mixer.begin(1.0f, 1.0f);
    throttle = 0.5f;
    mixer.steer();
    assert_outputs({0.5f, 0.5f, 0.5f, 0.5f}, mixer.get_output());
}

void test_zero_and_full_throttle_without_attitude() {
    Mixer mixer = make_mixer();
    mixer.begin(1.0f, 1.0f);

    throttle = 0.0f;
    mixer.steer();
    assert_outputs({0.0f, 0.0f, 0.0f, 0.0f}, mixer.get_output());

    throttle = 1.0f;
    mixer.steer();
    assert_outputs({1.0f, 1.0f, 1.0f, 1.0f}, mixer.get_output());
}

// Każda oś osobno: wyjście = throttle + komenda * wiersz macierzy.
static void check_single_axis(float& axis, const std::array<float, 4>& row) {
    Mixer mixer = make_mixer();
    mixer.begin(1.0f, 1.0f);
    throttle = 0.5f;
    axis = 0.2f;
    mixer.steer();
    std::array<float, 4> expected{};
    for (std::size_t i = 0; i < 4; ++i) {
        expected[i] = 0.5f + 0.2f * row[i];
    }
    assert_outputs(expected, mixer.get_output());
}

void test_yaw_pattern() { check_single_axis(yaw, EXPECTED_YAW); }
void test_pitch_pattern() { check_single_axis(pitch, EXPECTED_PITCH); }
void test_roll_pattern() { check_single_axis(roll, EXPECTED_ROLL); }

void test_reads_current_control_values_through_references() {
    Mixer mixer = make_mixer();
    mixer.begin(1.0f, 1.0f);
    throttle = 0.5f;
    mixer.steer();
    const std::array<float, 4> before = mixer.get_output();

    roll = 0.3f;  // zmiana zmiennej "z zewnątrz", bez ponownego tworzenia Mixera
    mixer.steer();
    TEST_ASSERT_FALSE_MESSAGE(std::fabs(before[1] - mixer.get_output()[1]) < EPS,
                              "Mixer nie widzi nowej wartosci roll");
}

// ---------- zakres wyjść ----------

void test_outputs_always_within_0_1() {
    Mixer mixer = make_mixer();
    mixer.begin(1.0f, 1.0f);
    const float cmds[] = {-1.0f, -0.5f, 0.0f, 0.5f, 1.0f};
    const float throttles[] = {0.0f, 0.1f, 0.5f, 0.9f, 1.0f};
    for (float y : cmds) for (float p : cmds) for (float r : cmds) for (float t : throttles) {
        yaw = y; pitch = p; roll = r; throttle = t;
        mixer.steer();
        for (float out : mixer.get_output()) {
            TEST_ASSERT_TRUE_MESSAGE(out >= -EPS && out <= 1.0f + EPS, "wyjscie poza zakresem 0..1");
        }
    }
}

// Przy pełnym gazie i małej komendzie orientacji różnica między silnikami
// ma zostać zachowana (gaz jest ograniczany, a nie sterowanie orientacją).
void test_attitude_difference_kept_at_full_throttle() {
    Mixer mixer = make_mixer();
    mixer.begin(1.0f, 1.0f);
    throttle = 1.0f;
    roll = 0.2f;
    mixer.steer();
    const auto& out = mixer.get_output();
    TEST_ASSERT_FLOAT_WITHIN(EPS, 0.4f, out[1] - out[0]);
    TEST_ASSERT_FLOAT_WITHIN(EPS, 1.0f, out[1]);
}

// ---------- informacja o nasyceniu (anti-windup) ----------

void test_saturation_false_when_demand_fits() {
    Mixer mixer = make_mixer();
    mixer.begin(1.0f, 1.0f);
    throttle = 0.5f;
    roll = 0.1f;
    mixer.steer();
    TEST_ASSERT_FALSE(mixer.get_saturation());
}

void test_saturation_true_when_attitude_demand_too_large() {
    Mixer mixer = make_mixer();
    mixer.begin(1.0f, 1.0f);
    throttle = 0.5f;
    roll = 1.0f;
    pitch = 1.0f;  // łącznie więcej, niż silniki mogą zrealizować
    mixer.steer();
    TEST_ASSERT_TRUE_MESSAGE(mixer.get_saturation(), "mixer nie zglasza nasycenia");
}

// ---------- geometria i begin() ----------

void test_geometry_scales_roll_on_narrow_frame() {
    // length = 2, width = 1: wiersz ROLL skalowany przez width / max = 0.5,
    // wiersz PITCH bez zmian (length / max = 1).
    Mixer mixer = make_mixer();
    mixer.begin(2.0f, 1.0f);
    throttle = 0.5f;
    roll = 0.2f;
    mixer.steer();
    std::array<float, 4> expected{};
    for (std::size_t i = 0; i < 4; ++i) expected[i] = 0.5f + 0.1f * EXPECTED_ROLL[i];
    assert_outputs(expected, mixer.get_output());

    roll = 0.0f;
    pitch = 0.2f;
    mixer.steer();
    for (std::size_t i = 0; i < 4; ++i) expected[i] = 0.5f + 0.2f * EXPECTED_PITCH[i];
    assert_outputs(expected, mixer.get_output());
}

void test_begin_twice_gives_same_result() {
    Mixer once = make_mixer();
    once.begin(2.0f, 1.0f);
    Mixer twice = make_mixer();
    twice.begin(2.0f, 1.0f);
    twice.begin(2.0f, 1.0f);

    throttle = 0.5f;
    roll = 0.2f;
    pitch = 0.2f;
    once.steer();
    twice.steer();
    assert_outputs(once.get_output(), twice.get_output());
}

void test_begin_sets_init_flag() {
    Mixer mixer = make_mixer();
    TEST_ASSERT_FALSE(mixer.get_init());
    mixer.begin(1.0f, 1.0f);
    TEST_ASSERT_TRUE(mixer.get_init());
}

// Błędne wymiary muszą zostać odrzucone: albo wyjątkiem, albo get_init() == false.
static void check_rejected(float length, float width, const char* msg) {
    Mixer mixer = make_mixer();
    bool threw = false;
    try {
        mixer.begin(length, width);
    } catch (...) {
        threw = true;
    }
    TEST_ASSERT_TRUE_MESSAGE(threw || !mixer.get_init(), msg);
}

void test_begin_rejects_zero() { check_rejected(0.0f, 1.0f, "przyjeto dlugosc 0"); }
void test_begin_rejects_negative() { check_rejected(1.0f, -1.0f, "przyjeto ujemna szerokosc"); }
void test_begin_rejects_nan() {
    check_rejected(std::numeric_limits<float>::quiet_NaN(), 1.0f, "przyjeto NaN");
}
void test_begin_rejects_infinity() {
    check_rejected(std::numeric_limits<float>::infinity(), 1.0f, "przyjeto nieskonczonosc");
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_hover_all_motors_equal_throttle);
    RUN_TEST(test_zero_and_full_throttle_without_attitude);
    RUN_TEST(test_yaw_pattern);
    RUN_TEST(test_pitch_pattern);
    RUN_TEST(test_roll_pattern);
    RUN_TEST(test_reads_current_control_values_through_references);
    RUN_TEST(test_outputs_always_within_0_1);
    RUN_TEST(test_attitude_difference_kept_at_full_throttle);
    RUN_TEST(test_saturation_false_when_demand_fits);
    RUN_TEST(test_saturation_true_when_attitude_demand_too_large);
    RUN_TEST(test_geometry_scales_roll_on_narrow_frame);
    RUN_TEST(test_begin_twice_gives_same_result);
    RUN_TEST(test_begin_sets_init_flag);
    RUN_TEST(test_begin_rejects_zero);
    RUN_TEST(test_begin_rejects_negative);
    RUN_TEST(test_begin_rejects_nan);
    RUN_TEST(test_begin_rejects_infinity);
    return UNITY_END();
}
