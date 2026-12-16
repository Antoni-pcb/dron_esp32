// Atrapa (mock) Arduino.h dla środowiska [env:native].
//
// Kompilator w testach natywnych dostaje -I test/mocks, więc #include <Arduino.h>
// w bibliotekach trafia tutaj zamiast do prawdziwego frameworka. Plik udaje tylko
// te funkcje, których używa projekt, i pozwala testom sterować czasem oraz podglądać,
// co zostało wysłane do LEDC.
//
// Odpowiada API Arduino-ESP32 core 2.x (ledcSetup / ledcAttachPin / ledcWrite po kanale).
#pragma once

#include <cstdint>
#include <cmath>
#include <map>

namespace mock {

// ---------- czas ----------
inline uint32_t now_us = 0;

inline void set_micros(uint32_t t) { now_us = t; }
inline void advance_micros(uint32_t dt) { now_us += dt; }

// ---------- LEDC ----------
struct ChannelSetup {
    double freq = 0;
    uint8_t bits = 0;
};

inline std::map<uint8_t, ChannelSetup> ledc_setup;   // kanał -> konfiguracja
inline std::map<uint8_t, uint8_t> ledc_pin_channel;  // pin -> kanał
inline std::map<uint8_t, uint32_t> ledc_duty;        // kanał -> ostatnie duty
inline std::map<uint8_t, int> ledc_write_count;      // kanał -> liczba ledcWrite
inline int ledc_fail_channel = -1;                   // kanał, dla którego ledcSetup ma zwrócić 0

inline void reset() {
    now_us = 0;
    ledc_setup.clear();
    ledc_pin_channel.clear();
    ledc_duty.clear();
    ledc_write_count.clear();
    ledc_fail_channel = -1;
}

}  // namespace mock

inline uint32_t micros() { return mock::now_us; }
inline uint32_t millis() { return mock::now_us / 1000; }

inline double ledcSetup(uint8_t channel, double freq, uint8_t bits) {
    if (channel == mock::ledc_fail_channel) {
        return 0;
    }
    mock::ledc_setup[channel] = {freq, bits};
    return freq;
}

inline void ledcAttachPin(uint8_t pin, uint8_t channel) {
    mock::ledc_pin_channel[pin] = channel;
}

inline void ledcWrite(uint8_t channel, uint32_t duty) {
    mock::ledc_duty[channel] = duty;
    mock::ledc_write_count[channel]++;
}
