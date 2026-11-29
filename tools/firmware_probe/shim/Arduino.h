#pragma once

// Host transport fixture. No device files or OS serial API.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstddef>
using std::min;
using std::max;
using std::isfinite;
template<class T> inline T constrain(T x, T lo, T hi) { return x < lo ? lo : x > hi ? hi : x; }
inline constexpr float PI = 3.14159265358979323846f, DEG_TO_RAD = PI/180.0f, RAD_TO_DEG = 180.0f/PI;
inline struct { void restart() { std::abort(); } unsigned getFreeHeap() { return 0; } } ESP;
using portMUX_TYPE = bool;
constexpr bool portMUX_INITIALIZER_UNLOCKED = false;
inline void portENTER_CRITICAL(bool* p) { if (*p) std::abort(); *p=true; }
inline void portEXIT_CRITICAL(bool* p) { if (!*p) std::abort(); *p=false; }
#include <cstdint>
#include <cstring>
#include <deque>
#include <vector>

inline uint32_t simulated_ms = 0;
inline uint32_t millis() { return simulated_ms; }

enum { LOW = 0, HIGH = 1, OUTPUT = 1, INPUT = 0, ADC_11db = 3, SERIAL_8N1 = 0 };
inline void analogSetPinAttenuation(int,int) { std::abort(); }
inline int analogReadMilliVolts(int) { std::abort(); }
inline int analogRead(int) { std::abort(); }
inline int digitalRead(int) { std::abort(); }
inline int pin_level = LOW;
inline void pinMode(int, int) {}
inline void digitalWrite(int, int level) { pin_level = level; }

struct HardwareSerial {
    std::deque<uint8_t> rx;
    std::vector<uint8_t> tx;
    int tx_capacity = 1024;

    void flush() {} // in-memory writes complete immediately
    int available() const { return static_cast<int>(rx.size()); }
    int availableForWrite() const { return tx_capacity; }
    int read() {
        if (rx.empty()) return -1;
        auto byte = rx.front(); rx.pop_front(); return byte;
    }
    size_t write(const uint8_t* data, size_t count) {
        tx.insert(tx.end(), data, data + count);
        return count;
    }
    void setRxBufferSize(size_t) {}
    void setTxBufferSize(size_t) {}
    void begin(int, int, int, int) {}
};

inline HardwareSerial Serial, Serial2;
