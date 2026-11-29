#pragma once
#include <cstdint>
#include <cstdlib>

// Single-threaded fixture: reject nested locks rather than pretending they succeed.
using SemaphoreHandle_t = bool*;
inline SemaphoreHandle_t xSemaphoreCreateMutex() { return new bool(false); }
inline int xSemaphoreTake(SemaphoreHandle_t lock, uint32_t) {
    if (*lock) return 0; // non-recursive mutex miss; this cooperative model does not measure wait time
    *lock = true;
    return 1;
}
inline void xSemaphoreGive(SemaphoreHandle_t lock) {
    if (!*lock) std::abort();
    *lock = false;
}
